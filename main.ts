// Rubik's Cube solver — a two-phase (Kociemba) solver written from the cube's
// geometry. Every move table is derived at startup from 3D rotations of the
// facelets, so nothing here is a copied table: the program builds its own
// cubie model, its own coordinates and its own pruning tables, then searches
// for the shortest solution it can find inside a fixed node budget.
//
// Entry point: main.ts at the repository root, Node 22. It reads
// /input/<id>/cube.txt (a 54-letter facelet string, Kociemba order) for each
// of the 10 instances and writes /output/<id>/solution.txt. Deterministic:
// the search counts nodes, never the clock, and every run on the same set
// gives the same answers byte for byte.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- 3D geometry
// Faces in Kociemba order: U, R, F, D, L, B. A facelet is (face, row, col),
// row/col read as the face is seen from outside with U up. Positions use
// x right, y up, z toward F; each coordinate is -1, 0 or 1.
const FACES = 'URFDLB';

// Position and outward normal of facelet (face f, row r, col c).
function faceletGeom(f, r, c) {
  switch (f) {
    case 0: return { p: [c - 1, 1, r - 1], n: [0, 1, 0] }; // U
    case 1: return { p: [1, 1 - r, 1 - c], n: [1, 0, 0] }; // R
    case 2: return { p: [c - 1, 1 - r, 1], n: [0, 0, 1] }; // F
    case 3: return { p: [c - 1, -1, 1 - r], n: [0, -1, 0] }; // D
    case 4: return { p: [-1, 1 - r, c - 1], n: [-1, 0, 0] }; // L
    default: return { p: [1 - c, 1 - r, -1], n: [0, 0, -1] }; // B
  }
}

const key3 = (v) => (v[0] + 1) * 9 + (v[1] + 1) * 3 + (v[2] + 1);
// Index of the facelet at position p with outward normal n.
const GEOM_TO_INDEX = new Map();
for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
  const g = faceletGeom(f, r, c);
  GEOM_TO_INDEX.set(key3(g.p) * 27 + key3(g.n), f * 9 + r * 3 + c);
}

// A clockwise quarter turn of a face, seen from outside it, is a -90 degree
// rotation about that face's outward normal. rot(axis, dir) returns the
// function mapping a vector by that rotation; dir = -1 is clockwise.
function rot(axis, dir) {
  // axis: 0 = x, 1 = y, 2 = z. Rotation by dir*90 degrees about the axis.
  return (v) => {
    const [x, y, z] = v;
    if (axis === 0) return dir === -1 ? [x, z, -y] : [x, -z, y];
    if (axis === 1) return dir === -1 ? [-z, y, x] : [z, y, -x];
    return dir === -1 ? [y, -x, z] : [-y, x, z];
  };
}
// Face f's outward normal axis and the sign for its clockwise turn.
const FACE_AXIS = [1, 0, 2, 1, 0, 2]; // U:y, R:x, F:z, D:y, L:x, B:z
const FACE_DIR = [-1, -1, -1, 1, 1, 1]; // D/L/B are clockwise about -axis

// Facelet permutation of a clockwise quarter turn of face f: new[i] = old[P[i]].
function faceTurnPerm(f) {
  const R = rot(FACE_AXIS[f], FACE_DIR[f]);
  const axis = FACE_AXIS[f];
  const nrm = [0, 0, 0];
  nrm[axis] = FACE_DIR[f] < 0 ? 1 : -1; // outward normal of face f
  const P = new Array(54);
  for (let i = 0; i < 54; i++) P[i] = i;
  for (let g = 0; g < 54; g++) {
    const ff = (g / 9) | 0, r = ((g / 3) | 0) % 3, c = g % 3;
    const { p, n } = faceletGeom(ff, r, c);
    if (p[axis] !== nrm[axis]) continue; // not on the turning face
    const p2 = R(p), n2 = R(n);
    const j = GEOM_TO_INDEX.get(key3(p2) * 27 + key3(n2));
    P[j] = g;
  }
  return P;
}
const TURN_PERM = [0, 1, 2, 3, 4, 5].map(faceTurnPerm);
const applyPerm = (s, P) => {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = s[P[i]];
  return out.join('');
};

// ---------------------------------------------------------------- cubie model
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB, DR,
// DF, DL, DB, FR, FL, BL, BR. A cubie is named by the faces of its solved
// position, in the order its facelets are listed below.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The cube a facelet string names, in cubie form, or null when it names none.
function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const seenC = new Set(), seenE = new Set();
  for (let i = 0; i < 8; i++) {
    const [a, b, c] = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[[a, b, c][ori]] !== 'U' && s[[a, b, c][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[[a, b, c][(ori + 1) % 3]], col2 = s[[a, b, c][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[[a, b, c][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const [a, b] = EDGE_FACELET[i];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === s[a] && ec[1] === s[b]);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === s[b] && ec[1] === s[a]);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j; eo[i] = o;
  }
  const cube = { cp, co, ep, eo };
  if (cubeToFacelets(cube) !== s) return null;
  return cube;
}

function cubeToFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++)
    out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++)
    out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// A basic quarter turn, derived: apply the face's facelet permutation to the
// solved cube and read the cubie form back. {cp, co, ep, eo} with the
// multiply convention: result.cp[to] = this.cp[m.cp[to]], co adds mod 3, and
// the same for edges mod 2.
function deriveBasic(face) {
  const moved = applyPerm(SOLVED_FACELETS, TURN_PERM[face]);
  const c = cubeFromFacelets(moved);
  if (c === null) throw new Error('derived turn does not parse');
  return c;
}
const BASIC = [0, 1, 2, 3, 4, 5].map(deriveBasic);

// The cube after applying move m (face*3 + power; power 0 quarter, 1 half,
// 2 counter-quarter). Pure: returns a fresh cube.
function applyMove(c, m) {
  const face = BASIC[(m / 3) | 0];
  const times = (m % 3) + 1;
  let cp = c.cp, co = c.co, ep = c.ep, eo = c.eo;
  for (let k = 0; k < times; k++) {
    const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
    for (let to = 0; to < 8; to++) { ncp[to] = cp[face.cp[to]]; nco[to] = (co[face.cp[to]] + face.co[to]) % 3; }
    for (let to = 0; to < 12; to++) { nep[to] = ep[face.ep[to]]; neo[to] = (eo[face.ep[to]] + face.eo[to]) % 2; }
    cp = ncp; co = nco; ep = nep; eo = neo;
  }
  return { cp, co, ep, eo };
}

const solvedCube = () => ({ cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] });
const isSolved = (c) => {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
};
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- coordinates
// Kociemba coordinates. A coordinate is a number naming one aspect of the
// cube: twist (corner orientations, 3^7), flip (edge orientations, 2^11),
// and permutation indices for a chosen set of cubies: the number is
// a * k! + b where a is the colexicographic rank of the positions holding the
// set (a = sum of C(position_i, i+1) over the set's positions in increasing
// order) and b is the Lehmer rank of the set's order in those positions.

const Cnk = (n, k) => {
  if (n < k || k < 0) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i > n - k; i--, j++) { s *= i; s /= j; }
  return s;
};
const fact = (n) => { let r = 1; for (let i = 2; i <= n; i++) r *= i; return r; };

// Index of a set of cubies (values start..end) among the corners (nPos 8) or
// edges (nPos 12). get/set are exact inverses. With fromEnd, the combination
// rank is taken on reversed positions, so the set's home positions (the
// highest ones) rank 0 — the slice edges' home is the middle layer, which is
// what phase 1 drives the cube to, so FRtoBR uses fromEnd.
function permCoord(isCorner, start, end, fromEnd = false) {
  const nPos = isCorner ? 8 : 12;
  const k = end - start + 1;
  const kFact = fact(k);
  const name = isCorner ? 'cp' : 'ep';
  return {
    size: Cnk(nPos, k) * kFact,
    get(c) {
      const perm = c[name];
      const our = [];
      let a = 0;
      if (fromEnd) {
        for (let j = nPos - 1; j >= 0; j--) {
          if (start <= perm[j] && perm[j] <= end) {
            a += Cnk(nPos - 1 - j, our.length + 1);
            our.push(perm[j]);
          }
        }
        our.reverse();
      } else {
        for (let j = 0; j < nPos; j++) {
          if (start <= perm[j] && perm[j] <= end) {
            a += Cnk(j, our.length + 1);
            our.push(perm[j]);
          }
        }
      }
      let b = 0;
      const rest = [];
      for (let v = start; v <= end; v++) rest.push(v);
      for (let i = 0; i < k; i++) {
        const idx = rest.indexOf(our[i]);
        b = b * (k - i) + idx;
        rest.splice(idx, 1);
      }
      return a * kFact + b;
    },
    set(c, index) {
      const a = (index / kFact) | 0;
      let b = index % kFact;
      const perm = c[name];
      for (let i = 0; i < nPos; i++) perm[i] = -1;
      // Positions: the k-subset of colex rank a (on reversed positions when
      // fromEnd, mapped back afterwards).
      const pos = [];
      let rem = a, need = k;
      for (let j = nPos - 1; j >= 0 && need > 0; j--) {
        const cc = Cnk(j, need);
        if (rem >= cc) { pos.push(j); rem -= cc; need--; }
      }
      pos.reverse();
      const real = fromEnd ? pos.map((j) => nPos - 1 - j).sort((x, y) => x - y) : pos;
      // Order: Lehmer decode of b into the values start..end.
      const vals = [];
      for (let v = start; v <= end; v++) vals.push(v);
      for (let i = 0; i < k; i++) {
        const f = fact(k - 1 - i);
        const idx = (b / f) | 0;
        b %= f;
        perm[real[i]] = vals[idx];
        vals.splice(idx, 1);
      }
      return c;
    },
  };
}

const twistCoord = {
  size: 2187,
  get(c) { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; },
  set(c, t) {
    let parity = 0;
    for (let i = 6; i >= 0; i--) { const o = t % 3; t = (t / 3) | 0; c.co[i] = o; parity += o; }
    c.co[7] = (3 - (parity % 3)) % 3;
    return c;
  },
};
const flipCoord = {
  size: 2048,
  get(c) { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; },
  set(c, f) {
    let parity = 0;
    for (let i = 10; i >= 0; i--) { const o = f % 2; f = (f / 2) | 0; c.eo[i] = o; parity += o; }
    c.eo[11] = (2 - (parity % 2)) % 2;
    return c;
  },
};

const COORD = {
  twist: twistCoord,
  flip: flipCoord,
  FRtoBR: permCoord(false, 8, 11, true),
  URFtoDLF: permCoord(true, 0, 5),
  URtoDF: permCoord(false, 0, 5),
  URtoUL: permCoord(false, 0, 2),
  UBtoDF: permCoord(false, 3, 5),
};
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_SLICE2 = 24;
const N_URFtoDLF = 20160, N_URtoDF = 20160;

const cornerParity = (c) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
};

// ---------------------------------------------------------------- tables
// Move table for one coordinate: table[v*18 + m] = the coordinate after
// move m. Built by setting a scratch cube to each value and applying the
// move (corner or edge half of the cube only, so the other half stays solved).
function moveTable(coord, isCorner) {
  const table = new Int32Array(coord.size * 18);
  const cube = solvedCube();
  for (let i = 0; i < coord.size; i++) {
    coord.set(cube, i);
    for (let m = 0; m < 18; m++) {
      const next = applyMove(cube, m);
      table[i * 18 + m] = coord.get(next);
    }
    // Reset the cube to solved before the next value (set() only writes its
    // own coordinate, so restore the other half explicitly).
    const s = solvedCube();
    cube.cp = s.cp; cube.co = s.co; cube.ep = s.ep; cube.eo = s.eo;
  }
  return table;
}

// Pruning table by breadth-first search from 0: table[i] is the fewest moves
// taking coordinate i to 0. next(i, m) is the transition.
function pruningTable(size, moves, next) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const queue = [0];
  let head = 0;
  while (head < queue.length) {
    const i = queue[head++];
    const d = table[i] + 1;
    for (const m of moves) {
      const j = next(i, m);
      if (table[j] === 255) { table[j] = d; queue.push(j); }
    }
  }
  return table;
}

const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U U2 U' R2 F2 D D2 D' L2 B2
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];

const T = {};
function initTables() {
  if (T.ready) return;
  T.twist = moveTable(COORD.twist, true);
  T.flip = moveTable(COORD.flip, false);
  T.FRtoBR = moveTable(COORD.FRtoBR, false);
  T.URFtoDLF = moveTable(COORD.URFtoDLF, true);
  T.URtoDF = moveTable(COORD.URtoDF, false);
  T.URtoUL = moveTable(COORD.URtoUL, false);
  T.UBtoDF = moveTable(COORD.UBtoDF, false);
  // merge[urtoul * 336 + ubtodf] = the URtoDF coordinate of the cube holding
  // those two edge triples. Only the 336 values each side can take inside
  // phase 2 are combined (the three edges sit among the eight U/D positions).
  T.merge = new Int32Array(336 * 336);
  const a = solvedCube(), b = solvedCube();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      COORD.URtoUL.set(a, x);
      COORD.UBtoDF.set(b, y);
      let bad = false;
      for (let i = 0; i < 12; i++) {
        if (a.ep[i] !== -1) {
          if (b.ep[i] !== -1) { bad = true; break; }
          b.ep[i] = a.ep[i];
        }
      }
      T.merge[x * 336 + y] = bad ? -1 : COORD.URtoDF.get(b);
      const s = solvedCube();
      a.cp = s.cp; a.co = s.co; a.ep = s.ep; a.eo = s.eo;
      const s2 = solvedCube();
      b.cp = s2.cp; b.co = s2.co; b.ep = s2.ep; b.eo = s2.eo;
    }
  }
  const all18 = Array.from({ length: 18 }, (_, m) => m);
  T.sliceTwist = pruningTable(N_SLICE * N_TWIST, all18, (i, m) => {
    const slice = i % N_SLICE, twist = (i / N_SLICE) | 0;
    return T.twist[twist * 18 + m] * N_SLICE + ((T.FRtoBR[slice * N_SLICE2 * 18 + m] / N_SLICE2) | 0);
  });
  T.sliceFlip = pruningTable(N_SLICE * N_FLIP, all18, (i, m) => {
    const slice = i % N_SLICE, flip = (i / N_SLICE) | 0;
    return T.flip[flip * 18 + m] * N_SLICE + ((T.FRtoBR[slice * N_SLICE2 * 18 + m] / N_SLICE2) | 0);
  });
  T.sliceURFtoDLFParity = pruningTable(N_SLICE2 * N_URFtoDLF * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N_SLICE2, c = (i / 2 / N_SLICE2) | 0;
    return (T.URFtoDLF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.sliceURtoDFParity = pruningTable(N_SLICE2 * N_URtoDF * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N_SLICE2, c = (i / 2 / N_SLICE2) | 0;
    return (T.URtoDF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.ready = true;
}

// ---------------------------------------------------------------- the search
// Two-phase search. Phase 1 drives the cube into the subgroup H = <U, D, R2,
// F2, L2, B2> (all corners and edges oriented, the four middle edges in the
// middle layer); phase 2 finishes inside H. Both phases are iterative
// deepening with the pruning tables as admissible distance bounds, so the
// first solution found at a given total length is the shortest two-phase
// solution of that length, and the search keeps going for shorter ones until
// its node budget is spent. The budget is a count of search nodes, never the
// clock, so the answers are deterministic.

const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Moves allowed after a move of face f in phase 1: no face twice running,
// opposite faces only in the order U D, R L, F B.
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let face = 0; face < 6; face++)
    if (last === 6 || (face !== last && face !== last - 3))
      for (let p = 0; p < 3; p++) out.push(face * 3 + p);
  return out;
});
const NEXT2 = Array.from({ length: 7 }, (_, last) =>
  MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3)));

function solve(cube, { maxLength = 22, nodes = Infinity } = {}) {
  initTables();
  const flip0 = COORD.flip.get(cube);
  const twist0 = COORD.twist.get(cube);
  const frtobr0 = COORD.FRtoBR.get(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORD.URFtoDLF.get(cube);
  const urtoul0 = COORD.URtoUL.get(cube);
  const ubtodf0 = COORD.UBtoDF.get(cube);

  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLength + 1;
  let spent = 0;
  let stop = false;

  const dist1 = (flip, twist, slice) =>
    Math.max(T.sliceFlip[N_SLICE * flip + slice], T.sliceTwist[N_SLICE * twist + slice]);
  const dist2 = (urtodf, urftodlf, frtobr, parity) =>
    Math.max(
      T.sliceURtoDFParity[(N_SLICE2 * urtodf + frtobr) * 2 + parity],
      T.sliceURFtoDLFParity[(N_SLICE2 * urftodlf + frtobr) * 2 + parity],
    );

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodes) { stop = true; return false; }
    if (togo === 0) return dist2(urtodf, urftodlf, frtobr, parity) === 0;
    if (dist2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    for (const m of NEXT2[last]) {
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, T.URtoDF[urtodf * 18 + m], T.URFtoDLF[urftodlf * 18 + m], T.FRtoBR[frtobr * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = urftodlf0, frtobr = frtobr0, parity = parity0;
    let urtoul = urtoul0, ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = T.URFtoDLF[urftodlf * 18 + m];
      frtobr = T.FRtoBR[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = T.URtoUL[urtoul * 18 + m];
      ubtodf = T.UBtoDF[ubtodf * 18 + m];
    }
    const urtodf = T.merge[urtoul * 336 + ubtodf];
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodes) { stop = true; return; }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    for (const m of NEXT1[last]) {
      path[depth] = m;
      phase1(depth + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m], (T.FRtoBR[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: spent };
}

// ---------------------------------------------------------------- orientations
// The two-phase subgroup is tied to the U/D axis, so the same cube solved
// with a different pair of faces as U/D gives a different (often shorter)
// two-phase solution. Three rotations cover the three axes: identity (U/D is
// the y axis), R becomes U (the x axis), F becomes U (the z axis). A solution
// of the rotated cube maps back move by move: a turn of the rotated face f'
// is a turn of the original face whose normal rotates onto f' 's, same power.
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const ROTATIONS = [
  { fwd: (v) => [v[0], v[1], v[2]], inv: (v) => [v[0], v[1], v[2]] },
  { fwd: (v) => [-v[1], v[0], v[2]], inv: (v) => [v[1], -v[0], v[2]] }, // R -> U
  { fwd: (v) => [v[0], v[2], -v[1]], inv: (v) => [v[0], -v[2], v[1]] }, // F -> U
];

function rotateFacelets(s, rot) {
  const out = new Array(54);
  for (let g = 0; g < 54; g++) {
    const f = (g / 9) | 0, r = ((g / 3) | 0) % 3, c = g % 3;
    const { p, n } = faceletGeom(f, r, c);
    const j = GEOM_TO_INDEX.get(key3(rot.fwd(p)) * 27 + key3(rot.fwd(n)));
    out[j] = s[g];
  }
  return out.join('');
}

function rotationMoveMap(rot) {
  const map = new Array(6);
  for (let f2 = 0; f2 < 6; f2++) {
    const n = FACE_NORMAL[f2];
    const src = rot.inv(n);
    map[f2] = FACE_NORMAL.findIndex((m) => m[0] === src[0] && m[1] === src[1] && m[2] === src[2]);
  }
  return map; // map[rotated face] = original face
}
const ROT_MAPS = ROTATIONS.map(rotationMoveMap);

// Solve one cube: try each orientation with its node budget, keep the
// shortest solution. The identity orientation gets the largest budget so a
// solution is all but certain even when the others find nothing.
const NODES_MAIN = 16000000;
const NODES_ALT = 8000000;

function solveCube(cube) {
  let best = null;
  for (let o = 0; o < ROTATIONS.length; o++) {
    const rot = ROTATIONS[o];
    const rc = o === 0 ? cube : cubeFromFacelets(rotateFacelets(cubeToFacelets(cube), rot));
    if (rc === null) continue;
    const r = solve(rc, { nodes: o === 0 ? NODES_MAIN : NODES_ALT });
    if (r.moves === null) continue;
    const map = ROT_MAPS[o];
    const moves = r.moves.map((m) => map[(m / 3) | 0] * 3 + (m % 3));
    if (best === null || moves.length < best.length) best = moves;
  }
  return best;
}

// ---------------------------------------------------------------- driver
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  const cube = cubeFromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const moves = solveCube(cube) ?? [];
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
