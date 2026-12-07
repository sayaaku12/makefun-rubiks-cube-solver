// solver.mjs — Variant A: from-scratch Kociemba two-phase Rubik's Cube solver.
// Written fresh in this session from the published algorithm (Kociemba, "The Two-Phase
// Algorithm") and from the cube's 3D geometry. No code is copied from any existing solver.
//
// Structure:
//   1. Geometry: facelets as 3D positions + normals; face turns as 90-degree rotations.
//      The six basic moves are DERIVED by rotating the solved cube's facelets, then
//      parsing the result back into cubie form. (Validated against the kit oracle.)
//   2. Coordinates: twist (3^7), flip (2^11), FRtoBR slice+perm (495*24), URFtoDLF,
//      URtoUL / UBtoDF (merged into URtoDF), corner parity. Combinadic + Lehmer indexing,
//      written from the definitions, self-consistent (set/get are exact inverses).
//   3. Pruning tables, all BFS-generated at startup (queue BFS, deterministic):
//      sliceTwist, sliceFlip, sliceURFtoDLFParity, sliceURtoDFParity, and the extra
//      combined twistFlip table (2187 x 2048) — the structural edge over the standard
//      max(sliceFlip, sliceTwist) bound.
//   4. Search: IDA* phase 1 (18 moves) + IDA* phase 2 (10 moves), node-budgeted,
//      keeps searching after the first solution for shorter ones.
//   5. Views: 3 UD axes x {cube, inverse cube} = 6 views; best (shortest) wins.
//   6. Post-process: merge/cancel simplification, verified solved before returning.
//
// Determinism: every budget is a node count. No clock, no randomness anywhere.

// ------------------------------------------------------------------ geometry
// Faces U=0 R=1 F=2 D=3 L=4 B=5. Facelet index = face*9 + row*3 + col, rows read top to
// bottom as the face is seen from outside (U up for R/F/L/B, F at the bottom of U's
// picture, F at the top of D's). A facelet is a 3D position (x,y,z in -1..1) plus an
// outward normal. +x = R, +y = U, +z = F.
const FACES = 'URFDLB';
const FACE_NORM = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

// (face, row, col) -> position, derived from the net orientation in the header above.
function faceletPos(face, r, c) {
  switch (face) {
    case 0: return [c - 1, 1, r - 1];   // U: F at the bottom of the picture
    case 1: return [1, 1 - r, 1 - c];   // R
    case 2: return [c - 1, 1 - r, 1];   // F
    case 3: return [c - 1, -1, 1 - r];  // D: F at the top of the picture
    case 4: return [-1, 1 - r, c - 1];  // L
    case 5: return [1 - c, 1 - r, -1];  // B
  }
  throw new Error('bad face');
}

const POS = new Array(54);    // POS[i] = [x,y,z] of facelet i
const NORM = new Array(54);   // NORM[i] = outward normal of facelet i
const POSNORM_TO_I = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const i = f * 9 + r * 3 + c;
      POS[i] = faceletPos(f, r, c);
      NORM[i] = FACE_NORM[f];
      POSNORM_TO_I.set(POS[i].join(',') + '|' + NORM[i].join(','), i);
    }
  }
}
const faceletAt = (p, n) => POSNORM_TO_I.get(p.join(',') + '|' + n.join(','));

// Clockwise quarter turn of face f, as seen looking at that face from outside:
// a rotation of the turning layer about the face axis. (x,y,z) -> rotated coords.
const ROT = [
  (x, y, z) => [-z, y, x],   // U: about +y by -90 deg
  (x, y, z) => [x, z, -y],   // R: about +x by -90 deg
  (x, y, z) => [y, -x, z],   // F: about +z by -90 deg
  (x, y, z) => [z, y, -x],   // D: about +y by +90 deg
  (x, y, z) => [x, -z, y],   // L: about +x by +90 deg
  (x, y, z) => [-y, x, z],   // B: about +z by +90 deg
];
const IN_LAYER = [
  (x, y, z) => y === 1,
  (x, y, z) => x === 1,
  (x, y, z) => z === 1,
  (x, y, z) => y === -1,
  (x, y, z) => x === -1,
  (x, y, z) => z === -1,
];

// to[j] = index of the facelet slot that old facelet j rotates into under face turn f.
function faceTurnPerm(f) {
  const to = new Int16Array(54);
  for (let j = 0; j < 54; j++) {
    const [x, y, z] = POS[j];
    if (IN_LAYER[f](x, y, z)) {
      const p2 = ROT[f](x, y, z);
      const n2 = ROT[f](NORM[j][0], NORM[j][1], NORM[j][2]);
      to[j] = faceletAt(p2, n2);
    } else {
      to[j] = j;
    }
  }
  return to;
}

// Whole-cube rotations used for the extra views (proper rotations, all facelets move):
// tip-forward: F comes up on top (U <- F). tip-right: R comes up on top (U <- R).
const VIEW_ROT = [
  (x, y, z) => [x, y, z],    // identity
  (x, y, z) => [x, z, -y],   // tip forward: (0,0,1)->(0,1,0)
  (x, y, z) => [-y, x, z],   // tip right: (1,0,0)->(0,1,0)
];
function rotPerm(rot) {
  const to = new Int16Array(54);
  for (let j = 0; j < 54; j++) {
    const p2 = rot(POS[j][0], POS[j][1], POS[j][2]);
    const n2 = rot(NORM[j][0], NORM[j][1], NORM[j][2]);
    to[j] = faceletAt(p2, n2);
  }
  return to;
}
// Colour relabel for a whole-cube rotation: sigma[old face] = new face holding it.
// A colour letter names the face whose centre has that colour; after rotating, the old
// face f's centre sits where the face rot(n_f) is, so colour f is renamed to that face.
function rotColourMap(rot) {
  const sigma = new Array(6);
  for (let f = 0; f < 6; f++) {
    const n2 = rot(FACE_NORM[f][0], FACE_NORM[f][1], FACE_NORM[f][2]);
    sigma[f] = FACE_NORM.findIndex((n) => n[0] === n2[0] && n[1] === n2[1] && n[2] === n2[2]);
  }
  return sigma;
}

// ------------------------------------------------------------------ cubies
// Corners URF UFL ULB UBR DFR DLF DBL DRB (0..7); edges UR UF UL UB DR DF DL DB
// FR FL BL BR (0..11). Face triples give each cubie's facelets in canonical order:
// the U/D facelet first, then the other two (this fixes the orientation convention).
const CORNER_POS = [[1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1], [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1]];
const EDGE_POS = [[1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1], [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1], [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1]];
const CORNER_FACES = [[0, 1, 2], [0, 2, 4], [0, 4, 5], [0, 5, 1], [3, 2, 1], [3, 4, 2], [3, 5, 4], [3, 1, 5]];
const EDGE_FACES = [[0, 1], [0, 2], [0, 4], [0, 5], [3, 1], [3, 2], [3, 4], [3, 5], [2, 1], [2, 4], [5, 4], [5, 1]];
const CORNER_COLOR = CORNER_FACES.map((t) => t.map((f) => FACES[f]).join(''));
const EDGE_COLOR = EDGE_FACES.map((t) => t.map((f) => FACES[f]).join(''));
const CORNER_FACELET = CORNER_FACES.map((fs, i) => fs.map((f) => faceletAt(CORNER_POS[i], FACE_NORM[f])));
const EDGE_FACELET = EDGE_FACES.map((fs, i) => fs.map((f) => faceletAt(EDGE_POS[i], FACE_NORM[f])));

const SOLVED_STRING = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// A cube in cubie form: cp/co (8 corners), ep/eo (12 edges).
// cp[i] = cubie at corner position i; co[i] = its twist (0 = U/D colour on the U/D facelet).
// ep/eo likewise; eo[i] = 0 when the edge's first-listed colour is on its first facelet.
function newCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}
// Parse a 54-letter facelet string into cubie form; null when it names no cube.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = newCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

// The six basic moves, DERIVED: rotate the solved cube's facelets, parse the result.
// BASIC[f] is the cube state after a clockwise quarter turn of face f.
const BASIC = (() => {
  const arr = [];
  for (let f = 0; f < 6; f++) {
    const to = faceTurnPerm(f);
    const out = new Array(54);
    for (let j = 0; j < 54; j++) out[to[j]] = SOLVED_STRING[j];
    const c = fromFacelets(out.join(''));
    if (c === null) throw new Error('geometry: face turn ' + FACES[f] + ' produced no cube');
    arr.push(c);
  }
  return arr;
})();

function cornerMultiply(c, m) {
  const cp = new Array(8);
  const co = new Array(8);
  for (let to = 0; to < 8; to++) {
    const from = m.cp[to];
    cp[to] = c.cp[from];
    co[to] = (c.co[from] + m.co[to]) % 3;
  }
  c.cp = cp;
  c.co = co;
}
function edgeMultiply(c, m) {
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 12; to++) {
    const from = m.ep[to];
    ep[to] = c.ep[from];
    eo[to] = (c.eo[from] + m.eo[to]) % 2;
  }
  c.ep = ep;
  c.eo = eo;
}
// Move number m = face*3 + power (power 0 quarter, 1 half, 2 counter-quarter).
function turn(c, m) {
  const face = BASIC[(m / 3) | 0];
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) {
    cornerMultiply(c, face);
    edgeMultiply(c, face);
  }
  return c;
}
function applyMoves(c, moves) {
  for (const m of moves) turn(c, m);
  return c;
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const moveFromName = (tok) => {
  const mm = /^([URFDLB])([2']?)$/.exec(tok);
  if (mm === null) return -1;
  return FACES.indexOf(mm[1]) * 3 + (mm[2] === '' ? 0 : mm[2] === '2' ? 1 : 2);
};
function parseMoves(text) {
  const out = [];
  for (const tok of text.split(/\s+/)) {
    if (tok === '') continue;
    const m = moveFromName(tok);
    if (m < 0) return null;
    out.push(m);
  }
  return out;
}
const invertMove = (m) => ((m / 3) | 0) * 3 + [2, 1, 0][m % 3];
function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) out[i] = invertMove(moves[moves.length - 1 - i]);
  return out;
}
// The inverse cube: undoing the scramble. cp/ep inverted, corner twist negated.
function inverseCube(c) {
  const inv = newCube();
  for (let i = 0; i < 8; i++) {
    inv.cp[c.cp[i]] = i;
    inv.co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[c.ep[i]] = i;
    inv.eo[c.ep[i]] = c.eo[i];
  }
  return inv;
}
function cornerParity(c) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

// ------------------------------------------------------------------ views
// Rotate a facelet string by whole-cube rotation v (0 identity, 1 F->U, 2 R->U) and
// relabel colours so the centres again read U,R,F,D,L,B in the fixed-centre model.
const VIEW_PERM = VIEW_ROT.map(rotPerm);
const VIEW_SIGMA = VIEW_ROT.map(rotColourMap);
const VIEW_INV_SIGMA = VIEW_SIGMA.map((sigma) => {
  const inv = new Array(6);
  for (let f = 0; f < 6; f++) inv[sigma[f]] = f;
  return inv;
});
function rotateFacelets(str, v) {
  const to = VIEW_PERM[v];
  const sigma = VIEW_SIGMA[v];
  const out = new Array(54);
  for (let j = 0; j < 54; j++) out[to[j]] = FACES[sigma[FACES.indexOf(str[j])]];
  return out.join('');
}
// A move in view v's coordinates -> the same physical turn in the original cube.
function unrotateMove(m, v) {
  return VIEW_INV_SIGMA[v][(m / 3) | 0] * 3 + (m % 3);
}
function unrotateMoves(moves, v) {
  return moves.map((m) => unrotateMove(m, v));
}

export {
  FACES, SOLVED_STRING, newCube, cloneCube, isSolved, toFacelets, fromFacelets,
  turn, applyMoves, moveName, moveFromName, parseMoves, invertMove, invertMoves,
  inverseCube, cornerParity, VIEW_ROT, rotPerm, rotColourMap, rotateFacelets,
  unrotateMove, unrotateMoves, VIEW_SIGMA, VIEW_PERM,
};

// ------------------------------------------------------------------ combinatorics
// Binomials C[n][k] (n<=12) and factorials; colex combinadic + Lehmer permutation code.
const CNK = (() => {
  const C = Array.from({ length: 13 }, () => new Array(13).fill(0));
  for (let n = 0; n <= 12; n++) {
    C[n][0] = 1;
    if (n > 0) C[n][n] = 1;
    for (let k = 1; k < n; k++) C[n][k] = C[n - 1][k - 1] + C[n - 1][k];
  }
  return C;
})();
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
// Index of the sorted position set p[0]<...<p[k-1] among the C(n,k) k-subsets (colex).
function combIndex(pos, k) {
  let idx = 0;
  for (let i = 0; i < k; i++) idx += CNK[pos[i]][i + 1];
  return idx;
}
// Inverse: the idx-th k-subset of {0..n-1}, sorted ascending.
function combUnrank(idx, n, k) {
  const pos = new Array(k);
  let x = idx;
  for (let i = k - 1; i >= 0; i--) {
    let p = i;
    while (p + 1 < n && CNK[p + 1][i + 1] <= x) p++;
    pos[i] = p;
    x -= CNK[p][i + 1];
  }
  return pos;
}
// Lehmer code of a sequence of k distinct ranks 0..k-1 (position order).
function permIndex(seq) {
  const k = seq.length;
  let idx = 0;
  const used = new Uint8Array(k);
  for (let i = 0; i < k; i++) {
    let smaller = 0;
    for (let v = 0; v < seq[i]; v++) if (!used[v]) smaller++;
    idx += smaller * FACT[k - 1 - i];
    used[seq[i]] = 1;
  }
  return idx;
}
function permUnrank(idx, k) {
  const seq = new Array(k);
  const avail = Array.from({ length: k }, (_, i) => i);
  let x = idx;
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const d = (x / f) | 0;
    x -= d * f;
    seq[i] = avail.splice(d, 1)[0];
  }
  return seq;
}

// ------------------------------------------------------------------ coordinates
// Each coordinate: get(cube) -> int, set(cube, value) -> cube. set/get are exact
// inverses on the coordinate's domain; other cubies are filled in canonical order.
const N_TWIST = 2187, N_FLIP = 2048, N_FRTOBR = 11880, N_SLICE = 495, N_SLICE2 = 24;
const N_URFTODLF = 20160, N_URTOUL = 1320, N_UBTODF = 1320, N_URTODF = 20160;

function setTwist(c, v) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) {
    const o = v % 3;
    v = (v / 3) | 0;
    c.co[i] = o;
    sum += o;
  }
  c.co[7] = (3 - (sum % 3)) % 3;
}
function getTwist(c) {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + c.co[i];
  return v;
}
function setFlip(c, v) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) {
    const o = v % 2;
    v = (v / 2) | 0;
    c.eo[i] = o;
    sum += o;
  }
  c.eo[11] = (2 - (sum % 2)) % 2;
}
function getFlip(c) {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i];
  return v;
}
// FRtoBR: positions of the 4 slice edges (8..11) among 12 (comb, 495) + their order (perm, 24).
// The combination index is REVERSED (494 - comb) so the solved cube — slice edges at
// home positions {8,9,10,11} — is coordinate 0, as the pruning BFS and the phase-1
// goal (twist, flip, slice) = (0,0,0) require. (A plain colex index would put the
// solved cube at 494, which made the search target the wrong coset.)
function getFRtoBR(c) {
  const pos = [];
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) {
    pos.push(i);
    seq.push(c.ep[i] - 8);
  }
  return (494 - combIndex(pos, 4)) * 24 + permIndex(seq);
}
function setFRtoBR(c, v) {
  const pos = combUnrank(494 - ((v / 24) | 0), 12, 4);
  const seq = permUnrank(v % 24, 4);
  const inSlice = new Uint8Array(12);
  for (const p of pos) inSlice[p] = 1;
  const ep = new Array(12);
  let r = 0;
  for (let i = 0; i < 12; i++) if (!inSlice[i]) ep[i] = r++;
  for (let k = 0; k < 4; k++) ep[pos[k]] = 8 + seq[k];
  c.ep = ep;
  c.eo = new Array(12).fill(0);
}
// URFtoDLF: positions of corners 0..5 among 8 (comb, 28) + their order (perm, 720).
function getURFtoDLF(c) {
  const pos = [];
  const seq = [];
  for (let i = 0; i < 8; i++) if (c.cp[i] <= 5) {
    pos.push(i);
    seq.push(c.cp[i]);
  }
  return combIndex(pos, 6) * 720 + permIndex(seq);
}
function setURFtoDLF(c, v) {
  const pos = combUnrank((v / 720) | 0, 8, 6);
  const seq = permUnrank(v % 720, 6);
  const inSet = new Uint8Array(8);
  for (const p of pos) inSet[p] = 1;
  const cp = new Array(8);
  let r = 6;
  for (let i = 0; i < 8; i++) if (!inSet[i]) cp[i] = r++;
  for (let k = 0; k < 6; k++) cp[pos[k]] = seq[k];
  c.cp = cp;
  c.co = new Array(8).fill(0);
}
// URtoUL: positions of edges 0..2 among 12 (comb, 220) + order (perm, 6). 1320 values.
function getURtoUL(c) {
  const pos = [];
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] <= 2) {
    pos.push(i);
    seq.push(c.ep[i]);
  }
  return combIndex(pos, 3) * 6 + permIndex(seq);
}
function setURtoUL(c, v) {
  const pos = combUnrank((v / 6) | 0, 12, 3);
  const seq = permUnrank(v % 6, 3);
  const inSet = new Uint8Array(12);
  for (const p of pos) inSet[p] = 1;
  const ep = new Array(12);
  let r = 3;
  for (let i = 0; i < 12; i++) if (!inSet[i]) ep[i] = r++;
  for (let k = 0; k < 3; k++) ep[pos[k]] = seq[k];
  c.ep = ep;
  c.eo = new Array(12).fill(0);
}
// UBtoDF: positions of edges 3..5 among 12 + order. 1320 values.
function getUBtoDF(c) {
  const pos = [];
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 3 && c.ep[i] <= 5) {
    pos.push(i);
    seq.push(c.ep[i] - 3);
  }
  return combIndex(pos, 3) * 6 + permIndex(seq);
}
function setUBtoDF(c, v) {
  const pos = combUnrank((v / 6) | 0, 12, 3);
  const seq = permUnrank(v % 6, 3);
  const inSet = new Uint8Array(12);
  for (const p of pos) inSet[p] = 1;
  const ep = new Array(12);
  let r = 0;
  for (let i = 0; i < 12; i++) if (!inSet[i]) ep[i] = r < 3 ? r++ : r++ + 3;
  for (let k = 0; k < 3; k++) ep[pos[k]] = 3 + seq[k];
  c.ep = ep;
  c.eo = new Array(12).fill(0);
}
// URtoDF: positions of edges 0..5 among 12 (comb, 924) + order (perm, 720).
// Only the restricted domain (positions within 0..7, i.e. phase 2) has 20160 values;
// set() is only ever called with v < 20160, which un-ranks into positions 0..7.
function getURtoDF(c) {
  const pos = [];
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] <= 5) {
    pos.push(i);
    seq.push(c.ep[i]);
  }
  return combIndex(pos, 6) * 720 + permIndex(seq);
}
function setURtoDF(c, v) {
  const pos = combUnrank((v / 720) | 0, 12, 6);
  const seq = permUnrank(v % 720, 6);
  const inSet = new Uint8Array(12);
  for (const p of pos) inSet[p] = 1;
  const ep = new Array(12);
  let r = 6;
  for (let i = 0; i < 12; i++) if (!inSet[i]) ep[i] = r++;
  for (let k = 0; k < 6; k++) ep[pos[k]] = seq[k];
  c.ep = ep;
  c.eo = new Array(12).fill(0);
}

// ------------------------------------------------------------------ tables
const T = {};
let TABLES_READY = false;

// Move table for one coordinate: apply each of the 18 moves to a cube set to each value.
function buildMoveTable(get, set, size, ArrayType) {
  const table = new ArrayType(size * 18);
  for (let i = 0; i < size; i++) {
    const c = newCube();
    set(c, i);
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) {
        turn(c, f * 3);
        table[i * 18 + f * 3 + p] = get(c);
      }
      turn(c, f * 3); // fourth quarter turn restores the set state
    }
  }
  return table;
}

// Queue BFS for a pruning table: distance from the solved state under `moves`.
// nextIdx(i, m) must return the successor index. Verifies every state is reached.
function bfsPruning(size, moves, nextIdx) {
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  table[0] = 0;
  queue[0] = 0;
  let head = 0, tail = 1, done = 1;
  while (head < tail) {
    const i = queue[head++];
    const d = table[i];
    for (let k = 0; k < moves.length; k++) {
      const j = nextIdx(i, moves[k]);
      if (table[j] === 255) {
        table[j] = d + 1;
        queue[tail++] = j;
        done++;
      }
    }
  }
  if (done !== size) throw new Error(`pruning table incomplete: ${done}/${size} reached`);
  return table;
}

const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U,U2,U',R2,F2,D,D2,D',L2,B2
const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
// Moves allowed after a move of face `last` (6 = none): never the same face twice, and
// opposite faces only in the order U D, R L, F B (UD = DU, so only one order is tried).
function allowedAfter(last) {
  const out = [];
  for (let f = 0; f < 6; f++) {
    if (f === last || f === last - 3) continue;
    for (let p = 0; p < 3; p++) out.push(f * 3 + p);
  }
  return out;
}
const NEXT1 = Array.from({ length: 7 }, (_, last) => allowedAfter(last));
const NEXT2 = Array.from({ length: 7 }, (_, last) =>
  MOVES2.filter((m) => ((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3));
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

function initTables() {
  if (TABLES_READY) return;
  T.twistMove = buildMoveTable(getTwist, setTwist, N_TWIST, Uint16Array);
  T.flipMove = buildMoveTable(getFlip, setFlip, N_FLIP, Uint16Array);
  T.frtobrMove = buildMoveTable(getFRtoBR, setFRtoBR, N_FRTOBR, Uint16Array);
  T.urftodlfMove = buildMoveTable(getURFtoDLF, setURFtoDLF, N_URFTODLF, Uint16Array);
  T.urtoulMove = buildMoveTable(getURtoUL, setURtoUL, N_URTOUL, Uint16Array);
  T.ubtodeMove = buildMoveTable(getUBtoDF, setUBtoDF, N_UBTODF, Uint16Array);
  T.urtodfMove = buildMoveTable(getURtoDF, setURtoDF, N_URTODF, Int32Array);
  // Corner parity flip of each move: a quarter turn is an odd corner permutation.
  T.parityMove = new Uint8Array(36);
  for (let m = 0; m < 18; m++) {
    const c = newCube();
    turn(c, m);
    const flip = cornerParity(c);
    T.parityMove[m] = flip;
    T.parityMove[18 + m] = flip;
  }
  // Slice coordinate (0..494) transitions, derived from the FRtoBR table.
  T.sliceMove = new Uint16Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) {
    for (let m = 0; m < 18; m++) T.sliceMove[s * 18 + m] = (T.frtobrMove[s * 24 * 18 + m] / 24) | 0;
  }
  // Slice permutation within the slice (0..23), valid for phase-2 moves only.
  T.slicePermMove = new Uint16Array(N_SLICE2 * 18);
  for (let s = 0; s < N_SLICE2; s++) {
    for (let m = 0; m < 18; m++) T.slicePermMove[s * 18 + m] = T.frtobrMove[s * 18 + m];
  }
  // Merge URtoUL (336-domain) + UBtoDF (336-domain) -> URtoDF (20160-domain).
  // In phase 2 the tracked edges sit in positions 0..7, so each coordinate is < 336.
  const posUL = [];
  const posDF = [];
  for (let x = 0; x < 336; x++) {
    const c = newCube();
    setURtoUL(c, x);
    posUL.push([0, 1, 2].map((e) => c.ep.indexOf(e)));
    const d = newCube();
    setUBtoDF(d, x);
    posDF.push([3, 4, 5].map((e) => d.ep.indexOf(e)));
  }
  T.merge = new Int16Array(336 * 336);
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      const pa = posUL[x];
      const pb = posDF[y];
      let overlap = false;
      for (const a of pa) for (const b of pb) if (a === b) overlap = true;
      if (overlap) {
        T.merge[x * 336 + y] = -1;
        continue;
      }
      // Positions of edges 0..5, sorted, with the edge at each position.
      const all = [];
      for (let k = 0; k < 3; k++) all.push([pa[k], k]);
      for (let k = 0; k < 3; k++) all.push([pb[k], 3 + k]);
      all.sort((u, v) => u[0] - v[0]);
      const positions = all.map((e) => e[0]);
      const seq = all.map((e) => e[1]);
      T.merge[x * 336 + y] = combIndex(positions, 6) * 720 + permIndex(seq);
    }
  }
  // ---- pruning tables (queue BFS) ----
  // sliceTwist: (twist, slice), 2187 x 495 — layout must match dist1's
  // sliceTwist[twist * 495 + slice] reads.
  T.sliceTwist = bfsPruning(N_TWIST * N_SLICE, ALL_MOVES, (i, m) => {
    const twist = (i / N_SLICE) | 0;
    const slice = i % N_SLICE;
    return T.twistMove[twist * 18 + m] * N_SLICE + T.sliceMove[slice * 18 + m];
  });
  // sliceFlip: (flip, slice), 2048 x 495 — layout must match dist1's
  // sliceFlip[flip * 495 + slice] reads.
  T.sliceFlip = bfsPruning(N_FLIP * N_SLICE, ALL_MOVES, (i, m) => {
    const flip = (i / N_SLICE) | 0;
    const slice = i % N_SLICE;
    return T.flipMove[flip * 18 + m] * N_SLICE + T.sliceMove[slice * 18 + m];
  });
  // twistFlip: (twist, flip), 2187 x 2048 — the extra combined table. Specialised
  // loop: the generic BFS would pay a closure call per successor (80M of them).
  {
    const size = N_TWIST * N_FLIP;
    const table = new Uint8Array(size).fill(255);
    const queue = new Int32Array(size);
    table[0] = 0;
    queue[0] = 0;
    let head = 0, tail = 1, done = 1;
    const twM = T.twistMove, flM = T.flipMove;
    while (head < tail) {
      const idx = queue[head++];
      const d = table[idx];
      const tw = idx >> 11; // / 2048
      const fl = idx & 2047;
      const twB = tw * 18, flB = fl * 18;
      for (let m = 0; m < 18; m++) {
        const j = twM[twB + m] * 2048 + flM[flB + m];
        if (table[j] === 255) {
          table[j] = d + 1;
          queue[tail++] = j;
          done++;
        }
      }
    }
    if (done !== size) throw new Error(`twistFlip table incomplete: ${done}/${size}`);
    T.twistFlip = table;
  }
  // Phase-2 tables: (slicePerm 24, coord 20160, parity 2), 10 phase-2 moves.
  const pm = T.parityMove;
  T.sliceURFtoDLFParity = bfsPruning(N_SLICE2 * N_URFTODLF * 2, MOVES2, (i, m) => {
    const p = i & 1;
    const s = ((i >> 1) % N_SLICE2);
    const c = (i >> 1) / N_SLICE2 | 0;
    return (T.urftodlfMove[c * 18 + m] * N_SLICE2 + T.slicePermMove[s * 18 + m]) * 2 + (p ^ pm[m]);
  });
  T.sliceURtoDFParity = bfsPruning(N_SLICE2 * N_URTODF * 2, MOVES2, (i, m) => {
    const p = i & 1;
    const s = ((i >> 1) % N_SLICE2);
    const c = (i >> 1) / N_SLICE2 | 0;
    return (T.urtodfMove[c * 18 + m] * N_SLICE2 + T.slicePermMove[s * 18 + m]) * 2 + (p ^ pm[m]);
  });
  TABLES_READY = true;
}

// TEMP-EXPORTS (dev testing; finalised at the end of the build)
export { initTables, T, getTwist, setTwist, getFlip, setFlip, getFRtoBR, setFRtoBR, getURFtoDLF, setURFtoDLF, getURtoUL, setURtoUL, getUBtoDF, setUBtoDF, getURtoDF, setURtoDF, newCube as _newCube2, BASIC as _BASIC2 };

// ------------------------------------------------------------------ search
// Kociemba two-phase, node-budgeted. Phase 1 (all 18 moves) drives
// (twist, flip, slice) to (0,0,0); phase 2 (10 moves) finishes inside the subgroup.
// dist1 = max(twistFlip, sliceFlip, sliceTwist) — the twistFlip table is the extra
// bound over the standard two; dist2 = max of the two phase-2 parity tables.
const FACE_OF = Array.from({ length: 18 }, (_, m) => (m / 3) | 0);

function solve(cube, opts) {
  initTables();
  const maxLength = opts.maxLength ?? 22;
  const nodeLimit = opts.nodes ?? Infinity;
  const first = !!opts.first;
  const flip0 = getFlip(cube);
  const twist0 = getTwist(cube);
  const frtobr0 = getFRtoBR(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const urftodlf0 = getURFtoDLF(cube);
  const urtoul0 = getURtoUL(cube);
  const ubtodf0 = getUBtoDF(cube);
  const parity0 = cornerParity(cube);

  const twistMove = T.twistMove, flipMove = T.flipMove, sliceMove = T.sliceMove;
  const urftodlfMove = T.urftodlfMove, urtodfMove = T.urtodfMove, slicePermMove = T.slicePermMove;
  const twistFlip = T.twistFlip, sliceFlip = T.sliceFlip, sliceTwist = T.sliceTwist;
  const sURF = T.sliceURFtoDLFParity, sUR = T.sliceURtoDFParity, pm = T.parityMove;
  const merge = T.merge;

  const dist1 = (flip, twist, slice) => {
    const a = twistFlip[twist * 2048 + flip];
    const b = sliceFlip[flip * 495 + slice];
    const c = sliceTwist[twist * 495 + slice];
    return a > b ? (a > c ? a : c) : (b > c ? b : c);
  };
  const dist2 = (urtodf, urftodlf, slicePerm, parity) => {
    const a = sUR[(urtodf * 24 + slicePerm) * 2 + parity];
    const b = sURF[(urftodlf * 24 + slicePerm) * 2 + parity];
    return a > b ? a : b;
  };

  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLength + 1;
  let spent = 0;
  let stop = false;

  function phase2(depth, togo, urtodf, urftodlf, slicePerm, parity, last) {
    if (++spent > nodeLimit) {
      stop = true;
      return false;
    }
    if (togo === 0) return dist2(urtodf, urftodlf, slicePerm, parity) === 0;
    if (dist2(urtodf, urftodlf, slicePerm, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, urtodfMove[urtodf * 18 + m], urftodlfMove[urftodlf * 18 + m], slicePermMove[slicePerm * 18 + m], parity ^ pm[m], FACE_OF[m])) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = urftodlf0;
    let frtobr = frtobr0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = urftodlfMove[urftodlf * 18 + m];
      frtobr = T.frtobrMove[frtobr * 18 + m];
      parity = parity ^ pm[m];
      urtoul = T.urtoulMove[urtoul * 18 + m];
      ubtodf = T.ubtodeMove[ubtodf * 18 + m];
    }
    const urtodf = merge[urtoul * 336 + ubtodf];
    if (urtodf < 0) return; // unreachable: phase-1 state whose halves overlap (cannot happen)
    const slicePerm = frtobr; // after phase 1 the slice edges sit in the slice: frtobr < 24
    const last = d1 === 0 ? 6 : FACE_OF[path[d1 - 1]];
    const d2min = dist2(urtodf, urftodlf, slicePerm, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, slicePerm, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodeLimit) {
      stop = true;
      return;
    }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, flipMove[flip * 18 + m], twistMove[twist * 18 + m], sliceMove[slice * 18 + m], FACE_OF[m]);
      if (stop) return;
    }
  }

  const d1min = dist1(flip0, twist0, slice0);
  for (let d1 = d1min; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: spent > nodeLimit ? nodeLimit : spent, bestLen };
}

// ------------------------------------------------------------------ views + driver
// Merge/cancel simplification: same-face moves combine (adjacent, or separated only by
// opposite-face moves, which commute). Quarter-turn units q = power + 1.
function simplify(moves) {
  const arr = moves.map((m) => ({ f: (m / 3) | 0, q: (m % 3) + 1 }));
  let changed = true;
  while (changed) {
    changed = false;
    for (let i = 0; i + 1 < arr.length; i++) {
      if (arr[i].f === arr[i + 1].f) {
        const q = (arr[i].q + arr[i + 1].q) % 4;
        if (q === 0) arr.splice(i, 2);
        else arr.splice(i, 2, { f: arr[i].f, q });
        changed = true;
        break;
      }
    }
    if (changed) continue;
    for (let i = 0; i < arr.length && !changed; i++) {
      for (let j = i + 1; j < arr.length; j++) {
        if (arr[j].f !== arr[i].f) continue;
        let ok = true;
        for (let k = i + 1; k < j; k++) {
          if (arr[k].f !== (arr[i].f + 3) % 6) { ok = false; break; }
        }
        if (!ok) break;
        const q = (arr[i].q + arr[j].q) % 4;
        arr.splice(j, 1);
        if (q === 0) arr.splice(i, 1);
        else arr[i] = { f: arr[i].f, q };
        changed = true;
        break;
      }
    }
  }
  return arr.map((e) => e.f * 3 + (e.q - 1));
}

// Convert a view solution back to moves on the original cube.
function convertView(moves, rot, inv) {
  let out = moves;
  if (inv) out = invertMoves(out);
  if (rot !== 0) out = unrotateMoves(out, rot);
  return out;
}

// Solve one cube (facelet string) within a node budget. Returns {moves, nodes}.
// Strategy: probe all 6 views for a first solution (<=22), rank them, then deepen
// the best views with the remaining budget (geometric split), shortening the best
// solution found. Falls back to a generous first-solution pass if nothing was found.
function solveCube(facelets, nodeBudget, opts = {}) {
  initTables();
  const probeNodes = opts.probeNodes ?? 600000;
  const deepenMode = opts.deepenMode ?? 'geo';
  const orig = fromFacelets(facelets);
  if (orig === null) throw new Error('cube.txt names no cube');
  if (isSolved(orig)) return { moves: [], nodes: 0 };
  const views = [];
  for (let v = 0; v < 3; v++) {
    const rotCube = fromFacelets(rotateFacelets(facelets, v));
    views.push({ cube: rotCube, rot: v, inv: false });
    views.push({ cube: inverseCube(rotCube), rot: v, inv: true });
  }
  let best = null;
  let bestLen = 23;
  let spent = 0;
  const probe = [];
  for (const vw of views) {
    const r = solve(vw.cube, { maxLength: 22, nodes: probeNodes, first: true });
    spent += r.nodes;
    probe.push({ vw, len: r.moves ? r.moves.length : Infinity, moves: r.moves, nodes: r.nodes });
    if (r.moves && r.moves.length < bestLen) {
      bestLen = r.moves.length;
      best = convertView(r.moves, vw.rot, vw.inv);
    }
  }
  // Deepen, best view first. Rank by probe length, then by probe nodes (a view whose
  // first solution came cheap is the easier view). 'geo': geometric budget split of
  // what is left; 'best': each view in turn gets all that remains (leftover from an
  // exhausted view flows to the next).
  const order = probe.slice().sort((a, b) => (a.len - b.len) || (a.nodes - b.nodes));
  let remaining = nodeBudget - spent;
  const shares = deepenMode === 'best' ? [1, 1, 1, 1, 1, 1] : [0.5, 0.25, 0.125, 0.0625, 0.03125, 0.03125];
  for (let oi = 0; oi < order.length; oi++) {
    if (remaining <= 0 || bestLen <= 14) break;
    const res = order[oi];
    if (res.len === Infinity) continue;
    const alloc = Math.max(0, Math.min(remaining, Math.floor(remaining * shares[oi]) || remaining));
    if (alloc < 1000) continue;
    const r = solve(res.vw.cube, { maxLength: bestLen - 1, nodes: alloc });
    spent += r.nodes;
    remaining -= r.nodes;
    if (r.moves && r.moves.length < bestLen) {
      bestLen = r.moves.length;
      best = convertView(r.moves, res.vw.rot, res.vw.inv);
    }
    // If the view exhausted its search space (spent < alloc), the leftover stays
    // in `remaining` for the next views automatically.
    if (r.nodes < alloc && r.moves === null) {
      // No shorter solution exists in this view at all; move on.
    }
  }
  // Fallback: a generous first-solution pass on the identity view.
  if (best === null) {
    const r = solve(views[0].cube, { maxLength: 24, nodes: Math.max(remaining, 2000000), first: true });
    spent += r.nodes;
    if (r.moves) {
      best = convertView(r.moves, 0, false);
      bestLen = r.moves.length;
    }
  }
  if (best === null) return { moves: null, nodes: spent };
  // Verify the raw solution solves the original cube, then simplify and re-verify.
  const checkCube = cloneCube(orig);
  applyMoves(checkCube, best);
  if (!isSolved(checkCube)) throw new Error('internal: solution does not solve the cube');
  const simple = simplify(best);
  const check2 = cloneCube(orig);
  applyMoves(check2, simple);
  if (isSolved(check2) && simple.length <= best.length) best = simple;
  return { moves: best, nodes: spent };
}

export { initTables as _initTables2, solve, solveCube, simplify, convertView };
