// solver.mjs — a from-scratch Rubik's Cube solver (Kociemba two-phase), written for
// rubiks-cube-solver-01-run-20261129. No code is copied from any existing solver: the cube
// model is derived below from the facelet net (faces U,R,F,D,L,B, nine facelets each, read
// row by row as seen from outside), the coordinates and tables are built from the published
// two-phase algorithm's ideas, and every table is generated at runtime from scratch.
//
// Design in brief:
//   * Geometry core: each of the 54 facelets gets a 3D position and outward normal from the
//     net. A face turn is a -90 degree rotation about the face's outward axis, applied to
//     the facelets in that layer. Cubie move tables are read off by turning a solved cube.
//   * Coordinates (phase 1): corner twist (3^7), edge flip (2^11), UD-slice set (C(12,4)).
//     Phase 2: corner permutation of URF..DLF (C(8,6)*6!), edge permutation of UR..DF
//     (C(8,6)*6!), slice permutation (4!), corner parity. Move tables + pruning tables are
//     built by breadth-first search at startup.
//   * Search: iterative-deepening A* (IDA*) phase 1 into the subgroup <U,D,R2,F2,L2,B2>,
//     then IDA* phase 2 inside it. Budgets are node counts only — never the clock — so two
//     runs are byte-identical.
//   * Views: the cube is solved from 6 viewpoints (3 choices of UD axis x the cube and its
//     inverse); the shortest solution over all views wins.

const FACES = 'URFDLB';

// ---------------------------------------------------------------- 3D geometry
//
// Axes: x is R+ / L-, y is U+ / D-, z is F+ / B-. A facelet's position and outward
// normal follow from the net, where each face is pictured as seen from outside with U up
// (U's picture has F at the bottom, D's has F at the top):
//   U: pos (c-1, +1, r-1)   R: pos (+1, 1-r, 1-c)  F: pos (c-1, 1-r, +1)
//   D: pos (c-1, -1, 1-r)   L: pos (-1, 1-r, c-1)  B: pos (1-c, 1-r, -1)
// (r = row 0..2 top to bottom, c = column 0..2 left to right, in the face's own picture.)

const POS = new Int8Array(54 * 3); // position of facelet i
const NOR = new Int8Array(54 * 3); // outward normal of facelet i
{
  const put = (f, r, c, x, y, z, nx, ny, nz) => {
    const i = 9 * f + 3 * r + c;
    POS[3 * i] = x; POS[3 * i + 1] = y; POS[3 * i + 2] = z;
    NOR[3 * i] = nx; NOR[3 * i + 1] = ny; NOR[3 * i + 2] = nz;
  };
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    put(0, r, c, c - 1, 1, r - 1, 0, 1, 0);    // U
    put(1, r, c, 1, 1 - r, 1 - c, 1, 0, 0);    // R
    put(2, r, c, c - 1, 1 - r, 1, 0, 0, 1);    // F
    put(3, r, c, c - 1, -1, 1 - r, 0, -1, 0);  // D
    put(4, r, c, -1, 1 - r, c - 1, -1, 0, 0);  // L
    put(5, r, c, 1 - c, 1 - r, -1, 0, 0, -1);  // B
  }
}

// Index of the facelet at (position, normal), for looking a rotated facelet up again.
const AT = new Int16Array(27 * 6).fill(-1);
for (let i = 0; i < 54; i++) {
  const pk = ((POS[3 * i] + 1) * 3 + (POS[3 * i + 1] + 1)) * 3 + (POS[3 * i + 2] + 1);
  const nk = NOR[3 * i] !== 0 ? (NOR[3 * i] > 0 ? 0 : 1) : NOR[3 * i + 1] !== 0 ? (NOR[3 * i + 1] > 0 ? 2 : 3) : (NOR[3 * i + 2] > 0 ? 4 : 5);
  AT[pk * 6 + nk] = i;
}
const atFacelet = (x, y, z, nx, ny, nz) => {
  const pk = ((x + 1) * 3 + (y + 1)) * 3 + (z + 1);
  const nk = nx !== 0 ? (nx > 0 ? 0 : 1) : ny !== 0 ? (ny > 0 ? 2 : 3) : (nz > 0 ? 4 : 5);
  return AT[pk * 6 + nk];
};

// A +/-90 degree turn about one coordinate axis, right-hand rule (+1 is +90).
function rotVec(axis, dir, x, y, z) {
  if (axis === 0) return dir === 1 ? [x, -z, y] : [x, z, -y];       // about x
  if (axis === 1) return dir === 1 ? [z, y, -x] : [-z, y, x];       // about y
  return dir === 1 ? [-y, x, z] : [y, -x, z];                      // about z
}

// Each face's outward axis (0=x, 1=y, 2=z) and its sign: U +y, R +x, F +z, D -y, L -x, B -z.
const FACE_AXIS = [1, 0, 2, 1, 0, 2];
const FACE_SIGN = [1, 1, 1, -1, -1, -1];

// FACE_PERM[f] is the facelet permutation of a clockwise quarter turn of face f as seen
// from outside it: a clockwise turn is -90 degrees about the outward axis. perm[i] is the
// new home of the sticker now at facelet i, so newFacelets[perm[i]] = oldFacelets[i].
const FACE_PERM = [];
for (let f = 0; f < 6; f++) {
  const axis = FACE_AXIS[f];
  const dir = -FACE_SIGN[f]; // -90 about the outward axis
  const perm = new Int16Array(54);
  for (let i = 0; i < 54; i++) {
    const x = POS[3 * i], y = POS[3 * i + 1], z = POS[3 * i + 2];
    const along = axis === 0 ? x * FACE_SIGN[f] : axis === 1 ? y * FACE_SIGN[f] : z * FACE_SIGN[f];
    if (along !== 1) { perm[i] = i; continue; } // not in the turning layer
    const [nx, ny, nz] = rotVec(axis, dir, x, y, z);
    const [ox, oy, oz] = rotVec(axis, dir, NOR[3 * i], NOR[3 * i + 1], NOR[3 * i + 2]);
    perm[i] = atFacelet(nx, ny, nz, ox, oy, oz);
  }
  FACE_PERM.push(perm);
}

function composePerm(a, b) { // apply a, then b: result[i] = b[a[i]]
  const out = new Int16Array(54);
  for (let i = 0; i < 54; i++) out[i] = b[a[i]];
  return out;
}
function invertPerm(p) {
  const out = new Int16Array(54);
  for (let i = 0; i < 54; i++) out[p[i]] = i;
  return out;
}

// MOVE_PERM[m], m = face*3 + power (0 quarter, 1 half, 2 counter-quarter).
const MOVE_PERM = [];
for (let f = 0; f < 6; f++) {
  const q = FACE_PERM[f];
  const h = composePerm(q, q);
  MOVE_PERM.push(q, h, composePerm(h, q));
}
function applyFaceletPerm(facelets, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = facelets[i];
  return out.join('');
}

// ---------------------------------------------------------------- cubie model
//
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB (0..7); edges UR, UF, UL, UB, DR, DF,
// DL, DB, FR, FL, BL, BR (0..11). A cubie state is cp/co (corners) and ep/eo (edges):
// cp[i] is the cubie now at position i, co[i] its twist (0..2); ep/eo likewise for edges.
// Applying a move M to a state S gives S composed with M: new cp[to] = S.cp[M.cp[to]],
// new co[to] = (S.co[M.cp[to]] + M.co[to]) % 3, and the same shape for the edges.

const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

export function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const seenC = new Set(), seenE = new Set();
  for (let i = 0; i < 8; i++) {
    const t = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[t[ori]] !== 'U' && s[t[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const a = s[t[ori]], b = s[t[(ori + 1) % 3]], c2 = s[t[(ori + 2) % 3]];
    let j = -1;
    for (let k = 0; k < 8; k++) {
      const cc = CORNER_COLOR[k];
      if (cc[0] === a && cc[1] === b && cc[2] === c2) { j = k; break; }
    }
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const t = EDGE_FACELET[i];
    const a = s[t[0]], b = s[t[1]];
    let j = -1, o = 0;
    for (let k = 0; k < 12; k++) {
      const ec = EDGE_COLOR[k];
      if (ec[0] === a && ec[1] === b) { j = k; o = 0; break; }
      if (ec[0] === b && ec[1] === a) { j = k; o = 1; break; }
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j; eo[i] = o;
  }
  const cube = { cp, co, ep, eo };
  if (cubeToFacelets(cube) !== s) return null;
  return cube;
}

export function cubeToFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++)
    out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++)
    out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// The six face turns as cubie tables, read off by turning a solved cube in facelet space.
const BASE = [];
for (let f = 0; f < 6; f++) {
  const turned = applyFaceletPerm(SOLVED_FACELETS.split(''), FACE_PERM[f]);
  const c = cubeFromFacelets(turned);
  BASE.push(c);
}
// multiply(a, b) = a composed with b (apply b after a).
function multiply(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    cp[to] = a.cp[b.cp[to]];
    co[to] = (a.co[b.cp[to]] + b.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    ep[to] = a.ep[b.ep[to]];
    eo[to] = a.eo[b.ep[to]] ^ b.eo[to];
  }
  return { cp, co, ep, eo };
}
const IDENTITY = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
// MOVES[m]: the cubie table of move m (face*3 + power).
const MOVES = [];
for (let f = 0; f < 6; f++) {
  const q = BASE[f];
  const h = multiply(q, q);
  MOVES.push(q, h, multiply(h, q));
}
export const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
export function parseMoves(text) {
  const out = [];
  for (const tok of text.split(/\s+/)) {
    if (tok === '') continue;
    const m = /^([URFDLB])([2']?)$/.exec(tok);
    if (m === null) return null;
    out.push(FACES.indexOf(m[1]) * 3 + (m[2] === '' ? 0 : m[2] === '2' ? 1 : 2));
  }
  return out;
}
export function applyMoves(cube, moves) {
  let c = cube;
  for (const m of moves) c = multiply(c, MOVES[m]);
  return c;
}
export function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
export function invertCube(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}
export function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    out[i] = (m % 3 === 1) ? m : m + (m % 3 === 0 ? 2 : -2);
  }
  return out;
}

// ---------------------------------------------------------------- combinatorics
//
// A coordinate packs a piece arrangement into one integer. Two shapes are used:
//  * a combination rank: which positions hold the tracked pieces, in the combinatorial
//    number system (positions p1 < ... < pk rank as C(p1,1) + C(p2,2) + ... + C(pk,k));
//  * a permutation rank: the order of the tracked pieces in those positions, as a Lehmer
//    (factorial number system) code.
// A coordinate is combination-rank * k! + permutation-rank.

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040];
function binom(n, k) {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) s = (s * (n - i)) / (i + 1);
  return Math.round(s);
}
function combRank(pos) {
  let r = 0;
  for (let i = 0; i < pos.length; i++) r += binom(pos[i], i + 1);
  return r;
}
function combUnrank(rank, k, n) {
  const pos = new Array(k);
  let r = rank;
  for (let i = k; i >= 1; i--) {
    let p = i - 1;
    while (binom(p + 1, i) <= r) p++;
    pos[i - 1] = p;
    r -= binom(p, i);
  }
  return pos;
}
function permRank(seq) {
  const k = seq.length;
  let r = 0;
  const used = new Uint8Array(k);
  for (let i = 0; i < k; i++) {
    let c = 0;
    for (let v = 0; v < seq[i]; v++) if (!used[v]) c++;
    r = r * (k - i) + c;
    used[seq[i]] = 1;
  }
  return r;
}
function permUnrank(rank, k) {
  const seq = new Array(k);
  const avail = [];
  for (let v = 0; v < k; v++) avail.push(v);
  let r = rank;
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const c = (r / f) | 0;
    r -= c * f;
    seq[i] = avail.splice(c, 1)[0];
  }
  return seq;
}

// Tracked-piece coordinates. Each is a pair of functions over a small array that holds
// the tracked piece id at each position, or -1 where an untracked piece sits:
//   FRtoBR:  edges 8..11 among 12 positions  (11880 = C(12,4) * 4!); slice = index / 24
//   URFtoDLF: corners 0..5 among 8 positions (20160 = C(8,6) * 6!)
//   URtoDF:  edges 0..5 among positions 0..7 (20160; only meaningful inside the subgroup,
//            where the slice edges sit in the slice positions and these six edges sit in
//            the other eight)
// The combination half is ranked two ways. Plain (colex): the tracked positions
// p1 < ... < pk rank as C(p1,1) + ... + C(pk,k), so the FIRST k positions rank 0 —
// right for URFtoDLF and URtoDF, whose solved state has the tracked pieces first.
// Mirrored ("from the end"): mirror the positions (q_i = n-1-p_{k+1-i}) and rank those,
// so the LAST k positions rank 0 — right for FRtoBR, whose solved state has the slice
// edges in the last four positions (the slice positions). The solved cube must rank 0 in
// every coordinate, because the pruning searches start from 0.
function trackedRank(arr, nPos, lo, count, fromEnd) {
  const pos = [], order = [];
  for (let j = 0; j < nPos; j++) if (arr[j] >= 0) { pos.push(j); order.push(arr[j] - lo); }
  const c = fromEnd ? combRank(pos.map((p, i) => (nPos - 1) - pos[pos.length - 1 - i])) : combRank(pos);
  return c * FACT[count] + permRank(order);
}
function trackedUnrank(idx, nPos, lo, count, fromEnd) {
  const a = (idx / FACT[count]) | 0, b = idx % FACT[count];
  let pos = combUnrank(a, count, nPos);
  if (fromEnd) pos = pos.map((p, i) => (nPos - 1) - pos[pos.length - 1 - i]);
  const order = permUnrank(b, count);
  const arr = new Int8Array(nPos).fill(-1);
  for (let i = 0; i < count; i++) arr[pos[i]] = order[i] + lo;
  return arr;
}
export const frtobrGet = (ep) => trackedRank(ep.map((e) => (e >= 8 ? e : -1)), 12, 8, 4, true);
export const urftodlfGet = (cp) => trackedRank(cp.map((c) => (c <= 5 ? c : -1)), 8, 0, 6, false);
export const urtodfGet = (ep) => trackedRank(ep.slice(0, 8).map((e) => (e <= 5 ? e : -1)), 8, 0, 6, false);
export function twistGet(co) {
  let v = 0;
  for (let i = 0; i <= 6; i++) v = 3 * v + co[i];
  return v;
}
export function flipGet(eo) {
  let v = 0;
  for (let i = 0; i <= 10; i++) v = 2 * v + eo[i];
  return v;
}
function cornerParity(cp) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (cp[j] > cp[i]) s++;
  return s % 2;
}

// ---------------------------------------------------------------- tables
//
// Sizes: twist 2187, flip 2048, FRtoBR 11880, URFtoDLF 20160, URtoDF 20160.
// A move table maps (coordinate, move) to the coordinate after the move; a pruning table
// maps a coordinate pair to a lower bound on the moves still needed (BFS from solved).

const N_TWIST = 2187, N_FLIP = 2048, N_FRTOBR = 11880, N_SLICE = 495;
const N_URFTODLF = 20160, N_URTODF = 20160, N_SPERM = 24, N_PARITY = 2;
/** Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

/** Moves allowed after a move of face `last` (6 = none yet): never the same face twice
 *  running, and two opposite faces only in the order U D, R L, F B (so U D U is out). */
function nextMoves(moves, last) {
  const out = [];
  for (const m of moves) {
    const f = (m / 3) | 0;
    if (last === 6 || (f !== last && f !== last - 3)) out.push(m);
  }
  return out;
}
const NEXT1 = Array.from({ length: 7 }, (_, last) => nextMoves(Array.from({ length: 18 }, (_, m) => m), last));
const NEXT2 = Array.from({ length: 7 }, (_, last) => nextMoves(MOVES2, last));

export const T = {};
export function initTables() {
  if (T.ready) return;
  // --- move tables: unrank a coordinate, apply the move to the piece array, rank back.
  T.twist = new Int32Array(N_TWIST * 18);
  for (let i = 0; i < N_TWIST; i++) {
    const co = new Array(8).fill(0);
    let v = i, parity = 0;
    for (let k = 6; k >= 0; k--) { co[k] = v % 3; parity += co[k]; v = (v / 3) | 0; }
    co[7] = (3 - (parity % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const nc = new Array(8);
      for (let to = 0; to < 8; to++) nc[to] = (co[mv.cp[to]] + mv.co[to]) % 3;
      T.twist[i * 18 + m] = twistGet(nc);
    }
  }
  T.flip = new Int32Array(N_FLIP * 18);
  for (let i = 0; i < N_FLIP; i++) {
    const eo = new Array(12).fill(0);
    let v = i, parity = 0;
    for (let k = 10; k >= 0; k--) { eo[k] = v % 2; parity += eo[k]; v = (v / 2) | 0; }
    eo[11] = parity % 2;
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const ne = new Array(12);
      for (let to = 0; to < 12; to++) ne[to] = eo[mv.ep[to]] ^ mv.eo[to];
      T.flip[i * 18 + m] = flipGet(ne);
    }
  }
  T.frtobr = new Int32Array(N_FRTOBR * 18);
  for (let i = 0; i < N_FRTOBR; i++) {
    const e = trackedUnrank(i, 12, 8, 4, true);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const ne = new Int8Array(12).fill(-1);
      for (let to = 0; to < 12; to++) { const from = mv.ep[to]; if (e[from] >= 0) ne[to] = e[from]; }
      T.frtobr[i * 18 + m] = trackedRank(ne, 12, 8, 4, true);
    }
  }
  T.urftodlf = new Int32Array(N_URFTODLF * 18);
  for (let i = 0; i < N_URFTODLF; i++) {
    const c = trackedUnrank(i, 8, 0, 6, false);
    for (let m = 0; m < 18; m++) {
      const mv = MOVES[m];
      const nc = new Int8Array(8).fill(-1);
      for (let to = 0; to < 8; to++) { const from = mv.cp[to]; if (c[from] >= 0) nc[to] = c[from]; }
      T.urftodlf[i * 18 + m] = trackedRank(nc, 8, 0, 6, false);
    }
  }
  // URtoDF is only ever read for phase-2 moves, inside the subgroup, where the six
  // tracked edges stay in positions 0..7; other entries are never used.
  T.urtodf = new Int32Array(N_URTODF * 18);
  for (let i = 0; i < N_URTODF; i++) {
    const e = trackedUnrank(i, 8, 0, 6, false);
    for (const m of MOVES2) {
      const mv = MOVES[m];
      const ne = new Int8Array(8).fill(-1);
      for (let to = 0; to < 8; to++) { const from = mv.ep[to]; if (e[from] >= 0) ne[to] = e[from]; }
      T.urtodf[i * 18 + m] = trackedRank(ne, 8, 0, 6, false);
    }
  }
  // Slice-only move table, derived from the FRtoBR table with the permutation fixed at 0:
  // which positions hold slice edges after a move depends only on which held them before.
  T.slice = new Int32Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) for (let m = 0; m < 18; m++)
    T.slice[s * 18 + m] = (T.frtobr[(s * N_SPERM) * 18 + m] / N_SPERM) | 0;

  // --- pruning tables: breadth-first search from solved over the coordinate pair.
  const bfs = (size, moves, next) => {
    const dist = new Uint8Array(size).fill(255);
    dist[0] = 0;
    const queue = new Int32Array(size);
    queue[0] = 0;
    let head = 0, tail = 1;
    while (head < tail) {
      const s = queue[head++];
      const d = dist[s] + 1;
      for (let k = 0; k < moves.length; k++) {
        const t = next(s, moves[k]);
        if (dist[t] === 255) { dist[t] = d; queue[tail++] = t; }
      }
    }
    return dist;
  };
  const ALL18 = Array.from({ length: 18 }, (_, m) => m);
  T.sliceFlip = bfs(N_SLICE * N_FLIP, ALL18, (i, m) =>
    T.flip[((i / N_SLICE) | 0) * 18 + m] * N_SLICE + T.slice[(i % N_SLICE) * 18 + m]);
  T.sliceTwist = bfs(N_SLICE * N_TWIST, ALL18, (i, m) =>
    T.twist[((i / N_SLICE) | 0) * 18 + m] * N_SLICE + T.slice[(i % N_SLICE) * 18 + m]);
  // In phase 2 the slice edges never leave the slice positions, so the FRtoBR index is
  // just its permutation (0..23); a quarter turn of any face flips the corner parity.
  T.sliceUrftodlfParity = bfs(N_SPERM * N_URFTODLF * N_PARITY, MOVES2, (i, m) => {
    const parity = i % 2;
    const rest = (i / 2) | 0;
    const sperm = rest % N_SPERM;
    const c = (rest / N_SPERM) | 0;
    return (T.urftodlf[c * 18 + m] * N_SPERM + T.frtobr[sperm * 18 + m]) * 2 + (parity ^ (m % 3 === 1 ? 0 : 1));
  });
  T.sliceUrtodfParity = bfs(N_SPERM * N_URTODF * N_PARITY, MOVES2, (i, m) => {
    const parity = i % 2;
    const rest = (i / 2) | 0;
    const sperm = rest % N_SPERM;
    const c = (rest / N_SPERM) | 0;
    return (T.urtodf[c * 18 + m] * N_SPERM + T.frtobr[sperm * 18 + m]) * 2 + (parity ^ (m % 3 === 1 ? 0 : 1));
  });
  T.ready = true;
}

// ---------------------------------------------------------------- the search
//
// Two-phase IDA*: phase 1 drives (flip, twist, slice) to zero — the subgroup
// <U, D, R2, F2, L2, B2> — then phase 2 finishes (URtoDF, URFtoDLF, slice permutation,
// parity) inside it. The search keeps going after its first solution, looking for
// shorter ones, until the node budget is spent. `nodes` counts every recursive call.

export function searchCube(cube, { maxLength = 22, nodes = Infinity, first = false } = {}) {
  initTables();
  const flip0 = flipGet(cube.eo);
  const twist0 = twistGet(cube.co);
  const frtobr0 = frtobrGet(cube.ep);
  const slice0 = (frtobr0 / N_SPERM) | 0;
  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLength + 1;
  let spent = 0;
  let stop = false;

  const dist1 = (flip, twist, slice) =>
    Math.max(T.sliceFlip[flip * N_SLICE + slice], T.sliceTwist[twist * N_SLICE + slice]);
  const dist2 = (urtodf, urftodlf, sperm, parity) =>
    Math.max(
      T.sliceUrtodfParity[(urtodf * N_SPERM + sperm) * 2 + parity],
      T.sliceUrftodlfParity[(urftodlf * N_SPERM + sperm) * 2 + parity]);

  function phase2(depth, togo, urtodf, urftodlf, sperm, parity, last) {
    if (++spent > nodes) { stop = true; return false; }
    if (togo === 0) return urtodf === 0 && urftodlf === 0 && sperm === 0 && parity === 0;
    if (dist2(urtodf, urftodlf, sperm, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1,
        T.urtodf[urtodf * 18 + m], T.urftodlf[urftodlf * 18 + m],
        T.frtobr[sperm * 18 + m], parity ^ (m % 3 === 1 ? 0 : 1), (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  // Replay the phase-1 path on the cube's own cubies to get the phase-2 coordinates.
  function startPhase2(d1) {
    let c = cube;
    for (let i = 0; i < d1; i++) c = multiply(c, MOVES[path[i]]);
    const urftodlf = urftodlfGet(c.cp);
    const urtodf = urtodfGet(c.ep);
    const sperm = frtobrGet(c.ep); // inside the subgroup this is just the permutation
    const parity = cornerParity(c.cp);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, sperm, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, sperm, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodes) { stop = true; return; }
    if (togo === 0) {
      // A phase-1 path ending in a phase-2 move is skipped: the same solution is found
      // with that move counted in phase 2 instead, so this only removes duplicates.
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1,
        T.flip[flip * 18 + m], T.twist[twist * 18 + m],
        T.slice[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, slice0, 6);
  return { moves: best, nodes: Math.min(spent, nodes) };
}

// ---------------------------------------------------------------- views
//
// A viewpoint is a rigid rotation of the whole cube, given by a rotation matrix over the
// facelet geometry. The three rotations below put U, F and R on top in turn, so the
// two-phase search runs with three different UD axes; each is tried on the cube and on
// its inverse (a solution of the inverse, inverted, solves the cube).

function rotationPerm(axis, dir) {
  const perm = new Int16Array(54);
  for (let i = 0; i < 54; i++) {
    const [x, y, z] = rotVec(axis, dir, POS[3 * i], POS[3 * i + 1], POS[3 * i + 2]);
    const [nx, ny, nz] = rotVec(axis, dir, NOR[3 * i], NOR[3 * i + 1], NOR[3 * i + 2]);
    perm[i] = atFacelet(x, y, z, nx, ny, nz);
  }
  return perm;
}
// [axis, dir, name]: identity (U on top), -90 about x (F on top), +90 about z (R on top).
export const ROTATIONS = [
  { perm: null, invFace: [0, 1, 2, 3, 4, 5] },
  { perm: rotationPerm(0, -1), invFace: null },
  { perm: rotationPerm(2, 1), invFace: null },
];
for (const rot of ROTATIONS) {
  if (!rot.perm) continue;
  // faceMap[f] = the face the rotation carries original face f onto;
  // invFace[g] = the original face that the rotation carries onto face g.
  rot.faceMap = new Array(6);
  rot.invFace = new Array(6);
  for (let f = 0; f < 6; f++) {
    const g = (rot.perm[9 * f + 4] / 9) | 0;
    rot.faceMap[f] = g;
    rot.invFace[g] = f;
  }
}
// The facelet string of the cube after a rigid rotation: rotate the stickers, then
// relabel the colours (a sticker of old face f now sits on face faceMap[f], which the
// fixed-centre model calls by its own name), so the centres match their faces again.
export function rotateFacelets(facelets, rot) {
  if (!rot.perm) return facelets;
  const inv = invertPerm(rot.perm);
  const out = new Array(54);
  for (let j = 0; j < 54; j++) out[j] = FACES[rot.faceMap[FACES.indexOf(facelets[inv[j]])]];
  return out.join('');
}

// Merge and cancel adjacent turns of one face (U U' vanishes, U U becomes U2), cascading.
export function simplifyMoves(moves) {
  const st = [];
  for (const m of moves) {
    const f = (m / 3) | 0;
    const q = (m % 3) + 1;
    if (st.length > 0 && ((st[st.length - 1] / 3) | 0) === f) {
      const top = st.pop();
      const sum = (((top % 3) + 1) + q) % 4;
      if (sum === 1) st.push(f * 3);
      else if (sum === 2) st.push(f * 3 + 1);
      else if (sum === 3) st.push(f * 3 + 2);
    } else st.push(m);
  }
  return st;
}

// Solve one cube from all six viewpoints with a node budget per view; keep the shortest.
export function solveCube(facelets, perViewNodes) {
  const cube = cubeFromFacelets(facelets);
  if (cube === null) return [];
  let best = null;
  for (const rot of ROTATIONS) {
    for (const inv of [false, true]) {
      let view = cubeFromFacelets(rotateFacelets(facelets, rot));
      if (inv) view = invertCube(view);
      const res = searchCube(view, { maxLength: 22, nodes: perViewNodes });
      if (res.moves === null) continue;
      let moves = inv ? invertMoves(res.moves) : res.moves;
      moves = moves.map((m) => rot.invFace[(m / 3) | 0] * 3 + (m % 3));
      moves = simplifyMoves(moves);
      if (best === null || moves.length < best.length) best = moves;
    }
  }
  if (best === null) {
    // Nothing found in any view within budget: one generous first-solution pass on the
    // plain cube, so the answer is still a valid solving sequence.
    const res = searchCube(cube, { maxLength: 22, nodes: 30000000, first: true });
    if (res.moves !== null) best = simplifyMoves(res.moves);
  }
  return best === null ? [] : best;
}
