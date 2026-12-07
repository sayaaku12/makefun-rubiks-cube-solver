// Variant A entry: from-scratch Kociemba two-phase solver (6 views, node-budgeted).
// Reads MAKEFUN_INPUT_DIR/<id>/cube.txt, writes MAKEFUN_OUTPUT_DIR/<id>/solution.txt.
// Deterministic: every budget is a node count; no clock, no randomness, no I/O outside
// the input/output dirs. Plain JavaScript in a .ts file (Node 22 type-stripping safe).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { initTables, solveCube, moveName } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
// Total node budget for the whole set of 10 cubes (tuned on the practice set; see NOTES.md).
// Per-cube allowance = pool / cubes left, so unspent nodes roll over to later cubes.
const TOTAL_NODES = 300000000;
// Node budget for the first-solution probe of each of the 6 views of a cube.
const PROBE_NODES = 600000;
// How the deepen budget is split across views: 'geo' (geometric) or 'best' (best view first, all it can use).
const DEEPEN_MODE = 'geo';

initTables();
const ids = readdirSync(I).sort();
let pool = TOTAL_NODES;
for (let k = 0; k < ids.length; k++) {
  const id = ids[k];
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const allowance = Math.floor(pool / (ids.length - k));
  let moves = null;
  let spent = allowance;
  try {
    const r = solveCube(facelets, allowance, { probeNodes: PROBE_NODES, deepenMode: DEEPEN_MODE });
    moves = r.moves;
    spent = r.nodes;
  } catch {
    moves = null; // never let one bad cube kill the whole run; it scores 0 alone
  }
  pool -= spent;
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
}
