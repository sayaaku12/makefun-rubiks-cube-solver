// Entry: a from-scratch Kociemba two-phase solver (see solver.mjs). Reads the cubes from
// MAKEFUN_INPUT_DIR, writes one solution.txt per cube under MAKEFUN_OUTPUT_DIR. Node
// budget per viewpoint; no clock, no randomness, so two runs write identical bytes.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { initTables, moveName, solveCube } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
// Node budget for each of the six viewpoints (3 axes x cube/inverse) of each cube.
// Measured on the practice set: 2M -> 706,455 (8.8 s), 3M -> 711,317, 4M -> 711,317,
// 5M -> 715,552 (17.2 s), 6M -> 715,552 (25 s), 12M -> 715,552 (56 s): the score
// plateaus at 5M, so 5M keeps the top score with a wide margin under the 60 s wall.
const PER_VIEW_NODES = 5000000;

initTables();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const moves = solveCube(facelets, PER_VIEW_NODES);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
