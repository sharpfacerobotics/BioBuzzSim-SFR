// Test helpers: a loaded simulation and pieces placed in a HIVE's upward CELL.

import {loadRapier, Simulation} from '../sim.mjs';
import {parseStep} from '../protocol.mjs';
import {spawnPiece} from '../pieces.mjs';
import {cellFrames, cellToField, CELL_HALF_WIDTH} from '../shapes.mjs';
import {HIVE, NECTAR_RADIUS, POLLEN_RADIUS, ROBOT_DEFAULTS} from '../constants.mjs';

/** A fresh simulation. @param {'field'|'none'} pieces @param {object} [robot] */
export async function makeSim(pieces = 'none', robot = {}) {
  const sim = new Simulation(await loadRapier());
  sim.init({...ROBOT_DEFAULTS, ...robot}, pieces);
  return sim;
}

/** Step with a request-shaped object (validated like the wire). @param {Simulation} sim @param {object} [req] */
export function step(sim, req = {}) {
  return sim.step(parseStep({dt: 0.01, ...req}));
}

/** Run n steps of 10 ms. */
export function run(sim, n, req = {}) {
  let reply;
  for (let i = 0; i < n; i++) reply = step(sim, req);
  return reply;
}

/**
 * Lay pieces on the floor of the upward CELL at either stop, against the back wall: a row across
 * the CELL from the side wall nearest the alliance, then further rows outward. Spawned 3 mm above the floor.
 * @param {Simulation} sim @param {'red'|'blue'} color @param {number} nectar @param {number} pollen
 */
export function loadCell(sim, color, nectar, pollen) {
  const tipped = sim.ctx.hives.find(h => h.alliance === color).state === 'tipped';
  const angle = tipped ? HIVE.alternate[color] : 0;
  const cell = cellFrames(color)[tipped ? 'B' : 'A'];
  const kinds = [...Array(nectar).fill(color === 'red' ? 'redNectar' : 'blueNectar'), ...Array(pollen).fill('pollen')];
  let y = -CELL_HALF_WIDTH + 0.002, s = HIVE.wall + 0.002, rowDepth = 0;
  for (const kind of kinds) {
    const r = kind === 'pollen' ? POLLEN_RADIUS : NECTAR_RADIUS;
    if (y + 2 * r > CELL_HALF_WIDTH) { s += rowDepth + 0.002; y = -CELL_HALF_WIDTH + 0.002; rowDepth = 0; }
    rowDepth = Math.max(rowDepth, 2 * r);
    spawnPiece(sim.ctx, kind, cellToField(color, angle, cell, {x: s + r, y: y + r, z: r + 0.003}));
    y += 2 * r + 0.002;
  }
}
