// Scoring summary: pieces resting in each HIVE's upward CELL, and how many times each HIVE tipped.

import {HIVE} from './constants.mjs';
import {insideCell, upwardCell} from './hive.mjs';

/**
 * @param {any} ctx with pieces and hives
 * @returns {Record<'red'|'blue', {cellPollen:number, cellNectar:number, tips:number}>}
 */
export function scoreSummary(ctx) {
  /** @type {any} */
  const out = {};
  for (const hive of ctx.hives) {
    const cell = upwardCell(hive);
    let cellPollen = 0, cellNectar = 0;
    for (const piece of ctx.pieces) {
      const v = piece.body.linvel();
      if (Math.hypot(v.x, v.y, v.z) > HIVE.restingSpeed) continue;
      if (!insideCell(hive, cell, piece.body.translation())) continue;
      if (piece.kind === 'pollen') cellPollen += 1;
      else cellNectar += 1;
    }
    out[hive.alliance] = {cellPollen, cellNectar, tips: hive.tips};
  }
  return out;
}
