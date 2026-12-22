// The printed tag36h11 pattern as a 10 x 10 grid of cells: one white cell all round, then the
// one-cell black border, then 6 x 6 data cells. Row 0 is the top edge, column 0 the viewer's left.
//
// The codes come from js-aruco2's copy of AprilRobotics' Tag36h11 table. test/pattern.test.mjs
// compares the grids with AprilRobotics' published tag pictures, which this module never reads.

import {createRequire} from 'node:module';

const require = createRequire(import.meta.url);
const {CV} = require('js-aruco2/src/cv.js');
const {AR} = require('js-aruco2/src/aruco.js');
require('js-aruco2/src/dictionaries/apriltag_36h11.js');

export {AR, CV};
export const DICTIONARY = 'APRILTAG_36h11';
export const GRID = 10; // tag36h11: 6 data + 2 border + 2 white cells
export const BORDER_CELLS = 8; // the published tag size is measured across the black border, 8 cells

const CODES = AR.DICTIONARIES[DICTIONARY].codeList;
export const DATA = 6; // data cells a side
/** @type {Map<number, Uint8Array>} */
const cache = new Map();

export const TAG_COUNT = CODES.length;

/** 1 = white, 0 = black, row by row. @param {number} id @returns {Uint8Array} */
export function tagGrid(id) {
  const known = cache.get(id);
  if (known) return known;
  if (!Number.isInteger(id) || id < 0 || id >= TAG_COUNT) throw new RangeError(`no tag36h11 id ${id}`);
  const bits = CODES[id].toString(2).padStart(DATA * DATA, '0');
  const grid = Uint8Array.from({length: GRID * GRID}, (_, i) => {
    const row = Math.floor(i / GRID), col = i % GRID;
    if (row === 0 || col === 0 || row === GRID - 1 || col === GRID - 1) return 1;
    if (row === 1 || col === 1 || row === GRID - 2 || col === GRID - 2) return 0;
    return Number(bits[(row - 2) * DATA + col - 2]);
  });
  cache.set(id, grid);
  return grid;
}
