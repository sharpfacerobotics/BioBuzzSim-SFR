// AprilTag detection from pixels only: this module is given an image and nothing about the scene.
//
// 1. js-aruco2 (MIT) finds dark four-sided outlines, with corners in whole pixels.
// 2. Each side of the black border is located to a fraction of a pixel, and the corners are taken
//    where the sides cross. A small tag's pose needs this.
// 3. The 10 x 10 cells are read through those corners and matched against the whole tag36h11 table.
//    (js-aruco2's own pipeline keeps only the largest of nested outlines, so it loses a tag
//    whenever the white sticker also stands out from what is behind it.)

import {RAD} from './pinhole.mjs';
import {AR, BORDER_CELLS, CV, DATA, DICTIONARY, GRID, TAG_COUNT, tagGrid} from './tag-pattern.mjs';
import {cameraInTag, homography} from './tag-pose.mjs';

/** @typedef {{id:number,corners:number[][],txDeg:number,tyDeg:number,ta:number,pose:import('./tag-pose.mjs').CameraInTag}} TagDetection */

const MAX_WRONG_BITS = 2; // AprilRobotics' usual limit; tag36h11 codes differ in at least 11 bits
const MIN_SIDE = 10; // assumption: under 1.25 pixels per cell a "decode" is luck
const TAG_IDS = {first: 30, last: 45}; // team: limelight/pipeline0_biobuzz_hive_tags.json fiducial_idfilters
const SIDE_SAMPLES = 24; // positions along each side
const PROFILE_SAMPLES = 17; // samples across the side at each position
const PASSES = 3; // each pass starts from the last one's corners

const MIN_CONTRAST = 20; // assumption: grey levels between the white edge and the black border

const finder = new AR.Detector({dictionaryName: DICTIONARY});

/** Every code in its four quarter turns, as 36 characters. @type {Map<string, {id:number,turns:number}>} */
const TURNED = new Map();
for (let id = 0; id < TAG_COUNT; id++) {
  const grid = tagGrid(id);
  for (let turns = 0; turns < 4; turns++) {
    let bits = '';
    for (let row = 0; row < DATA; row++) {
      for (let col = 0; col < DATA; col++) {
        let r = row, c = col;
        for (let n = 0; n < turns; n++) [r, c] = [DATA - 1 - c, r];
        bits += grid[(r + 2) * GRID + c + 2];
      }
    }
    TURNED.set(bits, {id, turns});
  }
}

/** Four-sided outlines in a grey image, corners clockwise on screen. @returns {number[][][]} */
function findSquares(grey, width, height) {
  const edges = {width, height, data: new Uint8Array(width * height)};
  CV.adaptiveThreshold({width, height, data: grey}, edges, 2, 7); // js-aruco2's own settings
  const contours = CV.findContours(edges, new Int32Array((width + 2) * (height + 2)));
  const squares = finder.clockwiseCorners(finder.findCandidates(contours, 4 * MIN_SIDE - 8, 0.05, MIN_SIDE - 1));
  return squares.map((square) => square.map((c) => [c.x + 0.5, c.y + 0.5]));
}

/** Brightness between pixels; pixel centres are at half-integer coordinates. */
function sample(grey, width, height, x, y) {
  const gx = Math.max(0, Math.min(width - 1.001, x - 0.5)), gy = Math.max(0, Math.min(height - 1.001, y - 0.5));
  const ix = Math.floor(gx), iy = Math.floor(gy), fx = gx - ix, fy = gy - iy, i = iy * width + ix;
  return (grey[i] * (1 - fx) + grey[i + 1] * fx) * (1 - fy) + (grey[i + width] * (1 - fx) + grey[i + width + 1] * fx) * fy;
}

const median = (list) => [...list].sort((a, b) => a - b)[list.length >> 1];

/** Best line through points, as a point and a direction. @param {number[][]} points */
function fitLine(points) {
  const n = points.length;
  const mx = points.reduce((s, p) => s + p[0], 0) / n, my = points.reduce((s, p) => s + p[1], 0) / n;
  let xx = 0, xy = 0, yy = 0;
  for (const [x, y] of points) {
    xx += (x - mx) ** 2;
    xy += (x - mx) * (y - my);
    yy += (y - my) ** 2;
  }
  const angle = Math.atan2(2 * xy, xx - yy) / 2;
  return {x: mx, y: my, dx: Math.cos(angle), dy: Math.sin(angle)};
}

/** Where the white edge meets the black border along one side, or null. */
function sideLine(image, a, b, opposite) {
  const {grey, width, height} = image;
  const length = Math.hypot(b[0] - a[0], b[1] - a[1]);
  const dx = (b[0] - a[0]) / length, dy = (b[1] - a[1]) / length;
  const nx = dy, ny = -dx; // outward, for corners running clockwise on screen
  const cell = ((a[0] - opposite[0]) * nx + (a[1] - opposite[1]) * ny) / BORDER_CELLS; // one cell, measured across this side
  if (!(cell > 0)) return null;
  const at = (t, off) => sample(grey, width, height, a[0] + t * (b[0] - a[0]) + off * nx, a[1] + t * (b[1] - a[1]) + off * ny);
  const places = Array.from({length: SIDE_SAMPLES}, (_, i) => 0.06 + 0.88 * i / (SIDE_SAMPLES - 1));
  const white = median(places.map((t) => at(t, cell / 2))), black = median(places.map((t) => at(t, -cell / 2)));
  if (white - black < MIN_CONTRAST) return null;
  const reach = 0.75 * cell;
  return fitLine(places.map((t) => {
    // The share of the profile that is white says how far out the edge lies.
    let share = 0;
    for (let i = 0; i < PROFILE_SAMPLES; i++) {
      const level = (at(t, reach * (2 * (i + 0.5) / PROFILE_SAMPLES - 1)) - black) / (white - black);
      share += Math.max(0, Math.min(1, level)) / PROFILE_SAMPLES;
    }
    const off = reach * (1 - 2 * share);
    return [a[0] + t * (b[0] - a[0]) + off * nx, a[1] + t * (b[1] - a[1]) + off * ny];
  }));
}

function crossing(p, q) {
  const det = p.dx * q.dy - p.dy * q.dx;
  if (Math.abs(det) < 1e-6) return null;
  const s = ((q.x - p.x) * q.dy - (q.y - p.y) * q.dx) / det;
  return [p.x + s * p.dx, p.y + s * p.dy];
}

/** Whole-pixel corners -> sub-pixel corners; null when the sides are not clean edges. */
function sharpen(image, start) {
  let corners = start;
  for (let pass = 0; pass < PASSES; pass++) {
    const sides = corners.map((c, i) => sideLine(image, c, corners[(i + 1) % 4], corners[(i + 2) % 4]));
    if (sides.some((s) => s === null)) return null;
    const next = sides.map((s, i) => crossing(sides[(i + 3) % 4], s));
    if (next.some((c) => c === null)) return null;
    corners = next;
  }
  const moved = Math.max(...corners.map((c, i) => Math.hypot(c[0] - start[i][0], c[1] - start[i][1])));
  return moved < 4 ? corners : null; // the first guess is good to about a pixel; more is a wrong edge
}

/**
 * Read the cells inside a square. Cell levels are judged against the square's own darkest and lightest.
 * @returns {{id:number,corners:number[][],wrong:number}|null} corners from the tag's top left, clockwise; wrong: misread cells
 */
function readTag(image, corners) {
  const h = homography([[0, 0], [BORDER_CELLS, 0], [BORDER_CELLS, BORDER_CELLS], [0, BORDER_CELLS]], corners);
  if (!h) return null;
  const level = (x, y) => {
    const w = h[6] * x + h[7] * y + 1;
    return sample(image.grey, image.width, image.height, (h[0] * x + h[1] * y + h[2]) / w, (h[3] * x + h[4] * y + h[5]) / w);
  };
  // Cell -1 and cell 8 are the white edge around the black border.
  const levels = Array.from({length: GRID ** 2}, (_, i) => level(i % GRID - 0.5, Math.floor(i / GRID) - 0.5));
  const middle = (Math.min(...levels) + Math.max(...levels)) / 2;
  let bits = '', wrong = 0;
  levels.forEach((v, i) => {
    const row = Math.floor(i / GRID), col = i % GRID, white = v > middle;
    const ring = Math.min(row, col, GRID - 1 - row, GRID - 1 - col); // 0 white edge, 1 black border, 2+ data
    if (ring >= 2) bits += white ? '1' : '0';
    else if (white !== (ring === 0)) wrong++;
  });
  if (wrong > MAX_WRONG_BITS) return null;
  let match = TURNED.get(bits), best = match ? 0 : MAX_WRONG_BITS + 1;
  if (!match) {
    for (const [code, tag] of TURNED) {
      let distance = 0;
      for (let i = 0; i < code.length && distance < best; i++) if (code[i] !== bits[i]) distance++;
      if (distance < best) [match, best] = [tag, distance];
    }
  }
  if (!match) return null;
  const {id, turns} = match;
  return {id, corners: corners.map((_, i) => corners[(i + turns) % 4]), wrong: wrong + best};
}

function greyOf({width, height, data}) {
  const grey = new Uint8Array(width * height);
  for (let i = 0, o = 0; i < grey.length; i++, o += 4) grey[i] = 0.299 * data[o] + 0.587 * data[o + 1] + 0.114 * data[o + 2] + 0.5;
  return grey;
}

/**
 * Find the HIVE tags in an RGBA image.
 * txDeg + right, tyDeg + up; ta is the black square's share of the image in percent.
 * @param {{width:number,height:number,data:Uint8ClampedArray}} picture
 * @param {import('./pinhole.mjs').Intrinsics} k @param {number} size printed size, metres
 * @returns {TagDetection[]} sorted by id
 */
export function detectTags(picture, k, size) {
  const {width, height} = picture, image = {width, height, grey: greyOf(picture)};
  // One printed square gives several outlines, which normally sharpen to the same corners; take the cleanest read.
  const reads = findSquares(image.grey, width, height).map((square) => {
    const sharp = sharpen(image, square);
    return sharp && readTag(image, sharp);
  }).filter((tag) => tag !== null).sort((a, b) => a.wrong - b.wrong);
  /** @type {TagDetection[]} */
  const found = [];
  for (const {id, corners} of reads) {
    if (id < TAG_IDS.first || id > TAG_IDS.last) continue;
    if (found.some((f) => f.id === id && Math.hypot(f.corners[0][0] - corners[0][0], f.corners[0][1] - corners[0][1]) < MIN_SIDE)) continue;
    const sides = corners.map((c, i) => Math.hypot(c[0] - corners[(i + 1) % 4][0], c[1] - corners[(i + 1) % 4][1]));
    if (Math.min(...sides) < MIN_SIDE) continue;
    const pose = cameraInTag(corners, size, k);
    if (!pose) continue;
    const [a, b, c, d] = corners;
    const diagonal = (p, q) => ({x: p[0], y: p[1], dx: q[0] - p[0], dy: q[1] - p[1]});
    const centre = crossing(diagonal(a, c), diagonal(b, d));
    if (!centre) continue;
    const area = Math.abs((c[0] - a[0]) * (d[1] - b[1]) - (c[1] - a[1]) * (d[0] - b[0])) / 2;
    found.push({
      id, corners,
      txDeg: Math.atan((centre[0] - k.cx) / k.fx) / RAD, tyDeg: Math.atan((k.cy - centre[1]) / k.fy) / RAD,
      ta: 100 * area / (width * height), pose,
    });
  }
  return found.sort((p, q) => p.id - q.id || q.ta - p.ta);
}
