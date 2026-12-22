import assert from 'node:assert/strict';
import test from 'node:test';
import {detectBlobs, RANGES, smallestBox} from '../blobs.mjs';
import {draw, WEBCAM} from './helpers.mjs';

const angleOf = (blob) => Math.atan((blob.cx - 640) / (640 / Math.tan(24.4 * Math.PI / 180))) * 180 / Math.PI; // ElementVision.update
const ROBOT = {x: -1.5, y: -1.3, heading: 0}; // looks along the open -Y side of the field
const ahead = (forward, right, radius) => [ROBOT.x + forward, ROBOT.y - right, radius];

test('an empty view has no blobs', () => {
  assert.deepEqual(detectBlobs(draw(WEBCAM, ROBOT, {})), {red: [], blue: [], yellow: []});
  assert.deepEqual(detectBlobs(draw(WEBCAM, {x: -1, y: 0.2, heading: 0.4}, {})), {red: [], blue: [], yellow: []}, 'HIVE and FLOWERs in view');
});

test('a POLLEN to the right is one yellow blob on the right at the right angle', () => {
  const {yellow, red, blue} = detectBlobs(draw(WEBCAM, ROBOT, {pollen: [ahead(1, 0.2, 0.0355)]}));
  assert.deepEqual([yellow.length, red.length, blue.length], [1, 0, 0]);
  // The camera pitches down, so depth along its axis is not the floor distance.
  const depth = Math.cos(-0.25) + (0.0355 - 0.25) * Math.sin(-0.25);
  const expected = Math.atan(0.2 / depth) * 180 / Math.PI;
  assert.ok(yellow[0].cx > 640);
  assert.ok(Math.abs(angleOf(yellow[0]) - expected) < 0.5, `${angleOf(yellow[0])}, expected ${expected}`);
});

test('red and blue NECTAR are each found in their own colour only', () => {
  const found = detectBlobs(draw(WEBCAM, ROBOT, {redNectar: [ahead(0.9, -0.2, 0.0455)], blueNectar: [ahead(0.9, 0.2, 0.0455)]}));
  assert.deepEqual([found.red.length, found.blue.length, found.yellow.length], [1, 1, 0]);
  assert.ok(found.red[0].cx < 640 && found.blue[0].cx > 640);
});

test('a rotated box is measured along its own sides', () => {
  const a = 30 * Math.PI / 180, c = Math.cos(a), s = Math.sin(a);
  const box = smallestBox([[-20, -5], [20, -5], [20, 5], [-20, 5]].map(([x, y]) => [100 + x * c - y * s, 50 + x * s + y * c]));
  for (const [key, value] of Object.entries({cx: 100, cy: 50, w: 40, h: 10, angleDeg: 30})) assert.ok(Math.abs(box[key] - value) < 1e-6, key);
});

/** Plain, slow version of the same steps: blur every pixel, threshold, fill holes, flood fill. */
function reference({width, height, data}, range) {
  const mirror = (i, n) => i < 0 ? -i : i >= n ? 2 * n - 2 - i : i, weights = [1, 4, 6, 4, 1];
  const planes = [new Float64Array(width * height), new Float64Array(width * height), new Float64Array(width * height)];
  for (let i = 0; i < width * height; i++) {
    const [r, g, b] = data.subarray(i * 4, i * 4 + 3), y = Math.round(0.299 * r + 0.587 * g + 0.114 * b);
    planes[0][i] = y;
    planes[1][i] = Math.max(0, Math.min(255, Math.round((r - y) * 0.713 + 128)));
    planes[2][i] = Math.max(0, Math.min(255, Math.round((b - y) * 0.564 + 128)));
  }
  const blurred = (plane, x, y) => {
    let sum = 0;
    for (let j = -2; j <= 2; j++) for (let i = -2; i <= 2; i++) sum += weights[i + 2] * weights[j + 2] * plane[mirror(y + j, height) * width + mirror(x + i, width)];
    return Math.floor((sum + 128) / 256);
  };
  const W = width + 2, on = new Uint8Array(W * (height + 2));
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const [l, cr, cb] = planes.map((p) => blurred(p, x, y));
      on[(y + 1) * W + x + 1] = Number(l >= range.yMin && cr >= range.cr[0] && cr <= range.cr[1] && cb >= range.cb[0] && cb <= range.cb[1]);
    }
  }
  const flood = (start, steps, inside, visit) => {
    const stack = [start];
    visit(start);
    while (stack.length) {
      const at = stack.pop();
      for (const s of steps) if (at + s >= 0 && at + s < on.length && inside(at + s)) stack.push((visit(at + s), at + s));
    }
  };
  const outside = new Uint8Array(on.length);
  flood(0, [1, -1, W, -W], (i) => !on[i] && !outside[i], (i) => { outside[i] = 1; });
  const done = outside.slice(), boxes = [];
  for (let i = 0; i < on.length; i++) {
    if (done[i]) continue;
    const box = [Infinity, Infinity, -Infinity, -Infinity];
    flood(i, [1, -1, W, -W, W + 1, W - 1, -W + 1, -W - 1], (n) => !done[n], (n) => {
      done[n] = 1;
      const x = n % W - 1, y = Math.floor(n / W) - 1;
      box.splice(0, 4, Math.min(box[0], x), Math.min(box[1], y), Math.max(box[2], x), Math.max(box[3], y));
    });
    boxes.push(box);
  }
  return boxes;
}

test('blobs agree with a plain flood-fill version on random pictures, holes and nesting included', () => {
  let seed = 7;
  const random = (n) => (seed = (seed * 1103515245 + 12345) % 2147483648) % n;
  const colors = [[250, 206, 34], [216, 26, 64], [24, 74, 214], [120, 120, 120]];
  for (let round = 0; round < 12; round++) {
    const width = 90, height = 70, data = new Uint8ClampedArray(width * height * 4).fill(120);
    for (let n = 0; n < 60; n++) {
      const color = colors[random(4)], x0 = random(width), y0 = random(height), w = 1 + random(24), h = 1 + random(18);
      for (let y = y0; y < Math.min(height, y0 + h); y++) for (let x = x0; x < Math.min(width, x0 + w); x++) data.set(color, (y * width + x) * 4);
    }
    const found = detectBlobs({width, height, data});
    for (const color of /** @type {const} */ (['red', 'blue', 'yellow'])) {
      const expected = reference({width, height, data}, RANGES[color]);
      assert.equal(found[color].length, expected.length, `${color}, picture ${round}`);
      // Every blob's centre must sit inside the outline of one expected patch.
      for (const {cx, cy} of found[color]) assert.ok(expected.some(([a, b, c, d]) => cx >= a - 1 && cx <= c + 1 && cy >= b - 1 && cy <= d + 1));
    }
  }
});

test('a ring counts with its hole filled and hides what is inside it, like an outer contour', () => {
  const width = 120, height = 100, data = new Uint8ClampedArray(width * height * 4).fill(120);
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const r = Math.hypot(x - 60, y - 50);
      if (r < 8 || (r > 25 && r < 40)) data.set([250, 206, 34], (y * width + x) * 4);
    }
  }
  const {yellow} = detectBlobs({width, height, data});
  assert.equal(yellow.length, 1);
  assert.ok(Math.abs(yellow[0].area - Math.PI * 40 ** 2) < 300, String(yellow[0].area));
});
