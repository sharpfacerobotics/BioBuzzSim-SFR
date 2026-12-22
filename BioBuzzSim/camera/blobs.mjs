// Colour blobs from pixels, following the FTC SDK's ColorBlobLocatorProcessor as ElementVision
// builds it: RGB -> YCrCb, 5 x 5 Gaussian blur, threshold, outer contours, rotated box.
//
// Source for thresholds and steps: org.firstinspires.ftc:Vision:12.0.0 sources jar,
// org/firstinspires/ftc/vision/opencv/ColorRange.java and ColorBlobLocatorProcessorImpl.java.
// Pixel positions use OpenCV's numbering (the first pixel's centre is 0,0), as in its RotatedRect.

/** @typedef {{cx:number,cy:number,w:number,h:number,angleDeg:number,area:number}} Blob */
/** @typedef {{yMin:number,cr:[number,number],cb:[number,number]}} Range Y upper limit is always 255 */

/** ColorRange.RED, BLUE, YELLOW: channel order Y, Cr, Cb. @type {Record<'red'|'blue'|'yellow', Range>} */
export const RANGES = {
  red: {yMin: 32, cr: [176, 255], cb: [0, 132]},
  blue: {yMin: 16, cr: [0, 127], cb: [155, 255]},
  yellow: {yMin: 32, cr: [128, 170], cb: [0, 120]},
};
const COLORS = /** @type {const} */ (['red', 'blue', 'yellow']);
const BIT = {red: 1, blue: 2, yellow: 4};
const BLOCK = 16; // pixels; only blocks that can hold a blob are blurred

/** RGB -> YCrCb with OpenCV's 8-bit formula (COLOR_RGB2YCrCb), fixed point with 14 bits. */
function toYCrCb(data, count) {
  const y = new Uint8ClampedArray(count), cr = new Uint8ClampedArray(count), cb = new Uint8ClampedArray(count);
  for (let i = 0, o = 0; i < count; i++, o += 4) {
    const r = data[o], g = data[o + 1], b = data[o + 2];
    const l = (4899 * r + 9617 * g + 1868 * b + 8192) >> 14;
    y[i] = l;
    cr[i] = ((r - l) * 11682 + (128 << 14) + 8192) >> 14;
    cb[i] = ((b - l) * 9241 + (128 << 14) + 8192) >> 14;
  }
  return {y, cr, cb};
}

/**
 * Blocks to look at. A blurred pixel is an average, so it can only reach Cr >= 176, Cb >= 155 or
 * Cb <= 120 if some pixel under the blur already does; blocks without one, and with no such
 * neighbour, are skipped without changing the result.
 */
function busyBlocks(cr, cb, width, height) {
  const bw = Math.ceil(width / BLOCK), bh = Math.ceil(height / BLOCK), busy = new Uint8Array(bw * bh);
  for (let y = 0, i = 0; y < height; y++) {
    const row = (y >> 4) * bw;
    for (let x = 0; x < width; x++, i++) {
      if (cr[i] < RANGES.red.cr[0] && cb[i] < RANGES.blue.cb[0] && cb[i] > RANGES.yellow.cb[1]) continue;
      const b = row + (x >> 4);
      if (busy[b]) continue;
      busy[b] = 1;
    }
  }
  const wide = new Uint8Array(bw * bh);
  for (let y = 0; y < bh; y++) {
    for (let x = 0; x < bw; x++) {
      if (!busy[y * bw + x]) continue;
      for (let ny = Math.max(0, y - 1); ny <= Math.min(bh - 1, y + 1); ny++) {
        for (let nx = Math.max(0, x - 1); nx <= Math.min(bw - 1, x + 1); nx++) wide[ny * bw + nx] = 1;
      }
    }
  }
  return {wide, bw, bh};
}

/** OpenCV's default border rule: reflect without repeating the edge pixel. */
const mirror = (i, n) => i < 0 ? -i : i >= n ? 2 * n - 2 - i : i;

/** 5 x 5 Gaussian of one block: weights 1 4 6 4 1, OpenCV's fixed kernel when sigma is 0. */
function blurBlock(src, width, height, x0, y0, x1, y1, out) {
  const w = x1 - x0, rows = y1 - y0 + 4, across = blurBlock.scratch;
  for (let r = 0; r < rows; r++) {
    const base = mirror(y0 - 2 + r, height) * width;
    for (let x = x0; x < x1; x++) {
      const inside = x >= 2 && x < width - 2, i = base + x;
      const a = inside ? src[i - 2] : src[base + mirror(x - 2, width)], b = inside ? src[i - 1] : src[base + mirror(x - 1, width)];
      const d = inside ? src[i + 1] : src[base + mirror(x + 1, width)], e = inside ? src[i + 2] : src[base + mirror(x + 2, width)];
      across[r * w + x - x0] = a + e + 4 * (b + d) + 6 * src[i];
    }
  }
  for (let j = 0; j < (y1 - y0) * w; j++) {
    out[j] = (across[j] + across[j + 4 * w] + 4 * (across[j + w] + across[j + 3 * w]) + 6 * across[j + 2 * w] + 128) >> 8;
  }
}
blurBlock.scratch = new Int32Array((BLOCK + 4) * BLOCK);

/** One bit per colour for each pixel, with a clear border of one pixel all round. */
function threshold(picture) {
  const {width, height, data} = picture, {y, cr, cb} = toYCrCb(data, width * height);
  const {wide, bw, bh} = busyBlocks(cr, cb, width, height);
  const stride = width + 2, mask = new Uint8Array(stride * (height + 2));
  const blurred = [y, cr, cb].map(() => new Uint8Array(BLOCK * BLOCK));
  for (let by = 0; by < bh; by++) {
    for (let bx = 0; bx < bw; bx++) {
      if (!wide[by * bw + bx]) continue;
      const x0 = bx * BLOCK, y0 = by * BLOCK, x1 = Math.min(width, x0 + BLOCK), y1 = Math.min(height, y0 + BLOCK);
      [y, cr, cb].forEach((plane, i) => blurBlock(plane, width, height, x0, y0, x1, y1, blurred[i]));
      const [py, pr, pb] = blurred;
      for (let yy = y0, j = 0; yy < y1; yy++) {
        for (let xx = x0; xx < x1; xx++, j++) {
          let bits = 0;
          for (const color of COLORS) {
            const range = RANGES[color];
            if (py[j] >= range.yMin && pr[j] >= range.cr[0] && pr[j] <= range.cr[1] && pb[j] >= range.cb[0] && pb[j] <= range.cb[1]) bits |= BIT[color];
          }
          mask[(yy + 1) * stride + xx + 1] = bits;
        }
      }
    }
  }
  return {mask, stride};
}

/** Walk the outer edge of the patch whose first pixel (topmost, then leftmost) is `start`. @returns {number[][]} */
function trace(mask, bit, stride, start) {
  const step = [1, stride + 1, stride, stride - 1, -1, -stride - 1, -stride, -stride + 1]; // clockwise on screen from +x
  const points = [];
  let at = start, from = 4, first = -1;
  for (;;) {
    let dir = -1;
    for (let i = 1; i <= 8; i++) {
      const d = (from + i) & 7;
      if (mask[at + step[d]] & bit) {
        dir = d;
        break;
      }
    }
    if (dir < 0) return [[start % stride - 1, Math.floor(start / stride) - 1]]; // a single pixel
    if (at === start) {
      if (first < 0) first = dir;
      else if (dir === first) return points;
    }
    points.push([at % stride - 1, Math.floor(at / stride) - 1]);
    at += step[dir];
    from = (dir + 4) & 7;
  }
}

/** Convex hull, corners in order. @param {number[][]} points */
export function hull(points) {
  const sorted = [...points].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const half = (list) => {
    const out = [];
    for (const p of list) {
      while (out.length > 1) {
        const a = out[out.length - 2], b = out[out.length - 1];
        if ((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) > 0) break;
        out.pop();
      }
      out.push(p);
    }
    out.pop();
    return out;
  };
  const both = [...half(sorted), ...half(sorted.reverse())];
  return both.length ? both : [points[0]];
}

/** Smallest rotated box; its angle is that of the w side, in (0, 90] degrees like OpenCV 4.5+. @param {number[][]} points */
export function smallestBox(points) {
  const corners = hull(points);
  if (corners.length === 1) return {cx: corners[0][0], cy: corners[0][1], w: 0, h: 0, angleDeg: 90};
  let best = null;
  corners.forEach((a, i) => {
    const b = corners[(i + 1) % corners.length], length = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const c = (b[0] - a[0]) / length, s = (b[1] - a[1]) / length;
    let lo = Infinity, hi = -Infinity, near = Infinity, far = -Infinity;
    for (const [x, y] of corners) {
      const along = x * c + y * s, off = y * c - x * s;
      lo = Math.min(lo, along);
      hi = Math.max(hi, along);
      near = Math.min(near, off);
      far = Math.max(far, off);
    }
    const w = hi - lo, h = far - near;
    if (best && w * h >= best.w * best.h - 1e-9) return;
    const m = (lo + hi) / 2, n = (near + far) / 2;
    best = {cx: m * c - n * s, cy: m * s + n * c, w, h, angleDeg: Math.atan2(s, c) * 180 / Math.PI};
  });
  let {w, h, angleDeg} = best;
  while (angleDeg <= 1e-9) {
    angleDeg += 90;
    [w, h] = [h, w];
  }
  while (angleDeg > 90 + 1e-9) {
    angleDeg -= 90;
    [w, h] = [h, w];
  }
  return {cx: best.cx, cy: best.cy, w, h, angleDeg};
}

/** Area enclosed by a contour, at least 1 (Blob.getContourArea). @param {number[][]} points */
function contourArea(points) {
  let twice = 0;
  points.forEach(([x, y], i) => {
    const [nx, ny] = points[(i + 1) % points.length];
    twice += x * ny - y * nx;
  });
  return Math.max(1, Math.trunc(Math.abs(twice) / 2));
}

/** Clear everything reachable from outside-in: the patch at `start` and all it encloses. */
function erase(mask, bit, stride, contour) {
  // Fill the contour row by row (even-odd), then remove what is inside: RETR_EXTERNAL ignores nested patches.
  const top = Math.min(...contour.map((p) => p[1])), bottom = contour.reduce((m, p) => Math.max(m, p[1]), 0);
  const rows = Array.from({length: bottom - top + 1}, () => []);
  contour.forEach(([x, y], i) => {
    const [nx, ny] = contour[(i + 1) % contour.length];
    if (ny > y) rows[y - top].push(x);
    else if (ny < y) rows[ny - top].push(nx);
    mask[(y + 1) * stride + x + 1] &= ~bit;
  });
  rows.forEach((xs, r) => {
    xs.sort((a, b) => a - b);
    for (let i = 0; i + 1 < xs.length; i += 2) {
      const base = (r + top + 1) * stride + 1;
      for (let x = xs[i]; x <= xs[i + 1]; x++) mask[base + x] &= ~bit;
    }
  });
}

/**
 * Red, blue and yellow blobs in an RGBA image, each list largest first.
 * @param {{width:number,height:number,data:Uint8ClampedArray}} picture
 * @returns {{red:Blob[],blue:Blob[],yellow:Blob[]}}
 */
export function detectBlobs(picture) {
  const {mask, stride} = threshold(picture);
  const found = {red: [], blue: [], yellow: []};
  for (let i = stride; i < mask.length - stride; i++) {
    if (!mask[i]) continue;
    for (const color of COLORS) {
      const bit = BIT[color];
      if (!(mask[i] & bit)) continue;
      const contour = trace(mask, bit, stride, i);
      found[color].push({...smallestBox(contour), area: contourArea(contour)});
      erase(mask, bit, stride, contour);
    }
  }
  for (const color of COLORS) found[color].sort((a, b) => b.area - a.area);
  return found;
}
