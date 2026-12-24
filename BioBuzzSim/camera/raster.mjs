// A small software rasteriser: flat convex faces, AprilTag faces and balls, with a depth buffer.
//
// Every surface is drawn from its plane (or sphere) equation in the camera frame, so depth and
// texture position are exact at each pixel. The depth buffer holds 1/z, which is linear across a
// flat face; bigger is nearer and 0 is "nothing drawn".

import {cross, dot, minus} from './pinhole.mjs';
import {GRID} from './tag-pattern.mjs';

/** @typedef {import('./pinhole.mjs').V3} V3 */
/** @typedef {import('./pinhole.mjs').Intrinsics} Intrinsics */
/** @typedef {{width:number,height:number,data:Uint8ClampedArray,words:Uint32Array,depth:Float32Array,k:Intrinsics}} Canvas RGBA; words is the same memory, one pixel each */
/** @typedef {(x:number,y:number,z:number)=>number} Shader camera-frame point -> pixelWord */

export const NEAR = 0.02; // assumption: nothing closer than 2 cm to the lens is drawn
const TAPS = 4; // each tag pixel averages 4 x 4 samples of the pattern, so cell edges are antialiased

/** @param {Intrinsics} k @returns {Canvas} */
export function createCanvas(k) {
  const n = k.width * k.height, data = new Uint8ClampedArray(n * 4);
  return {width: k.width, height: k.height, data, words: new Uint32Array(data.buffer), depth: new Float32Array(n), k};
}

/** One opaque pixel as a 32-bit word. @param {number[]} rgb */
export const pixelWord = (rgb) => new Uint32Array(Uint8ClampedArray.of(rgb[0], rgb[1], rgb[2], 255).buffer)[0];

/** @param {Canvas} canvas @param {number[]} rgb */
export function clear(canvas, rgb) {
  canvas.words.fill(pixelWord(rgb));
  canvas.depth.fill(0);
}

/** Keep the part of a convex polygon in front of the near plane. @param {V3[]} points @returns {V3[]} */
export function clipNear(points) {
  /** @type {V3[]} */
  const out = [];
  for (let i = 0; i < points.length; i++) {
    const a = points[i], b = points[(i + 1) % points.length];
    if (a[2] >= NEAR) out.push(a);
    if (a[2] >= NEAR !== b[2] >= NEAR) {
      const t = (NEAR - a[2]) / (b[2] - a[2]);
      out.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), NEAR]);
    }
  }
  return out;
}

/**
 * Visit each row of pixels whose centres are inside a flat convex face. The painter runs along the
 * row itself, testing depth, because a call per pixel would double the drawing time.
 * @param {Canvas} canvas @param {V3[]} points corners in the camera frame
 * @param {V3} normal outward normal in the camera frame; faces seen from behind are skipped
 * @param {(first:number,last:number,u:number,v:number,inverse:number,step:number)=>void} paint first and last
 *   pixel; (u, v, 1) is the first pixel's ray and inverse its 1/z, which grows by step per pixel
 */
function scan(canvas, points, normal, paint) {
  const d = dot(normal, points[0]);
  if (d >= 0) return; // the camera is behind this face
  const poly = clipNear(points);
  if (poly.length < 3) return;
  const {width, height, k} = canvas;
  const px = poly.map((p) => k.cx + k.fx * p[0] / p[2]), py = poly.map((p) => k.cy + k.fy * p[1] / p[2]);
  const yStart = Math.max(0, Math.ceil(Math.min(...py) - 0.5));
  const yEnd = Math.min(height - 1, Math.floor(Math.max(...py) - 0.5));
  for (let y = yStart; y <= yEnd; y++) {
    const yc = y + 0.5;
    let lo = Infinity, hi = -Infinity;
    for (let i = 0, j = px.length - 1; i < px.length; j = i++) {
      if (py[i] <= yc === py[j] <= yc) continue;
      const x = px[i] + (yc - py[i]) / (py[j] - py[i]) * (px[j] - px[i]);
      if (x < lo) lo = x;
      if (x > hi) hi = x;
    }
    const xStart = Math.max(0, Math.ceil(lo - 0.5)), xEnd = Math.min(width - 1, Math.ceil(hi - 0.5) - 1);
    if (xStart > xEnd) continue;
    const u = (xStart + 0.5 - k.cx) / k.fx, v = (yc - k.cy) / k.fy;
    // On the plane normal.X = d with X = z (u, v, 1): 1/z = normal.(u, v, 1) / d.
    const inverse = (normal[0] * u + normal[1] * v + normal[2]) / d;
    paint(y * width + xStart, y * width + xEnd, u, v, inverse, normal[0] / d / k.fx);
  }
}

/** Depth only, for shadow maps. Reuse the same clipping and coverage as the camera. */
export function fillDepth(canvas, points, normal) {
  const {depth} = canvas;
  scan(canvas, points, normal, (first,last,u,v,inverse,step) => {
    for (let i=first,w=inverse;i<=last;i++,w+=step) if(w>depth[i]) depth[i]=w;
  });
}

/** One colour over a flat face. @param {Canvas} canvas @param {V3[]} points @param {V3} normal @param {number[]} rgb */
export function fillFace(canvas, points, normal, rgb) {
  const {words, depth} = canvas, word = pixelWord(rgb);
  scan(canvas, points, normal, (first, last, u, v, inverse, step) => {
    for (let i = first, w = inverse; i <= last; i++, w += step) {
      if (w <= depth[i]) continue;
      depth[i] = w;
      words[i] = word;
    }
  });
}

/** A flat face coloured point by point. @param {Canvas} canvas @param {V3[]} points @param {V3} normal @param {Shader} shader */
export function shadeFace(canvas, points, normal, shader, sampleStep=1) {
  const {words, depth, k} = canvas, du = 1 / k.fx;
  scan(canvas, points, normal, (first, last, u, v, inverse, step) => {
    let next=first, color=0;
    for (let i = first, w = inverse, uu = u; i <= last; i++, w += step, uu += du) {
      if (w <= depth[i]) continue;
      depth[i] = w;
      // Slowly varying irradiance can reuse a sample across adjacent pixels.
      // Depth and silhouettes still resolve at every pixel.
      if(i>=next) {
        color=shader(uu / w, v / w, 1 / w);
        next=i+sampleStep;
      }
      words[i] = color;
    }
  });
}

/**
 * An AprilTag including its white cells.
 * @param {Canvas} canvas @param {V3} centre camera frame
 * @param {V3} normal out of the printed face @param {V3} up toward the tag's top edge, unit
 * @param {number} cell size of one cell, metres @param {Uint8Array} grid from tagGrid()
 * @param {number[]} white @param {number[]} black
 */
export function drawTag(canvas, centre, normal, up, cell, grid, white, black) {
  // Seen from the front, right = up x normal (up +Z, normal +X toward the viewer: right is +Y).
  const right = cross(up, normal), half = GRID / 2 * cell;
  const corner = (r, t) => /** @type {V3} */ (centre.map((c, i) => c + half * (r * right[i] + t * up[i])));
  const {data, depth, k} = canvas, d = dot(normal, centre);
  const paint = (i, u, v) => {
    let sum = 0;
    for (let ty = 0; ty < TAPS; ty++) {
      const vs = v + ((ty + 0.5) / TAPS - 0.5) / k.fy;
      for (let tx = 0; tx < TAPS; tx++) {
        const us = u + ((tx + 0.5) / TAPS - 0.5) / k.fx;
        const z = d / (normal[0] * us + normal[1] * vs + normal[2]);
        const p = minus([us * z, vs * z, z], centre);
        const col = Math.floor(dot(p, right) / cell + GRID / 2), row = Math.floor(GRID / 2 - dot(p, up) / cell);
        // Just outside the sticker counts as its white edge.
        sum += col < 0 || row < 0 || col >= GRID || row >= GRID ? 1 : grid[row * GRID + col];
      }
    }
    const w = sum / (TAPS * TAPS), o = i * 4;
    for (let c = 0; c < 3; c++) data[o + c] = black[c] + w * (white[c] - black[c]);
  };
  scan(canvas, [corner(-1, 1), corner(1, 1), corner(1, -1), corner(-1, -1)], normal, (first, last, u, v, inverse, step) => {
    for (let i = first; i <= last; i++) {
      const w = inverse + (i - first) * step;
      if (w <= depth[i]) continue;
      depth[i] = w;
      paint(i, u + (i - first) / k.fx, v);
    }
  });
}

/** Image-axis bounds of a sphere: slopes of its tangent rays. @returns {[number,number]} */
function slopes(offset, z, radius) {
  const reach = Math.hypot(offset, z);
  if (reach <= radius) return [-Infinity, Infinity];
  const middle = Math.atan2(offset, z), spread = Math.asin(radius / reach);
  const edge = (a) => a <= -Math.PI / 2 ? -Infinity : a >= Math.PI / 2 ? Infinity : Math.tan(a);
  return [edge(middle - spread), edge(middle + spread)];
}

/**
 * A ball, solved per pixel. @param {Canvas} canvas @param {V3} c centre in the camera frame
 * @param {number} radius @param {number[]} rgb @param {(nx:number,ny:number,nz:number)=>number} light brightness for a camera-frame normal
 */
export function drawBall(canvas, c, radius, rgb, light, lamp=null) {
  if (c[2] + radius <= NEAR) return;
  const {width, height, data, depth, k} = canvas;
  const [u0, u1] = slopes(c[0], c[2], radius), [v0, v1] = slopes(c[1], c[2], radius);
  const xStart = Math.max(0, Math.floor(k.cx + k.fx * u0)), xEnd = Math.min(width - 1, Math.ceil(k.cx + k.fx * u1));
  const yStart = Math.max(0, Math.floor(k.cy + k.fy * v0)), yEnd = Math.min(height - 1, Math.ceil(k.cy + k.fy * v1));
  const rest = dot(c, c) - radius * radius;
  for (let y = yStart; y <= yEnd; y++) {
    const v = (y + 0.5 - k.cy) / k.fy;
    for (let x = xStart; x <= xEnd; x++) {
      const u = (x + 0.5 - k.cx) / k.fx;
      const a = u * u + v * v + 1, b = u * c[0] + v * c[1] + c[2], disc = b * b - a * rest;
      if (disc < 0) continue;
      const z = (b - Math.sqrt(disc)) / a;
      if (z < NEAR) continue;
      const i = y * width + x;
      if (1 / z <= depth[i]) continue;
      depth[i] = 1 / z;
      const nx=(u*z-c[0])/radius, ny=(v*z-c[1])/radius, nz=(z-c[2])/radius;
      const s=light(nx,ny,nz), o=i*4;
      if (lamp) {
        const power=lamp.power(nx,ny,nz);
        for(let j=0;j<3;j++) data[o+j]=rgb[j]*Math.sqrt(s*s+power*lamp.rgb[j]);
      } else {
        data[o] = rgb[0] * s;
        data[o + 1] = rgb[1] * s;
        data[o + 2] = rgb[2] * s;
      }
    }
  }
}
