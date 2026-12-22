// Camera pose from the four corners of one tag.
//
// Solved in the tag's right-handed frame: x to the viewer's right, y down, z into the tag.
// A flat square seen by one camera can have two poses that fit nearly as well (tilted one way or
// the other), so both are refined and the one with the smaller corner error is kept.

import {cross, dot, unit} from './pinhole.mjs';

/** @typedef {import('./pinhole.mjs').V3} V3 */
/** @typedef {{r:V3[], t:V3}} Pose camera point = r * tag point + t; r is a list of rows */
/** @typedef {{x:number,y:number,z:number,rx:number,ry:number,rz:number}} CameraInTag */

const SQUARE = [[-1, -1], [1, -1], [1, 1], [-1, 1]]; // top-left, top-right, bottom-right, bottom-left
const STEPS = 60; // refinement steps; it stops early once settled, small distant tags take the longest

/** Solve a small linear system by elimination with pivoting. @param {number[][]} m rows with the right side appended */
export function solve(m) {
  const n = m.length, a = m.map((row) => [...row]);
  for (let i = 0; i < n; i++) {
    let best = i;
    for (let r = i + 1; r < n; r++) if (Math.abs(a[r][i]) > Math.abs(a[best][i])) best = r;
    [a[i], a[best]] = [a[best], a[i]];
    if (Math.abs(a[i][i]) < 1e-14) return null;
    for (let r = 0; r < n; r++) {
      if (r === i) continue;
      const f = a[r][i] / a[i][i];
      for (let c = i; c <= n; c++) a[r][c] -= f * a[i][c];
    }
  }
  return a.map((row, i) => row[n] / row[i]);
}

/** Homography from tag plane points to image points, 8 numbers with the ninth fixed at 1. */
export function homography(from, to) {
  return solve(from.flatMap(([x, y], i) => {
    const [u, v] = to[i];
    return [[x, y, 1, 0, 0, 0, -u * x, -u * y, u], [0, 0, 0, x, y, 1, -v * x, -v * y, v]];
  }));
}

const apply = (r, p) => /** @type {V3} */ (r.map((row) => dot(row, p)));
const multiply = (a, b) => a.map((row) => [0, 1, 2].map((c) => row[0] * b[0][c] + row[1] * b[1][c] + row[2] * b[2][c]));

/** Rotation matrix for a rotation vector (axis times angle). @param {number[]} w */
function turn(w) {
  const angle = Math.hypot(w[0], w[1], w[2]);
  if (angle < 1e-15) return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const [x, y, z] = w.map((v) => v / angle), c = Math.cos(angle), s = Math.sin(angle), d = 1 - c;
  return [[c + x * x * d, x * y * d - z * s, x * z * d + y * s], [y * x * d + z * s, c + y * y * d, y * z * d - x * s],
    [z * x * d - y * s, z * y * d + x * s, c + z * z * d]];
}

/** Corner misfit in normalised image units. @param {Pose} pose */
function residuals(pose, model, seen) {
  return model.flatMap((p, i) => {
    const q = apply(pose.r, p);
    const z = q[2] + pose.t[2];
    return [(q[0] + pose.t[0]) / z - seen[i][0], (q[1] + pose.t[1]) / z - seen[i][1]];
  });
}

const squares = (v) => v.reduce((sum, e) => sum + e * e, 0);
const nudge = (pose, d) => ({r: multiply(turn(d.slice(0, 3)), pose.r), t: pose.t.map((v, i) => v + d[i + 3])});

/** Damped least squares on the corner misfit. @param {Pose} start */
function refine(start, model, seen) {
  let pose = start, error = residuals(pose, model, seen), cost = squares(error), damping = 1e-4;
  for (let step = 0; step < STEPS; step++) {
    const h = 1e-6;
    const columns = Array.from({length: 6}, (_, j) => {
      const moved = residuals(nudge(pose, Array.from({length: 6}, (_, i) => i === j ? h : 0)), model, seen);
      return moved.map((e, i) => (e - error[i]) / h);
    });
    const delta = solve(columns.map((a, i) => [
      ...columns.map((b, j) => a.reduce((sum, v, n) => sum + v * b[n], 0) * (i === j ? 1 + damping : 1)),
      -a.reduce((sum, v, n) => sum + v * error[n], 0)]));
    if (!delta) break;
    const next = nudge(pose, delta), nextError = residuals(next, model, seen), nextCost = squares(nextError);
    if (next.t[2] > 0 && nextCost < cost) {
      const gain = cost - nextCost;
      [pose, error, cost, damping] = [next, nextError, nextCost, damping / 10];
      if (gain < 1e-18) break;
    } else damping *= 10;
  }
  return {pose, cost};
}

/** First guess straight from the homography. @returns {Pose|null} */
function firstGuess(model, seen) {
  const h = homography(model, seen);
  if (!h) return null;
  const a = [h[0], h[3], h[6]], b = [h[1], h[4], h[7]];
  const scale = 2 / (Math.hypot(...a) + Math.hypot(...b));
  const x = unit(a), z = unit(cross(x, b)), y = cross(z, x);
  return {r: [0, 1, 2].map((i) => /** @type {V3} */ ([x[i], y[i], z[i]])), t: [h[2] * scale, h[5] * scale, scale]};
}

/** The same tag tilted the other way about the line of sight. @param {Pose} pose @returns {Pose} */
function mirrorTilt(pose) {
  const sight = unit(pose.t), normal = /** @type {V3} */ (pose.r.map((row) => row[2]));
  const axis = cross(normal, sight), s = Math.hypot(...axis);
  if (s < 1e-9) return pose;
  const angle = 2 * Math.atan2(s, dot(normal, sight));
  return {r: multiply(turn(axis.map((v) => v / s * angle)), pose.r), t: pose.t};
}

/**
 * Camera position and rotation in the tag's frame.
 * x, y, z in metres on Limelight's documented target axes: right, down, OUT of the printed face
 * (https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems).
 * rx, ry, rz in radians: Rz(rz) Ry(ry) Rx(rx) turns a camera-axes vector (right, down, forward)
 * into (right, down, into the tag); all zero when the camera looks squarely at an upright tag.
 * @param {number[][]} corners pixels, tag order from the top left clockwise
 * @param {number} size black border edge to edge, metres @param {import('./pinhole.mjs').Intrinsics} k
 * @returns {CameraInTag|null}
 */
export function cameraInTag(corners, size, k) {
  const model = SQUARE.map(([x, y]) => [x * size / 2, y * size / 2, 0]);
  const seen = corners.map(([px, py]) => [(px - k.cx) / k.fx, (py - k.cy) / k.fy]);
  const guess = firstGuess(model, seen);
  if (!guess) return null;
  const first = refine(guess, model, seen), second = refine(mirrorTilt(first.pose), model, seen);
  const {r, t} = (second.cost < first.cost ? second : first).pose;
  const back = [0, 1, 2].map((c) => /** @type {V3} */ ([r[0][c], r[1][c], r[2][c]])); // camera axes -> tag axes
  const at = apply(back, t).map((v) => -v);
  return {
    x: at[0], y: at[1], z: -at[2],
    rx: Math.atan2(back[2][1], back[2][2]),
    ry: Math.asin(Math.max(-1, Math.min(1, -back[2][0]))),
    rz: Math.atan2(back[1][0], back[0][0]),
  };
}
