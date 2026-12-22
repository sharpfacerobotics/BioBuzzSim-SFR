// Pinhole camera: field frame -> camera frame -> pixels. No lens distortion (assumption).
//
// Camera frame: x right, y down, z forward (the usual computer-vision axes).
// Pixels: (0,0) is the image's top-left corner, so the centre of the first pixel is (0.5, 0.5).

/** @typedef {[number,number,number]} V3 */
/** @typedef {{x:number,y:number,z:number,yaw:number,pitch:number,roll:number}} Mount robot-relative, metres and radians */
/** @typedef {{width:number,height:number,fx:number,fy:number,cx:number,cy:number}} Intrinsics */
/** @typedef {{at:V3,right:V3,down:V3,forward:V3}} View camera position and axes in the field frame */

export const RAD = Math.PI / 180;

/** @param {ArrayLike<number>} a @param {ArrayLike<number>} b */
export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
/** @param {ArrayLike<number>} a @param {ArrayLike<number>} b @returns {V3} */
export const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
/** @param {ArrayLike<number>} a @param {ArrayLike<number>} b @returns {V3} */
export const minus = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
/** @param {ArrayLike<number>} a @returns {V3} */
export const unit = (a) => {
  const m = Math.hypot(a[0], a[1], a[2]);
  return [a[0] / m, a[1] / m, a[2] / m];
};

/**
 * @param {number} width @param {number} height @param {number} hfovDeg
 * @param {number} [vfovDeg] left out: square pixels
 * @returns {Intrinsics}
 */
export function intrinsics(width, height, hfovDeg, vfovDeg) {
  const fx = width / 2 / Math.tan(hfovDeg * RAD / 2);
  const fy = vfovDeg === undefined ? fx : height / 2 / Math.tan(vfovDeg * RAD / 2);
  return {width, height, fx, fy, cx: width / 2, cy: height / 2};
}

/**
 * Where a robot-mounted camera is and which way it looks.
 * Mount: +x forward, +y left, +z up; +yaw left, +pitch up, +roll right-handed about the forward axis.
 * @param {{x:number,y:number,heading:number}} robot @param {Mount} mount @returns {View}
 */
export function viewFrom(robot, mount) {
  const c = Math.cos(robot.heading), s = Math.sin(robot.heading);
  const yaw = robot.heading + mount.yaw;
  const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(mount.pitch), sp = Math.sin(mount.pitch);
  const cr = Math.cos(mount.roll), sr = Math.sin(mount.roll);
  const left = [-sy, cy, 0], up = [-sp * cy, -sp * sy, cp];
  return {
    at: [robot.x + mount.x * c - mount.y * s, robot.y + mount.x * s + mount.y * c, mount.z],
    forward: [cp * cy, cp * sy, sp],
    right: /** @type {V3} */ (left.map((l, i) => -(l * cr + up[i] * sr))),
    down: /** @type {V3} */ (left.map((l, i) => l * sr - up[i] * cr)),
  };
}

/** Field point -> camera frame. @param {View} view @param {ArrayLike<number>} p @returns {V3} */
export function toCamera(view, p) {
  const d = minus(p, view.at);
  return [dot(d, view.right), dot(d, view.down), dot(d, view.forward)];
}

/** Field direction -> camera frame. @param {View} view @param {ArrayLike<number>} n @returns {V3} */
export const turnToCamera = (view, n) => [dot(n, view.right), dot(n, view.down), dot(n, view.forward)];
