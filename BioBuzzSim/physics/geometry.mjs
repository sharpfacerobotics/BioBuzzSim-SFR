// Small vector and quaternion helpers. Plain objects {x,y,z} and {x,y,z,w}.

/** @typedef {{x:number,y:number,z:number}} Vec3 */
/** @typedef {{x:number,y:number,z:number,w:number}} Quat */

/** @param {Vec3} axis unit axis @param {number} angle radians @returns {Quat} */
export function quatAxisAngle(axis, angle) {
  const s = Math.sin(angle / 2);
  return {x: axis.x * s, y: axis.y * s, z: axis.z * s, w: Math.cos(angle / 2)};
}

/** Hamilton product a*b. @param {Quat} a @param {Quat} b @returns {Quat} */
export function quatMul(a, b) {
  return {
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
  };
}

/** @param {Quat} q @returns {Quat} */
export function quatConj(q) {
  return {x: -q.x, y: -q.y, z: -q.z, w: q.w};
}

/** Rotate v by unit quaternion q. @param {Quat} q @param {Vec3} v @returns {Vec3} */
export function rotate(q, v) {
  const tx = 2 * (q.y * v.z - q.z * v.y);
  const ty = 2 * (q.z * v.x - q.x * v.z);
  const tz = 2 * (q.x * v.y - q.y * v.x);
  return {
    x: v.x + q.w * tx + (q.y * tz - q.z * ty),
    y: v.y + q.w * ty + (q.z * tx - q.x * tz),
    z: v.z + q.w * tz + (q.x * ty - q.y * tx),
  };
}

/** @param {Vec3} a @param {Vec3} b @returns {Vec3} */
export const add = (a, b) => ({x: a.x + b.x, y: a.y + b.y, z: a.z + b.z});
/** @param {Vec3} a @param {Vec3} b @returns {Vec3} */
export const sub = (a, b) => ({x: a.x - b.x, y: a.y - b.y, z: a.z - b.z});

export const IDENTITY = Object.freeze({x: 0, y: 0, z: 0, w: 1});
export const Z_AXIS = Object.freeze({x: 0, y: 0, z: 1});

/** Heading about +Z of a rotation, radians in (-pi, pi]. @param {Quat} q */
export function yawOf(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

/** Wrap an angle to (-pi, pi]. @param {number} a */
export function wrap(a) {
  let r = a % (2 * Math.PI);
  if (r > Math.PI) r -= 2 * Math.PI;
  if (r <= -Math.PI) r += 2 * Math.PI;
  return r;
}

/** Round for the wire so replies stay small. 0.1 mm / 0.1 mrad. @param {number} v */
export function r4(v) {
  return Math.round(v * 1e4) / 1e4;
}
