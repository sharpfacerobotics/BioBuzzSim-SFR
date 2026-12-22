// The two HIVEs as physics: each a passive, bistable arm with a CELL at each end, hinged on the
// shared frame (the frame itself is built with the field). Shapes come from shapes.mjs. The centre of mass sits a little above the pivot on the
// stops' bisector, so the HIVE is an inverted pendulum held on whichever stop it leans toward.
// Compliant stop pads (tuning) and the centre of mass are tuned to the field guide 12.3
// calibration; see test/hive.test.mjs.

import {FRICTION, GROUP_HIVE, HIVE, BOUNCE} from './constants.mjs';
import {IDENTITY, quatConj, rotate, sub} from './geometry.mjs';
import {cellFrames, HINGE_AXIS, hingeRotation, hiveCellLocalBoxes, hivePivot, insideCellLocal, tagPoses} from './shapes.mjs';

/**
 * @typedef {object} Hive
 * @property {'red'|'blue'} alliance
 * @property {any} body
 * @property {number} alt alternate stop angle
 * @property {ReturnType<typeof cellFrames>} cells
 * @property {'rest'|'tipped'} state
 * @property {number} tips
 */

/**
 * Build one HIVE (rotating arm with its CELLs, revolute joint with limits).
 * @param {import('./field.mjs').Ctx} ctx @param {'red'|'blue'} alliance @returns {Hive}
 */
export function buildHive(ctx, alliance) {
  const {R, world} = ctx;
  const pivot = hivePivot(alliance);
  const alt = HIVE.alternate[alliance];
  const com = rotate(hingeRotation(-alt / 2), {x: 0, y: 0, z: HIVE.comRadius});
  const I = HIVE.inertia;
  const body = world.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(pivot.x, pivot.y, pivot.z)
    .setAdditionalMassProperties(HIVE.mass, com, {x: I, y: I, z: I}, IDENTITY)
    .setAngularDamping(HIVE.angularDamping).setCcdEnabled(true));
  for (const b of hiveCellLocalBoxes(alliance)) {
    world.createCollider(R.ColliderDesc.cuboid(b.half.x, b.half.y, b.half.z).setTranslation(b.center.x, b.center.y, b.center.z)
      .setRotation(b.quat).setDensity(0).setFriction(FRICTION).setRestitution(BOUNCE.hive)
      .setRestitutionCombineRule(R.CoefficientCombineRule.Min).setCollisionGroups(GROUP_HIVE), body);
  }
  const anchor = world.createRigidBody(R.RigidBodyDesc.fixed().setTranslation(pivot.x, pivot.y, pivot.z));
  const joint = world.createImpulseJoint(R.JointData.revolute({x: 0, y: 0, z: 0}, {x: 0, y: 0, z: 0}, HINGE_AXIS),
    anchor, body, true);
  joint.setLimits(Math.min(0, alt) - HIVE.stops.travel, Math.max(0, alt) + HIVE.stops.travel);
  joint.setContactsEnabled(false);
  return {alliance, body, alt, cells: cellFrames(alliance), state: 'rest', tips: 0};
}

/** Joint angle about the hinge axis, radians. @param {Hive} hive */
export function hiveAngle(hive) {
  const q = hive.body.rotation(), a = HINGE_AXIS;
  return 2 * Math.atan2(q.x * a.x + q.y * a.y + q.z * a.z, q.w);
}

/**
 * Compliant stop pads: compression-only spring-damper past each stop's contact angle (tuning).
 * Call once per substep before world.step(). @param {Hive} hive @param {number} h substep seconds
 */
export function applyStopPads(hive, h) {
  const body = hive.body, a = HINGE_AXIS;
  if (body.isSleeping()) return;
  const {travel, stiffness, damping, maxTorque} = HIVE.stops;
  const [lo, hi] = hive.alt > 0 ? [0, hive.alt] : [hive.alt, 0];
  const angle = hiveAngle(hive);
  const w = body.angvel();
  const omega = w.x * a.x + w.y * a.y + w.z * a.z;
  let torque = 0;
  if (angle < lo) torque = stiffness * Math.min(travel, lo - angle) - damping * Math.min(0, omega);
  else if (angle > hi) torque = -stiffness * Math.min(travel, angle - hi) - damping * Math.max(0, omega);
  torque = Math.max(-maxTorque, Math.min(maxTorque, torque));
  if (Math.abs(torque) > 1e-9) body.applyTorqueImpulse({x: a.x * torque * h, y: a.y * torque * h, z: a.z * torque * h}, false);
}

/** Update rest/tipped state and the tip count (one tip per crossing of the halfway angle). @param {Hive} hive */
export function updateHiveState(hive) {
  const state = Math.abs(hiveAngle(hive)) > Math.abs(hive.alt) / 2 ? 'tipped' : 'rest';
  if (state !== hive.state) hive.tips += 1;
  hive.state = state;
}

/** The CELL that is currently upward. @param {Hive} hive */
export function upwardCell(hive) {
  return hive.state === 'rest' ? hive.cells.A : hive.cells.B;
}

/** Is a world point inside a CELL (behind the open end, under the roof)? @param {Hive} hive @param {any} cell @param {any} p */
export function insideCell(hive, cell, p) {
  const local = rotate(quatConj(hive.body.rotation()), sub(p, hive.body.translation()));
  return insideCellLocal(rotate(quatConj(cell.rot), sub(local, cell.origin)));
}

/** Live tag poses of one HIVE. @param {Hive} hive */
export function hiveTags(hive) {
  return tagPoses(hive.alliance, hiveAngle(hive));
}
