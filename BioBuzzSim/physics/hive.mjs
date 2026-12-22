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
 * @property {any} joint
 * @property {any} anchor       kinematic hinge bearing, moved by the frame's sway
 * @property {number|null} stickAt  joint angle where this tip will bind, null = it will not
 * @property {boolean} armed    waiting for the next tip to start
 * @property {boolean} stuck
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
  const anchor = world.createRigidBody(R.RigidBodyDesc.kinematicPositionBased().setTranslation(pivot.x, pivot.y, pivot.z));
  const joint = world.createImpulseJoint(R.JointData.revolute({x: 0, y: 0, z: 0}, {x: 0, y: 0, z: 0}, HINGE_AXIS),
    anchor, body, true);
  joint.setContactsEnabled(false);
  const hive = {alliance, body, alt, cells: cellFrames(alliance), state: 'rest', tips: 0,
    joint, anchor, pivot, stickAt: null, armed: true, stuck: false};
  freeLimits(hive);
  return hive;
}

function freeLimits(hive) {
  hive.joint.setLimits(Math.min(0, hive.alt) - HIVE.stops.travel, Math.max(0, hive.alt) + HIVE.stops.travel);
}

/** Small seeded generator (mulberry32), so a run with the same seed binds on the same tips. @param {number} seed */
export function seededRandom(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), a | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * Rock the shared frame: a damped spring pushed by the robot's force on it. Both hinges ride on it, so the
 * arms and their loads feel a hit through the solver. Call before world.step().
 * @param {any} ctx @param {number} force N along X during the last substep @param {number} h
 */
export function swayFrame(ctx, force, h) {
  const s = ctx.sway, {mass, lever, hertz, damping, max} = HIVE.sway, w = 2 * Math.PI * hertz;
  if (force === 0 && s.x === 0 && s.v === 0) return;
  s.v += h * (force * lever / mass - w * w * s.x - 2 * damping * w * s.v);
  s.x = Math.max(-max, Math.min(max, s.x + h * s.v));
  if (force === 0 && Math.abs(s.x) < 1e-5 && Math.abs(s.v) < 1e-4) s.x = s.v = 0;
  for (const hive of ctx.hives) {
    hive.body.wakeUp();
    hive.anchor.setNextKinematicTranslation({x: hive.pivot.x + s.x, y: hive.pivot.y, z: hive.pivot.z});
  }
}

/** Hardest single push (N s) any piece gave this arm in the last substep. */
function pieceImpulse(ctx, hive) {
  let most = 0;
  for (let i = 0; i < hive.body.numColliders(); i++) {
    const collider = hive.body.collider(i);
    ctx.world.contactPairsWith(collider, (other) => {
      ctx.world.contactPair(collider, other, (manifold) => {
        for (let k = 0; k < manifold.numContacts(); k++) most = Math.max(most, manifold.contactImpulse(k));
      });
    });
  }
  return most;
}

/** Occasionally bind the hinge partway through a tip, and free it on a jolt. Call after world.step(). @param {any} ctx @param {Hive} hive */
export function updateStuck(ctx, hive) {
  const {from, to, freeSpeed, freeImpulse} = HIVE.stuck;
  if (hive.stuck) {
    if (Math.abs(ctx.sway.v) < freeSpeed && pieceImpulse(ctx, hive) < freeImpulse) return;
    hive.stuck = false;
    hive.stickAt = null;
    freeLimits(hive);
    hive.body.wakeUp();
    return;
  }
  const chance = ctx.tuning.hiveStuckPercent / 100;
  if (chance === 0) return;
  const travelled = hiveAngle(hive) / hive.alt; // 0 at one stop, 1 at the other
  if (travelled < 0.05 || travelled > 0.95) {
    hive.armed = true;
    hive.stickAt = null;
  } else if (hive.armed && travelled > 0.1 && travelled < 0.9) {
    hive.armed = false;
    const binds = ctx.random() < chance, along = from + (to - from) * ctx.random();
    if (binds) hive.stickAt = travelled < 0.5 ? along : 1 - along;
    hive.fromLow = travelled < 0.5;
  }
  if (hive.stickAt === null || (hive.fromLow ? travelled < hive.stickAt : travelled > hive.stickAt)) return;
  const angle = hiveAngle(hive);
  hive.stuck = true;
  hive.joint.setLimits(angle, angle);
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
  // Dry bearing friction: constant while swinging, never enough in one substep to reverse the arm.
  let torque = -Math.sign(omega) * Math.min(HIVE.hingeFriction, HIVE.inertia * Math.abs(omega) / h);
  if (angle < lo) torque += stiffness * Math.min(travel, lo - angle) - damping * Math.min(0, omega);
  else if (angle > hi) torque += -stiffness * Math.min(travel, angle - hi) - damping * Math.max(0, omega);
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
