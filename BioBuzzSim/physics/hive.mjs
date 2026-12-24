// The two HIVEs as physics: each a passive, bistable arm with a CELL at each end, hinged on the
// shared frame (the frame itself is built with the field). Shapes come from shapes.mjs. The centre of mass sits a little above the pivot on the
// stops' bisector, so the HIVE is an inverted pendulum held on whichever stop it leans toward.
// Compliant stop pads (tuning) and the centre of mass are tuned to the field guide 12.3
// calibration; see test/hive.test.mjs.

import {FRICTION, GRAVITY, GROUP_HIVE, HIVE, BOUNCE} from './constants.mjs';
import {IDENTITY, quatConj, quatMul, rotate, sub, yawOf} from './geometry.mjs';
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
 * @property {any} anchor       shared spring-mounted frame
 * @property {boolean} miscalibrated
 * @property {number} releaseTime  remaining free travel time after breakaway
 * @property {number|null} heldAt  physical stop angle, or null during free motion
 * @property {number} quietTime   time nearly motionless away from the two stops
 * @property {number} overloadTime
 * @property {boolean} stuck
 */

/**
 * Build one HIVE (rotating arm with its CELLs, revolute joint with limits).
 * @param {import('./field.mjs').Ctx} ctx @param {'red'|'blue'} alliance @returns {Hive}
 */
export function buildHive(ctx, alliance, miscalibrated = false) {
  const {R, world} = ctx;
  const pivot = hivePivot(alliance);
  const alt = HIVE.alternate[alliance];
  const com = rotate(hingeRotation(-alt / 2), {x: 0, y: 0, z: HIVE.comRadius});
  const I = HIVE.inertia;
  const body = world.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(pivot.x, pivot.y, pivot.z)
    .setAdditionalMassProperties(HIVE.mass, com, {x: I, y: I, z: I}, IDENTITY)
    .setCanSleep(false).setAngularDamping(HIVE.angularDamping).setCcdEnabled(true));
  for (const b of hiveCellLocalBoxes(alliance)) {
    world.createCollider(R.ColliderDesc.cuboid(b.half.x, b.half.y, b.half.z).setTranslation(b.center.x, b.center.y, b.center.z)
      .setRotation(b.quat).setDensity(0).setFriction(FRICTION).setRestitution(BOUNCE.hive)
      .setRestitutionCombineRule(R.CoefficientCombineRule.Min).setCollisionGroups(GROUP_HIVE), body);
  }
  const anchor = ctx.support;
  const joint = world.createImpulseJoint(R.JointData.revolute(pivot, {x: 0, y: 0, z: 0}, HINGE_AXIS),
    anchor, body, true);
  joint.setContactsEnabled(false);
  const hive = {alliance, body, alt, cells: cellFrames(alliance), state: 'rest', tips: 0,
    joint, anchor, pivot, miscalibrated, heldAt: null, releaseTime: 0, quietTime: 0, overloadTime: 0, stuck: false};
  if (miscalibrated) holdStop(hive, 0);
  else freeLimits(hive);
  return hive;
}

function freeLimits(hive) {
  hive.joint.setLimits(Math.min(0, hive.alt) - HIVE.stops.travel, Math.max(0, hive.alt) + HIVE.stops.travel);
}

/** Small seeded generator (mulberry32), so a seed reproduces the field calibration. @param {number} seed */
export function seededRandom(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), a | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Parallel to X, the kick has a sign. A lateral strike shakes the foot
 * and the one-sided stop lets the arm move away from that stop. This is
 * an approximation of flex in the linkage, not a command to complete a tip. */
export function strikeFrame(ctx, along, magnitude, closingSpeed) {
  if (magnitude < 1) return;
  // Select compliance from the approach speed, independent of how many
  // solver steps absorb momentum. Only actual normal impulse transfers.
  const {lever, softSpeed, hardSpeed, flexLever, maxAngularImpulse} = HIVE.impact;
  const u = Math.min(1, Math.max(0, (closingSpeed-softSpeed)/(hardSpeed-softSpeed)));
  const kick = Math.min(maxAngularImpulse, magnitude*(lever + flexLever*u*u*(3-2*u)));
  const q = ctx.support.rotation();
  const hitY = rotate(quatConj(q),ctx.robot.body.translation()).y;
  const axial = along/magnitude;
  for (const hive of ctx.hives) {
    // A shock reaching the opposite bearing is attenuated.
    const transfer = hive.pivot.y*hitY > 0 ? 1 : .55;
    if (hive.heldAt !== null) {
      if (magnitude*transfer < HIVE.breakaway.frameImpulse) continue;
      releaseStop(hive);
    }
    const away = Math.sign(hiveAngle(hive) - hive.alt/2);
    const lateral = (1-Math.abs(axial))*away;
    const y = (axial + lateral)*kick*transfer*ctx.tuning.hiveImpactScale;
    hive.body.applyTorqueImpulse(rotate(q,{x:0,y,z:0}),true);
  }
}

function holdStop(hive, stop) {
  hive.joint.setLimits(stop, stop);
  hive.heldAt = stop;
  hive.overloadTime = 0;
  hive.stuck = false;
}

/** Net gravity moment about the bearing from settled pieces. A ball over the
 * lip or still in flight cannot count as a static load. Include the opposite
 * cell so a counterweight and a second row have their real moment arms. */
function loadTorque(ctx, hive) {
  const pivot = hive.body.translation(), local = quatConj(hive.anchor.rotation());
  let moment = 0;
  for (const piece of ctx.pieces) {
    const p = piece.body.translation();
    if (p.z < .65) continue;
    const lever = rotate(local,sub(p,pivot));
    if (Math.abs(lever.y)>HIVE.cellWidth/2) continue;
    const v = piece.body.linvel();
    if (Math.hypot(v.x,v.y,v.z) > .15) continue;
    if (insideCell(hive, hive.cells.A, p) || insideCell(hive, hive.cells.B, p)) {
      moment += lever.x * piece.body.mass() * -GRAVITY;
    }
  }
  return moment;
}

/** Static breakaway only at the starting stop. A hard frame impact removes
 * the extra resistance. Rapier still decides whether the arm actually tips. */
export function updateStuck(ctx, hive, h) {
  if (!hive.miscalibrated) return;
  if (hive.heldAt === null) {
    // Give a newly unlocked arm time to accelerate away from the stop.
    hive.releaseTime -= h;
    if (hive.releaseTime > 0) return;
    const angle = hiveAngle(hive);
    if (Math.abs(rotate(quatConj(hive.anchor.rotation()),hive.body.angvel()).y) < .08) {
      for (const stop of [0,hive.alt]) {
        if (Math.abs(angle-stop) < .005) holdStop(hive, stop);
      }
    }
    return;
  }
  const nominal = HIVE.mass * -GRAVITY * HIVE.comRadius * Math.sin(HIVE.tilt) + HIVE.hingeFriction;
  const torque = loadTorque(ctx, hive) * (hive.heldAt === 0 ? -Math.sign(hive.alt) : Math.sign(hive.alt));
  hive.stuck = torque >= nominal;
  hive.overloadTime = torque >= nominal + ctx.tuning.hiveExtraTorqueNm ? hive.overloadTime + h : 0;
  if (hive.overloadTime >= HIVE.breakaway.loadSeconds) releaseStop(hive);
}

function releaseStop(hive) {
  hive.heldAt = null;
  hive.releaseTime = .20;
  hive.stuck = false;
  freeLimits(hive);
  hive.body.wakeUp();
}

/** Joint angle about the hinge axis, radians. @param {Hive} hive */
export function hiveAngle(hive) {
  const q = quatMul(quatConj(hive.anchor.rotation()),hive.body.rotation()), a = HINGE_AXIS;
  return 2 * Math.atan2(q.x * a.x + q.y * a.y + q.z * a.z, q.w);
}

/**
 * Compliant stop pads: compression-only spring-damper past each stop's contact angle (tuning).
 * Call once per substep before world.step(). @param {Hive} hive @param {number} h substep seconds
 */
export function applyStopPads(hive, h, ctx) {
  const body = hive.body, a = rotate(hive.anchor.rotation(),HINGE_AXIS);
  if (body.isSleeping() || hive.heldAt !== null) return;
  const {travel, stiffness, damping, maxTorque} = HIVE.stops;
  const [lo, hi] = hive.alt > 0 ? [0, hive.alt] : [hive.alt, 0];
  const angle = hiveAngle(hive);
  const w = body.angvel();
  const omega = w.x * a.x + w.y * a.y + w.z * a.z;
  // A turning point is normal. A stationary arm between the stops is not.
  // Suppress dry friction there at very low speeds. Resolve a sustained
  // balance using the signed gravity moment of the arm and both loads.
  const between = angle > lo+.005 && angle < hi-.005;
  hive.quietTime = between && Math.abs(omega)<.035 ? hive.quietTime+h : 0;
  const friction = HIVE.hingeFriction * (between ? Math.min(1,Math.abs(omega)/.06) : 1);
  // Dry bearing friction: constant while swinging, never enough in one substep to reverse the arm.
  let torque = -Math.sign(omega) * Math.min(friction, HIVE.inertia * Math.abs(omega) / h);
  if (hive.quietTime > .18) {
    const phase = angle - hive.alt/2;
    const moment = HIVE.mass * -GRAVITY * HIVE.comRadius * Math.sin(phase) - loadTorque(ctx,hive);
    // A perfectly level empty arm returns toward its last stop on a tie.
    const back = hive.state === 'rest' ? -Math.sign(hive.alt) : Math.sign(hive.alt);
    const direction = Math.abs(moment) > 1e-5 ? Math.sign(moment) : back;
    torque += direction * .075;
  }
  if (angle < lo) torque += stiffness * Math.min(travel, lo - angle) - damping * Math.min(0, omega);
  else if (angle > hi) torque += -stiffness * Math.min(travel, angle - hi) - damping * Math.max(0, omega);
  torque = Math.max(-maxTorque, Math.min(maxTorque, torque));
  if (Math.abs(torque) > 1e-9) body.applyTorqueImpulse({x: a.x * torque * h, y: a.y * torque * h, z: a.z * torque * h}, false);
}

/** Only credit an arrival at the other stop. Mid-swing rocking is not a completed tip. */
export function updateHiveState(hive) {
  const progress = hiveAngle(hive) / hive.alt;
  if (hive.state === 'rest' ? progress < .99 : progress > .01) return;
  hive.state = hive.state === 'rest' ? 'tipped' : 'rest';
  hive.tips++;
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
  return tagPoses(hive.alliance, hiveAngle(hive), yawOf(hive.anchor.rotation()));
}
