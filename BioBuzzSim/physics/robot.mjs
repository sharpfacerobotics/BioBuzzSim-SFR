// The robot: a box that follows the commanded field velocity through a traction-limited drive,
// is stopped by fixed structures and pushes game pieces.

import {BOUNCE, CONTACT_SLOP, FIELD_HALF, GRAVITY, GRIP, GROUP_ROBOT, GROUP_ROBOT_SKIN, ROBOT_CLEARANCE} from './constants.mjs';
import {quatAxisAngle, r4, wrap, yawOf, Z_AXIS} from './geometry.mjs';

const BUMPER_FRICTION = 0.2; // assumption: plastic/aluminium chassis sliding on a wall or piece

/**
 * @typedef {object} RobotConfig
 * @property {number} length @property {number} width @property {number} height @property {number} mass
 * @property {number} x @property {number} y @property {number} heading
 */

/**
 * @typedef {object} Robot
 * @property {RobotConfig} config
 * @property {any} body
 * @property {any} collider   the box that structures touch, carries the mass
 * @property {number} maxForce   N, static grip limit
 * @property {number} maxTorque  N m
 * @property {number} yawInertia kg m^2
 * @property {boolean} slipping  wheels have broken loose, kinetic grip only
 * @property {boolean} contact   touched a structure during the last step
 * @property {number} push       mean structure contact force during the last step, N
 */

/**
 * @param {import('./field.mjs').Ctx} ctx
 * @param {RobotConfig} config
 * @returns {Robot}
 */
export function buildRobot(ctx, config) {
  const {R, world} = ctx;
  const {length, width, height, mass} = config;
  const z = ROBOT_CLEARANCE + height / 2;
  const body = world.createRigidBody(R.RigidBodyDesc.dynamic().setTranslation(config.x, config.y, z)
    .setRotation(quatAxisAngle(Z_AXIS, config.heading)).enabledTranslations(true, true, false)
    .enabledRotations(false, false, true).setGravityScale(0).setCanSleep(false));
  const collider = world.createCollider(R.ColliderDesc.cuboid(length / 2, width / 2, height / 2)
    .setMass(mass).setFriction(BUMPER_FRICTION).setRestitution(BOUNCE.recoil).setRestitutionCombineRule(R.CoefficientCombineRule.Min).setCollisionGroups(GROUP_ROBOT), body);
  world.createCollider(R.ColliderDesc.cuboid(length / 2, width / 2, height / 2).setDensity(0).setFriction(BUMPER_FRICTION)
    .setRestitution(BOUNCE.robot).setRestitutionCombineRule(R.CoefficientCombineRule.Min).setCollisionGroups(GROUP_ROBOT_SKIN), body);
  const maxForce = GRIP.static * mass * -GRAVITY;
  return {
    config, body, collider, maxForce,
    // Four corner wheels each give a quarter of the force at the half diagonal (assumption).
    maxTorque: maxForce * Math.hypot(length, width) / 2,
    yawInertia: mass * (length * length + width * width) / 12,
    slipping: false, contact: false, push: 0,
  };
}

const PLACE_PASSES = 12; // assumption: enough to settle a box wedged into a corner or a FLOWER
const PLACE_GAP = 0.001; // assumption: leave 1 mm between the moved box and a structure

/**
 * Teleport the robot box (protocol "place"), zero its velocity, and if the spot overlaps a fixed
 * structure push it out horizontally to the nearest free spot. Pieces and HIVEs are left alone.
 * @param {import('./field.mjs').Ctx} ctx @param {Robot} robot @param {{x:number,y:number,heading:number}} at
 * @returns {{x:number,y:number}} where the box ended up
 */
export function placeRobot(ctx, robot, at) {
  const {R, world} = ctx, {length, width, height} = robot.config;
  const z = ROBOT_CLEARANCE + height / 2;
  const rot = quatAxisAngle(Z_AXIS, at.heading);
  const shape = new R.Cuboid(length / 2, width / 2, height / 2);
  const pos = {x: at.x, y: at.y, z};
  const others = [...ctx.structures].map((handle) => world.getCollider(handle));
  // The perimeter wall is thin, so first keep the whole box inside the field; then clear other structures.
  const c = Math.abs(Math.cos(at.heading)), s = Math.abs(Math.sin(at.heading));
  const ex = FIELD_HALF - (length / 2) * c - (width / 2) * s - PLACE_GAP;
  const ey = FIELD_HALF - (length / 2) * s - (width / 2) * c - PLACE_GAP;
  for (let pass = 0; pass < PLACE_PASSES; pass++) {
    const cx = Math.max(-ex, Math.min(ex, pos.x)), cy = Math.max(-ey, Math.min(ey, pos.y));
    let moved = cx !== pos.x || cy !== pos.y;
    pos.x = cx;
    pos.y = cy;
    for (const other of others) {
      const hit = other.contactShape(shape, pos, rot, 0);
      if (!hit || hit.distance >= 0) continue;
      // normal1 points out of the structure; move along its horizontal part by the penetration depth.
      const nx = hit.normal1.x, ny = hit.normal1.y, nh = Math.hypot(nx, ny);
      if (nh < 1e-6) continue;
      const depth = (-hit.distance + PLACE_GAP) / nh;
      pos.x += (nx / nh) * depth;
      pos.y += (ny / nh) * depth;
      moved = true;
    }
    if (!moved) break;
  }
  robot.body.setTranslation(pos, true);
  robot.body.setRotation(rot, true);
  robot.body.setLinvel({x: 0, y: 0, z: 0}, true);
  robot.body.setAngvel({x: 0, y: 0, z: 0}, true);
  robot.slipping = false;
  return {x: pos.x, y: pos.y};
}

const clip = (value, limit) => Math.max(-limit, Math.min(limit, value));

/**
 * Drive impulse for one substep: close the gap to the commanded velocity, limited by the wheels' grip.
 * @param {Robot} robot @param {{vx:number,vy:number,omega:number}} drive @param {number} h
 */
export function applyDrive(robot, drive, h) {
  const {body, config, maxForce, maxTorque, yawInertia} = robot;
  const v = body.linvel();
  let jx = config.mass * (drive.vx - v.x), jy = config.mass * (drive.vy - v.y);
  const j = Math.hypot(jx, jy), kinetic = GRIP.kinetic / GRIP.static;
  // Static grip holds up to its limit. Once broken, the wheels slide until less than the kinetic grip is asked for.
  robot.slipping = j > maxForce * h * (robot.slipping ? kinetic : 1);
  const limit = maxForce * h * (robot.slipping ? kinetic : 1);
  if (j > limit) { jx *= limit / j; jy *= limit / j; }
  body.applyImpulse({x: jx, y: jy, z: 0}, true);
  const jw = clip(yawInertia * (drive.omega - body.angvel().z), maxTorque * h);
  body.applyTorqueImpulse({x: 0, y: 0, z: jw}, true);
}

/**
 * After a substep: did the box touch a fixed structure, how hard (N) is it pressed, and how hard does
 * it push the HIVE frame along X, the direction its arms swing? The push on the frame is the momentum the robot
 * lost: the engine's own contact impulses spike when a hit spreads over several bars.
 * @param {import('./field.mjs').Ctx} ctx @param {Robot} robot @param {number} h
 * @param {number} vxBefore field X velocity just before the substep
 * @returns {{contact:boolean, force:number, frameX:number}}
 */
export function measureContact(ctx, robot, h, vxBefore) {
  let contact = false, impulse = 0, onFrame = false;
  ctx.world.contactPairsWith(robot.collider, (other) => {
    if (!ctx.structures.has(other.handle)) return;
    ctx.world.contactPair(robot.collider, other, (manifold) => {
      for (let i = 0; i < manifold.numContacts(); i++) {
        if (manifold.contactDist(i) <= CONTACT_SLOP) contact = true;
        if (manifold.contactImpulse(i) > 0 && ctx.frame.has(other.handle)) onFrame = true;
        impulse += manifold.contactImpulse(i);
      }
    });
  });
  return {contact, force: impulse / h, frameX: onFrame ? robot.config.mass * (vxBefore - robot.body.linvel().x) / h : 0};
}

/** Reply fields. @param {Robot} robot */
export function robotState(robot) {
  const t = robot.body.translation(), v = robot.body.linvel();
  return {
    x: r4(t.x), y: r4(t.y), heading: r4(wrap(yawOf(robot.body.rotation()))),
    vx: r4(v.x), vy: r4(v.y), omega: r4(robot.body.angvel().z),
    contact: robot.contact, pushNewtons: Math.round(robot.push * 10) / 10, slipping: robot.slipping,
  };
}
