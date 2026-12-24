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
 * @property {boolean[]} wheelSlip  per-wheel static or sliding grip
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
    .setMass(mass).setFriction(BUMPER_FRICTION).setRestitution(ctx.tuning.chassisRestitution).setRestitutionCombineRule(R.CoefficientCombineRule.Min).setCollisionGroups(GROUP_ROBOT), body);
  world.createCollider(R.ColliderDesc.cuboid(length / 2, width / 2, height / 2).setDensity(0).setFriction(BUMPER_FRICTION)
    .setRestitution(BOUNCE.robot).setRestitutionCombineRule(R.CoefficientCombineRule.Min).setCollisionGroups(GROUP_ROBOT_SKIN), body);
  const maxForce = GRIP.static * mass * -GRAVITY;
  return {
    config, body, collider, maxForce,
    wheelSlip: [false, false, false, false],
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
  robot.wheelSlip.fill(false);
  return {x: pos.x, y: pos.y};
}

/**
 * Split the required planar impulse and yaw moment among four wheel patches.
 * Allocate grip once per wheel so turning consumes some of the same traction
 * as translation. Equal normal loads and isotropic tile friction are estimates.
 * @param {Robot} robot @param {{vx:number,vy:number,omega:number}} drive
 * @param {number} h substep seconds @param {number} remaining time to reach the host command
 */
export function applyDrive(robot, drive, h, remaining = h) {
  const {body, config, maxForce, yawInertia, wheelSlip} = robot;
  const v = body.linvel(), fraction = h / remaining / 4;
  const jx = config.mass * (drive.vx - v.x) * fraction;
  const jy = config.mass * (drive.vy - v.y) * fraction;
  // Wheel centers from the AdvantageScope assembly, scaled with the chassis.
  const halfX = .1278 * config.length / .4064, halfY = .1552 * config.width / .4064;
  const turn = yawInertia * (drive.omega - body.angvel().z) * fraction / (halfX*halfX + halfY*halfY);
  const heading = yawOf(body.rotation()), c = Math.cos(heading), s = Math.sin(heading);
  const grip = maxForce * h / 4, kinetic = grip * GRIP.kinetic / GRIP.static;
  let totalX = 0, totalY = 0, torque = 0;
  for (let i = 0; i < 4; i++) {
    const x = i < 2 ? halfX : -halfX, y = i % 2 ? -halfY : halfY;
    const rx = c*x - s*y, ry = s*x + c*y;
    const fx = jx - turn*ry, fy = jy + turn*rx;
    const demand = Math.hypot(fx, fy);
    wheelSlip[i] = demand > (wheelSlip[i] ? kinetic : grip);
    const scale = wheelSlip[i] ? kinetic / demand : 1;
    totalX += fx*scale;
    totalY += fy*scale;
    torque += (rx*fy - ry*fx)*scale;
  }
  robot.slipping = wheelSlip.some(Boolean);
  body.applyImpulse({x: totalX, y: totalY, z: 0}, true);
  body.applyTorqueImpulse({x: 0, y: 0, z: torque}, true);
}

/**
 * After a substep: did the box touch a fixed structure, how hard (N) is it pressed, and how hard does
 * it push the HIVE frame in the plane of the field? The push on the frame is the momentum the robot
 * lost: the engine's own contact impulses spike when a hit spreads over several bars.
 * @param {import('./field.mjs').Ctx} ctx @param {Robot} robot @param {number} h
 * @param {{x:number,y:number}} before field velocity just before the substep
 * @returns {{contact:boolean, force:number, frameX:number, frameY:number}}
 */
export function measureContact(ctx, robot, h, before) {
  let contact = false, impulse = 0, jx = 0, jy = 0;
  ctx.world.contactPairsWith(robot.collider, (other) => {
    if (!ctx.structures.has(other.handle)) return;
    ctx.world.contactPair(robot.collider, other, (manifold, flipped) => {
      let normalImpulse = 0;
      for (let i = 0; i < manifold.numContacts(); i++) {
        if (manifold.contactDist(i) <= CONTACT_SLOP) contact = true;
        normalImpulse += manifold.contactImpulse(i);
      }
      impulse += normalImpulse;
      if (normalImpulse && ctx.frame.has(other.handle)) {
        const n = manifold.normal(), j = flipped ? -normalImpulse : normalImpulse;
        jx += n.x*j;
        jy += n.y*j;
      }
    });
  });
  // Use only the frame normal, excluding glancing slides and simultaneous
  // impacts elsewhere. Bound it by the measured loss of chassis momentum.
  const after = robot.body.linvel(), j = Math.hypot(jx,jy);
  const lost = j ? robot.config.mass*((before.x-after.x)*jx + (before.y-after.y)*jy)/j : 0;
  const factor = j ? Math.max(0,Math.min(1,lost/j))/h : 0;
  return {contact, force: impulse/h, frameX: factor*jx, frameY: factor*jy};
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
