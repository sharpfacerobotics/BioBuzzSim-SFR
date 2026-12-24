// One simulated field: Rapier world, structures, HIVEs, pieces and the robot.
// Deterministic: seeded randomness only, no wall clock; a fresh world is built on every init/reset.

import RAPIER from '@dimforge/rapier3d-compat';
import {GRAVITY, MAX_SUBSTEP, PROTOCOL, TUNING_DEFAULTS} from './constants.mjs';
import {springWalls, wallState} from './walls.mjs';
import {buildField, flowerState, resolveFlowerContacts, springMounts, updateFlowers} from './field.mjs';
import {applyStopPads, buildHive, hiveAngle, hiveTags, seededRandom, strikeFrame, updateHiveState, updateStuck} from './hive.mjs';
import {cullLost, listPieces, spawnFieldPieces} from './pieces.mjs';
import {applyDrive, buildRobot, measureContact, placeRobot, robotState} from './robot.mjs';
import {runIntake} from './intake.mjs';
import {applyPieceMotion, scatterLandings, settleReleased, spawnReleases} from './launch.mjs';
import {scoreSummary} from './scoring.mjs';
import {r4, yawOf} from './geometry.mjs';

let ready = null;
const DEPRECATION = 'using deprecated parameters for the initialization function';

/** rapier3d-compat 0.19.3's own init() hands its embedded WASM bytes to the loader in the old form,
 * so the loader warns once on every start. init() takes no arguments to change that, so swallow exactly
 * that one warning, only while init runs; every other warning still reaches stderr. */
async function initQuietly() {
  const warn = console.warn;
  console.warn = (...args) => { if (!String(args[0]).startsWith(DEPRECATION)) warn(...args); };
  try {
    await RAPIER.init();
  } finally {
    console.warn = warn;
  }
  return RAPIER;
}
/** Load Rapier's WASM once. Its init may log to the console, so callers keep stdout clean (bridge.mjs). */
export function loadRapier() {
  ready ??= initQuietly();
  return ready;
}

/**
 * @typedef {object} StepInput
 * @property {number} dt
 * @property {boolean} [rotations]
 * @property {{vx:number,vy:number,omega:number}} drive
 * @property {{power:number,room:number,gripSeconds?:number,ramp?:boolean,mouth:import('./intake.mjs').Mouth}} intake
 * @property {import('./launch.mjs').Release[]} launches
 * @property {import('./launch.mjs').Release[]} ejects
 * @property {{x:number,y:number,heading:number}|null} place
 */

export class Simulation {
  /** @param {any} R loaded RAPIER module */
  constructor(R) {
    this.R = R;
    /** @type {any} */ this.ctx = null;
    this.t = 0;
  }

  /**
   * Build a fresh world.
   * @param {import('./robot.mjs').RobotConfig} robot @param {'field'|'none'} pieces
   * @param {number} [preload] POLLEN on the robot at the start, left out of the sideline rack on its side
   * @param {Partial<typeof TUNING_DEFAULTS>} [tuning]
   */
  init(robot, pieces, preload = 0, tuning = {}) {
    if (this.ctx) this.ctx.world.free();
    const world = new this.R.World({x: 0, y: 0, z: GRAVITY});
    world.timestep = MAX_SUBSTEP;
    world.maxCcdSubsteps = 4; // resolve a rim hit and a second impact within the same substep
    const settings = {...TUNING_DEFAULTS, ...tuning};
    const ctx = {R: this.R, world, structures: new Set(), frame: new Set(), pieces: [], hives: [], robot: null,
      tuning: settings, random: seededRandom(settings.seed), walls: [],
      landings: [], normalIterations: world.numInternalPgsIterations, scatterRandom: seededRandom(settings.seed ^ 0x6c616e64)};
    this.frameImpulse = 0;
    buildField(ctx);
    // One calibration per hinge for the match. Draw blue first to preserve seed 7.
    const chance = settings.hiveStuckPercent / 100;
    const blue = ctx.random() < chance, red = ctx.random() < chance;
    ctx.hives = [buildHive(ctx, 'red', red), buildHive(ctx, 'blue', blue)];
    if (pieces === 'field') spawnFieldPieces(ctx, preload, robot.y);
    ctx.robot = buildRobot(ctx, robot);
    this.ctx = ctx;
    this.t = 0;
    return {ok: true, protocol: PROTOCOL, tags: this.tags()};
  }

  /** Live tag poses of both HIVEs, ids 30..45, rounded for the wire. */
  tags() {
    const all = this.ctx.hives.flatMap(hiveTags).sort((a, b) => a.id - b.id);
    return all.map((t) => ({id: t.id, c: t.c.map(r4), n: t.n.map(r4), u: t.u.map(r4), size: t.size}));
  }

  /** Advance dt seconds in equal substeps of at most MAX_SUBSTEP. @param {StepInput} input */
  step(input) {
    const ctx = this.ctx;
    if (!ctx) throw new Error('step before init');
    const {world, robot} = ctx;
    if (input.place) placeRobot(ctx, robot, input.place);
    spawnReleases(ctx, input.launches);
    spawnReleases(ctx, input.ejects);
    const n = Math.max(1, Math.ceil(input.dt / MAX_SUBSTEP - 1e-9));
    const h = input.dt / n;
    world.timestep = h;
    const captured = [];
    ctx.intakeContacts = 0;
    ctx.intakePair = false;
    let contact = false, force = 0;
    this.frameImpulse = 0;
    for (let i = 0; i < n; i++) {
      applyDrive(robot, input.drive, h, (n-i)*h);
      resolveFlowerContacts(ctx);
      springWalls(ctx, h);
      springMounts(ctx,h);
      for (const hive of ctx.hives) applyStopPads(hive, h, ctx);
      applyPieceMotion(ctx,h);
      const velocity = robot.body.linvel();
      world.step();
      scatterLandings(ctx);
      const touch = measureContact(ctx, robot, h, velocity);
      contact ||= touch.contact;
      force += touch.force;
      // Subtract the maximum drive impulse during this contact. The
      // remainder comes from momentum lost in the collision itself.
      const forceNorm = Math.hypot(touch.frameX,touch.frameY);
      const hit = Math.max(0,forceNorm-robot.maxForce)*h;
      if (hit > 0) {
        const yaw = yawOf(ctx.support.rotation());
        const along = touch.frameX*Math.cos(yaw)+touch.frameY*Math.sin(yaw);
        const closing = (velocity.x*touch.frameX+velocity.y*touch.frameY)/forceNorm;
        strikeFrame(ctx,hit*along/forceNorm,hit,closing);
        this.frameImpulse += hit;
      }
      updateFlowers(ctx);
      for (const hive of ctx.hives) { updateHiveState(hive); updateStuck(ctx, hive, h); }
      settleReleased(ctx);
      runIntake(ctx, robot, input.intake, h, captured);
    }
    robot.contact = contact;
    robot.push = force / n;
    this.t += input.dt;
    cullLost(ctx);
    return this.reply(captured, input.rotations);
  }

  /** @param {number[][]} captured */
  reply(captured, rotations = false) {
    const ctx = this.ctx;
    const pieces = listPieces(ctx, rotations);
    const hives = {};
    for (const hive of ctx.hives) hives[hive.alliance] = {angle: r4(hiveAngle(hive)), state: hive.state, stuck: hive.stuck, miscalibrated: hive.miscalibrated};
    return {
      ok: true, t: Math.round(this.t * 1e6) / 1e6, robot: robotState(ctx.robot), taken: captured.length, captured,
      intakeContacts: ctx.intakeContacts, intakePair: ctx.intakePair,
      pollen: pieces.pollen, redNectar: pieces.redNectar, blueNectar: pieces.blueNectar,
      hives, frameImpulse: r4(this.frameImpulse), frameYaw: r4(yawOf(ctx.support.rotation())),
      flowers: flowerState(ctx), walls: wallState(ctx), scored: scoreSummary(ctx), tags: this.tags(),
    };
  }

  dispose() {
    if (this.ctx) this.ctx.world.free();
    this.ctx = null;
  }
}
