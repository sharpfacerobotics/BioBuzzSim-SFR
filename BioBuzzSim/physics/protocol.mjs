// JSON-lines protocol: one request line in, exactly one reply object out. Validates at the boundary.
// Unknown keys are ignored in both directions.

import {MAX_DT, MOUTH_DEFAULTS, ROBOT_DEFAULTS, TUNING_DEFAULTS} from './constants.mjs';
import {MAX_PRELOAD} from './pieces.mjs';

class ProtocolError extends Error {}

/** @param {unknown} v @param {string} name @param {number} [fallback] */
function num(v, name, fallback) {
  if (v === undefined && fallback !== undefined) return fallback;
  if (typeof v !== 'number' || !Number.isFinite(v)) throw new ProtocolError(`${name} must be a finite number`);
  return v;
}

/** @param {unknown} v @param {string} name */
function obj(v, name) {
  if (v === undefined || v === null) return {};
  if (typeof v !== 'object' || Array.isArray(v)) throw new ProtocolError(`${name} must be an object`);
  return /** @type {Record<string, unknown>} */ (v);
}

/** @param {unknown} raw */
function robotConfig(raw) {
  const r = obj(raw, 'robot'), d = ROBOT_DEFAULTS;
  const out = {
    length: num(r.length, 'robot.length', d.length), width: num(r.width, 'robot.width', d.width),
    height: num(r.height, 'robot.height', d.height), mass: num(r.mass, 'robot.mass', d.mass),
    x: num(r.x, 'robot.x', d.x), y: num(r.y, 'robot.y', d.y), heading: num(r.heading, 'robot.heading', d.heading),
  };
  for (const k of ['length', 'width', 'height', 'mass']) {
    if (out[k] <= 0) throw new ProtocolError(`robot.${k} must be positive`);
  }
  if (out.length > 1 || out.width > 1 || out.height > 1) throw new ProtocolError('robot box larger than 1 m');
  return out;
}

/** Optional physics settings. @param {unknown} raw */
function tuningConfig(raw) {
  const t = obj(raw, 'tuning'), out = {};
  const limits = {floorBounce: [0, .9], floorScatter: [0, 2], rollDecel: [0, 5], wallSpring: [0, 20000], frameSpring: [0, 30000], flowerSpring: [0, 2500], chassisRestitution: [0, .75], hiveStuckPercent: [0, 100], hiveExtraTorqueNm: [0, 1], hiveImpactScale: [0, 2], intakeRow: [0, 4], seed: [0, 2 ** 31]};
  for (const [k, [lo, hi]] of Object.entries(limits)) {
    out[k] = num(t[k], `tuning.${k}`, TUNING_DEFAULTS[k]);
    if (out[k] < lo || out[k] > hi) throw new ProtocolError(`tuning.${k} must be in [${lo}, ${hi}]`);
  }
  if (!Number.isInteger(out.intakeRow)) throw new ProtocolError('tuning.intakeRow must be a whole number');
  return out;
}

/** @param {unknown} raw @param {string} name */
function releases(raw, name) {
  if (raw === undefined || raw === null) return [];
  if (!Array.isArray(raw) || raw.length > 64) throw new ProtocolError(`${name} must be an array of at most 64`);
  return raw.map((e, i) => {
    const r = obj(e, `${name}[${i}]`);
    const out = {};
    for (const k of ['x', 'y', 'z', 'vx', 'vy', 'vz']) out[k] = num(r[k], `${name}[${i}].${k}`);
    out.wx = num(r.wx, 'wx', 0);
    out.wy = num(r.wy, 'wy', 0);
    if (Math.hypot(out.wx, out.wy) > 900) throw new ProtocolError('excessive spin');
    if (r.dragPerMeter !== undefined) {
      out.dragPerMeter = num(r.dragPerMeter, 'dragPerMeter');
      if (out.dragPerMeter < 0 || out.dragPerMeter > 1) throw new ProtocolError('dragPerMeter must be in [0, 1]');
    }
    if (Math.abs(out.x) > 3 || Math.abs(out.y) > 3 || out.z < 0 || out.z > 3) throw new ProtocolError(`${name}[${i}] outside the field`);
    if (Math.hypot(out.vx, out.vy, out.vz) > 30) throw new ProtocolError(`${name}[${i}] faster than 30 m/s`);
    return out;
  });
}

/** @param {Record<string, unknown>} req */
export function parseStep(req) {
  const dt = num(req.dt, 'dt');
  if (dt <= 0 || dt > MAX_DT) throw new ProtocolError(`dt must be in (0, ${MAX_DT}]`);
  const d = obj(req.drive, 'drive');
  const it = obj(req.intake, 'intake');
  const m = obj(it.mouth, 'intake.mouth');
  const mouth = {
    x: num(m.x, 'mouth.x', MOUTH_DEFAULTS.x), y: num(m.y, 'mouth.y', MOUTH_DEFAULTS.y),
    halfWidth: num(m.halfWidth, 'mouth.halfWidth', MOUTH_DEFAULTS.halfWidth),
  };
  if (m.halfDepth !== undefined) mouth.halfDepth = num(m.halfDepth, 'mouth.halfDepth');
  const gripSeconds = num(it.gripSeconds, 'gripSeconds', 0);
  if (gripSeconds < 0 || gripSeconds > .5) throw new ProtocolError('gripSeconds must be in [0, .5]');
  if (it.ramp !== undefined && typeof it.ramp !== 'boolean') throw new ProtocolError('intake.ramp must be a boolean');
  let place = null;
  if (req.place !== undefined && req.place !== null) {
    const p = obj(req.place, 'place');
    place = {x: num(p.x, 'place.x'), y: num(p.y, 'place.y'), heading: num(p.heading, 'place.heading')};
  }
  return {
    dt, rotations: req.rotations === true,
    drive: {vx: num(d.vx, 'drive.vx', 0), vy: num(d.vy, 'drive.vy', 0), omega: num(d.omega, 'drive.omega', 0)},
    intake: {power: num(it.power, 'intake.power', 0), room: num(it.room, 'intake.room', 0), mouth, gripSeconds, ramp: it.ramp === true},
    launches: releases(req.launches, 'launches'), ejects: releases(req.ejects, 'ejects'), place,
  };
}

/**
 * Handle one request line.
 * @param {import('./sim.mjs').Simulation} sim
 * @param {string} line
 * @returns {{reply: object, quit: boolean}}
 */
export function handleLine(sim, line) {
  try {
    let req;
    try {
      req = JSON.parse(line);
    } catch {
      throw new ProtocolError('request is not valid JSON');
    }
    req = obj(req, 'request');
    switch (req.op) {
      case 'init':
      case 'reset': {
        const pieces = req.pieces ?? 'field';
        if (pieces !== 'field' && pieces !== 'none') throw new ProtocolError('pieces must be "field" or "none"');
        const preload = num(req.preload, 'preload', 0);
        if (!Number.isInteger(preload) || preload < 0 || preload > MAX_PRELOAD) {
          throw new ProtocolError(`preload must be an integer 0..${MAX_PRELOAD}`);
        }
        return {reply: sim.init(robotConfig(req.robot), pieces, preload, tuningConfig(req.tuning)), quit: false};
      }
      case 'step':
        if (!sim.ctx) throw new ProtocolError('step before init');
        return {reply: sim.step(parseStep(req)), quit: false};
      case 'quit':
        return {reply: {ok: true}, quit: true};
      default:
        throw new ProtocolError(`unknown op ${JSON.stringify(req.op)}`);
    }
  } catch (error) {
    const message = error instanceof ProtocolError ? error.message : `internal error: ${error?.message ?? error}`;
    return {reply: {ok: false, error: message}, quit: false};
  }
}
