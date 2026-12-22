// Intake: swallow POLLEN whose centre is inside the robot-relative mouth box.

import {FLOWER, FLOWERS, INTAKE_THRESHOLD, MOUTH_HALF_DEPTH, MOUTH_MAX_Z, POLLEN_RADIUS} from './constants.mjs';
import {removePiece} from './pieces.mjs';
import {r4, yawOf} from './geometry.mjs';

/**
 * @typedef {object} Mouth
 * @property {number} x          robot-relative centre, +X forward (m)
 * @property {number} y          robot-relative centre, +Y left (m)
 * @property {number} halfWidth  half the mouth width across the robot (m)
 * @property {number} [halfDepth] half the mouth depth along the robot (m), default MOUTH_HALF_DEPTH (assumption)
 */

/** FLOWER surrounding the POLLEN centre. FLOWERs are axis-aligned squares. @param {{x:number,y:number}} p */
function flowerAt(p) {
  const half = FLOWER.outerHalf;
  return FLOWERS.find((f) => Math.abs(p.x - f.x) <= half && Math.abs(p.y - f.y) <= half);
}

export function inFlower(p) { return !!flowerAt(p); }

/**
 * POLLEN currently inside the mouth box, nearest the mouth centre first (ties keep field order).
 * POLLEN held in a FLOWER count only while the flower ramp is fully down (team: PollenField.contact).
 * @param {any} ctx @param {import('./robot.mjs').Robot} robot @param {Mouth} mouth @param {boolean} [ramp]
 */
export function pollenInMouth(ctx, robot, mouth, ramp = false) {
  const t = robot.body.translation();
  const heading = yawOf(robot.body.rotation());
  const c = Math.cos(heading), s = Math.sin(heading);
  const halfDepth = mouth.halfDepth ?? MOUTH_HALF_DEPTH;
  const found = [];
  ctx.pieces.forEach((piece, order) => {
    if (piece.kind !== 'pollen') return;
    const p = piece.body.translation();
    if (p.z > MOUTH_MAX_Z) return;
    const flower = flowerAt(p);
    // A lowered ramp reaches into the retrieval opening, never through a side pipe.
    if (flower && (!ramp || c*flower.open[0] + s*flower.open[1] > -.8)) return;
    const dx = p.x - t.x, dy = p.y - t.y;
    const fx = dx * c + dy * s - mouth.x, fy = -dx * s + dy * c - mouth.y;
    // Roller axle + tire radius + pollen radius is about 0.261 m. Allow 4 mm of
    // compliance, plus 35 mm of reach for the ramp. Both plates must clear the ball.
    if (fx < -halfDepth || fx > Math.min(halfDepth, flower ? .035 : 0)) return;
    if (Math.abs(fy) > mouth.halfWidth - POLLEN_RADIUS + .008) return;
    found.push({piece, order, d: fx * fx + fy * fy});
  });
  found.sort((a, b) => a.d - b.d || a.order - b.order);
  return found.map((f) => f.piece);
}

/**
 * Hold each candidate against the rollers before transferring it to the funnel.
 * @param {any} ctx @param {import('./robot.mjs').Robot} robot
 * @param {{power:number, room:number, mouth:Mouth, ramp?:boolean, gripSeconds?:number}} intake
 * @param {number} dt @param {number[][]} captured contact points for this step
 */
export function runIntake(ctx, robot, intake, dt, captured) {
  const room = Math.floor(intake.room) - captured.length;
  const active = intake.power > INTAKE_THRESHOLD && room > 0;
  const candidates = active ? pollenInMouth(ctx, robot, intake.mouth, intake.ramp).slice(0, room) : [];
  for (const piece of ctx.pieces) {
    if (piece.grip && !candidates.includes(piece)) piece.grip = 0;
  }
  for (const piece of candidates) {
    piece.grip = (piece.grip || 0) + dt * Math.min(1, intake.power);
    if (piece.grip + 1e-9 < (intake.gripSeconds ?? 0)) continue;
    const p = piece.body.translation();
    captured.push([r4(p.x), r4(p.y), r4(p.z)]);
    removePiece(ctx, piece);
  }
}
