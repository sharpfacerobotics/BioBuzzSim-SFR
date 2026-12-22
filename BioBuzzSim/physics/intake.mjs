// Intake: swallow POLLEN whose centre is inside the robot-relative mouth box.

import {FLOWER, FLOWERS, INTAKE_THRESHOLD, MOUTH_HALF_DEPTH, MOUTH_MAX_Z} from './constants.mjs';
import {removePiece} from './pieces.mjs';
import {yawOf} from './geometry.mjs';

/**
 * @typedef {object} Mouth
 * @property {number} x          robot-relative centre, +X forward (m)
 * @property {number} y          robot-relative centre, +Y left (m)
 * @property {number} halfWidth  half the mouth width across the robot (m)
 * @property {number} [halfDepth] half the mouth depth along the robot (m), default MOUTH_HALF_DEPTH (assumption)
 */

/** Is a POLLEN centre inside a FLOWER's footprint (held in it)? FLOWERs are axis-aligned squares. @param {{x:number,y:number}} p */
export function inFlower(p) {
  const half = FLOWER.outerHalf;
  return FLOWERS.some((f) => Math.abs(p.x - f.x) <= half && Math.abs(p.y - f.y) <= half);
}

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
    if (p.z > MOUTH_MAX_Z || (!ramp && inFlower(p))) return;
    const dx = p.x - t.x, dy = p.y - t.y;
    const fx = dx * c + dy * s - mouth.x, fy = -dx * s + dy * c - mouth.y;
    if (Math.abs(fx) <= halfDepth && Math.abs(fy) <= mouth.halfWidth) found.push({piece, order, d: fx * fx + fy * fy});
  });
  found.sort((a, b) => a.d - b.d || a.order - b.order);
  return found.map((f) => f.piece);
}

/**
 * Swallow up to `room` POLLEN when the intake runs forward.
 * @param {any} ctx @param {import('./robot.mjs').Robot} robot
 * @param {{power:number, room:number, mouth:Mouth, ramp?:boolean}} intake
 * @returns {number} POLLEN taken
 */
export function runIntake(ctx, robot, intake) {
  const room = Math.floor(intake.room);
  if (!(intake.power > INTAKE_THRESHOLD) || room <= 0) return 0;
  const taken = pollenInMouth(ctx, robot, intake.mouth, intake.ramp === true).slice(0, room);
  for (const piece of taken) removePiece(ctx, piece);
  return taken.length;
}
