// Launches and reverse ejects: POLLEN leaving the robot this step, spawned with the given velocity.
// They start inside or against the robot box (the shooter is on the robot), so they ignore the
// robot until their centre is clear of it; after that they collide with it like any piece.

import {GROUP_DEFAULT, POLLEN_RADIUS, NECTAR_RADIUS, PIECE_LINEAR_DAMPING, PIECE_ANGULAR_DAMPING, ROLL_DECEL} from './constants.mjs';
import {spawnPiece} from './pieces.mjs';
import {yawOf} from './geometry.mjs';

const CLEARANCE = 0.01; // assumption: 1 cm gap before a released POLLEN can touch the robot again

/** @typedef {{x:number,y:number,z:number,vx:number,vy:number,vz:number,wx?:number,wy?:number,dragPerMeter?:number}} Release  field frame, m and m/s */

/** Spawn each released POLLEN. @param {any} ctx @param {Release[]} releases */
export function spawnReleases(ctx, releases) {
  for (const r of releases) {
    const piece = spawnPiece(ctx, 'pollen', {x: r.x, y: r.y, z: r.z}, {x: r.vx, y: r.vy, z: r.vz}, true);
    if (r.wx || r.wy) piece.body.setAngvel({x: r.wx ?? 0, y: r.wy ?? 0, z: 0}, true);
    if (r.dragPerMeter !== undefined) piece.dragPerMeter = r.dragPerMeter;
  }
  return releases.length;
}

/** Apply air drag in flight and rolling resistance only on the tiles.
 * Coulomb friction from the contact solver handles slip and spin transfer.
 * @param {any} ctx */
export function applyPieceMotion(ctx) {
  for (const piece of ctx.pieces) {
    const body = piece.body;
    if (body.isSleeping()) continue;
    const radius = piece.kind === 'pollen' ? POLLEN_RADIUS : NECTAR_RADIUS;
    const v = body.linvel();
    const touching = body.translation().z <= radius + .002;
    if (touching && Math.abs(v.z) < .08) {
      const spin = body.angvel();
      const slip = Math.hypot(v.x - radius * spin.y, v.y + radius * spin.x);
      if (slip < .06) {
        // Match angular and translational decay so a rolling piece does not skid.
        const drag = ROLL_DECEL / Math.max(.02, Math.hypot(v.x, v.y));
        body.setLinearDamping(drag);
        body.setAngularDamping(drag);
        continue;
      }
    }
    const drag = piece.dragPerMeter;
    body.setLinearDamping(drag === undefined ? PIECE_LINEAR_DAMPING : drag * Math.hypot(v.x, v.y, v.z));
    body.setAngularDamping(PIECE_ANGULAR_DAMPING);
  }
}

/** Give released POLLEN back their robot collisions once they are clear of the box. @param {any} ctx */
export function settleReleased(ctx) {
  const robot = ctx.robot, t = robot.body.translation(), heading = yawOf(robot.body.rotation());
  const c = Math.cos(heading), s = Math.sin(heading), {length, width, height} = robot.config;
  const margin = POLLEN_RADIUS + CLEARANCE;
  for (const piece of ctx.pieces) {
    if (!piece.released) continue;
    const p = piece.body.translation(), dx = p.x - t.x, dy = p.y - t.y;
    const inside = Math.abs(dx * c + dy * s) < length / 2 + margin && Math.abs(-dx * s + dy * c) < width / 2 + margin
      && Math.abs(p.z - t.z) < height / 2 + margin;
    if (inside) continue;
    piece.collider.setCollisionGroups(GROUP_DEFAULT);
    piece.released = false;
  }
}
