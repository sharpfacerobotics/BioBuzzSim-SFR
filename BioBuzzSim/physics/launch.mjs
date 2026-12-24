// Launches and reverse ejects: POLLEN leaving the robot this step, spawned with the given velocity.
// They start inside or against the robot box (the shooter is on the robot), so they ignore the
// robot until their centre is clear of it; after that they collide with it like any piece.

import {GROUP_PIECE, POLLEN_RADIUS, NECTAR_RADIUS, PIECE_LINEAR_DAMPING, PIECE_ANGULAR_DAMPING} from './constants.mjs';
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
export function applyPieceMotion(ctx,h) {
  ctx.landings.length=0;
  for (const piece of ctx.pieces) {
    const body = piece.body;
    if (body.isSleeping()) continue;
    const radius = piece.kind === 'pollen' ? POLLEN_RADIUS : NECTAR_RADIUS;
    const v = body.linvel();
    const gap = body.translation().z-radius;
    const touching = gap<=.002;
    if (ctx.tuning.floorScatter && v.z < -1 && gap <= .005-h*v.z) {
      // Save only fast candidates. Require a solved floor contact after
      // the substep, so a wall or another piece cannot trigger a tile bounce.
      ctx.landings.push(piece);
    }
    if (touching && Math.abs(v.z) < .08) {
      const spin = body.angvel();
      const slip = Math.hypot(v.x - radius * spin.y, v.y + radius * spin.x);
      if (slip < .06) {
        // Match angular and translational decay so a rolling piece does not skid.
        const drag = ctx.tuning.rollDecel / Math.max(.02, Math.hypot(v.x, v.y));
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

/**
 * Approximate the small variation in the contact normal as a perforated ball
 * lands on foam. A tangentially moving or spinning impact has more scatter
 * than a vertical drop. Rotate the solved rebound in a seeded vertical plane.
 * Never increase its speed or loft. The solver retains spin and handles
 * subsequent piece contacts. No position correction or midair perturbation.
 */
export function scatterLandings(ctx) {
  for (const piece of ctx.landings) {
    const body=piece.body, v=body.linvel();
    if (v.z<=.1) continue;
    let landed=false;
    ctx.world.contactPair(piece.collider,ctx.floor,manifold=>{
      for(let i=0;i<manifold.numContacts();i++) if(manifold.contactImpulse(i)>0) landed=true;
    });
    if (!landed) continue;
    const pollen=piece.kind==='pollen', radius=pollen ? POLLEN_RADIUS : NECTAR_RADIUS;
    const w=body.angvel();
    const activity=Math.min(1,Math.hypot(v.x,v.y,radius*w.x,radius*w.y)/.65);
    const azimuth=2*Math.PI*ctx.scatterRandom();
    const x=Math.cos(azimuth), y=Math.sin(azimuth);
    // POLLEN diverges more than the three heavier NECTAR in the playoff clip.
    const angle=ctx.tuning.floorScatter*activity*(pollen ? .36 : .17)*(.35+.65*ctx.scatterRandom());
    const along=v.x*x+v.y*y, c=Math.cos(angle), s=Math.sin(angle);
    const delta=along*(c-1)+v.z*s;
    const z=Math.max(0,Math.min(v.z,v.z*c-along*s));
    body.setLinvel({x:v.x+delta*x,y:v.y+delta*y,z},true);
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
    piece.collider.setCollisionGroups(GROUP_PIECE);
    piece.released = false;
  }
}
