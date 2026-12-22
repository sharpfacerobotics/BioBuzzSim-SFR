// Game pieces: 40 POLLEN and 8 + 8 NECTAR, their starting positions, spawning and listing.

import {FIELD_HALF, FLOWERS, FRICTION, HIVE, HOLLOW_INERTIA, NECTAR_MASS, NECTAR_RADIUS, PIECE_ANGULAR_DAMPING,
  PIECE_LINEAR_DAMPING, GROUP_PIECE, GROUP_RELEASED, POLLEN_MASS, POLLEN_RADIUS, BOUNCE, WALL_THICKNESS} from './constants.mjs';
import {IDENTITY, r4} from './geometry.mjs';
import {CELL_HALF_WIDTH, cellFrames, cellToField} from './shapes.mjs';

/** @typedef {'pollen'|'redNectar'|'blueNectar'} Kind */
/** @typedef {{kind:Kind, body:any, collider:any, released:boolean, dragPerMeter?:number}} Piece */

const SPEC = {
  pollen: {radius: POLLEN_RADIUS, mass: POLLEN_MASS},
  redNectar: {radius: NECTAR_RADIUS, mass: NECTAR_MASS},
  blueNectar: {radius: NECTAR_RADIUS, mass: NECTAR_MASS},
};

/** Outer face of the perimeter wall. Pieces the team stages on or past the wall are moved just clear of it. */
const WALL_OUTSIDE = FIELD_HALF + WALL_THICKNESS;
const CLEAR = 0.002; // assumption: 2 mm gap so nothing starts in contact

/**
 * Create one piece body. Hollow ball: mass and inertia from tuning, collider carries no density.
 * @param {import('./field.mjs').Ctx & {pieces: Piece[]}} ctx
 * @param {Kind} kind
 * @param {{x:number,y:number,z:number}} at
 * @param {{x:number,y:number,z:number}} [v]
 * @param {boolean} [released] leaving the robot: ignore the robot box until clear of it
 */
export function spawnPiece(ctx, kind, at, v, released = false) {
  const {R, world} = ctx;
  const {radius, mass} = SPEC[kind];
  const I = HOLLOW_INERTIA * mass * radius * radius;
  let desc = R.RigidBodyDesc.dynamic().setTranslation(at.x, at.y, at.z)
    .setAdditionalMassProperties(mass, {x: 0, y: 0, z: 0}, {x: I, y: I, z: I}, IDENTITY)
    .setLinearDamping(PIECE_LINEAR_DAMPING).setAngularDamping(PIECE_ANGULAR_DAMPING).setCcdEnabled(true);
  if (v) desc = desc.setLinvel(v.x, v.y, v.z);
  const body = world.createRigidBody(desc);
  const collider = world.createCollider(R.ColliderDesc.ball(radius).setDensity(0).setFriction(FRICTION)
    .setRestitution(Math.max(BOUNCE.piece, ctx.tuning?.floorBounce ?? 0)) // fixed surfaces take the lower of the two values
    .setCollisionGroups(released ? GROUP_RELEASED : GROUP_PIECE), body);
  const piece = {kind, body, collider, released};
  ctx.pieces.push(piece);
  return piece;
}

/** Remove a piece from the world and the list. @param {any} ctx @param {Piece} piece */
export function removePiece(ctx, piece) {
  ctx.world.removeRigidBody(piece.body);
  const i = ctx.pieces.indexOf(piece);
  if (i >= 0) ctx.pieces.splice(i, 1);
}

/** POLLEN a robot may start with (team: PollenFlow.CAPACITY). */
export const MAX_PRELOAD = 4;

/**
 * Starting POLLEN positions: 40 less the preload.
 * @param {number} [preload] POLLEN already on the robot, left out of one sideline rack from j = 0
 * @param {number} [robotY] init robot y; rack side = robotY >= 0 ? 1 : -1 (team: PollenScene.pollen rackSide)
 */
export function pollenStart(preload = 0, robotY = 0) {
  const rackSide = robotY >= 0 ? 1 : -1;
  const out = [];
  // Four FLOWERs, a stack of four each. team: PollenScene.staged zones 0-3 for x, y; touching balls
  // (one diameter pitch, manual) rather than the display's 0.0734 m so the stack does not drop at the start.
  for (const f of FLOWERS) for (let i = 0; i < 4; i++) out.push({x: f.x, y: f.y, z: POLLEN_RADIUS * (1 + 2 * i)});
  // Two rows of four on the floor near the corners. team: PollenScene.staged zones 4 and 5.
  for (const side of [1, -1]) {
    for (let i = 0; i < 4; i++) out.push({x: side * 1.7596, y: -side * (1.5393 + i * 0.07344), z: POLLEN_RADIUS});
  }
  // Sideline racks, eight per side. team: PollenScene x = side*(0.6708 + j*0.07112), y = side*1.8555.
  // Assumption: that y overlaps a 1 in wall, so the row rests on the floor just outside the wall.
  const rackY = WALL_OUTSIDE + POLLEN_RADIUS + CLEAR;
  for (const side of [-1, 1]) {
    for (let j = side === rackSide ? preload : 0; j < 8; j++) {
      out.push({x: side * (0.6708 + j * 0.07112), y: side * rackY, z: POLLEN_RADIUS});
    }
  }
  return out;
}

/**
 * Starting NECTAR positions for one alliance (8). team: PollenScene.nectar().
 * @param {'red'|'blue'} alliance
 */
export function nectarStart(alliance) {
  const side = alliance === 'blue' ? 1 : -1;
  const out = [];
  // Three in the HIVE's upward CELL on the floor against the back wall, in a row along the side wall nearest
  // their own ALLIANCE AREA (manual fig 9-17 shows them there; team row pitch 0.09195). CELL-local y = -W is
  // that wall for both HIVEs. Row centre lands at |y| 0.4393 (team 0.4412 / 0.4417, which would touch the wall).
  const cell = cellFrames(alliance).A;
  for (let i = 0; i < 3; i++) {
    const local = {x: HIVE.wall + NECTAR_RADIUS + 0.0005, y: -CELL_HALF_WIDTH + NECTAR_RADIUS + CLEAR + i * 0.09195, z: NECTAR_RADIUS};
    out.push(cellToField(alliance, 0, cell, local));
  }
  // Five beside the wall. team: rows at |y| 1.8688 and 1.94843; assumption: moved out together to clear a 1 in wall.
  const shift = WALL_OUTSIDE + NECTAR_RADIUS + CLEAR - 1.8688;
  for (let i = 0; i < 3; i++) out.push({x: (i - 1) * 0.09195, y: side * (1.8688 + shift), z: NECTAR_RADIUS});
  for (const x of [-0.04597, 0.04597]) out.push({x, y: side * (1.94843 + shift), z: NECTAR_RADIUS});
  return out;
}

/** Spawn the field set in a fixed order. @param {any} ctx @param {number} [preload] @param {number} [robotY] */
export function spawnFieldPieces(ctx, preload = 0, robotY = 0) {
  const start = pollenStart(preload, robotY);
  // Optional intake drill. Move existing sideline pieces, preserving inventory.
  const row = ctx.tuning.intakeRow;
  for (let i = 0; i < row; i++) {
    start[start.length-1-i] = {x: 1, y: -1 + (i-(row-1)/2)*.07344, z: POLLEN_RADIUS};
  }
  for (const p of start) spawnPiece(ctx, 'pollen', p);
  for (const p of nectarStart('red')) spawnPiece(ctx, 'redNectar', p);
  for (const p of nectarStart('blue')) spawnPiece(ctx, 'blueNectar', p);
}

/** Positions of every free piece, grouped for the reply. @param {{pieces: Piece[]}} ctx */
export function listPieces(ctx, rotations = false) {
  /** @type {Record<Kind, number[][]>} */
  const out = {pollen: [], redNectar: [], blueNectar: []};
  for (const piece of ctx.pieces) {
    const t = piece.body.translation();
    const pose = [r4(t.x), r4(t.y), r4(t.z)];
    if (rotations) {
      const q = piece.body.rotation();
      pose.push(r4(q.w), r4(q.x), r4(q.y), r4(q.z));
    }
    out[piece.kind].push(pose);
  }
  return out;
}

/** Remove pieces that left the world entirely (fell through or flew far away). @param {any} ctx */
export function cullLost(ctx) {
  for (const piece of [...ctx.pieces]) {
    const t = piece.body.translation();
    if (t.z < -1 || Math.abs(t.x) > 5 || Math.abs(t.y) > 5) removePiece(ctx, piece);
  }
}
