// Fixed field structures as colliders: floor, perimeter wall, the four FLOWERs and the HIVE frame (shapes.mjs).
// Every collider except the floor is a "structure": the robot reports contact with them.

import {FRICTION, GROUP_DEFAULT, GROUP_FRAME, BOUNCE} from './constants.mjs';
import {fieldBoxes} from './shapes.mjs';

/**
 * @typedef {object} Ctx  Shared simulation context.
 * @property {any} R                    the RAPIER module
 * @property {any} world                the RAPIER.World
 * @property {Set<number>} structures   collider handles of fixed structures (walls, FLOWERs, HIVE frames)
 * @property {Set<number>} frame        the HIVE frame's share of `structures`
 * @property {typeof import('./constants.mjs').TUNING_DEFAULTS} tuning
 */

/**
 * Add fixed box colliders for a list of shapes.Box on one fixed body.
 * @param {Ctx} ctx @param {import('./shapes.mjs').Box[]} boxes
 */
export function addFixedBoxes(ctx, boxes) {
  const {R, world} = ctx;
  const body = world.createRigidBody(R.RigidBodyDesc.fixed());
  for (const b of boxes) {
    const desc = R.ColliderDesc.cuboid(b.half.x, b.half.y, b.half.z).setTranslation(b.center.x, b.center.y, b.center.z)
      .setRotation(b.quat).setFriction(FRICTION).setRestitution(b.part === 'floor' ? ctx.tuning.floorBounce : BOUNCE.wall)
      .setRestitutionCombineRule(R.CoefficientCombineRule.Min)
      .setCollisionGroups(b.part === 'hive-frame' ? GROUP_FRAME : GROUP_DEFAULT);
    const collider = world.createCollider(desc, body);
    if (b.part !== 'floor') ctx.structures.add(collider.handle);
    if (b.part === 'hive-frame') ctx.frame.add(collider.handle);
  }
  return body;
}

/** Build floor, walls, FLOWERs and the HIVE frame. @param {Ctx} ctx */
export function buildField(ctx) {
  return addFixedBoxes(ctx, fieldBoxes());
}
