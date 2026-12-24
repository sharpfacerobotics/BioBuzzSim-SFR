// Intake mouth: swallow a POLLEN in front, not one beside, only when running forward, up to room.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {makeSim, run, step} from './helpers.mjs';
import {spawnPiece} from '../pieces.mjs';
import {FLOWER, POLLEN_RADIUS, ROBOT_DEFAULTS} from '../constants.mjs';

const at = (x, y) => ({x, y, z: POLLEN_RADIUS});
const on = {power: 1, room: 4, mouth: {x: 0.265, y: 0, halfWidth: 0.127}};

test('intake swallows a POLLEN in front of the mouth and not one beside it', async () => {
  const sim = await makeSim('none', {x: 0, y: 0, heading: 0});
  spawnPiece(sim.ctx, 'pollen', at(0.25, 0));
  spawnPiece(sim.ctx, 'pollen', at(0, 0.35));
  const reply = step(sim, {intake: on});
  assert.equal(reply.taken, 1);
  assert.equal(reply.pollen.length, 1);
  assert.ok(Math.abs(reply.pollen[0][1] - 0.35) < 0.01, 'the one beside the robot is left');
  sim.dispose();
});

test('the mouth turns with the robot', async () => {
  const sim = await makeSim('none', {x: 0, y: 0, heading: Math.PI / 2});
  spawnPiece(sim.ctx, 'pollen', at(0.25, 0)); // now beside
  spawnPiece(sim.ctx, 'pollen', at(0, 0.25)); // now in front
  const reply = step(sim, {intake: on});
  assert.equal(reply.taken, 1);
  assert.ok(Math.abs(reply.pollen[0][0] - 0.25) < 0.01);
  sim.dispose();
});

test('no intake below the power threshold, in reverse, or with no room; room caps the count', async () => {
  const sim = await makeSim('none', {x: 0, y: 0, heading: 0});
  for (const y of [-0.08, 0, 0.08]) spawnPiece(sim.ctx, 'pollen', at(0.25, y));
  assert.equal(step(sim, {intake: {...on, power: 0.05}}).taken, 0);
  assert.equal(step(sim, {intake: {...on, power: -1}}).taken, 0);
  assert.equal(step(sim, {intake: {...on, room: 0}}).taken, 0);
  assert.equal(step(sim, {intake: {...on, room: 2}}).taken, 2);
  assert.equal(step(sim, {intake: on}).taken, 1);
  sim.dispose();
});

test('NECTAR is never swallowed', async () => {
  const sim = await makeSim('none', {x: 0, y: 0, heading: 0});
  spawnPiece(sim.ctx, 'blueNectar', {x: 0.26, y: 0, z: 0.0455});
  assert.equal(step(sim, {intake: on}).taken, 0);
  sim.dispose();
});

test('a FLOWER gives up its stack one POLLEN at a time, only with the ramp down, and the stack drops to refill', async () => {
  // FLOWER at (-1.7282, -0.5942); its retrieval opening faces +X, toward the field (manual fig 9-12).
  const flower = {x: -1.7282, y: -0.5942};
  const inStack = (reply) => reply.pollen.filter((p) => Math.hypot(p[0] - flower.x, p[1] - flower.y) < 0.03);
  const sim = await makeSim('field', {x: -1.2, y: flower.y, heading: Math.PI});
  const drive = {vx: -0.4, vy: 0, omega: 0};
  let taken = 0, reply;
  for (let i = 0; i < 200; i++) taken += (reply = step(sim, {drive, intake: on})).taken;
  assert.equal(taken, 0, 'ramp up: the held stack stays put even with the mouth on it');
  assert.equal(reply.robot.contact, true);
  const stop = flower.x + FLOWER.outerHalf + ROBOT_DEFAULTS.length / 2;
  assert.ok(Math.abs(reply.robot.x - stop) < 0.01, `robot stops at the FLOWER's outer size: x = ${reply.robot.x}`);
  // One POLLEN with room for one: the stack then drops so a POLLEN sits in the bottom ring again.
  taken += step(sim, {drive, intake: {...on, room: 1, ramp: true}}).taken;
  assert.equal(taken, 1);
  reply = run(sim, 60, {drive});
  const stack = inStack(reply).map((p) => p[2]).sort((a, b) => a - b);
  assert.equal(stack.length, 3);
  assert.ok(Math.abs(stack[0] - POLLEN_RADIUS) < 0.003, `refilled bottom POLLEN at z = ${stack[0]}`);
  for (let i = 0; i < 200; i++) taken += step(sim, {drive, intake: {...on, ramp: true}}).taken;
  assert.equal(taken, 4);
  sim.dispose();
});

test('POLLEN loose on the floor is taken with the ramp up or down', async () => {
  for (const ramp of [false, true]) {
    const sim = await makeSim('none', {x: 0, y: 0, heading: 0});
    spawnPiece(sim.ctx, 'pollen', at(0.25, 0));
    assert.equal(step(sim, {intake: {...on, ramp}}).taken, 1);
    sim.dispose();
  }
});

test('a glancing pass, side plate overlap or a ball beyond the rollers cannot produce a pickup', async () => {
  const sim = await makeSim('none', {x: 0, y: 0, heading: 0});
  spawnPiece(sim.ctx, 'pollen', at(.25, -.116));
  spawnPiece(sim.ctx, 'pollen', at(.315, .08));
  spawnPiece(sim.ctx, 'pollen', at(.25, -.015));
  const intake = {...on, gripSeconds: .045};
  for (let i=0; i<4; i++) assert.equal(step(sim, {intake}).taken, 0);
  step(sim); // lost contact
  for (let i=0; i<4; i++) assert.equal(step(sim, {intake}).taken, 0);
  const r = step(sim, {intake});
  assert.equal(r.taken, 1);
  assert.ok(Math.abs(r.captured[0][1] + .015) < .002);
  assert.equal(run(sim, 20, {intake}).pollen.length, 2);
  sim.dispose();
});

test('one to four floor contacts are independent of room and only co-gripped pieces count as a pair', async () => {
  for (const count of [1, 2, 3, 4]) {
    const sim = await makeSim('none');
    for (let i=0; i<count; i++) spawnPiece(sim.ctx, 'pollen', at(.25, (i-(count-1)/2)*.07344));
    const intake = {...on, room: 2, gripSeconds: .045};
    assert.equal(step(sim, {intake: {...intake, room: 0}}).intakeContacts, count);
    const before = run(sim, 4, {intake});
    assert.equal(before.taken, 0);
    assert.equal(before.intakeContacts, count);
    const after = step(sim, {intake});
    assert.equal(after.taken, Math.min(2, count));
    assert.equal(after.intakePair, count > 1);
    assert.equal(after.taken + after.pollen.length, count);
    sim.dispose();
  }
});

test('separate singles in the same 50 ms host tick are not a simultaneous grip', async () => {
  const sim = await makeSim('none');
  const intake = {...on, room: 2, gripSeconds: .045};
  spawnPiece(sim.ctx, 'pollen', at(.25, -.04));
  run(sim, 3, {intake});
  spawnPiece(sim.ctx, 'pollen', at(.25, .04));
  const result = step(sim, {intake, dt:.05});
  assert.equal(result.taken, 2);
  assert.equal(result.intakePair, false);
  sim.dispose();
});
