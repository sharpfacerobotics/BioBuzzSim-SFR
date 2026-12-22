// "place": teleport the robot without resetting pieces or HIVEs.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {makeSim, run, step} from './helpers.mjs';
import {FIELD_HALF, ROBOT_DEFAULTS} from '../constants.mjs';

test('place moves the robot, zeroes its velocity and keeps every piece where it was', async () => {
  const sim = await makeSim('field', {x: -1.2, y: -1.2});
  const before = run(sim, 50, {drive: {vx: 0.3, vy: 0, omega: 0}});
  const reply = step(sim, {place: {x: 1.0, y: -1.2, heading: Math.PI / 2}});
  assert.ok(Math.abs(reply.robot.x - 1.0) < 1e-3 && Math.abs(reply.robot.y + 1.2) < 1e-3);
  assert.ok(Math.abs(reply.robot.heading - Math.PI / 2) < 1e-3);
  assert.equal(reply.robot.vx, 0);
  assert.equal(reply.pollen.length, before.pollen.length);
  // Pieces and HIVEs are not reset: nothing jumps (resting pieces settle by well under a millimetre).
  const near = (a, b) => a.every((p, i) => Math.hypot(p[0] - b[i][0], p[1] - b[i][1], p[2] - b[i][2]) < 0.002);
  assert.ok(near(reply.pollen, before.pollen) && near(reply.blueNectar, before.blueNectar) && near(reply.redNectar, before.redNectar));
  assert.ok(Math.abs(reply.hives.red.angle - before.hives.red.angle) < 0.002);
  sim.dispose();
});

test('place into a wall pushes the box out to the nearest free spot', async () => {
  const sim = await makeSim('none', {x: 0, y: -1.2});
  const reply = step(sim, {place: {x: 1.75, y: -1.2, heading: 0}});
  const free = FIELD_HALF - ROBOT_DEFAULTS.length / 2;
  assert.ok(Math.abs(reply.robot.x - free) < 0.005, `x = ${reply.robot.x}`);
  assert.ok(Math.abs(reply.robot.y + 1.2) < 1e-3);
  const later = run(sim, 20);
  assert.ok(Math.abs(later.robot.vx) < 0.01, 'no explosive separation');
  sim.dispose();
});

test('place into a corner clears both walls', async () => {
  const sim = await makeSim('none', {x: 0, y: -1.2});
  const reply = step(sim, {place: {x: 1.8, y: 1.8, heading: Math.PI / 4}});
  const reach = Math.hypot(ROBOT_DEFAULTS.length, ROBOT_DEFAULTS.width) / 2;
  assert.ok(reply.robot.x + reach <= FIELD_HALF + 0.005 && reply.robot.y + reach <= FIELD_HALF + 0.005,
    `${reply.robot.x}, ${reply.robot.y}`);
  sim.dispose();
});
