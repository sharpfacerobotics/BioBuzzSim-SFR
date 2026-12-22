// The shared HIVE frame (manual fig 9-8): robots drive under it along X; the triangles at the Y ends stop them.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {makeSim, step} from './helpers.mjs';
import {HIVE, ROBOT_DEFAULTS} from '../constants.mjs';

for (const y of [0.2, -0.2]) {
  test(`a 0.4064 m robot drives under the frame along X at y = ${y} without touching anything`, async () => {
    const sim = await makeSim('field', {x: -1.2, y, heading: 0});
    let reply, touched = false;
    for (let i = 0; i < 480 && !touched; i++) {
      reply = step(sim, {drive: {vx: 0.5, vy: 0, omega: 0}});
      touched = reply.robot.contact;
    }
    assert.equal(touched, false, `contact at x = ${reply.robot.x}`);
    assert.ok(Math.abs(reply.robot.x - 1.2) < 0.02 && Math.abs(reply.robot.y - y) < 0.005, `${reply.robot.x}, ${reply.robot.y}`);
  });
}

test('a robot at y = 0.63 is stopped by the triangle', async () => {
  const sim = await makeSim('field', {x: -1.2, y: 0.63, heading: 0});
  let reply;
  for (let i = 0; i < 300; i++) reply = step(sim, {drive: {vx: 0.5, vy: 0, omega: 0}});
  assert.equal(reply.robot.contact, true);
  const stop = -HIVE.frameDepth / 2 - HIVE.beam / 2 - ROBOT_DEFAULTS.length / 2;
  assert.ok(Math.abs(reply.robot.x - stop) < 0.01, `stopped at x = ${reply.robot.x}, base bar end ${stop}`);
  assert.ok(reply.robot.pushNewtons > 50);
});
