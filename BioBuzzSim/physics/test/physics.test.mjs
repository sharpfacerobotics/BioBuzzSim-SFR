// Basic physical behaviour: resting, walls, following the drive command.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {makeSim, run, step} from './helpers.mjs';
import {POLLEN_RADIUS, FIELD_HALF, ROBOT_DEFAULTS} from '../constants.mjs';

test('a dropped POLLEN comes to rest on the floor', async () => {
  const sim = await makeSim('none', {x: -1, y: -1});
  step(sim, {launches: [{x: 0.5, y: 0.5, z: 0.6, vx: 0, vy: 0, vz: 0}]});
  const reply = run(sim, 300);
  assert.equal(reply.pollen.length, 1);
  const [x, y, z] = reply.pollen[0];
  assert.ok(Math.abs(z - POLLEN_RADIUS) < 0.002, `rests with its centre one radius up, z = ${z}`);
  assert.ok(Math.hypot(x - 0.5, y - 0.5) < 0.01, 'does not wander');
  sim.dispose();
});

test('the robot driven into a wall stops there and reports contact and push', async () => {
  const sim = await makeSim('none', {x: 1.2, y: 0, heading: 0});
  const reply = run(sim, 150, {drive: {vx: 1, vy: 0, omega: 0}});
  const stopX = FIELD_HALF - ROBOT_DEFAULTS.length / 2;
  assert.ok(Math.abs(reply.robot.x - stopX) < 0.01, `front face on the wall, x = ${reply.robot.x}`);
  assert.ok(Math.abs(reply.robot.vx) < 0.05, `stalled, vx = ${reply.robot.vx}`);
  assert.equal(reply.robot.contact, true);
  assert.ok(reply.robot.pushNewtons > 50, `drive presses on the wall, ${reply.robot.pushNewtons} N`);
  const free = run(sim, 50, {drive: {vx: -0.5, vy: 0, omega: 0}});
  assert.equal(free.robot.contact, false);
  assert.equal(free.robot.pushNewtons, 0);
  sim.dispose();
});

test('the robot follows a commanded velocity in open field', async () => {
  const sim = await makeSim('none', {x: -1.5, y: -1.2}); // clear of HIVE frames and FLOWERs
  const reply = run(sim, 100, {drive: {vx: 0.4, vy: 0.2, omega: 0.5}});
  assert.ok(Math.abs(reply.robot.vx - 0.4) < 0.01 && Math.abs(reply.robot.vy - 0.2) < 0.01);
  assert.ok(Math.abs(reply.robot.omega - 0.5) < 0.01);
  assert.ok(Math.abs(reply.robot.heading - 0.5) < 0.02, `heading ${reply.robot.heading}`);
  sim.dispose();
});

test('a drop rebounds on the tile and then settles', async () => {
  const sim = await makeSim('none', {x: -1.5, y: -1.2});
  step(sim, {launches: [{x: -.9, y: 1.2, z: .7, vx: 0, vy: 0, vz: 0}]});
  run(sim, 36);
  let peak = 0;
  for (let i = 0; i < 22; i++) peak = Math.max(peak, step(sim).pollen[0][2]);
  assert.ok(peak > .07 && peak < .12, 'loses energy on impact');
  assert.ok(Math.abs(run(sim, 170).pollen[0][2] - POLLEN_RADIUS) < .002);
  sim.dispose();
});

test('tile friction transfers spin and rolling resistance stops a loose piece', async () => {
  const sim = await makeSim('none', {x: -1.5, y: -1.2});
  const shot = {x: -.9, y: 1.2, z: POLLEN_RADIUS, vx: 1, vy: 0, vz: 0};
  const first = step(sim, {rotations: true, launches: [shot,{...shot, y: 1.5, wy: -15}]});
  assert.equal(first.pollen[1].length, 7);
  assert.ok(Math.abs(first.pollen[1][5]) > .01);
  const [rolling, spinning] = run(sim, 200).pollen;
  assert.ok(rolling[0] > -.62 && rolling[0] < -.1);
  assert.ok(spinning[0] < rolling[0] - .1, 'reverse spin shortens roll');
  assert.ok(Math.abs(run(sim, 100).pollen[0][0] - rolling[0]) < .003);
  sim.dispose();
});

test('fast head-on POLLEN separate in midair and conserve horizontal momentum', async () => {
  const sim = await makeSim('none', {x: -1.5, y: -1.2});
  const a = {x: -.9, y: 1.2, z: .7, vx: 7, vy: 0, vz: 0};
  step(sim, {launches: [a, {...a, x: -.54, vx: -7}]});
  const after = run(sim, 4);
  const [left, right] = sim.ctx.pieces.map(p => p.body.linvel().x);
  assert.ok(left < -1 && right > 1 && right < 7);
  assert.ok(Math.abs(left + right) < .01);
  assert.ok(after.pollen[0][2] > .65 && after.pollen[0][0] + .071 < after.pollen[1][0]);
  sim.dispose();
});
