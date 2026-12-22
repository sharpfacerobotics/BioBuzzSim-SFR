// Heavier contact: pieces bounce off the chassis, the chassis recoils and slides, hits rock the HIVE frame,
// tips follow load and impact speed, hinges can bind, FLOWER stacks resist and lift.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {loadRapier, Simulation} from '../sim.mjs';
import {handleLine} from '../protocol.mjs';
import {spawnPiece} from '../pieces.mjs';
import {cellFrames, cellToField} from '../shapes.mjs';
import {FLOWER, FLOWERS, GRIP, HIVE, POLLEN_RADIUS, ROBOT_DEFAULTS} from '../constants.mjs';
import {loadCell, makeSim, run, step} from './helpers.mjs';

async function tuned(tuning, robot = {x: 1.2, y: 1.2}) {
  const sim = new Simulation(await loadRapier());
  sim.init({...ROBOT_DEFAULTS, ...robot}, 'none', 0, tuning);
  return sim;
}

test('a POLLEN bounces back off the chassis', async () => {
  const sim = await makeSim('none', {x: 0, y: 1.3, heading: 0});
  spawnPiece(sim.ctx, 'pollen', {x: 0.4, y: 1.3, z: 0.2}, {x: -3, y: 0, z: 0});
  run(sim, 8);
  const v = sim.ctx.pieces[0].body.linvel().x;
  assert.ok(v > 0.6 && v < 1.5, `leaves at ${v} m/s after hitting at 3`);
  sim.dispose();
});

test('the chassis recoils from a wall a little, then presses against it', async () => {
  const sim = await makeSim('none', {x: 0.9, y: 0, heading: 0});
  let back = 0, reply;
  for (let i = 0; i < 150; i++) {
    reply = step(sim, {drive: {vx: 1.5, vy: 0, omega: 0}});
    back = Math.min(back, reply.robot.vx);
  }
  assert.ok(back < -0.04 && back > -0.3, `recoil ${back} m/s`);
  assert.equal(reply.robot.contact, true);
  assert.ok(Math.abs(reply.robot.vx) < 0.05);
  sim.dispose();
});

test('wheels hold an ordinary start but slide through a hard reversal and against a wall', async () => {
  const sim = await makeSim('none', {x: -1.5, y: -1.2});
  // The team's 260 in/s^2 is 6.6 m/s^2: ramp the command that fast and the wheels never break loose.
  for (let i = 1; i <= 15; i++) {
    const r = step(sim, {drive: {vx: 0.066 * i, vy: 0, omega: 0}});
    assert.equal(r.robot.slipping, false);
  }
  const before = sim.ctx.robot.body.linvel().x;
  const reversed = step(sim, {drive: {vx: -1, vy: 0, omega: 0}});
  assert.equal(reversed.robot.slipping, true);
  const decel = (before - reversed.robot.vx) / 0.01;
  assert.ok(Math.abs(decel - GRIP.kinetic * 9.81) < 0.3, `kinetic grip only, ${decel} m/s^2`);
  sim.dispose();
  const wall = await makeSim('none', {x: 1.5, y: 0});
  const r = run(wall, 150, {drive: {vx: 1.5, vy: 0, omega: 0}});
  assert.equal(r.robot.slipping, true);
  assert.ok(Math.abs(r.robot.pushNewtons - GRIP.kinetic * 14.5 * 9.81) < 8, `${r.robot.pushNewtons} N`);
  wall.dispose();
});

/** Settle a load in red's upward CELL, then run the robot into the end of a frame bar at `speed`. */
async function ram(speed, pollen) {
  const y = -HIVE.frameWidth / 2, sim = await makeSim('none', {x: -1.2, y, heading: 0});
  loadCell(sim, 'red', 0, pollen);
  run(sim, 200);
  let sway = 0, reply;
  for (let i = 0; i < 300; i++) {
    reply = step(sim, {drive: {vx: speed, vy: 0, omega: 0}});
    sway = Math.max(sway, reply.swayMm);
  }
  sim.dispose();
  return {sway, reply};
}

test('ramming the HIVE frame rocks it: a hard hit tips a nearly full HIVE, a gentle one does not', async () => {
  const gentle = await ram(0.3, 7), hard = await ram(2, 7), empty = await ram(2, 0);
  assert.ok(gentle.sway > 0 && hard.sway > 2 * gentle.sway, `${gentle.sway} mm, ${hard.sway} mm`);
  assert.equal(gentle.reply.hives.red.state, 'rest');
  assert.equal(hard.reply.scored.red.tips, 1);
  assert.equal(empty.reply.hives.red.state, 'rest', 'an empty HIVE stays put');
});

/** Steps until red passes half way, and the tip's angular speeds. */
function tipHistory(sim) {
  const speeds = [];
  let last = 0;
  for (let i = 1; i <= 600; i++) {
    const a = Math.abs(step(sim).hives.red.angle);
    speeds.push((a - last) / 0.01);
    last = a;
    if (a > Math.PI / 6) return {steps: i, speeds};
  }
  return {steps: Infinity, speeds};
}

test('a tip speeds up as it goes, and a heavier load tips faster', async () => {
  const times = [];
  for (const pollen of [9, 14]) {
    const sim = await tuned({});
    loadCell(sim, 'red', 0, pollen);
    const {steps, speeds} = tipHistory(sim);
    const early = speeds.find((v) => v > 0.05);
    assert.ok(speeds.at(-1) > 3 * early, `accelerates, ${early} -> ${speeds.at(-1)} rad/s`);
    times.push(steps);
    sim.dispose();
  }
  assert.ok(times[1] < times[0], `${times} steps`);
});

test('a faster POLLEN kicks the HIVE harder', async () => {
  const kicks = [];
  for (const speed of [1, 5]) {
    const sim = await tuned({});
    loadCell(sim, 'red', 0, 6);
    run(sim, 200);
    const target = cellToField('red', 0, cellFrames('red').A, {x: HIVE.cellLength * 0.85, y: 0.1, z: 0.06});
    spawnPiece(sim.ctx, 'pollen', target, {x: 0, y: 0, z: -speed});
    let most = 0;
    for (let i = 0; i < 30; i++) most = Math.max(most, Math.abs(step(sim).hives.red.angle));
    kicks.push(most);
    sim.dispose();
  }
  assert.ok(kicks[1] > 1.3 * kicks[0], `${kicks} rad`);
});

test('a bound hinge stops partway, holds its load, and a jolt frees it', async () => {
  const sim = await tuned({hiveStuckPercent: 100, seed: 5}, {x: -1.2, y: -HIVE.frameWidth / 2});
  loadCell(sim, 'red', 0, 10);
  const held = run(sim, 400).hives.red;
  assert.equal(held.stuck, true);
  const part = Math.abs(held.angle) / (Math.PI / 3);
  assert.ok(part > 0.28 && part < 0.72, `bound at ${part} of the tip`);
  assert.ok(Math.abs(run(sim, 200).hives.red.angle - held.angle) < 0.01, 'does not creep');
  const after = run(sim, 400, {drive: {vx: 2, vy: 0, omega: 0}}).hives.red;
  assert.equal(after.stuck, false);
  assert.equal(after.state, 'tipped');
  assert.ok(Math.abs(Math.abs(after.angle) - Math.PI / 3) < 0.04);
  sim.dispose();
});

test('binding is off by default, follows the seed, and happens about as often as asked', async () => {
  const outcome = async (tuning) => {
    const sim = await tuned(tuning);
    loadCell(sim, 'red', 0, 10);
    const {stuck, angle} = run(sim, 250).hives.red;
    sim.dispose();
    return {stuck, angle};
  };
  assert.equal((await outcome({})).stuck, false);
  assert.deepEqual(await outcome({hiveStuckPercent: 100, seed: 9}), await outcome({hiveStuckPercent: 100, seed: 9}));
  let bound = 0;
  for (let seed = 1; seed <= 30; seed++) bound += (await outcome({hiveStuckPercent: 30, seed})).stuck ? 1 : 0;
  assert.ok(bound >= 3 && bound <= 16, `${bound} of 30 at 30%`);
});

const intake = {power: 1, room: 1, ramp: true, gripSeconds: 0.045, mouth: {x: 0.265, y: 0, halfWidth: 0.127}};
const f = FLOWERS[0], stop = f.x + FLOWER.outerHalf + ROBOT_DEFAULTS.length / 2;

test('a full FLOWER gives up its first POLLEN more slowly than its last', async () => {
  const waits = [];
  for (const count of [4, 1]) {
    const sim = await makeSim('none', {x: stop + 0.002, y: f.y, heading: Math.PI});
    for (let i = 0; i < count; i++) spawnPiece(sim.ctx, 'pollen', {x: f.x, y: f.y, z: POLLEN_RADIUS * (1 + 2 * i)});
    run(sim, 30);
    let n = 1;
    while (step(sim, {intake}).taken === 0 && n < 100) n++;
    waits.push(n);
    sim.dispose();
  }
  assert.ok(waits[0] >= waits[1] + 2, `${waits} steps`);
});

test('driving the ramp in faster throws the FLOWER stack higher', async () => {
  const rise = [];
  for (const speed of [0.2, 1.2]) {
    const sim = await makeSim('none', {x: stop + 0.3, y: f.y, heading: Math.PI});
    for (let i = 0; i < 4; i++) spawnPiece(sim.ctx, 'pollen', {x: f.x, y: f.y, z: POLLEN_RADIUS * (1 + 2 * i)});
    let top = 0;
    for (let i = 0; i < 200; i++) {
      const r = step(sim, {drive: {vx: -speed, vy: 0, omega: 0}, intake: {...intake, room: 0}});
      top = Math.max(top, ...r.pollen.map((p) => p[2]));
    }
    rise.push(top - 7 * POLLEN_RADIUS);
    sim.dispose();
  }
  assert.ok(rise[0] < 0.006 && rise[1] > 0.02, `${rise} m`);
});

test('floor bounce and rolling settings reach the field and are checked', async () => {
  const peak = async (floorBounce) => {
    const sim = await tuned({floorBounce});
    spawnPiece(sim.ctx, 'pollen', {x: -0.9, y: 1.2, z: 0.7});
    run(sim, 38);
    let top = 0;
    for (let i = 0; i < 40; i++) top = Math.max(top, step(sim).pollen[0][2]);
    sim.dispose();
    return top;
  };
  assert.ok(await peak(0.7) > await peak(0.3) + 0.1);
  const sim = new Simulation(await loadRapier());
  assert.match(handleLine(sim, '{"op":"init","tuning":{"floorBounce":2}}').reply.error, /floorBounce/);
  assert.equal(handleLine(sim, '{"op":"init","tuning":{"rollDecel":0.4,"seed":3}}').reply.ok, true);
  assert.equal(sim.ctx.tuning.rollDecel, 0.4);
  sim.dispose();
});
