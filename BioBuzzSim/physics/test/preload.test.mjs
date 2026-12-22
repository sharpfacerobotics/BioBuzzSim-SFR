// Preload: POLLEN already on the robot are left out of the sideline rack on the robot's side.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {loadRapier, Simulation} from '../sim.mjs';
import {handleLine} from '../protocol.mjs';

const RACK_Y = 1.85; // sideline rows sit just outside the wall at |y| ~ 1.89; nothing else is that far out in y
const RACK_X = (j) => 0.6708 + j * 0.07112; // team: PollenScene sideline x

async function start(req) {
  const sim = new Simulation(await loadRapier());
  const init = handleLine(sim, JSON.stringify({op: 'init', pieces: 'field', ...req})).reply;
  const reply = init.ok ? handleLine(sim, JSON.stringify({op: 'step', dt: 0.01})).reply : init;
  sim.dispose();
  return reply;
}

/** Sideline POLLEN on one side (+1 / -1), sorted by |x|. */
const rack = (pollen, side) => pollen.filter((p) => side * p[1] > RACK_Y && side * p[0] > 0)
  .map((p) => Math.abs(p[0])).sort((a, b) => a - b);

test('preload 0 (or absent) leaves all 40 POLLEN on the field', async () => {
  for (const req of [{robot: {y: -1}}, {robot: {y: 1}, preload: 0}]) {
    const reply = await start(req);
    assert.equal(reply.pollen.length, 40);
    assert.equal(rack(reply.pollen, 1).length, 8);
    assert.equal(rack(reply.pollen, -1).length, 8);
  }
});

for (const [y, side] of [[1.2, 1], [0, 1], [-1.2, -1]]) {
  test(`preload 4 with the robot at y = ${y} empties the first four slots of the ${side > 0 ? '+Y' : '-Y'} rack`, async () => {
    const reply = await start({robot: {x: -1.2, y}, preload: 4});
    assert.equal(reply.pollen.length, 36, 'field POLLEN + 4 on board = 40');
    const near = rack(reply.pollen, side), far = rack(reply.pollen, -side);
    assert.equal(far.length, 8, 'the other rack is full');
    assert.equal(near.length, 4);
    for (let j = 0; j < 4; j++) assert.ok(Math.abs(near[j] - RACK_X(j + 4)) < 0.002, `slot ${j + 4} remains`);
  });
}

test('preload 2 leaves slots 0 and 1 empty', async () => {
  const near = rack((await start({robot: {y: -0.5}, preload: 2})).pollen, -1);
  assert.equal(near.length, 6);
  assert.ok(Math.abs(near[0] - RACK_X(2)) < 0.002);
});

test('invalid preload counts are refused', async () => {
  for (const preload of [-1, 5, 1.5, '2', null, true]) {
    const reply = await start({robot: {y: 1}, preload});
    assert.equal(reply.ok, false, `preload ${JSON.stringify(preload)}`);
    assert.match(reply.error, /preload/);
  }
});
