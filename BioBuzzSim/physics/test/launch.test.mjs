// Shots at a HIVE's upward CELL. Its open end faces outward and up 30 degrees (manual figs 9-9, 9-10),
// so a shot from outside the HIVE toward the open end can score; one at the closed end or roof cannot.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {makeSim, run, step} from './helpers.mjs';
import {hivePivot} from '../shapes.mjs';

const SPEEDS = Array.from({length: 36}, (_, i) => Math.round((4 + i * 0.1) * 10) / 10); // 4.0 .. 7.5 m/s
const RELEASE_X = 1.45; // |x| of the release point, 0.3 m up (team: release height about 0.299 m), robot just behind it
// Red's upward CELL at the start is on the audience side (+X), blue's on the far side (-X).
const OPEN_SIDE = {red: 1, blue: -1};

/** Which speeds score in `color`'s upward CELL, shooting along X from side `from` (+1 or -1) at `degrees`. */
async function sweep(color, from, degrees) {
  const y = hivePivot(color).y, a = (degrees * Math.PI) / 180, out = [];
  for (const speed of SPEEDS) {
    const sim = await makeSim('none', {x: from * (RELEASE_X - 0.05), y, heading: from > 0 ? Math.PI : 0});
    step(sim, {launches: [{x: from * RELEASE_X, y, z: 0.3, vx: -from * speed * Math.cos(a), vy: 0, vz: speed * Math.sin(a)}]});
    const reply = run(sim, 500); // flight about 1 s, then it rolls to rest against the back wall
    out.push(reply.scored[color].cellPollen === 1 && reply.hives[color].state === 'rest');
    sim.dispose();
  }
  return out;
}

for (const color of ['red', 'blue']) {
  test(`${color}: shots at 60 degrees toward the open end land over one contiguous band of speeds`, async (t) => {
    const lands = await sweep(color, OPEN_SIDE[color], 60);
    const first = lands.indexOf(true), last = lands.lastIndexOf(true);
    assert.ok(first > 0, 'some speeds land, and the slowest (clearly short) does not');
    assert.ok(last < SPEEDS.length - 1, 'the fastest (clearly long) does not land');
    assert.ok(lands.slice(first, last + 1).every(Boolean), `contiguous band: ${lands.map(Number).join('')}`);
    const width = SPEEDS[last] - SPEEDS[first];
    t.diagnostic(`${color} band ${SPEEDS[first].toFixed(1)}..${SPEEDS[last].toFixed(1)} m/s (${width.toFixed(1)} m/s wide at 0.1 resolution)`);
    assert.ok(width >= 0.5, `band ${width.toFixed(1)} m/s`);
  });

  test(`${color}: shots at the closed end and roof never score`, async () => {
    for (const degrees of [50, 55]) {
      const lands = await sweep(color, -OPEN_SIDE[color], degrees);
      assert.ok(!lands.some(Boolean), `${degrees} deg: ${lands.map(Number).join('')}`);
    }
  });
}

test('air resistance changes the real bridge trajectory and gives way to rolling resistance', async () => {
  const sim = await makeSim('none', {x: -1.1, y: 1.2, heading: 0});
  const shot = {x: -1.1, y: 1.2, z: .31, vx: 1.6, vy: 0, vz: 5};
  assert.throws(() => step(sim, {launches: [{...shot, dragPerMeter: -1}]}), /dragPerMeter/);
  step(sim, {launches: [{...shot, dragPerMeter: 0}, {...shot, y: 1.45, dragPerMeter: .1}]});
  run(sim, 39);
  const [free, drag] = sim.ctx.pieces;
  assert.ok(free.body.translation().x > drag.body.translation().x + .025);
  assert.ok(free.body.translation().z > drag.body.translation().z + .05);
  run(sim, 120);
  assert.ok(drag.body.linearDamping() > .2);
  assert.ok(free.body.linearDamping() > .2);
  sim.dispose();
});
