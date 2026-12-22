// HIVE calibration (field guide 12.3), manual geometry, staged NECTAR and live tags.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {makeSim, run, loadCell} from './helpers.mjs';
import {HIVE} from '../constants.mjs';
import {rotate} from '../geometry.mjs';
import {cellFrames, cellToField, hiveBoxes, hivePivot, tagPoses} from '../shapes.mjs';

const CASES = [
  {nectar: 3, pollen: 3, state: 'tipped'},
  {nectar: 3, pollen: 2, state: 'rest'},
  {nectar: 0, pollen: 8, state: 'tipped'},
  {nectar: 0, pollen: 7, state: 'rest'},
];

for (const color of ['red', 'blue']) {
  for (const c of CASES) {
    test(`${color} HIVE: ${c.nectar} NECTAR + ${c.pollen} POLLEN in the upward CELL -> ${c.state}`, async () => {
      const sim = await makeSim('none', {x: 1.2, y: 1.2});
      loadCell(sim, color, c.nectar, c.pollen);
      const reply = run(sim, 400);
      const hive = reply.hives[color];
      assert.equal(hive.state, c.state);
      const alt = color === 'blue' ? Math.PI / 3 : -Math.PI / 3;
      if (c.state === 'tipped') {
        assert.ok(Math.abs(hive.angle - alt) < 0.03, `rests on the alternate stop pad, angle ${hive.angle}`);
        assert.equal(reply.scored[color].tips, 1);
      } else {
        assert.ok(Math.abs(hive.angle) < 0.03, `stays on the resting stop pad, angle ${hive.angle}`);
        assert.equal(reply.scored[color].cellPollen, c.pollen);
        assert.equal(reply.scored[color].cellNectar, c.nectar);
        assert.equal(reply.scored[color].tips, 0);
      }
      sim.dispose();
    });
  }
}

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
/** Tags a camera at `eye` can see the printed side of: the face points toward the camera. */
const visibleFrom = (tags, eye) => tags.filter((t) => dot(t.n, [eye[0] - t.c[0], eye[1] - t.c[1], eye[2] - t.c[2]]) > 0).map((t) => t.id);
/** Tag ids in order of increasing FTC Y (manual fig 9-17). */
const ORDER = {red: {audience: [34, 35, 36, 37], far: [33, 32, 31, 30]}, blue: {audience: [38, 39, 40, 41], far: [45, 44, 43, 42]}};

test('tags: all 16 ids, unit normals and up vectors, in every reply', async () => {
  const sim = await makeSim('field');
  const reply = run(sim, 1);
  assert.deepEqual(reply.tags.map((t) => t.id), Array.from({length: 16}, (_, i) => 30 + i));
  for (const t of reply.tags) {
    assert.ok(Math.abs(Math.hypot(...t.n) - 1) < 1e-3 && Math.abs(Math.hypot(...t.u) - 1) < 1e-3);
    assert.ok(Math.abs(dot(t.n, t.u)) < 1e-3, 'u lies in the tag plane');
    assert.equal(t.size, 0.08255);
  }
  sim.dispose();
});

test('tags: order along Y, under the CELL floors, top edge outward along the arm', async () => {
  for (const color of ['red', 'blue']) {
    const tags = tagPoses(color, 0), byId = new Map(tags.map((t) => [t.id, t])), pivot = hivePivot(color);
    for (const [side, list] of Object.entries(ORDER[color])) {
      const cluster = list.map((id) => byId.get(id));
      for (let i = 1; i < 4; i++) assert.ok(cluster[i].c[1] > cluster[i - 1].c[1], `${color} ${side}: ${list} by increasing Y`);
      const sx = side === 'audience' ? 1 : -1;
      for (const t of cluster) {
        assert.ok(sx * t.c[0] > 0.2, `${t.id} on the ${side} CELL`);
        assert.ok(t.n[2] < -0.85, `${t.id} printed side faces down`);
        assert.ok(sx * t.u[0] > 0.8, `${t.id} top edge points outward along the arm`);
        assert.ok(Math.abs(t.c[1] - pivot.y) < 0.2, `${t.id} within the CELL width`);
      }
    }
  }
});

for (const color of ['red', 'blue']) {
  test(`${color} tags: a tip hides the upward CELL's cluster and shows the other one`, async () => {
    // Cameras low and outside the HIVE at each end of the arm, in line with it (as a robot's camera would be).
    // Each CELL's cluster is checked only from its own end; occlusion by the HIVE itself is not modelled here.
    const y = hivePivot(color).y, audience = [2.0, y, 0.3], far = [-2.0, y, 0.3];
    const up = color === 'red' ? ORDER[color].audience : ORDER[color].far;
    const down = color === 'red' ? ORDER[color].far : ORDER[color].audience;
    const upEye = color === 'red' ? audience : far, downEye = color === 'red' ? far : audience;
    const sim = await makeSim('none', {x: 1.5, y: 1.2});
    const before = run(sim, 1).tags.filter((t) => [...up, ...down].includes(t.id));
    assert.deepEqual(visibleFrom(before, upEye).filter((id) => up.includes(id)).sort(), [...up].sort(), 'upward CELL cluster seen from its side');
    assert.deepEqual(visibleFrom(before, downEye).filter((id) => down.includes(id)), [], 'lower CELL cluster faces away');
    loadCell(sim, color, 0, 12);
    const reply = run(sim, 400);
    assert.equal(reply.hives[color].state, 'tipped');
    const after = reply.tags.filter((t) => [...up, ...down].includes(t.id));
    assert.deepEqual(visibleFrom(after, upEye).filter((id) => up.includes(id)), [], 'previous cluster now hidden');
    assert.deepEqual(visibleFrom(after, downEye).filter((id) => down.includes(id)).sort(), [...down].sort(), 'other cluster now seen');
    sim.dispose();
  });
}

/** Arm tilt from level in degrees, positive when the audience (+X) end is up. */
function armTilt(color, angle) {
  const cell = cellFrames(color).A;
  const a = cellToField(color, angle, cell, {x: 0, y: 0, z: 0}), b = cellToField(color, angle, cell, {x: 1, y: 0, z: 0});
  return ((Math.asin(b.z - a.z) * 180) / Math.PI) * Math.sign(b.x - a.x);
}

for (const color of ['red', 'blue']) {
  test(`${color}: rest and tipped positions are 30 degrees either side of level (manual fig 9-10)`, async () => {
    const sim = await makeSim('none', {x: 1.5, y: 1.2});
    const rest = run(sim, 100).hives[color].angle;
    loadCell(sim, color, 0, 12);
    const tipped = run(sim, 400).hives[color].angle;
    const r = armTilt(color, rest), t = armTilt(color, tipped);
    assert.ok(Math.abs(Math.abs(r) - 30) < 1 && Math.abs(Math.abs(t) - 30) < 1 && Math.sign(r) === -Math.sign(t), `rest ${r}, tipped ${t}`);
    assert.equal(Math.sign(r), color === 'red' ? 1 : -1, 'upward CELL at the start: red audience side, blue far side');
    sim.dispose();
  });
}

test('manual fig 9-10 heights: opening bottom 1.359, top 1.666, lowest point 0.777 (within 0.03)', () => {
  for (const color of ['red', 'blue']) {
    const cell = cellFrames(color).A;
    const bottom = cellToField(color, 0, cell, {x: HIVE.cellLength, y: 0, z: 0}).z;
    const top = cellToField(color, 0, cell, {x: HIVE.cellLength, y: 0, z: HIVE.peakHeight}).z;
    let lowest = Infinity;
    for (const b of hiveBoxes(color, 0)) {
      for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1]) {
        lowest = Math.min(lowest, b.center.z + rotate(b.quat, {x: sx * b.half.x, y: sy * b.half.y, z: sz * b.half.z}).z);
      }
    }
    assert.ok(Math.abs(bottom - 1.359) < 0.03, `${color} opening bottom ${bottom}`);
    assert.ok(Math.abs(top - 1.666) < 0.03, `${color} opening top ${top}`);
    assert.ok(Math.abs(lowest - 0.777) < 0.03, `${color} lowest point ${lowest}`);
  }
});

test('staged NECTAR stay put in the upward CELLs for 10 s', async () => {
  const sim = await makeSim('field', {x: 1.5, y: -1.2});
  const first = run(sim, 1);
  const last = run(sim, 1000);
  for (const kind of ['redNectar', 'blueNectar']) {
    for (let i = 0; i < 3; i++) {
      const [a, b] = [first[kind][i], last[kind][i]];
      assert.ok(Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) < 0.01, `${kind} ${i}: ${a} -> ${b}`);
    }
  }
  for (const color of ['red', 'blue']) {
    assert.equal(last.hives[color].state, 'rest');
    assert.deepEqual(last.scored[color], {cellPollen: 0, cellNectar: 3, tips: 0});
  }
  sim.dispose();
});

test('a tipped HIVE spills its load onto the floor and leaves the opposite cell empty', async () => {
  for (const color of ['red', 'blue']) {
    const sim = await makeSim('none', {x: 1.5, y: -1.2});
    loadCell(sim, color, 3, 3);
    const result = run(sim, 800);
    assert.deepEqual(result.scored[color], {tips: 1, cellPollen: 0, cellNectar: 0});
    assert.equal(result.pollen.length, 3);
    assert.equal(result[color+'Nectar'].length, 3);
    for (const p of [...result.pollen,...result[color+'Nectar']]) assert.ok(p[2] < .06);
    sim.dispose();
  }
});
