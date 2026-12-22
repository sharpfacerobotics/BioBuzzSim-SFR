// Same script twice -> byte-identical replies (fresh worlds, no randomness, no wall clock).
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {loadRapier, Simulation} from '../sim.mjs';
import {handleLine} from '../protocol.mjs';

function script() {
  const lines = [JSON.stringify({op: 'init', robot: {x: -1.2, y: -0.6, heading: Math.PI}, pieces: 'field'})];
  for (let i = 0; i < 400; i++) {
    const req = {
      op: 'step', dt: 0.01,
      drive: {vx: -0.3 * Math.cos(i / 60), vy: 0.2 * Math.sin(i / 40), omega: 0.4 * Math.sin(i / 90)},
      intake: {power: i % 100 < 70 ? 1 : -1, room: 4, mouth: {x: 0.265, y: 0, halfWidth: 0.127}, ramp: i > 200},
    };
    if (i % 50 === 25) req.launches = [{x: -1, y: -0.6, z: 0.3, vx: 1.3, vy: 0.1, vz: 5}];
    if (i % 80 === 40) req.ejects = [{x: -1.4, y: -0.6, z: 0.05, vx: -0.6, vy: 0, vz: 0.4}];
    if (i === 300) req.place = {x: 1, y: -1, heading: 1};
    lines.push(JSON.stringify(req));
  }
  return lines;
}

async function play() {
  const sim = new Simulation(await loadRapier());
  const out = script().map((line) => JSON.stringify(handleLine(sim, line).reply));
  sim.dispose();
  return out;
}

test('the same script twice gives identical replies', async () => {
  const a = await play(), b = await play();
  assert.equal(a.length, 401);
  for (const reply of a) assert.ok(JSON.parse(reply).ok, reply.slice(0, 200));
  for (let i = 0; i < a.length; i++) assert.equal(a[i], b[i], `reply ${i} differs`);
});
