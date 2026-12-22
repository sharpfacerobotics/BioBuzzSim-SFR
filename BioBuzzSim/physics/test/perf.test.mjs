// Speed: a full protocol step (10 ms, two substeps) with every piece on the field, robot driving and pieces flying.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {loadRapier, Simulation} from '../sim.mjs';
import {handleLine} from '../protocol.mjs';

const BUDGET_MS = 2;

test(`a full step with every piece can average under ${BUDGET_MS} ms`, async (t) => {
  const sim = new Simulation(await loadRapier());
  handleLine(sim, JSON.stringify({op: 'init', robot: {x: -1.2, y: -1.2}, pieces: 'field'}));
  const lines = [];
  for (let i = 0; i < 1000; i++) {
    const req = {op: 'step', dt: 0.01, drive: {vx: 0.4 * Math.cos(i / 80), vy: 0.4 * Math.sin(i / 80), omega: 0.3},
      intake: {power: 1, room: 4, mouth: {x: 0.265, y: 0, halfWidth: 0.127}}};
    if (i % 40 === 0) req.launches = [{x: -1.2, y: -1.2, z: 0.3, vx: 1, vy: 1.2, vz: 5}];
    lines.push(JSON.stringify(req));
  }
  for (const line of lines.slice(0, 100)) handleLine(sim, line); // warm up the JIT
  // Judge the quietest 100-step stretch, so other programs sharing the computer cannot fail the test.
  const means = [];
  for (let from = 100; from < lines.length; from += 100) {
    const start = process.hrtime.bigint();
    for (const line of lines.slice(from, from + 100)) JSON.stringify(handleLine(sim, line).reply);
    means.push(Number(process.hrtime.bigint() - start) / 1e6 / 100);
  }
  const best = Math.min(...means);
  t.diagnostic(`mean step ${best.toFixed(3)} ms in the quietest stretch, ${Math.max(...means).toFixed(3)} ms in the busiest`);
  sim.dispose();
  assert.ok(best < BUDGET_MS, `${best.toFixed(3)} ms`);
});
