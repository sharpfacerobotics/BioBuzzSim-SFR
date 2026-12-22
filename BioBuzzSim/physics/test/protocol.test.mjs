// The bridge as Java runs it: a child process speaking JSON lines on stdin/stdout.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {fileURLToPath} from 'node:url';
import {createInterface} from 'node:readline';

const BRIDGE = fileURLToPath(new URL('../bridge.mjs', import.meta.url));

/** Send each request, collect exactly one reply per line, then wait for the process to end. */
async function converse(requests) {
  const child = spawn(process.execPath, [BRIDGE], {stdio: ['pipe', 'pipe', 'pipe']});
  let stderr = '';
  child.stderr.on('data', (d) => { stderr += d; });
  const replies = [];
  const lines = createInterface({input: child.stdout});
  lines.on('line', (line) => replies.push(JSON.parse(line)));
  for (const r of requests) child.stdin.write(`${typeof r === 'string' ? r : JSON.stringify(r)}\n`);
  child.stdin.end();
  const code = await new Promise((resolve) => child.on('close', resolve));
  return {replies, code, stderr};
}

const robot = {length: 0.4064, width: 0.4064, height: 0.33, mass: 14.5, x: -1.2, y: -1.2, heading: 0};

test('round trip: init, step, errors, reset, quit', async () => {
  const {replies, code, stderr} = await converse([
    {op: 'step', dt: 0.01},
    {op: 'init', robot, pieces: 'field'},
    {op: 'step', dt: 0.01, drive: {vx: 0.5, vy: 0, omega: 0}, intake: {power: 1, room: 4, mouth: {x: 0.265, y: 0, halfWidth: 0.127}, ramp: false},
      launches: [{x: -1.2, y: -1.2, z: 0.3, vx: 1, vy: 0, vz: 3}], ejects: [], futureKey: 'ignored'},
    'not json',
    {op: 'step', dt: 0},
    {op: 'step', dt: 0.01, drive: {vx: 'fast'}},
    {op: 'fly'},
    {op: 'reset', robot, pieces: 'none'},
    {op: 'step', dt: 0.02},
    {op: 'quit'},
    {op: 'step', dt: 0.01},
  ]);
  assert.equal(code, 0);
  assert.equal(stderr, '', 'nothing on stderr, not even the Rapier init warning');
  assert.equal(replies.length, 10, 'one reply per request up to and including quit');
  assert.deepEqual(replies[0], {ok: false, error: 'step before init'});
  const init = replies[1];
  assert.equal(init.ok, true);
  assert.equal(init.protocol, 'biobuzz-bridge-1');
  assert.deepEqual(init.tags.map((t) => t.id), Array.from({length: 16}, (_, i) => 30 + i));
  for (const t of init.tags) for (const k of ['c', 'n', 'u']) assert.equal(t[k].length, 3);
  const s = replies[2];
  assert.equal(s.ok, true);
  assert.equal(s.t, 0.01);
  for (const k of ['x', 'y', 'heading', 'vx', 'vy', 'omega', 'contact', 'pushNewtons']) assert.ok(k in s.robot, k);
  assert.equal(s.pollen.length, 41, '40 field POLLEN plus one launched');
  assert.equal(s.redNectar.length, 8);
  assert.equal(s.blueNectar.length, 8);
  assert.equal(s.taken, 0);
  assert.deepEqual(Object.keys(s.hives).sort(), ['blue', 'red']);
  assert.equal(s.hives.red.state, 'rest');
  assert.deepEqual(s.scored.red, {cellPollen: 0, cellNectar: 3, tips: 0});
  assert.deepEqual(s.scored.blue, {cellPollen: 0, cellNectar: 3, tips: 0});
  assert.equal(s.tags.length, 16);
  for (const bad of replies.slice(3, 7)) assert.equal(bad.ok, false, JSON.stringify(bad));
  assert.match(replies[4].error, /dt/);
  assert.match(replies[5].error, /drive\.vx/);
  assert.equal(replies[7].ok, true);
  assert.equal(replies[8].t, 0.02, 'reset restarts the clock');
  assert.equal(replies[8].pollen.length, 0);
  assert.deepEqual(replies[9], {ok: true});
});

test('the helper exits cleanly when stdin closes without quit', async () => {
  const {replies, code} = await converse([{op: 'init', robot, pieces: 'none'}]);
  assert.equal(code, 0);
  assert.equal(replies.length, 1);
});
