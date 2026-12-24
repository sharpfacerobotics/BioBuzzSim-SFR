import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {existsSync, mkdirSync, mkdtempSync, readFileSync, realpathSync, rmSync, symlinkSync, writeFileSync} from 'node:fs';
import {createServer, get} from 'node:http';
import {tmpdir} from 'node:os';
import path from 'node:path';
import {createInterface} from 'node:readline';
import test from 'node:test';
import {fileURLToPath} from 'node:url';
import {inflateSync} from 'node:zlib';
import {EMPTY, LIMELIGHT, WEBCAM} from './helpers.mjs';

const PROGRAM = fileURLToPath(new URL('../camera.mjs', import.meta.url));
const {tags: _, ...WORLD} = EMPTY;
const FRAME = {op: 'frame', t: 1.25, camera: 'limelight', robot: {x: 1.4, y: -0.44, heading: Math.PI}, ...WORLD};
const INIT = {op: 'init', mjpegPort: 0, cameras: [LIMELIGHT, WEBCAM]};

/** Run the real program in its own folder. */
function start(t) {
  const outer = realpathSync(mkdtempSync(path.join(tmpdir(), 'biobuzz-camera-')));
  const cwd = path.join(outer, 'work');
  mkdirSync(cwd);
  const program = spawn(process.execPath, [PROGRAM], {cwd});
  let errors = '';
  program.stderr.on('data', (d) => { errors += d; });
  const lines = createInterface({input: program.stdout})[Symbol.asyncIterator]();
  const exited = new Promise((done) => program.once('exit', done));
  t.after(async () => {
    program.kill();
    await exited; // Windows cannot delete the folder of a running program.
    rmSync(outer, {recursive: true, force: true});
  });
  return {
    cwd, outer, errors: () => errors,
    async ask(request) {
      program.stdin.write(`${typeof request === 'string' ? request : JSON.stringify(request)}\n`);
      return JSON.parse((await lines.next()).value);
    },
    closed: () => exited,
  };
}

test('init, frame, snapshot and quit answer as the protocol says', async (t) => {
  const helper = start(t);
  assert.deepEqual(await helper.ask(INIT), {ok: true, protocol: 'biobuzz-camera-1'});
  const tags = await helper.ask(FRAME);
  assert.deepEqual(Object.keys(tags), ['ok', 't', 'detections', 'ms']);
  assert.equal(tags.t, 1.25);
  assert.ok(tags.detections.length > 0);
  assert.deepEqual(Object.keys(tags.detections[0]), ['id', 'corners', 'txDeg', 'tyDeg', 'ta', 'pose']);
  assert.deepEqual(Object.keys(tags.detections[0].pose), ['x', 'y', 'z', 'rx', 'ry', 'rz']);
  const blobs = await helper.ask({...FRAME, camera: 'webcam', robot: {x: -1.5, y: -1.3, heading: 0}, pollen: [[-0.6, -1.3, 0.0355]]});
  assert.deepEqual(Object.keys(blobs.detections), ['red', 'blue', 'yellow']);
  assert.deepEqual(Object.keys(blobs.detections.yellow[0]), ['cx', 'cy', 'w', 'h', 'angleDeg', 'area']);
  assert.deepEqual(await helper.ask({op: 'snapshot', camera: 'limelight', file: 'shots/one.png'}), {ok: true});
  const png = readFileSync(path.join(helper.cwd, 'shots/one.png'));
  assert.deepEqual([png.readUInt32BE(16), png.readUInt32BE(20)], [640, 480]);
  const size = png.readUInt32BE(33);
  assert.equal(inflateSync(png.subarray(41, 41 + size)).length, (640 * 3 + 1) * 480);
  assert.deepEqual(await helper.ask({op: 'quit'}), {ok: true});
  assert.equal(await helper.closed(), 0);
});

test('the same request twice gives identical pixels and detections', async (t) => {
  const helper = start(t);
  await helper.ask(INIT);
  const request = {...FRAME, pollen: [[0.3, -0.4, 0.5]]};
  const first = await helper.ask(request);
  await helper.ask({op: 'snapshot', camera: 'limelight', file: 'a.png'});
  await helper.ask({...request, robot: {x: 0.2, y: 0.9, heading: 2}});
  const second = await helper.ask(request);
  await helper.ask({op: 'snapshot', camera: 'limelight', file: 'b.png'});
  assert.deepEqual(second.detections, first.detections);
  assert.ok(readFileSync(path.join(helper.cwd, 'a.png')).equals(readFileSync(path.join(helper.cwd, 'b.png'))));
});

test('bad requests get an error and the helper keeps running', async (t) => {
  const helper = start(t);
  assert.match((await helper.ask(FRAME)).error, /init first/);
  await helper.ask(INIT);
  const bad = [{...FRAME, lamp:'__proto__'}, {...FRAME, lamp:5}, '{nope', '[]', 'null', {op: 'dance'}, {...FRAME, camera: 'nobody'}, {...FRAME, camera: '__proto__'}, {...FRAME, t: 'now'},
    {...FRAME, robot: {x: 0, y: 0}}, {...FRAME, pollen: [[1, 2]]}, {...FRAME, pollen: 'many'}, {...FRAME, hives: {red: {angle: 0}}},
    {...FRAME, tags: [{id: 9999, c: [0, 0, 0], n: [1, 0, 0], u: [0, 0, 1], size: 1}]},
    {...FRAME, tags: [{id: 30, c: [0, 0, 0], n: [0, 0, 0], u: [0, 0, 1], size: 1}]},
    {op: 'init', cameras: []}, {...INIT, cameras: [{...LIMELIGHT, width: 1e9}]}, {...INIT, cameras: [LIMELIGHT, LIMELIGHT]},
    {...INIT, cameras: [{...LIMELIGHT, name: '<script>'}]}, {...INIT, mjpegPort: 70000}];
  for (const request of bad) {
    const reply = await helper.ask(request);
    assert.equal(reply.ok, false, JSON.stringify(request));
    assert.ok(reply.error);
  }
  assert.equal((await helper.ask(FRAME)).ok, true, 'a refused init leaves the old cameras in place');
});

test('snapshots cannot leave the working directory', async (t) => {
  const helper = start(t);
  await helper.ask(INIT);
  assert.match((await helper.ask({op: 'snapshot', camera: 'limelight', file: 'early.png'})).error, /not drawn/);
  await helper.ask(FRAME);
  symlinkSync(helper.outer, path.join(helper.cwd, 'out'));
  writeFileSync(path.join(helper.outer, 'victim.png'), 'keep');
  symlinkSync(path.join(helper.outer, 'victim.png'), path.join(helper.cwd, 'link.png'));
  const files = ['../escape.png', 'a/../../escape.png', path.join(helper.outer, 'escape.png'), 'out/escape.png', 'out/new/escape.png',
    'link.png', 'C:\\escape.png', 'notes.txt', '', '.', 'nul\0.png', 7, null];
  for (const file of files) assert.equal((await helper.ask({op: 'snapshot', camera: 'limelight', file})).ok, false, String(file));
  assert.equal(existsSync(path.join(helper.outer, 'escape.png')), false);
  assert.equal(existsSync(path.join(helper.outer, 'new')), false);
  assert.equal(readFileSync(path.join(helper.outer, 'victim.png'), 'utf8'), 'keep');
});

/** A port nothing is using right now. */
const freePort = () => new Promise((done) => {
  const server = createServer().listen(0, '127.0.0.1', () => {
    const {port} = /** @type {import('node:net').AddressInfo} */ (server.address());
    server.close(() => done(port));
  });
});

test('the live view lists the cameras and streams JPEG pictures, to local names only', async (t) => {
  const helper = start(t), port = await freePort();
  assert.equal((await helper.ask({...INIT, mjpegPort: port})).ok, true);
  const html = await (await fetch(`http://127.0.0.1:${port}/`)).text();
  assert.match(html, /src="\/limelight"[\s\S]*src="\/webcam"/);
  const foreign = await new Promise((done) => get({port, host: '127.0.0.1', headers: {host: 'evil.example'}}, (res) => {
    res.resume();
    done(res.statusCode);
  }));
  assert.equal(foreign, 403);
  const stop = new AbortController();
  const response = await fetch(`http://127.0.0.1:${port}/limelight`, {signal: stop.signal});
  assert.match(response.headers.get('content-type') ?? '', /multipart\/x-mixed-replace/);
  await helper.ask(FRAME);
  const {value} = await response.body.getReader().read();
  assert.match(Buffer.from(value).toString('latin1'), /Content-Type: image\/jpeg/);
  stop.abort();
});

test('a taken port costs only the live view', async (t) => {
  const helper = start(t), blocker = createServer();
  const port = await new Promise((done) => blocker.listen(0, '127.0.0.1', () => done(/** @type {any} */ (blocker.address()).port)));
  t.after(() => blocker.close());
  assert.equal((await helper.ask({...INIT, mjpegPort: port})).ok, true);
  assert.equal((await helper.ask(FRAME)).ok, true);
  assert.match(helper.errors(), /no live view/);
});


test('frame lamp affects the snapshot and follows the chassis separately from the lens', async (t) => {
  const helper=start(t);
  await helper.ask(INIT);
  const picture=async (lamp,heading)=>{
    // An airborne pollen in the upward-looking lens. The perimeter is below its view.
    const request={...FRAME, robot:{x:1.4,y:-.76,heading:0}, chassis:[1.4,-.76,heading],
      pollen:[[1.69,-.76,.38]], lamp};
    assert.equal((await helper.ask(request)).ok,true);
    await helper.ask({op:'snapshot',camera:'limelight',file:'lamp.png'});
    return readFileSync(path.join(helper.cwd,'lamp.png'));
  };
  const original=await picture(undefined,0), active=await picture('BLUE',0);
  assert.ok(!active.equals(original));
  assert.ok(!active.equals(await picture('BLUE',Math.PI)));
  assert.ok(original.equals(await picture('OFF',0)));
});
