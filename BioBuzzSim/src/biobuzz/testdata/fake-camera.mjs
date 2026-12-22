// Test stand-in for BioBuzzSim/camera/camera.mjs (biobuzz-camera-1). It draws nothing: tags and blobs
// come from the same pinhole geometry the picture would show. Used only while the real helper is
// absent. Wrappers set globalThis.FAKE_CAMERA = {slowMs, dieAfter} to test a slow or dying camera.
import readline from 'node:readline';

const opts = globalThis.FAKE_CAMERA || {};
const cams = {};
let served = 0;
const R = {pollen: 0.0355, nectar: 0.0455};

function view(cam, robot, p) {
  const m = cam.mount, c = Math.cos(robot.heading), s = Math.sin(robot.heading);
  const at = [robot.x + m.x * c - m.y * s, robot.y + m.x * s + m.y * c, m.z];
  const h = robot.heading + m.yaw, dx = p[0] - at[0], dy = p[1] - at[1], dz = p[2] - at[2];
  const f = dx * Math.cos(h) + dy * Math.sin(h), l = -dx * Math.sin(h) + dy * Math.cos(h);
  return {fwd: f * Math.cos(m.pitch) + dz * Math.sin(m.pitch), up: -f * Math.sin(m.pitch) + dz * Math.cos(m.pitch),
    right: -l, d: [dx, dy, dz]};
}

function tags(cam, m) {
  const out = [], hh = cam.hfovDeg * Math.PI / 360, hv = (cam.vfovDeg || cam.hfovDeg * cam.height / cam.width) * Math.PI / 360;
  for (const t of m.tags || []) {
    const v = view(cam, m.robot, t.c), range = Math.hypot(...v.d);
    if (range > 3.5 || v.fwd <= 0) continue;
    const facing = -(t.n[0] * v.d[0] + t.n[1] * v.d[1] + t.n[2] * v.d[2]) / range;
    if (facing < Math.cos(75 * Math.PI / 180)) continue;
    const tx = Math.atan2(v.right, v.fwd), ty = Math.atan2(v.up, v.fwd);
    if (Math.abs(tx) > hh || Math.abs(ty) > hv) continue;
    const ta = 100 * t.size * t.size * facing / (range * range) / (4 * Math.tan(hh) * Math.tan(hv));
    out.push({id: t.id, corners: [], txDeg: tx * 180 / Math.PI, tyDeg: ty * 180 / Math.PI, ta,
      pose: {x: 0, y: 0, z: range, rx: 0, ry: 0, rz: 0}});
  }
  return out;
}

function blobs(cam, m) {
  const fpx = cam.width / 2 / Math.tan(cam.hfovDeg * Math.PI / 360), out = {red: [], blue: [], yellow: []};
  const add = (list, pieces, r) => {
    for (const p of pieces || []) {
      const v = view(cam, m.robot, p);
      if (v.fwd <= 0.05) continue;
      const cx = cam.width / 2 + fpx * v.right / v.fwd, cy = cam.height / 2 - fpx * v.up / v.fwd, w = 2 * fpx * r / v.fwd;
      if (cx < 0 || cx >= cam.width || cy < 0 || cy >= cam.height) continue;
      list.push({cx, cy, w, h: w, angleDeg: 0, area: Math.PI * w * w / 4});
    }
  };
  add(out.yellow, m.pollen, R.pollen);
  add(out.red, m.redNectar, R.nectar);
  add(out.blue, m.blueNectar, R.nectar);
  for (const k of Object.keys(out)) out[k].sort((a, b) => b.area - a.area);
  return out;
}

function sleep(ms) { Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms); }

readline.createInterface({input: process.stdin}).on('line', (line) => {
  let reply;
  try {
    const m = JSON.parse(line);
    if (m.op === 'init') {
      for (const c of m.cameras) cams[c.name] = c;
      reply = {ok: true, protocol: 'biobuzz-camera-1'};
    } else if (m.op === 'frame') {
      const start = Date.now(), cam = cams[m.camera];
      if (!cam) throw new Error('unknown camera ' + m.camera);
      if (opts.dieAfter !== undefined && served++ >= opts.dieAfter) process.exit(3);
      if (opts.slowMs) sleep(opts.slowMs);
      reply = {ok: true, t: m.t, detections: cam.detect === 'tags' ? tags(cam, m) : blobs(cam, m), ms: Date.now() - start};
    } else if (m.op === 'quit') {
      process.stdout.write('{"ok":true}\n');
      process.exit(0);
    } else {
      reply = {ok: false, error: 'unknown op ' + m.op};
    }
  } catch (err) {
    reply = {ok: false, error: String(err && err.message || err)};
  }
  process.stdout.write(JSON.stringify(reply) + '\n');
});
