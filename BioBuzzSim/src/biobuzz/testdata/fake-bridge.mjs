// Test stand-in for BioBuzzSim/physics/bridge.mjs. Speaks biobuzz-bridge-1 with deliberately crude
// physics: a box that follows the command inside the perimeter, ballistic balls, no HIVE.
// Used only when the real helper is absent, so the Java side can be tested on its own.
import readline from 'node:readline';

const HALF = 3.6576 / 2, R = 0.0355, G = 9.81;
let robot, pollen, launched, t;

function tags() {
  // Two plain wall tags facing into the field, enough to exercise the tags plumbing.
  return [
    { id: 30, c: [-HALF, 0, 0.5], n: [1, 0, 0], u: [0, 0, 1], size: 0.08255 },
    { id: 38, c: [HALF, 0, 0.5], n: [-1, 0, 0], u: [0, 0, 1], size: 0.08255 },
  ];
}

function init(m) {
  const r = m.robot || {};
  robot = { x: r.x || 0, y: r.y || 0, heading: r.heading || 0, half: (r.length || 0.4064) / 2, mass: r.mass || 14.5 };
  pollen = m.pieces === 'field' ? [[0.6, 0, R], [-0.6, 0, R]] : [];
  launched = [];
  t = 0;
  return { ok: true, protocol: 'biobuzz-bridge-1', tags: tags() };
}

function step(m) {
  const dt = m.dt || 0.01, d = m.drive || {};
  if (m.place) Object.assign(robot, { x: m.place.x, y: m.place.y, heading: m.place.heading });
  robot.heading += (d.omega || 0) * dt;
  const e = robot.half * (Math.abs(Math.cos(robot.heading)) + Math.abs(Math.sin(robot.heading)));
  let vx = d.vx || 0, vy = d.vy || 0, push = 0;
  const nx = robot.x + vx * dt, ny = robot.y + vy * dt;
  const cx = Math.max(-HALF + e, Math.min(HALF - e, nx)), cy = Math.max(-HALF + e, Math.min(HALF - e, ny));
  const contact = cx !== nx || cy !== ny || Math.abs(robot.x) >= HALF - e - 1e-6 || Math.abs(robot.y) >= HALF - e - 1e-6;
  if (cx !== nx) { push += robot.mass * Math.abs(vx) / 0.05; vx = 0; }
  if (cy !== ny) { push += robot.mass * Math.abs(vy) / 0.05; vy = 0; }
  robot.x = cx; robot.y = cy;
  for (const v of [...(m.launches || []), ...(m.ejects || [])]) launched.push({ ...v });
  for (const b of launched) {
    if (b.z <= R && b.vz <= 0) continue;
    b.x += b.vx * dt; b.y += b.vy * dt; b.z += b.vz * dt; b.vz -= G * dt;
    if (b.z < R) { b.z = R; b.vx = b.vy = b.vz = 0; }
  }
  let taken = 0;
  const intake = m.intake || {};
  if ((intake.power || 0) > 0.05) {
    const mouth = intake.mouth || { x: 0.265, y: 0, halfWidth: 0.127 };
    const c = Math.cos(robot.heading), s = Math.sin(robot.heading);
    pollen = pollen.filter(p => {
      if (taken >= (intake.room || 0)) return true;
      const dx = p[0] - robot.x, dy = p[1] - robot.y;
      const f = dx * c + dy * s, l = -dx * s + dy * c;
      const inside = Math.abs(f - mouth.x) < 0.08 && Math.abs(l - mouth.y) < mouth.halfWidth;
      if (inside) taken++;
      return !inside;
    });
  }
  t += dt;
  return {
    ok: true, t,
    robot: { x: robot.x, y: robot.y, heading: robot.heading, vx, vy, omega: d.omega || 0, contact, pushNewtons: push },
    taken,
    pollen: [...pollen, ...launched.map(b => [b.x, b.y, b.z])], redNectar: [], blueNectar: [],
    hives: { red: { angle: 0, state: 'rest' }, blue: { angle: 0, state: 'rest' } },
    scored: { red: { cellPollen: 0, cellNectar: 0, tips: 0 }, blue: { cellPollen: 0, cellNectar: 0, tips: 0 } },
    tags: tags(),
  };
}

const rl = readline.createInterface({ input: process.stdin });
rl.on('line', line => {
  let reply;
  try {
    const m = JSON.parse(line);
    if (m.op === 'init' || m.op === 'reset') reply = init(m);
    else if (m.op === 'step') reply = step(m);
    else if (m.op === 'quit') { process.stdout.write('{"ok":true}\n'); process.exit(0); }
    else reply = { ok: false, error: 'unknown op ' + m.op };
  } catch (err) {
    reply = { ok: false, error: String(err && err.message || err) };
  }
  process.stdout.write(JSON.stringify(reply) + '\n');
});
