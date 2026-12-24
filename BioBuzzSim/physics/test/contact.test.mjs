// Heavier contact: pieces bounce off the chassis, the chassis recoils and slides, hits rock the HIVE frame,
// tips follow load and impact speed, hinges can bind, FLOWER stacks resist and lift.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {loadRapier, Simulation} from '../sim.mjs';
import {handleLine} from '../protocol.mjs';
import {spawnPiece} from '../pieces.mjs';
import {rotate} from '../geometry.mjs';
import {cellFrames, cellToField, tagPoses} from '../shapes.mjs';
import {FLOWER, FLOWERS, GRIP, HIVE, POLLEN_RADIUS, ROBOT_DEFAULTS} from '../constants.mjs';
import {loadCell, makeSim, run, step} from './helpers.mjs';

async function tuned(tuning, robot = {x: 1.2, y: 1.2}) {
  const sim = new Simulation(await loadRapier());
  sim.init({...ROBOT_DEFAULTS, ...robot}, 'none', 0, tuning);
  return sim;
}

test('a side hit turns the support and both tag sets, then the frame springs back', async () => {
  for (const tuning of [{}, {frameSpring:0}]) {
    const sim = await tuned(tuning, {x:-.456, y:0});
    let peak = 0, impulse = 0;
    for (let i=0; i<70; i++) {
      const r = step(sim, {drive:{vx:0, vy:-2, omega:0}});
      impulse = Math.max(impulse, r.frameImpulse);
      if (Math.abs(r.frameYaw) <= peak) continue;
      peak = Math.abs(r.frameYaw);
      for (const side of ['blue','red']) {
        for (const tag of tagPoses(side, r.hives[side].angle, r.frameYaw)) {
          const actual = r.tags.find(t => t.id === tag.id);
          for (const key of ['c','n','u']) {
            assert.ok(tag[key].every((v,j) => Math.abs(v-actual[key][j]) < .00025));
          }
        }
      }
    }
    assert.ok(impulse > 7, 'side impact registered');
    if (tuning.frameSpring === 0) assert.equal(peak,0);
    else assert.ok(peak > .01 && peak < .07, 'frame twists a few degrees');
    const end = run(sim, 240, {drive:{vx:0,vy:0,omega:0}});
    assert.ok(Math.abs(end.frameYaw) < .001);
    assert.ok(Math.abs(end.hives.red.angle) < .02);
    sim.dispose();
  }
});

test('each FLOWER loads its own wall, leans under impact and recovers', async () => {
  for (const [i,f] of FLOWERS.entries()) {
    const [dx,dy] = f.open;
    const sim = await makeSim('none', {x:f.x+.73*dx, y:f.y+.73*dy});
    let travel = 0, tilt = 0;
    for (let j=0;j<85;j++) {
      const r = step(sim, {drive:{vx:-2*dx,vy:-2*dy,omega:0}});
      const [x,y,z,w,qx,qy] = r.flowers[i];
      const [wx,wy] = r.walls[[1,10,7,4][i]];
      assert.ok(Math.hypot(x-f.x-wx,y-f.y-wy,z) < .001, 'base stays attached');
      travel = Math.max(travel, -dx*wx-dy*wy);
      tilt = Math.max(tilt, 2*Math.hypot(qx,qy));
    }
    assert.ok(travel > .015 && travel < .09, 'wall travels under a direct flower hit');
    assert.ok(tilt > .005 && tilt < .15, 'top ring leans');
    const [x,y,z,w,qx,qy] = run(sim, 110, {drive:{vx:0,vy:0,omega:0}}).flowers[i];
    assert.ok(Math.hypot(x-f.x,y-f.y,z) < .002);
    assert.ok(Math.hypot(qx,qy) < .002);
    sim.dispose();
  }
});

test('a wall hit away from the FLOWER still carries the bracket, including a locked one', async () => {
  for (const tuning of [{}, {flowerSpring:0}, {wallSpring:0,flowerSpring:0}]) {
    const sim = await tuned(tuning, {x:1,y:0});
    let peak = 0;
    for (let i=0;i<75;i++) {
      const r = step(sim, {drive:{vx:2,vy:0,omega:0}});
      const [x,y,z,w,qx,qy,qz] = r.flowers[2];
      assert.ok(Math.abs(x-FLOWERS[2].x-r.walls[7][0]) < .001);
      if (tuning.flowerSpring === 0) assert.ok(Math.hypot(qx,qy,qz) < .001);
      peak = Math.max(peak,x-FLOWERS[2].x);
    }
    assert.ok(tuning.wallSpring === 0 ? peak < .001 : peak > .02);
    sim.dispose();
  }
});

test('a POLLEN bounces back off the chassis', async () => {
  const sim = await makeSim('none', {x: 0, y: 1.3, heading: 0});
  spawnPiece(sim.ctx, 'pollen', {x: 0.4, y: 1.3, z: 0.2}, {x: -3, y: 0, z: 0});
  run(sim, 8);
  const v = sim.ctx.pieces[0].body.linvel().x;
  assert.ok(v > 0.6 && v < 1.5, `leaves at ${v} m/s after hitting at 3`);
  sim.dispose();
});

test('visible chassis recoil from a flexible wall settles into a sustained push', async () => {
  const sim = await makeSim('none', {x: 0.9, y: 0, heading: 0});
  let back = 0, reply;
  for (let i = 0; i < 150; i++) {
    reply = step(sim, {drive: {vx: 1.5, vy: 0, omega: 0}});
    back = Math.min(back, reply.robot.vx);
  }
  assert.ok(back < -.25 && back > -.85, `recoil ${back} m/s`);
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
  let swing = 0, reply;
  for (let i = 0; i < 300; i++) {
    reply = step(sim, {drive: {vx: speed, vy: 0, omega: 0}});
    swing = Math.max(swing,Math.abs(reply.hives.red.angle));
    for (const hive of sim.ctx.hives) {
      const p = hive.body.translation();
      const bearing=rotate(hive.anchor.rotation(),hive.pivot);
      assert.ok(Math.hypot(p.x-bearing.x,p.y-bearing.y,p.z-bearing.z)<.001);
    }
  }
  sim.dispose();
  return {swing, reply};
}

test('ramming the HIVE frame rocks it: a hard hit tips a nearly full HIVE, a gentle one does not', async () => {
  const gentle = await ram(0.3, 7), hard = await ram(2, 7), empty = await ram(2, 0);
  assert.ok(gentle.swing > 0 && hard.swing > 2 * gentle.swing, `${gentle.swing} rad, ${hard.swing} rad`);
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

test('miscalibration holds a normal tipping load at the stop until the driver hits the frame', async () => {
  for (const [side, sign, nectar, pollen] of [['red', 1, 0, 8], ['blue', -1, 3, 3]]) {
    const sim = await tuned({hiveStuckPercent: 100, seed: 5}, {x: -sign*1.2, y: -sign*HIVE.frameWidth/2});
    loadCell(sim, side, nectar, pollen);
    const held = run(sim, 400);
    assert.equal(held.hives[side].miscalibrated, true);
    assert.equal(held.hives[side].stuck, true);
    assert.ok(Math.abs(held.hives[side].angle) < .005);
    assert.equal(held.scored[side].tips, 0);
    let swinging = false, arrived = false, result;
    for (let i=0; i<400; i++) {
      result = step(sim, {drive: {vx: sign*2, vy: 0, omega: 0}});
      const arm = result.hives[side];
      const progress = Math.abs(arm.angle) / (Math.PI/3);
      // The rim can rebound a degree or two after the first arrival. A
      // rebound cannot erase a completed tip or score a second one.
      if (progress >= .99) arrived = true;
      if (arrived) {
        assert.ok(progress > .95, 'settles at the opposite stop');
        assert.equal(result.scored[side].tips, 1);
      } else if (progress > .1 && progress < .98) {
        swinging = true;
        assert.equal(arm.stuck, false);
        assert.equal(result.scored[side].tips, 0);
      }
    }
    assert.ok(swinging, side);
    assert.equal(result.hives[side].state, 'tipped');
    assert.equal(result.scored[side].tips, 1);
    assert.ok(Math.abs(Math.abs(result.hives[side].angle) - Math.PI / 3) < .04);
    sim.dispose();
  }
});

test('sustained extra weight can overcome a miscalibrated stop without a hit', async () => {
  const sim = await tuned({hiveStuckPercent: 100});
  loadCell(sim, 'red', 0, 10);
  const result = run(sim, 450);
  assert.equal(result.hives.red.state, 'tipped');
  assert.equal(result.scored.red.tips, 1);
  // Fault is calibration for the entire match, including the opposite stop.
  loadCell(sim, 'red', 0, 8);
  const opposite = run(sim, 400);
  assert.equal(opposite.hives.red.stuck, true);
  assert.ok(Math.abs(opposite.hives.red.angle + Math.PI/3) < .005);
  assert.equal(opposite.scored.red.cellPollen, 8);
  assert.equal(opposite.scored.red.tips, 1);
  sim.dispose();
});

test('miscalibration is off by default, follows the seed, and happens about as often as asked', async () => {
  const outcome = async (tuning) => {
    const sim = await tuned(tuning);
    loadCell(sim, 'red', 0, 8);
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

test('off-center flower extraction takes longer at the same stack load', async () => {
  const times = [];
  for (const offset of [0, .05, .09]) {
    const sim = await makeSim('field', {x: stop + .002, y: f.y + offset, heading: Math.PI});
    run(sim, 30);
    let n = 1;
    while (step(sim, {intake}).taken === 0 && n < 100) n++;
    times.push(n);
    sim.dispose();
  }
  assert.ok(times[0] < times[1] && times[1] < times[2] && times[2] < 100, times.join(','));
});

test('combined turning and acceleration can break traction at just the outer wheels', async () => {
  const sim = await makeSim('none', {x:.9, y:.9});
  const out = step(sim, {drive:{vx:.07, vy:0, omega:.25}});
  assert.equal(out.robot.slipping, true);
  assert.equal(sim.ctx.robot.wheelSlip.filter(Boolean).length, 2);
  assert.ok(out.robot.vx > 0 && out.robot.vx < .07);
  assert.ok(out.robot.omega > 0 && out.robot.omega < .25);
  sim.dispose();
});

test('a fast impact bows a side, rotates its wings and recoils visibly before settling', async () => {
  for (const [x,y,vx,vy,mid] of [[.8,0,1.5,0,7],[.8,1.05,2,0,7],[-.8,0,-2,0,1],[0,.8,0,2,10],[0,-.8,0,-2,4]]) {
    const sim = await tuned({}, {x,y});
    let max = 0, bounce = 0, out, crest;
    for (let i=0; i<150; i++) {
      out = step(sim, {drive:{vx,vy,omega:0}});
      const wall = out.walls[mid], displacement = Math.hypot(wall[0],wall[1]);
      const distance = vx ? Math.abs(out.robot.x) : Math.abs(out.robot.y);
      if (displacement > max) { max=displacement; crest=distance; }
      if (crest) bounce = Math.max(bounce, crest-distance);
      assert.ok(distance < 1.71);
    }
    assert.ok(max>.02 && max<.07, 'wall travel '+max);
    assert.ok(bounce>.015 && bounce<.13, 'robot recoil '+bounce);
    assert.equal(out.walls[mid-1][2], -out.walls[mid+1][2]);
    assert.ok(out.walls[mid-1][2] !== 0);
    const rest = run(sim,200,{drive:{vx:-vx*.2,vy:-vy*.2,omega:0}});
    assert.ok(rest.walls.flat().every(v => Math.abs(v)<.001));
    sim.dispose();
  }
});

test('locked perimeter and a soft spring produce different physical collision points', async () => {
  for (const wallSpring of [0,3000]) {
    const sim = await tuned({wallSpring},{x:1,y:0});
    let maxX=0;
    for (let i=0; i<110; i++) {
      const out=step(sim, {drive:{vx:1.5,vy:0,omega:0}});
      maxX=Math.max(maxX,out.robot.x);
      if (!wallSpring) assert.ok(out.walls.flat().every(v => v===0));
    }
    assert.ok(wallSpring ? maxX>1.66 : maxX<1.64);
    sim.dispose();
  }
});

test('a perimeter impact has a visible rise and recovery like the playoff rail', async () => {
  const sim = await makeSim('none', {x:.7,y:0});
  try {
    let start, peak, recovered, travel=0;
    for(let i=0;i<180;i++) {
      const r=step(sim,{drive:{vx:2,vy:0,omega:0}});
      const x=r.walls[7][0];
      if(start===undefined && x>.001) start=i;
      if(x>travel) { peak=i; travel=x; }
      if(travel>.025 && x<.002) { recovered=i; break; }
    }
    // Top rail shifted by about eight pixels in the oblique view. Its
    // displacement in metres is approximate. One step is ten milliseconds.
    assert.ok(travel>.025 && travel<.060);
    assert.ok(peak-start>=6 && peak-start<=16);
    assert.ok(recovered-start>=16 && recovered-start<=35);
  } finally { sim.dispose(); }
});

test('a loaded arm takes about two and a half seconds to fall after a moderate bump', async () => {
  // Qualifier playoff 6, near blue rim from 5.5 to 8.0 s. Exact load and
  // approach speed are unknown, so use a reference load and a timing range.
  const sim=await tuned({hiveStuckPercent:100}, {x:1.25,y:HIVE.frameWidth/2});
  try {
    loadCell(sim,'blue',0,8);
    run(sim,300);
    let hit, halfway, end;
    for(let i=0;i<450;i++) {
      const r=step(sim,{drive:{vx:-1,vy:0,omega:0}});
      if(hit===undefined && r.robot.contact) hit=i;
      if(halfway===undefined && r.hives.blue.angle>=Math.PI/6) halfway=i;
      if(r.scored.blue.tips===1) { end=i; break; }
    }
    assert.ok(end-hit>=190 && end-hit<=290,'time to tip (ticks) '+(end-hit));
    assert.ok(halfway-hit > end-halfway);
  } finally { sim.dispose(); }
});

test('a 2 m/s side hit on each flower turns the chassis without catapulting it backward', async () => {
  for(const f of FLOWERS) {
    const [nx,ny]=f.open, tx=-ny, ty=nx;
    const start={x:f.x+.1482*nx-.9942*tx,y:f.y+.1482*ny-.9942*ty,heading:Math.atan2(ty,tx)};
    const sim=await makeSim('none',start);
    let hit=false,reverse=0,yaw=0;
    for(let i=0;i<100;i++) {
      const {robot:r}=step(sim,{drive:{vx:2*tx,vy:2*ty,omega:0}});
      hit ||= r.contact;
      reverse=Math.max(reverse,-r.vx*tx-r.vy*ty);
      yaw=Math.max(yaw,Math.abs(r.omega));
      assert.ok(Math.hypot(r.vx,r.vy)<=2.01,'contact created linear speed');
    }
    assert.ok(hit && yaw>.3,'an off-axis hit should rotate the robot');
    assert.ok(reverse<.5,'reverse speed '+reverse);
    sim.dispose();
  }
});

test('hive unloads scatter after tile contact, repeat with a seed and can be disabled', async () => {
  async function unload(seed,floorScatter) {
    const sim=await tuned({seed,floorScatter},{x:1.45,y:1.4});
    loadCell(sim,'red',3,3);
    let first, before, after;
    for(let i=0;i<550;i++) {
      const r=step(sim);
      const points=[...r.redNectar,...r.pollen];
      if(first===undefined && points.some(p=>p[2]<.075)) {
        first=i;
        before=points;
      }
      if(i===first+85) {after=points;break;}
    }
    sim.dispose();
    assert.equal(after?.length,6);
    return {before,after};
  }
  const smooth=await unload(7,0), scattered=await unload(7,1);
  assert.deepEqual(scattered.before,smooth.before);
  assert.deepEqual(scattered,await unload(7,1));
  assert.notDeepEqual(scattered.after,(await unload(23,1)).after);
  for(const index of [0,3]) {
    const delta=scattered.after.slice(index,index+3).map((p,i)=>Math.abs(p[1]-smooth.after[index+i][1]));
    assert.ok(Math.max(...delta)>.05,'group stayed in a straight lane');
  }
  const span=points=>Math.max(...points.map(p=>p[1]))-Math.min(...points.map(p=>p[1]));
  assert.ok(span(scattered.after)>span(smooth.after)+.10);
});
