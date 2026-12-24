// The shared HIVE frame (manual fig 9-8): robots drive under it along X; the triangles at the Y ends stop them.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {makeSim, step, run, loadCell} from './helpers.mjs';
import {HIVE, ROBOT_DEFAULTS} from '../constants.mjs';
import {cellFrames, cellToField, hingeRotation} from '../shapes.mjs';
import {spawnPiece} from '../pieces.mjs';

for (const y of [0.2, -0.2]) {
  test(`a 0.4064 m robot drives under the frame along X at y = ${y} without touching anything`, async () => {
    const sim = await makeSim('field', {x: -1.2, y, heading: 0});
    let reply, touched = false;
    for (let i = 0; i < 480 && !touched; i++) {
      reply = step(sim, {drive: {vx: 0.5, vy: 0, omega: 0}});
      touched = reply.robot.contact;
    }
    assert.equal(touched, false, `contact at x = ${reply.robot.x}`);
    assert.ok(Math.abs(reply.robot.x - 1.2) < 0.02 && Math.abs(reply.robot.y - y) < 0.005, `${reply.robot.x}, ${reply.robot.y}`);
  });
}

test('a robot centered on the foot is stopped at the CAD end of the bracket', async () => {
  const sim = await makeSim('field', {x: -1.2, y: 0.602, heading: 0});
  let reply;
  for (let i = 0; i < 300; i++) reply = step(sim, {drive: {vx: 0.5, vy: 0, omega: 0}});
  assert.equal(reply.robot.contact, true);
  const stop = -HIVE.frameDepth / 2 - ROBOT_DEFAULTS.length / 2;
  assert.ok(Math.abs(reply.robot.x - stop) < 0.01, `stopped at x = ${reply.robot.x}, base bar end ${stop}`);
  assert.ok(reply.robot.pushNewtons > 50);
});

test('a glancing approach first touches the actual foot, then can slide around it', async () => {
  const sim = await makeSim('none', {x:-1.2, y:.63});
  try {
    let first;
    for (let i=0; i<400; i++) {
      const r = step(sim,{drive:{vx:.5,vy:0,omega:0}});
      if (r.robot.contact) first ??= r.robot;
      // Once alongside, a turning chassis must remain outside the rail.
      if (Math.abs(r.robot.x) < .3) {
        const extent = .2032*(Math.abs(Math.sin(r.robot.heading))+Math.abs(Math.cos(r.robot.heading)));
        assert.ok(r.robot.y - extent > .60);
      }
    }
    assert.ok(Math.abs(first.x + .49475 + .2032) < .006);
  } finally { sim.dispose(); }
});

test('ramming the nearby foot can tip four or five pollen, but a slow push cannot', async () => {
  for (const [side, n, speed, lateral, tips] of [
    ['red',4,2,false,1], ['blue',5,2,false,1], ['blue',4,2,true,1],
    ['red',5,2,true,1], ['red',5,.35,true,0], ['blue',4,.35,false,0]
  ]) {
    const s = side === 'red' ? 1 : -1;
    const sim = await makeSim('none', lateral ? {x:.456*s,y:-1.4*s} : {x:-1.25*s,y:-.602*s});
    try {
      loadCell(sim,side,0,n);
      assert.equal(run(sim,150).scored[side].tips,0);
      const drive = {vx:lateral ? 0 : speed*s,vy:lateral ? speed*s : 0,omega:0};
      const r = run(sim,520,{drive});
      assert.equal(r.scored[side].tips,tips,JSON.stringify({side,n,speed,lateral}));
      assert.equal(r.scored[side==='red'?'blue':'red'].tips,0);
    } finally { sim.dispose(); }
  }
});

test('even a perfectly balanced arm at mid travel must settle on an end stop', async () => {
  for (const color of ['blue','red']) {
    for (const load of [0,4]) {
      const sim = await makeSim('none',{x:1.25,y:1.25});
      try {
        const hive = sim.ctx.hives.find(h => h.alliance === color);
        const half = hive.alt / 2;
        hive.body.setRotation(hingeRotation(half),true);
        hive.miscalibrated = true;
        // The fault can engage only at an end. Ball centres start on the level floor.
        for(let i=0;i<load;i++) {
          const p=cellToField(color,half,cellFrames(color).A,{x:.09,y:(i-1.5)*.08,z:.037});
          spawnPiece(sim.ctx,'pollen',p);
        }
        const r = run(sim,520);
        const a = r.hives[color].angle;
        assert.ok(Math.min(Math.abs(a),Math.abs(a-hive.alt)) < .03, color+' ended at '+a);
        if(load) assert.equal(r.scored[color].tips,1);
      } finally { sim.dispose(); }
    }
  }
});
