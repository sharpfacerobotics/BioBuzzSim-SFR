import assert from 'node:assert/strict';
import test from 'node:test';
import {lighting} from '../lighting.mjs';
import {boxFaces, mountedBoxes} from '../scene.mjs';
import {EMPTY, LIMELIGHT, SIZE, draw} from './helpers.mjs';
import {detectTags} from '../tag-detect.mjs';
import {tagPoses} from '../../physics/shapes.mjs';

test('the overhead lights leave distinct moving shadows under a tipping hive', () => {
  const world = {...EMPTY,hives:{red:{angle:-Math.PI/3},blue:{angle:0}}};
  const shadow = w => lighting({},mountedBoxes(w).flatMap(boxFaces),w);
  const open = lighting({},[],EMPTY), rest = shadow(EMPTY), tipped = shadow(world);
  let brighter = 0, darker = 0;
  for (let x=-1.5;x<1.5;x+=.025) for (let y=-1.5;y<1.5;y+=.025) {
    const a=rest.tile(x,y), b=tipped.tile(x,y);
    assert.ok(a<=open.tile(x,y) && b<=open.tile(x,y));
    if (a-b>10) darker++;
    if (b-a>10) brighter++;
  }
  assert.ok(darker>50 && brighter>50,'light and shade trade places');
  assert.ok(rest.tile(1.4,1.4)===tipped.tile(1.4,1.4));
});

test('moving a pollen clears its old shadow on a reused camera', () => {
  const canvas={};
  const a = lighting(canvas,[],{...EMPTY,pollen:[[.8,-.2,.0355]]});
  const shade = a.tile(.8,-.2), bright = a.tile(-.8,.2);
  const b = lighting(canvas,[],{...EMPTY,pollen:[[-.8,.2,.0355]]});
  assert.ok(shade+20 < b.tile(.8,-.2));
  assert.ok(bright > b.tile(-.8,.2)+20);
});

test('the frame sign clips tag 38 from the corner, with a clear view closer in', () => {
  const tags = [...tagPoses('red',0),...tagPoses('blue',0)];
  const visible = (x,y,h) => {
    const at = {x:x-.05088*Math.cos(h),y:y-.05088*Math.sin(h),heading:h+.6};
    const mount = {x:-.045,y:0,z:.4,yaw:0,pitch:Math.PI/6,roll:0};
    const canvas = draw(LIMELIGHT,at,{tags},mount);
    return detectTags(canvas,canvas.k,SIZE).map(d=>d.id);
  };
  const corner = visible(-1.5,-1.5,Math.PI/8);
  assert.ok(!corner.includes(38) && corner.includes(42));
  assert.ok(visible(-1,-.5,0).includes(38));
});

test('chassis rotation carries both floodlights and the floor spill clears when switched off', () => {
  const canvas={};
  const lit=(heading,lamp)=>lighting(canvas,[],{...EMPTY,lamp,robot:{x:0,y:0,heading}});
  const a=lit(0,'GREEN');
  const power=a.lamp.surface(.36,.14,.65,[0,0,-1]);
  assert.ok(power>1);
  assert.equal(a.lamp.surface(2,0,.65,[0,0,-1]),0);
  assert.equal(a.lamp.surface(.36,.14,.65,[0,0,1]),0);
  const floor=a.tile(.08,.095)>>8;
  assert.ok(floor>0);
  assert.equal(a.tile(1.5,1.5)>>8,0);
  const b=lit(Math.PI/2,'ORANGE');
  assert.ok(Math.abs(power-b.lamp.surface(-.14,.36,.65,[0,0,-1]))<1e-6);
  assert.ok(Math.abs(floor-(b.tile(-.095,.08)>>8))<=1);
  const off=lit(0,'OFF');
  assert.equal(off.lamp,null);
  assert.equal(off.tile(.08,.095)>>8,0);
});

test('a panel blocks the direct lamp beams but leaves the diffuse spill', () => {
  const robot={x:0,y:0,heading:0};
  const read=faces=>lighting({},faces,{...EMPTY,robot,lamp:'BLUE'}).lamp.surface(.29,0,.8,[0,0,-1]);
  const panel=boxFaces({center:{x:.18,y:0,z:.5},half:{x:.16,y:.28,z:.01},
    quat:{x:0,y:0,z:0,w:1},part:'hive-frame'});
  const bright=read([]), shadow=read(panel);
  assert.ok(shadow>0 && shadow<bright*.25);
});

test('lamp color reaches camera pixels on the wall and a pollen without changing depth', () => {
  const robot={x:1.36,y:-.76,heading:0};
  const camera={width:240,height:180,hfovDeg:70,mount:{x:0,y:0,z:.21,pitch:0,yaw:0,roll:0}};
  for(const pollen of [[],[[1.64,-.76,.21]]]) {
    const frame=lamp=>draw(camera,robot,{robot,lamp,pollen});
    const dark=frame('OFF'), red=frame('RED'), blue=frame('BLUE');
    const i=(90*240+120)*4;
    assert.ok(red.data[i]>dark.data[i], 'a warmer red channel');
    assert.ok(blue.data[i+2]>dark.data[i+2], 'a brighter blue channel');
    assert.ok(blue.data[i+2]>red.data[i+2]);
    assert.deepEqual(dark.depth,blue.depth);
    assert.deepEqual(frame(undefined).data,dark.data);
  }
});
