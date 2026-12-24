import assert from 'node:assert/strict';
import test from 'node:test';
import {hiveBoxes, tagPoses} from '../../physics/shapes.mjs';
import {detectTags} from '../tag-detect.mjs';
import {mountedBoxes} from '../scene.mjs';
import {FLOWERS} from '../../physics/constants.mjs';
import {draw, HIGH, LEVEL, LIMELIGHT, SIZE, tagFacingX} from './helpers.mjs';

const DEG = 180 / Math.PI;
const near = (actual, expected, slack, what) => assert.ok(Math.abs(actual - expected) <= slack, `${what}: ${actual}, expected ${expected}`);
const look = (robot, world, mount) => {
  const canvas = draw(LIMELIGHT, robot, world, mount);
  return detectTags(canvas, canvas.k, SIZE);
};
const ids = (found) => found.map((t) => t.id);

test('camera geometry follows frame yaw and the translation and tilt of each flower', () => {
  const hives = {red:{angle:-.7}, blue:{angle:.1}};
  const yaw = .027, lean = .04;
  const flowers = FLOWERS.map(f => [f.x+.03,f.y,0,Math.cos(lean/2),0,Math.sin(lean/2),0]);
  const rest = mountedBoxes({hives});
  const moved = mountedBoxes({hives, frameYaw:yaw, flowers});
  const seen = new Set();
  rest.forEach(({center,part},i) => {
    const {x,y,z} = center;
    const p = moved[i].center;
    if (part === 'flower') {
      const f = FLOWERS.find(f => Math.hypot(f.x-x,f.y-y) < .15);
      seen.add(f);
      near(p.x, f.x+.03+(x-f.x)*Math.cos(lean)+z*Math.sin(lean), 1e-7, 'flower X');
      near(p.z, z*Math.cos(lean)-(x-f.x)*Math.sin(lean), 1e-7, 'flower Z');
    } else {
      near(p.x, x*Math.cos(yaw)-y*Math.sin(yaw), 1e-7, 'support and baskets X');
      near(p.y, x*Math.sin(yaw)+y*Math.cos(yaw), 1e-7, 'support and baskets Y');
    }
  });
  assert.equal(seen.size,4);
});

for (const distance of [1, 2]) {
  test(`a tag ${distance} m ahead, 0.2 m right and 0.1 m up is found where it is`, () => {
    // The camera looks along -X, so its right is +Y.
    const [tag, ...rest] = look({x: distance, y: -0.2, heading: Math.PI}, {tags: [tagFacingX(37)]}, {...LEVEL, z: HIGH - 0.1});
    assert.equal(rest.length, 0);
    assert.equal(tag.id, 37);
    near(tag.txDeg, Math.atan(0.2 / distance) * DEG, 0.5, 'tx');
    near(tag.tyDeg, Math.atan(0.1 / distance) * DEG, 0.5, 'ty');
    const {x, y, z, rx, ry, rz} = tag.pose;
    near(Math.hypot(x, y, z), Math.hypot(distance, 0.2, 0.1), 0.05 * distance, 'distance');
    near(z, distance, 0.05 * distance, 'z');
    near(x, -0.2, 0.05 * distance, 'x: the camera is left of the tag');
    near(y, 0.1, 0.05 * distance, 'y: the camera is below the tag');
    for (const angle of [rx, ry, rz]) near(angle, 0, 0.05, 'rotation');
    const widthPx = SIZE / distance * 320 / Math.tan(27.25 / DEG), heightPx = SIZE / distance * 240 / Math.tan(21 / DEG);
    near(tag.ta, 100 * widthPx * heightPx / (640 * 480), 0.01, 'area');
  });
}

test('camera yaw, pitch and roll show up in the pose with the documented signs', () => {
  // Close up: the tilt of a square seen face-on is the least certain part of its pose.
  const at = {x: 0.4, y: 0, heading: Math.PI}, world = {tags: [tagFacingX(30)]};
  const [yaw] = look(at, world, {...LEVEL, z: HIGH, yaw: 0.2});
  near(yaw.txDeg, 0.2 * DEG, 0.1, 'turning left moves the tag right');
  near(yaw.pose.ry, -0.2, 0.05, 'ry');
  const [pitch] = look(at, world, {...LEVEL, z: HIGH, pitch: 0.15});
  near(pitch.tyDeg, -0.15 * DEG, 0.1, 'looking up moves the tag down');
  near(pitch.pose.rx, 0.15, 0.05, 'rx');
  const [roll] = look(at, world, {...LEVEL, z: HIGH, roll: 0.3});
  near(roll.pose.rz, 0.3, 0.02, 'rz');
});

test('a tag facing away, or behind the camera, is not found', () => {
  const back = {...tagFacingX(33), n: [-1, 0, 0]};
  assert.deepEqual(look({x: 1, y: 0, heading: Math.PI}, {tags: [back]}, {...LEVEL, z: HIGH}), []);
  assert.deepEqual(look({x: 1, y: 0, heading: 0}, {tags: [tagFacingX(33)]}, {...LEVEL, z: HIGH}), []);
});

test('a tag behind a HIVE CELL panel is not found, and is once it stands in front', () => {
  // The closed back wall of the upward red CELL, seen from the pivot side: the tallest panel that is thin along the arm.
  const wall = hiveBoxes('red', 0).filter((b) => b.part === 'cell-A' && b.half.x < 0.01).sort((a, b) => b.half.z - a.half.z)[0];
  const {x, z} = wall.center, y = wall.center.y + 0.1; // beside the arm bar
  const robot = {x: x - 1, y, heading: 0}, mount = {...LEVEL, z};
  const tag = (offset) => ({...tagFacingX(35), n: [-1, 0, 0], c: [x + offset, y, z]});
  assert.deepEqual(look(robot, {tags: [tag(0.05)]}, mount), []);
  assert.deepEqual(ids(look(robot, {tags: [tag(-0.05)]}, mount)), [35]);
});

test('a ball in front of a tag hides it', () => {
  const robot = {x: 1, y: 0, heading: Math.PI}, mount = {...LEVEL, z: HIGH};
  assert.deepEqual(look(robot, {tags: [tagFacingX(35)], blueNectar: [[0.2, 0, HIGH]]}, mount), []);
});

test('tipping the red HIVE changes which of its tags are found', () => {
  const robot = {x: 1.4, y: -0.44, heading: Math.PI};
  const world = (angle) => ({hives: {red: {angle}, blue: {angle: 0}}, tags: tagPoses('red', angle)});
  const rest = ids(look(robot, world(0))), tipped = ids(look(robot, world(-Math.PI / 3)));
  assert.ok(rest.length >= 4, `at rest: ${rest}`);
  assert.notDeepEqual(tipped, rest);
});

test('tags left out of a request are taken from the HIVE angles', () => {
  const robot = {x: 1.4, y: -0.44, heading: Math.PI};
  const tags = [...tagPoses('red', 0), ...tagPoses('blue', 0)];
  assert.deepEqual(look(robot, {tags: undefined}), look(robot, {tags}));
});

test('camera keeps the hinge at rest without frame yaw and follows a displaced wall panel', () => {
  const robot = {x: 1.4, y: -.44, heading: Math.PI};
  const hives = {red: {angle: 0}, blue: {angle: 0}};
  const tags = [...tagPoses('red', 0), ...tagPoses('blue', 0)];
  assert.deepEqual(draw(LIMELIGHT, robot, {hives,tags:undefined}).words, draw(LIMELIGHT,robot,{hives,tags}).words);
  const at = {x:1.3,y:0,heading:0}, mount = {...LEVEL,z:.35};
  const walls = Array.from({length:12}, () => [0,0,0]);
  const rest = draw(LIMELIGHT,at,{walls},mount);
  walls[7][0] = .04;
  const flex = draw(LIMELIGHT,at,{walls},mount);
  assert.ok(flex.words.some((v,i) => v !== rest.words[i]));
});
