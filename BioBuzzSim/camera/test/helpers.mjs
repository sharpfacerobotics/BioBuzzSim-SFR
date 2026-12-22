import {intrinsics, viewFrom} from '../pinhole.mjs';
import {createCanvas} from '../raster.mjs';
import {drawScene} from '../scene.mjs';

export const SIZE = 0.08255; // team: limelight/pipeline0_biobuzz_hive_tags.json
export const LIMELIGHT = {name: 'limelight', width: 640, height: 480, hfovDeg: 54.5, vfovDeg: 42, detect: 'tags',
  mount: {x: 0.15, y: 0, z: 0.3, yaw: 0, pitch: Math.PI / 6, roll: 0}};
export const WEBCAM = {name: 'webcam', width: 1280, height: 720, hfovDeg: 48.8, detect: 'blobs',
  mount: {x: 0, y: 0, z: 0.25, yaw: 0, pitch: -0.25, roll: 0}};
export const LEVEL = {x: 0, y: 0, z: 0, yaw: 0, pitch: 0, roll: 0};
export const EMPTY = {pollen: [], redNectar: [], blueNectar: [], hives: {red: {angle: 0}, blue: {angle: 0}}, tags: []};

/** Draw a world with one camera. */
export function draw(camera, robot, world, mount = camera.mount) {
  const canvas = createCanvas(intrinsics(camera.width, camera.height, camera.hfovDeg, camera.vfovDeg));
  drawScene(canvas, viewFrom(robot, mount), {...EMPTY, ...world});
  return canvas;
}

/** Tag tests run at this height, well above the HIVEs, so only the tag is in view. */
export const HIGH = 3;
/** Upright tag at the field centre facing +X. */
export const tagFacingX = (id) => ({id, c: [0, 0, HIGH], n: [1, 0, 0], u: [0, 0, 1], size: SIZE});
