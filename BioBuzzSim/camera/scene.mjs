// What the cameras look at: field, HIVEs, pieces and tags, drawn into a canvas.
// All shapes and sizes come from physics/shapes.mjs and physics/constants.mjs, so pictures and
// collisions agree. Colours and lighting are chosen here and are all assumptions.

import {FIELD_HALF, FLOWERS, NECTAR_RADIUS, POLLEN_RADIUS} from '../physics/constants.mjs';
import {add, quatAxisAngle, quatMul, rotate, sub, Z_AXIS} from '../physics/geometry.mjs';
import {fieldBoxes, flowerBoxes, hiveBoxes, hiveFrameBoxes, tagPoses, wallPanels} from '../physics/shapes.mjs';
import {toCamera, turnToCamera, unit} from './pinhole.mjs';
import {clear, drawBall, drawTag, fillFace, pixelWord, shadeFace} from './raster.mjs';
import {BORDER_CELLS, tagGrid} from './tag-pattern.mjs';

/** @typedef {import('./pinhole.mjs').V3} V3 */
/** @typedef {import('./pinhole.mjs').View} View */
/** @typedef {import('../physics/shapes.mjs').Box} Box */
/** @typedef {{points:V3[],normal:V3,part:string}} Face field frame */
/** @typedef {{id:number,c:number[],n:number[],u:number[],size:number}} Tag live tag, field frame */
/**
 * @typedef {object} World
 * @property {number[][]} pollen @property {number[][]} redNectar @property {number[][]} blueNectar
 * @property {{red:{angle:number},blue:{angle:number}}} hives
 * @property {number[][]} [walls]
 * @property {number} [frameYaw]
 * @property {number[][]} [flowers] world coordinates, then quaternion wxyz
 * @property {Tag[]} [tags] left out: taken from the HIVE angles
 */

const BACKDROP = [168, 172, 176]; // the room behind the field
const ROOM_FLOOR = [92, 94, 98]; // floor outside the wall
const TILE = [112, 114, 118]; // grey foam tiles
const SEAM = [92, 94, 98];
const TILE_SIZE = FIELD_HALF / 3; // FTC field: six tiles a side
const SEAM_HALF = 0.003; // assumption: 6 mm visible seam
const PART_COLORS = {
  wall: [196, 200, 204], flower: [150, 176, 150], 'hive-frame': [140, 143, 148], 'cell-A': [214, 212, 208],
  'cell-B': [196, 198, 204],
};
const TAG_WHITE = [250, 250, 250], TAG_BLACK = [22, 22, 22];
// This red has enough blue in it that its soft edge never enters the FTC SDK's YELLOW range. An
// orange-leaning red gets a thin "yellow" outline there, in the real SDK as well.
const YELLOW = [250, 206, 34], RED = [216, 26, 64], BLUE = [24, 74, 214];

const SUN = unit([0.35, 0.25, 0.9]); // overhead venue lights, slightly off vertical so sides differ
const AMBIENT = 0.68; // high, because light tiles and many lamps fill the shadows
const DIRECT = 0.32;

const brightness = (facing) => AMBIENT + DIRECT * Math.max(0, facing);
const lit = (rgb, normal) => {
  const s = brightness(normal[0] * SUN[0] + normal[1] * SUN[1] + normal[2] * SUN[2]);
  return rgb.map((c) => c * s);
};

const FACE_SIGNS = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
const AXES = /** @type {const} */ (['x', 'y', 'z']);

/** The six faces of an oriented box. @param {Box} box @returns {Face[]} */
export function boxFaces(box) {
  const faces = [];
  AXES.forEach((axis, i) => {
    const b = AXES[(i + 1) % 3], c = AXES[(i + 2) % 3];
    for (const side of [-1, 1]) {
      const normal = rotate(box.quat, {x: 0, y: 0, z: 0, [axis]: side});
      const points = FACE_SIGNS.map(([sb, sc]) => {
        const local = {x: 0, y: 0, z: 0, [axis]: side * box.half[axis], [b]: sb * box.half[b], [c]: sc * box.half[c]};
        const p = add(box.center, rotate(box.quat, local));
        return /** @type {V3} */ ([p.x, p.y, p.z]);
      });
      faces.push({points, normal: /** @type {V3} */ ([normal.x, normal.y, normal.z]), part: box.part});
    }
  });
  return faces;
}

const FIELD_FACES = fieldBoxes().filter(b => b.part === 'floor').flatMap(boxFaces);
const FRAME = hiveFrameBoxes();
const MOUNTS = FLOWERS.map(f => flowerBoxes(f).map(b => ({...b,
  center:sub(b.center,{x:f.x,y:f.y,z:0})})));

function move(box, q, offset) {
  return {...box,center:add(offset,rotate(q,box.center)),quat:quatMul(q,box.quat)};
}

/** Reconstruct world geometry from the same body poses used for contacts. */
export function mountedBoxes(world) {
  const {red,blue}=world.hives;
  const yaw=quatAxisAngle(Z_AXIS,world.frameYaw ?? 0);
  const boxes=[...FRAME,...hiveBoxes('red',red.angle),...hiveBoxes('blue',blue.angle)]
    .map(b=>move(b,yaw,{x:0,y:0,z:0}));
  for (const [i, f] of FLOWERS.entries()) {
    const [x,y,z,w,qx,qy,qz]=world.flowers?.[i] ?? [f.x,f.y,0,1,0,0,0];
    for (const b of MOUNTS[i]) boxes.push(move(b,{w,x:qx,y:qy,z:qz},{x,y,z}));
  }
  return boxes;
}

/** Tiles with seams inside the wall, plain floor outside. @param {View} view @returns {import('./raster.mjs').Shader} */
function floorShader(view) {
  const {at, right, down, forward} = view;
  const [tile, seam, room] = [TILE, SEAM, ROOM_FLOOR].map((rgb) => pixelWord(lit(rgb, [0, 0, 1])));
  const [rx, ry] = right, [dx, dy] = down, [fx, fy] = forward, [ax, ay] = at;
  const offSeam = (v) => Math.abs(v - Math.floor(v / TILE_SIZE + 0.5) * TILE_SIZE);
  return (x, y, z) => {
    const wx = ax + x * rx + y * dx + z * fx, wy = ay + x * ry + y * dy + z * fy;
    if (Math.abs(wx) > FIELD_HALF || Math.abs(wy) > FIELD_HALF) return room;
    return offSeam(wx) < SEAM_HALF || offSeam(wy) < SEAM_HALF ? seam : tile;
  };
}

/** @param {import('./raster.mjs').Canvas} canvas @param {View} view @param {Face} face @param {any} floor */
function drawFace(canvas, view, face, floor) {
  const points = face.points.map((p) => toCamera(view, p)), normal = turnToCamera(view, face.normal);
  if (face.part === 'floor' && face.normal[2] > 0.5) shadeFace(canvas, points, normal, floor);
  else fillFace(canvas, points, normal, lit(PART_COLORS[face.part] ?? TILE, face.normal));
}

/**
 * Draw one picture. The robot itself is not drawn, so it never blocks its own view (assumption).
 * @param {import('./raster.mjs').Canvas} canvas @param {View} view @param {World} world
 */
export function drawScene(canvas, view, world) {
  clear(canvas, BACKDROP);
  const {red, blue} = world.hives;
  const floor = floorShader(view);
  const moving = mountedBoxes(world);
  moving.push(...wallPanels(world.walls));
  for (const face of FIELD_FACES) drawFace(canvas, view, face, floor);
  for (const face of moving.flatMap(boxFaces)) drawFace(canvas, view, face, floor);
  const tags = world.tags ?? [...tagPoses('red', red.angle, world.frameYaw), ...tagPoses('blue', blue.angle, world.frameYaw)];
  for (const tag of tags) {
    const normal = unit(tag.n);
    drawTag(canvas, toCamera(view, tag.c), turnToCamera(view, normal), turnToCamera(view, unit(tag.u)),
      tag.size / BORDER_CELLS, tagGrid(tag.id), lit(TAG_WHITE, normal), lit(TAG_BLACK, normal));
  }
  const sun = turnToCamera(view, SUN);
  const light = (x, y, z) => brightness(x * sun[0] + y * sun[1] + z * sun[2]);
  const balls = (list, radius, rgb) => {
    for (const p of list) drawBall(canvas, toCamera(view, p), radius, rgb, light);
  };
  balls(world.pollen, POLLEN_RADIUS, YELLOW);
  balls(world.redNectar, NECTAR_RADIUS, RED);
  balls(world.blueNectar, NECTAR_RADIUS, BLUE);
}
