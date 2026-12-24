// What the cameras look at: field, HIVEs, pieces and tags, drawn into a canvas.
// All shapes and sizes come from physics/shapes.mjs and physics/constants.mjs, so pictures and
// collisions agree. Colours and lighting are chosen here and are all assumptions.

import {FIELD_HALF, FLOWERS, ROBOT_DEFAULTS, ROBOT_CLEARANCE, NECTAR_RADIUS, POLLEN_RADIUS} from '../physics/constants.mjs';
import {add, quatAxisAngle, quatMul, rotate, sub, Z_AXIS} from '../physics/geometry.mjs';
import {fieldBoxes, flowerBoxes, hiveBoxes, hiveFrameBoxes, tagPoses, wallPanels} from '../physics/shapes.mjs';
import {toCamera, turnToCamera, unit} from './pinhole.mjs';
import {clear, drawBall, drawTag, fillFace, pixelWord, shadeFace} from './raster.mjs';
import {lighting} from './lighting.mjs';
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
 * @property {{x:number,y:number,heading:number}} [robot]
 * @property {string} [lamp]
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

const lit = (rgb,s) => rgb.map(c => c*s);
const palette = rgb => Uint32Array.from({length:256},(_,i)=>pixelWord(lit(rgb,i/200)));
const TILE_LIGHT = palette(TILE), SEAM_LIGHT = palette(SEAM);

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

// Mix in linear light, approximately gamma 2. Reuse a pixel to avoid
// allocating a typed array per sample on the 1280x720 webcam.
const scratch = new Uint8ClampedArray([0,0,0,255]), packed = new Uint32Array(scratch.buffer);

function lampWord(rgb,s,power,tint) {
  for(let j=0;j<3;j++) scratch[j]=rgb[j]*Math.sqrt(s*s+power*tint[j]);
  return packed[0];
}

const litPalettes=new WeakMap();
function floorColors(lamp) {
  if (!lamp) return [TILE_LIGHT, SEAM_LIGHT];
  if (!litPalettes.has(lamp.rgb)) {
    litPalettes.set(lamp.rgb,[TILE,SEAM].map(base=>{
      const colors=new Uint32Array(65536);
      for(let i=0;i<colors.length;i++) colors[i]=lampWord(base,(i&255)/200,(i>>8)/100,lamp.rgb);
      return colors;
    }));
  }
  return litPalettes.get(lamp.rgb);
}

/** Tiles with seams inside the wall, plain floor outside. @param {View} view @returns {import('./raster.mjs').Shader} */
function floorShader(view,light) {
  const {at, right, down, forward} = view;
  const [tile,seam]=floorColors(light.lamp);
  const room = pixelWord(ROOM_FLOOR);
  const [rx, ry] = right, [dx, dy] = down, [fx, fy] = forward, [ax, ay] = at;
  const offSeam = (v) => Math.abs(v - Math.floor(v / TILE_SIZE + 0.5) * TILE_SIZE);
  return (x, y, z) => {
    const wx = ax + x * rx + y * dx + z * fx, wy = ay + x * ry + y * dy + z * fy;
    if (Math.abs(wx) > FIELD_HALF || Math.abs(wy) > FIELD_HALF) return room;
    const colors = offSeam(wx) < SEAM_HALF || offSeam(wy) < SEAM_HALF ? seam : tile;
    return colors[light.tile(wx,wy)];
  };
}

/** @param {import('./raster.mjs').Canvas} canvas @param {View} view @param {Face} face @param {any} floor */
function drawFace(canvas, view, face, floor, light) {
  const points = face.points.map((p) => toCamera(view, p)), normal = turnToCamera(view, face.normal);
  if (face.part === 'floor' && face.normal[2] > 0.5) shadeFace(canvas, points, normal, floor);
  else {
    const center = face.points[0].map((a,i)=>(a+face.points[2][i])/2);
    const base=PART_COLORS[face.part] ?? TILE, s=light.surface(center,face.normal);
    if (!light.lamp?.near(center,face.points[0])) fillFace(canvas, points, normal, lit(base,s));
    else {
      // Sample at the actual hit location so a long wall can have a small bright patch.
      const {at,right:r,down:d,forward:f}=view;
      shadeFace(canvas,points,normal,(x,y,z)=>{
        const power=light.lamp.surface(at[0]+r[0]*x+d[0]*y+f[0]*z,at[1]+r[1]*x+d[1]*y+f[1]*z,
          at[2]+r[2]*x+d[2]*y+f[2]*z,face.normal);
        return lampWord(base,s,power,light.lamp.rgb);
      },Math.max(1,Math.round(canvas.width/240)));
    }
  }
}

/**
 * Draw one picture. The robot itself is not drawn, so it never blocks its own view (assumption).
 * @param {import('./raster.mjs').Canvas} canvas @param {View} view @param {World} world
 */
export function drawScene(canvas, view, world) {
  clear(canvas, BACKDROP);
  const {red, blue} = world.hives;
  const moving = mountedBoxes(world);
  moving.push(...wallPanels(world.walls));
  const faces = moving.flatMap(boxFaces);
  // The chassis blocks ceiling light, even though it is hidden from its own cameras.
  let casters = faces;
  if (world.robot) {
    const {length,width,height} = ROBOT_DEFAULTS, {x,y,heading} = world.robot;
    casters = faces.concat(boxFaces({part:'robot',center:{x,y,z:ROBOT_CLEARANCE+height/2},
      half:{x:length/2,y:width/2,z:height/2},quat:quatAxisAngle(Z_AXIS,heading)}));
  }
  const light = lighting(canvas,casters,world);
  const floor = floorShader(view,light);
  for (const face of FIELD_FACES) drawFace(canvas, view, face, floor, light);
  for (const face of faces) drawFace(canvas, view, face, floor, light);
  const tags = world.tags ?? [...tagPoses('red', red.angle, world.frameYaw), ...tagPoses('blue', blue.angle, world.frameYaw)];
  for (const tag of tags) {
    const normal = unit(tag.n), intensity=light.surface(tag.c,normal);
    const power=light.lamp?.surface(...tag.c,normal) ?? 0;
    const paper=rgb=>power ? rgb.map((c,j)=>c*Math.sqrt(intensity*intensity+power*light.lamp.rgb[j])) : lit(rgb,intensity);
    drawTag(canvas, toCamera(view, tag.c), turnToCamera(view, normal), turnToCamera(view, unit(tag.u)),
      tag.size / BORDER_CELLS, tagGrid(tag.id), paper(TAG_WHITE), paper(TAG_BLACK));
  }
  const balls = (list, radius, rgb) => {
    for (const p of list) drawBall(canvas, toCamera(view, p), radius, rgb, light.sphere(view,p,radius),light.lamp?.sphere(view,p,radius));
  };
  balls(world.pollen, POLLEN_RADIUS, YELLOW);
  balls(world.redNectar, NECTAR_RADIUS, RED);
  balls(world.blueNectar, NECTAR_RADIUS, BLUE);
}
