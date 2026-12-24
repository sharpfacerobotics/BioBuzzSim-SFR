// The camera helper's requests: checking, drawing, detecting, replying.
//
// init     {op, mjpegPort, cameras:[{name, width, height, hfovDeg, vfovDeg?, mount, detect:"tags"|"blobs"}]}
// frame    {op, t, camera, robot, chassis?, lamp?, pollen, redNectar, blueNectar, hives, tags?, walls?, frameYaw?, flowers?}
// snapshot {op, camera, file}
// quit     {op}
// A bad request gets {ok:false, error} and changes nothing.

import {bioBuzzColors} from './floodlights.mjs';
import {TAG_SIZE} from '../physics/constants.mjs';
import {detectBlobs} from './blobs.mjs';
import {intrinsics, viewFrom} from './pinhole.mjs';
import {encodePng} from './png.mjs';
import {createCanvas} from './raster.mjs';
import {drawScene} from './scene.mjs';
import {writeInside} from './snapshot.mjs';
import {detectTags} from './tag-detect.mjs';
import {TAG_COUNT} from './tag-pattern.mjs';
import {startView} from './view.mjs';

export const PROTOCOL = 'biobuzz-camera-1';
// Limits against typing mistakes, all assumptions.
const MAX_SIDE = 4096, MIN_SIDE_PX = 16, MAX_CAMERAS = 8, MAX_PIECES = 1000, MAX_TAGS = 100, MAX_METRES = 100;

/** @typedef {{name:string,detect:'tags'|'blobs',mount:import('./pinhole.mjs').Mount,canvas:import('./raster.mjs').Canvas,drawn:boolean}} Camera */

class BadRequest extends Error {}

const need = (ok, message) => {
  if (!ok) throw new BadRequest(message);
};
const isObject = (v) => typeof v === 'object' && v !== null && !Array.isArray(v);

function number(v, name, low, high) {
  need(typeof v === 'number' && Number.isFinite(v) && v >= low && v <= high, `${name} must be a number from ${low} to ${high}`);
  return v;
}
const metres = (v, name) => number(v, name, -MAX_METRES, MAX_METRES);
const radians = (v, name) => number(v, name, -1e4, 1e4);

function triple(v, name) {
  need(Array.isArray(v) && v.length === 3, `${name} must be [x,y,z]`);
  return v.map((e, i) => metres(e, `${name}[${i}]`));
}

function direction(v, name) {
  const d = triple(v, name);
  need(Math.hypot(...d) > 1e-6, `${name} must not be zero`);
  return d;
}

function pieces(v, name) {
  if (v === undefined) return [];
  need(Array.isArray(v) && v.length <= MAX_PIECES, `${name} must be a list of at most ${MAX_PIECES} positions`);
  return v.map((p, i) => triple(p, `${name}[${i}]`));
}

function mountPoses(v) {
  if (v === undefined || Array.isArray(v) && v.length===0) return [];
  need(Array.isArray(v) && v.length===4, 'expected four flower mounts');
  return v.map(p => {
    need(Array.isArray(p) && p.length===7, 'flower pose must be [x,y,z,w,qx,qy,qz]');
    const q=p.slice(3).map(x=>number(x,'flower rotation',-1,1));
    const norm=Math.hypot(...q);
    need(Math.abs(norm-1)<.002, 'expected unit flower quaternion');
    return [...triple(p.slice(0,3),'flower position'),...q.map(x=>x/norm)];
  });
}

function tagList(v) {
  if (v === undefined) return undefined;
  need(Array.isArray(v) && v.length <= MAX_TAGS, `tags must be a list of at most ${MAX_TAGS}`);
  return v.map((tag, i) => {
    const name = `tags[${i}]`;
    need(isObject(tag), `${name} must be an object`);
    need(Number.isInteger(tag.id) && tag.id >= 0 && tag.id < TAG_COUNT, `${name}.id is not a tag36h11 id`);
    return {id: tag.id, c: triple(tag.c, `${name}.c`), n: direction(tag.n, `${name}.n`), u: direction(tag.u, `${name}.u`),
      size: number(tag.size, `${name}.size`, 0.001, 10)};
  });
}

/** @returns {Camera} */
function readCamera(v, i) {
  const name = `cameras[${i}]`;
  need(isObject(v), `${name} must be an object`);
  need(typeof v.name === 'string' && /^[\w-]{1,40}$/.test(v.name), `${name}.name must be letters, digits, - or _`);
  for (const side of ['width', 'height']) {
    number(v[side], `${name}.${side}`, MIN_SIDE_PX, MAX_SIDE);
    need(Number.isInteger(v[side]), `${name}.${side} must be a whole number`);
  }
  number(v.hfovDeg, `${name}.hfovDeg`, 1, 170);
  if (v.vfovDeg !== undefined) number(v.vfovDeg, `${name}.vfovDeg`, 1, 170);
  need(v.detect === 'tags' || v.detect === 'blobs', `${name}.detect must be "tags" or "blobs"`);
  need(isObject(v.mount), `${name}.mount must be an object`);
  const m = v.mount, at = `${name}.mount`;
  const mount = {x: metres(m.x, `${at}.x`), y: metres(m.y, `${at}.y`), z: metres(m.z, `${at}.z`),
    yaw: radians(m.yaw, `${at}.yaw`), pitch: radians(m.pitch, `${at}.pitch`), roll: radians(m.roll, `${at}.roll`)};
  const canvas = createCanvas(intrinsics(v.width, v.height, v.hfovDeg, v.vfovDeg));
  return {name: v.name, detect: v.detect, mount, canvas, drawn: false};
}

/** @param {{log:(text:string)=>void, directory?:string}} options directory: where snapshots may go, default the working directory */
export function createSession({log, directory = process.cwd()}) {
  /** @type {Map<string, Camera>} */
  let cameras = new Map();
  /** @type {import('./view.mjs').LiveView|null} */
  let view = null;

  const cameraFor = (name) => {
    const camera = cameras.get(name);
    need(camera, cameras.size ? `no camera named ${JSON.stringify(name)}` : 'send init first');
    return camera;
  };

  async function init(request) {
    const list = request.cameras, port = request.mjpegPort ?? 0;
    number(port, 'mjpegPort', 0, 65535);
    need(Number.isInteger(port), 'mjpegPort must be a whole number');
    need(Array.isArray(list) && list.length > 0 && list.length <= MAX_CAMERAS, `cameras must list 1 to ${MAX_CAMERAS} cameras`);
    const next = new Map(list.map(readCamera).map((c) => [c.name, c]));
    need(next.size === list.length, 'camera names must differ');
    await view?.close();
    cameras = next;
    view = port ? await startView(port, [...next.keys()], log) : null;
    return {ok: true, protocol: PROTOCOL};
  }

  function frame(request) {
    const camera = cameraFor(request.camera);
    const t = number(request.t, 't', -1e9, 1e9);
    need(isObject(request.robot), 'robot must be an object');
    const robot = {x: metres(request.robot.x, 'robot.x'), y: metres(request.robot.y, 'robot.y'), heading: radians(request.robot.heading, 'robot.heading')};
    const {hives} = request;
    need(isObject(hives) && isObject(hives.red) && isObject(hives.blue), 'hives must hold red and blue');
    // The Limelight pose follows the turret. The shadow stays with the chassis.
    const [x,y,heading] = request.chassis === undefined ? [robot.x,robot.y,robot.heading]
      : triple(request.chassis,'chassis');
    const lamp = request.lamp === undefined ? 'OFF' : request.lamp;
    need(typeof lamp === 'string' && (lamp==='OFF' || Object.hasOwn(bioBuzzColors,lamp)), 'unknown lamp color');
    const world = {
      robot:{x,y,heading}, lamp,
      pollen: pieces(request.pollen, 'pollen'), redNectar: pieces(request.redNectar, 'redNectar'),
      blueNectar: pieces(request.blueNectar, 'blueNectar'), tags: tagList(request.tags),
      walls: pieces(request.walls, 'walls'), flowers:mountPoses(request.flowers),
      frameYaw:radians(request.frameYaw ?? 0,'frameYaw'),
      hives: {red: {angle: radians(hives.red.angle, 'hives.red.angle')}, blue: {angle: radians(hives.blue.angle, 'hives.blue.angle')}},
    };
    const started = performance.now();
    const {canvas} = camera;
    drawScene(canvas, viewFrom(robot, camera.mount), world);
    camera.drawn = true;
    const ms = performance.now() - started;
    // The detectors are handed the picture and the lens, never the world.
    const detections = camera.detect === 'tags' ? detectTags(canvas, canvas.k, TAG_SIZE) : detectBlobs(canvas);
    view?.show(camera.name, canvas);
    return {ok: true, t, detections, ms: Math.round(ms * 100) / 100};
  }

  async function snapshot(request) {
    const {canvas, drawn} = cameraFor(request.camera);
    need(drawn, 'this camera has not drawn a frame yet');
    const problem = await writeInside(directory, request.file, () => encodePng(canvas));
    need(!problem, problem);
    return {ok: true};
  }

  /** @param {string} line @returns {Promise<{reply:object, quit:boolean}>} */
  async function handle(line) {
    try {
      /** @type {any} */
      let request;
      try {
        request = JSON.parse(line);
      } catch {
        throw new BadRequest('not valid JSON');
      }
      need(isObject(request), 'a request must be a JSON object');
      switch (request.op) {
        case 'init': return {reply: await init(request), quit: false};
        case 'frame': return {reply: frame(request), quit: false};
        case 'snapshot': return {reply: await snapshot(request), quit: false};
        case 'quit': return {reply: {ok: true}, quit: true};
        default: throw new BadRequest(`unknown op ${JSON.stringify(request.op)}`);
      }
    } catch (error) {
      if (!(error instanceof BadRequest)) log(error instanceof Error ? error.stack ?? error.message : String(error));
      return {reply: {ok: false, error: error instanceof Error ? error.message : String(error)}, quit: false};
    }
  }

  return {handle, close: async () => view?.close()};
}
