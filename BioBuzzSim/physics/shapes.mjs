// Pure geometry of every structure, as oriented boxes. No Rapier here: the physics colliders
// (field.mjs, hive.mjs) and the camera helper (BioBuzzSim/camera/) are both built from these
// functions, so pictures and collisions agree.
//
// Box: {part, center:{x,y,z}, half:{x,y,z}, quat:{x,y,z,w}} in the FTC field frame (metres).
// Dimension sources are in constants.mjs ("manual fig 9-x", "FTC field", "team", "assumption").
//
// HIVE (manual figs 9-9 to 9-11): a straight arm in the X-Z plane on a hinge along Y, a CELL at each
// end. Joint angle 0 is the resting stop with CELL A upward (arm tilted 30 degrees); the other stop
// (blue +pi/3, red -pi/3) tilts it 30 degrees the other way with CELL B upward. Red's CELL A is on
// the audience side (+X), blue's on the far side (-X). Each CELL is closed at its inner end (toward
// the pivot) and open at its outer end, with a flat floor, two side walls and a two-slope roof.
//
// CELL-local frame: s along the arm outward from the CELL's inner face, y across (along the hinge),
// w up from the floor's top surface, perpendicular to the arm.

import {FIELD_HALF, FLOOR_HALF, FLOWER, FLOWERS, HIVE, TAG_SIZE, WALL_HEIGHT, WALL_THICKNESS} from './constants.mjs';
import {add, IDENTITY, quatAxisAngle, quatMul, rotate, Z_AXIS} from './geometry.mjs';

/** @typedef {import('./geometry.mjs').Vec3} Vec3 */
/** @typedef {import('./geometry.mjs').Quat} Quat */
/** @typedef {{part:string, center:Vec3, half:Vec3, quat:Quat}} Box */
/** @typedef {'red'|'blue'} Color */
/** @typedef {{side:number, origin:Vec3, rot:Quat}} CellFrame side: +1 audience (+X) end, -1 far end */

const box = (part, half, center, quat = IDENTITY) => ({part, half, center, quat});
const X_AXIS = Object.freeze({x: 1, y: 0, z: 0});

/** Hinge axis, FTC frame: -Y, so a positive joint angle raises the +X end of an arm. */
export const HINGE_AXIS = Object.freeze({x: 0, y: -1, z: 0});
export const CELL_HALF_WIDTH = HIVE.cellWidth / 2; // manual fig 9-11
const CELL_INNER = HIVE.cellGap / 2; // manual fig 9-9: inner face 0.239 from the pivot along the arm
/** Tag centres under the CELL floor: 0.116 from the inner end (read off manual fig 9-16) and these
 * offsets across the CELL (read off manual fig 9-16), printed side down, just outside the floor. */
const TAG_S = 0.116;
const TAG_Y = [-0.1645, -0.0696, 0.0696, 0.1645];
const TAG_W = -HIVE.wall - 0.001;
/** Tag ids in order of increasing FTC Y (manual fig 9-17): audience-side and far-side CELL of each HIVE. */
const TAG_IDS = {
  red: {audience: [34, 35, 36, 37], far: [33, 32, 31, 30]},
  blue: {audience: [38, 39, 40, 41], far: [45, 44, 43, 42]},
};

/** Rotation of a HIVE's moving part at a joint angle. @param {number} angle */
export const hingeRotation = (angle) => quatAxisAngle(HINGE_AXIS, angle);

/** Pivot: x = 0, y = +-half the 0.6475 centre spacing (manual fig 9-10), height manual fig 9-8. @param {Color} color */
export function hivePivot(color) {
  return {x: 0, y: color === 'blue' ? HIVE.pivotY : -HIVE.pivotY, z: HIVE.pivotHeight};
}

/** Body frame = FTC axes at the resting stop. Level arm -> resting tilt (30 degrees, CELL A end up). @param {Color} color */
const restRotation = (color) => hingeRotation(-HIVE.alternate[color] / 2);

/** CELL frames in the moving body's frame (origin at the pivot). @param {Color} color @returns {{A:CellFrame,B:CellFrame}} */
export function cellFrames(color) {
  const rest = restRotation(color);
  const frame = (side) => {
    const level = side > 0 ? IDENTITY : quatAxisAngle(Z_AXIS, Math.PI); // s along +X or -X
    return {side, origin: rotate(rest, {x: side * CELL_INNER, y: 0, z: HIVE.floorOffset}), rot: quatMul(rest, level)};
  };
  const a = color === 'red' ? 1 : -1; // red's upward CELL at the start is on the audience side, blue's on the far side
  return {A: frame(a), B: frame(-a)};
}

/** A CELL-local point in the moving body's frame. @param {CellFrame} cell @param {Vec3} p */
export const cellToBody = (cell, p) => add(cell.origin, rotate(cell.rot, p));

/** A CELL-local point in the field at a joint angle. @param {Color} color @param {number} angle @param {CellFrame} cell @param {Vec3} p */
export function cellToField(color, angle, cell, p) {
  return add(hivePivot(color), rotate(hingeRotation(angle), cellToBody(cell, p)));
}

/** Panels of one CELL in its own frame (manual fig 9-9 length, fig 9-11 cross-section, assumption thickness). */
function cellPanels() {
  const L = HIVE.cellLength, W = CELL_HALF_WIDTH, H = HIVE.sideHeight, P = HIVE.peakHeight, t = HIVE.wall;
  const extra = CELL_INNER - HIVE.barStart;
  const panels = [
    box('floor', {x: L / 2, y: W + t, z: t / 2}, {x: L / 2, y: 0, z: -t / 2}),
    box('back', {x: t / 2, y: W + t, z: H / 2}, {x: t / 2, y: 0, z: H / 2}),
    box('bar', {x: (L + extra) / 2, y: HIVE.armBar / 2, z: HIVE.armBar / 2}, {x: (L - extra) / 2, y: 0, z: -t - HIVE.armBar / 2}),
  ];
  // The gable of the closed end, in narrow steps under the roof line.
  const step = (P - H) / 7;
  for (let k = 0; k < 7; k++) {
    const mid = H + (k + 0.5) * step;
    panels.push(box('back', {x: t / 2, y: W * (1 - (mid - H) / (P - H)), z: step / 2}, {x: t / 2, y: 0, z: mid}));
  }
  const span = Math.hypot(W, P - H), pitch = Math.atan2(P - H, W);
  for (const side of [-1, 1]) {
    panels.push(box('side', {x: L / 2, y: t / 2, z: H / 2}, {x: L / 2, y: side * (W + t / 2), z: H / 2}));
    const q = quatAxisAngle(X_AXIS, -side * pitch);
    const n = rotate(q, {x: 0, y: 0, z: 1});
    panels.push(box('roof', {x: L / 2, y: span / 2 + t, z: t / 2},
      {x: L / 2, y: side * W / 2 + n.y * t / 2, z: (H + P) / 2 + n.z * t / 2}, q));
  }
  return panels;
}

/** Is a CELL-local point inside the CELL (behind the open end, under the roof)? @param {Vec3} c */
export function insideCellLocal(c) {
  const W = CELL_HALF_WIDTH, H = HIVE.sideHeight, P = HIVE.peakHeight;
  if (c.x < HIVE.wall || c.x > HIVE.cellLength || Math.abs(c.y) > W || c.z < -0.01) return false;
  return c.z <= H + (P - H) * (1 - Math.abs(c.y) / W);
}

/** CELL panels in the moving body's frame, part 'cell-A' / 'cell-B'. @param {Color} color @returns {Box[]} */
export function hiveCellLocalBoxes(color) {
  const out = [];
  for (const [key, cell] of Object.entries(cellFrames(color))) {
    for (const p of cellPanels()) out.push(box(`cell-${key}`, p.half, cellToBody(cell, p.center), quatMul(cell.rot, p.quat)));
  }
  return out;
}

/** The moving part of one HIVE (its two CELLs) in the field at a joint angle. @param {Color} color @param {number} angle */
export function hiveBoxes(color, angle) {
  const q = hingeRotation(angle), pivot = hivePivot(color);
  return hiveCellLocalBoxes(color).map((b) => box(b.part, b.half, add(pivot, rotate(q, b.center)), quatMul(q, b.quat)));
}

/** Rotation taking +Z to unit vector d. @param {Vec3} d */
function fromZ(d) {
  const axis = {x: -d.y, y: d.x, z: 0}, s = Math.hypot(axis.x, axis.y);
  if (s < 1e-9) return IDENTITY;
  return quatAxisAngle({x: axis.x / s, y: axis.y / s, z: 0}, Math.acos(Math.max(-1, Math.min(1, d.z))));
}

/**
 * FTC V1 am-5854, measured in the same assembly as the AdvantageScope component.
 * The full width/depth dimensions include the feet. The 1.9 mm horizontal flange
 * is below the chassis. Only the folded lip, end brackets and leaning tubes block it.
 * @returns {Box[]}
 */
export function hiveFrameBoxes() {
  const out = [], b = HIVE.beam / 2;
  const beam = (half, center, q) => out.push(box('hive-frame',half,center,q));
  for (const ey of [-1, 1]) {
    // am-5878 folded sheet. The taller end brackets extend beyond the lip.
    beam({x:.4712,y:.006,z:.0273}, {x:0,y:ey*.6172,z:.0273});
    for (const fx of [-1, 1]) {
      beam({x:.029,y:.0238,z:.026}, {x:fx*(HIVE.frameDepth/2-.029),y:ey*.6023,z:.028});
      // The tubes meet the top block below the bearing. Their axes lean
      // toward the centre along both X and Y.
      const axis = {x:-fx*.394655, y:-ey*.241922, z:.886409};
      beam({x:b,y:b,z:.581025}, {x:fx*.24215,y:ey*.464,z:.5285}, fromZ(axis));
    }
    beam({x:.0388,y:.0413,z:.0602}, {x:0,y:ey*.308,z:1.063});
  }
  beam({x:b,y:.305,z:b}, {x:0,y:0,z:1.0528});
  // Two inclined center sign panels can deflect a shot through the frame.
  for (const side of [-1,1]) {
    beam({x:.0016,y:.383,z:.082}, {x:side*.074,y:0,z:.941}, hingeRotation(side*.419));
  }
  return out;
}

/** A square ring (rings of manual fig 9-12) in FLOWER-local u, v. */
function ring(at, q, hole, z0, z1) {
  const o = FLOWER.outerHalf, h = hole / 2, zc = (z0 + z1) / 2, hz = (z1 - z0) / 2;
  return [
    box('flower', {x: (o - h) / 2, y: o, z: hz}, at((o + h) / 2, 0, zc), q),
    box('flower', {x: (o - h) / 2, y: o, z: hz}, at(-(o + h) / 2, 0, zc), q),
    box('flower', {x: h, y: (o - h) / 2, z: hz}, at(0, (o + h) / 2, zc), q),
    box('flower', {x: h, y: (o - h) / 2, z: hz}, at(0, -(o + h) / 2, zc), q),
  ];
}

/** One FLOWER (manual fig 9-12, simplified to boxes). Local u faces the retrieval opening. */
export function flowerBoxes(flower) {
  const yaw = Math.atan2(flower.open[1], flower.open[0]);
  const q = quatAxisAngle(Z_AXIS, yaw), c = Math.cos(yaw), s = Math.sin(yaw);
  const at = (u, v, z) => ({x: flower.x + u * c - v * s, y: flower.y + u * s + v * c, z});
  const F = FLOWER, o = F.outerHalf, low = F.opening + F.ring, high = F.height - F.ring;
  const out = [
    ...ring(at, q, F.bottomHole + 0.003, 0, F.bottomRing), // 1.5 mm clearance round the bottom POLLEN (assumption)
    ...ring(at, q, F.ringHole, F.opening, low),
    ...ring(at, q, F.ringHole, high, F.height),
    // Square extrusion on the wall side joins the bottom and middle rings; the field side stays open.
    box('flower', {x: F.extrusion / 2, y: F.extrusion / 2, z: (F.opening - F.bottomRing) / 2},
      at(-(o - F.extrusion / 2), 0, (F.opening + F.bottomRing) / 2), q),
    box('flower', {x: 0.003, y: o, z: F.backstop / 2}, at(-(o - 0.003), 0, F.height + F.backstop / 2), q),
  ];
  for (const du of [-1, 1]) for (const dv of [-1, 1]) {
    out.push(box('flower', {x: F.pipe / 2, y: F.pipe / 2, z: (high - low) / 2},
      at(du * F.pipeCentre, dv * F.pipeCentre, (low + high) / 2), q));
  }
  return out;
}

/** Floor slab (top at z = 0), perimeter wall, FLOWERs and the HIVE frame: at their resting poses. @returns {Box[]} */
export function fieldBoxes() {
  const t = WALL_THICKNESS / 2, h = WALL_HEIGHT / 2, reach = FIELD_HALF + WALL_THICKNESS;
  const out = [box('floor', {x: FLOOR_HALF, y: FLOOR_HALF, z: 0.05}, {x: 0, y: 0, z: -0.05})];
  for (const s of [-1, 1]) {
    out.push(box('wall', {x: t, y: reach, z: h}, {x: s * (FIELD_HALF + t), y: 0, z: h}));
    out.push(box('wall', {x: reach, y: t, z: h}, {x: 0, y: s * (FIELD_HALF + t), z: h}));
  }
  for (const flower of FLOWERS) out.push(...flowerBoxes(flower));
  out.push(...hiveFrameBoxes());
  return out;
}

/**
 * Live AprilTag poses on the outside of both CELL floors of one HIVE at a joint angle (manual figs 9-16, 9-17).
 * c: centre; n: outward unit normal (printed side, the floor's underside); u: unit vector to the tag's top edge,
 * outward along the arm (bottom edge toward the field centre). Field frame.
 * @param {Color} color @param {number} angle
 * @returns {{id:number, c:number[], n:number[], u:number[], size:number}[]}
 */
export function tagPoses(color, angle, frameYaw=0) {
  const q = hingeRotation(angle), arr = (v) => [v.x, v.y, v.z], tags = [];
  for (const cell of Object.values(cellFrames(color))) {
    const ids = TAG_IDS[color][cell.side > 0 ? 'audience' : 'far'];
    const rot = quatMul(q, cell.rot);
    const n = arr(rotate(rot, {x: 0, y: 0, z: -1})), u = arr(rotate(rot, {x: 1, y: 0, z: 0}));
    // CELL-local y runs along FTC +Y on the audience end and -Y on the far end; ids go by increasing FTC Y.
    const offsets = [...TAG_Y].sort((a, b) => cell.side * a - cell.side * b);
    offsets.forEach((y, i) => {
      tags.push({id: ids[i], c: arr(cellToField(color, angle, cell, {x: TAG_S, y, z: TAG_W})), n, u, size: TAG_SIZE});
    });
  }
  if (frameYaw) {
    const c=Math.cos(frameYaw), s=Math.sin(frameYaw);
    for (const tag of tags) for (const v of [tag.c,tag.n,tag.u]) {
      [v[0],v[1]]=[c*v[0]-s*v[1],s*v[0]+c*v[1]];
    }
  }
  return tags;
}

/** Panel order is -X, -Y, +X, +Y. Within a side, parallel coordinates
 * increase from negative to positive. Shared by collision and camera models. */
export function wallPanels(motion = []) {
  const out = [], half = FIELD_HALF/3, t = WALL_THICKNESS/2, z = WALL_HEIGHT/2;
  for (const sign of [-1,1]) for (const alongY of [true,false]) {
    const normal = sign*(FIELD_HALF+t);
    for (const along of [-2*half, 0, 2*half]) {
      const [dx,dy,yaw] = motion[out.length] ?? [0,0,0];
      const x = (alongY ? normal : along)+dx, y = (alongY ? along : normal)+dy;
      out.push(box('wall', {x:alongY ? t : half, y:alongY ? half : t, z},
        {x,y,z}, quatAxisAngle(Z_AXIS,yaw)));
    }
  }
  return out;
}
