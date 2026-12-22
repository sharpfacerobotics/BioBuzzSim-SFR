// One spring mode per side. Each center panel moves normal to the field.
// Both outside panels pivot about the corners to follow the center panel
// without free joints or gaps at the seams. The same poses drive the cameras
// and AdvantageScope. Mass, spring rate and damping are estimates.
import {BOUNCE, FIELD_HALF, FRICTION} from './constants.mjs';
import {Z_AXIS, quatAxisAngle, r4} from './geometry.mjs';
import {wallPanels} from './shapes.mjs';

// Effective moving mass including connected rails. The near rail in playoff 6
// peaks ~0.1 s after contact and first returns near rest ~0.25 s after contact.
const MASS = 20;
const SPAN = 2*FIELD_HALF/3;
// Panels contact chassis and pieces, never intersecting perpendicular rails.
const GROUP_PANEL = (0x0040 << 16) | (0x0002 | 0x0020 | 0x0004);

export function buildWalls(ctx) {
  const {R, world, tuning} = ctx;
  const panels = wallPanels();
  for (let i=0; i<12; i+=3) {
    const alongY = i === 0 || i === 6;
    const {center,half} = panels[i+1];
    const desc = tuning.wallSpring === 0 ? R.RigidBodyDesc.fixed() :
      R.RigidBodyDesc.dynamic().setGravityScale(0).enabledTranslations(alongY,!alongY,false)
        .enabledRotations(false,false,false);
    const body = world.createRigidBody(desc.setTranslation(center.x,center.y,center.z));
    const colliders = [];
    for (const side of [-1,0,1]) {
      const collider = world.createCollider(R.ColliderDesc.cuboid(half.x,half.y,half.z)
        .setTranslation(alongY ? 0 : SPAN*side, alongY ? SPAN*side : 0, 0)
        .setMass(side === 0 ? MASS : 0).setFriction(FRICTION).setCollisionGroups(GROUP_PANEL)
        .setRestitution(Math.max(BOUNCE.wall,tuning.chassisRestitution))
        .setRestitutionCombineRule(R.CoefficientCombineRule.Min), body);
      ctx.structures.add(collider.handle);
      colliders.push(collider);
    }
    ctx.walls.push({body, colliders, alongY, center, offset:0});
  }
}

function displacement({body,alongY,center}) {
  const pos = body.translation();
  return alongY ? pos.x-center.x : pos.y-center.y;
}

function angle(alongY, side, d) {
  return (alongY ? 1 : -1)*side*Math.atan(d / SPAN);
}

/** Integrate spring force at both seams. Damping removes energy. The
 * progressive stop resists unusually strong impacts past 4 cm of travel. */
export function springWalls(ctx, h) {
  const k = 2*ctx.tuning.wallSpring;
  if (!k) return;
  const damping = .52*Math.sqrt(k*MASS);
  for (const wall of ctx.walls) {
    const {body,colliders,alongY} = wall;
    if (body.isSleeping()) continue;
    const d = displacement(wall);
    const v = body.linvel(), speed = alongY ? v.x : v.y;
    const force = -k*d - 36000*Math.sign(d)*Math.max(0,Math.abs(d)-.04) - damping*speed;
    body.applyImpulse({x:alongY ? force*h : 0,y:alongY ? 0 : force*h,z:0},false);
    if (Math.abs(d-wall.offset) < .00001) continue;
    wall.offset = d;
    for (const side of [-1,1]) {
      const panel = colliders[1+side];
      panel.setTranslationWrtParent({x:alongY ? -d/2 : SPAN*side, y:alongY ? SPAN*side : -d/2,z:0});
      panel.setRotationWrtParent(quatAxisAngle(Z_AXIS, angle(alongY,side,d)));
    }
  }
}

// [field X displacement, field Y displacement, yaw] about each panel center.
export function wallState(ctx) {
  const poses = [];
  for (const wall of ctx.walls) {
    const d = displacement(wall);
    for (const side of [-1,0,1]) {
      const delta = r4(side === 0 ? d : d/2);
      poses.push([wall.alongY ? delta : 0,wall.alongY ? 0 : delta,r4(angle(wall.alongY,side,d))]);
    }
  }
  return poses;
}
