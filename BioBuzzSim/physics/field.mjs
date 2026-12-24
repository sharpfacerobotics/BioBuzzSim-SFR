// Ground, spring-mounted frame, and FLOWER mounts. The same rigid bodies carry
// contacts, the two HIVE hinges, the camera geometry and the logged poses.
import {BOUNCE, FLOWERS, FRICTION, GROUP_DEFAULT, GROUP_FRAME} from './constants.mjs';
import {buildWalls} from './walls.mjs';
import {fieldBoxes, flowerBoxes, hiveFrameBoxes} from './shapes.mjs';
import {IDENTITY, r4, rotate, sub} from './geometry.mjs';

// Only the robot and game pieces contact the mounts. The floor and mounting
// brackets overlap the support geometry by design.
const CONTACTS = 0x0002 | 0x0020 | 0x0004;
const ZERO = {x:0,y:0,z:0};
const WALL_FOR_FLOWER = [0,3,2,1]; // FLOWERS order vs -X, -Y, +X, +Y
const FRAME_INERTIA = 14, FLOWER_INERTIA = .38; // estimated effective kg m²

function attachBoxes(ctx, body, boxes, group) {
  const {R, world} = ctx;
  for (const b of boxes) {
    const pos = sub(b.center,body.translation());
    const floor = b.part === 'floor';
    const bounce = floor ? ctx.tuning.floorBounce : b.part === 'flower' ? BOUNCE.flower
      : Math.max(BOUNCE.wall,ctx.tuning.chassisRestitution);
    const desc = R.ColliderDesc.cuboid(b.half.x,b.half.y,b.half.z).setTranslation(pos.x,pos.y,pos.z)
      .setRotation(b.quat).setDensity(0).setFriction(FRICTION).setCollisionGroups(group)
      .setRestitution(bounce)
      .setRestitutionCombineRule(R.CoefficientCombineRule.Min);
    const collider = world.createCollider(desc,body);
    if (floor) ctx.floor = collider;
    else ctx.structures.add(collider.handle);
    if (b.part === 'hive-frame') ctx.frame.add(collider.handle);
  }
}

function support(R, mass, inertia) {
  return R.RigidBodyDesc.dynamic().setGravityScale(0)
    .setAdditionalMassProperties(mass,ZERO,{x:inertia,y:inertia,z:inertia},IDENTITY);
}

export function buildField(ctx) {
  const {R,world} = ctx;
  buildWalls(ctx);
  attachBoxes(ctx,world.createRigidBody(R.RigidBodyDesc.fixed()),
    fieldBoxes().filter(b => b.part === 'floor'), GROUP_DEFAULT);

  // The feet twist about the centre of the footprint. The frame cannot
  // walk across the floor. Off-centre contact provides the actual torque.
  const frame = ctx.tuning.frameSpring === 0 ? R.RigidBodyDesc.fixed() :
    support(R,30,FRAME_INERTIA).enabledTranslations(false,false,false).enabledRotations(false,false,true);
  ctx.support = world.createRigidBody(frame);
  attachBoxes(ctx,ctx.support,hiveFrameBoxes(),GROUP_FRAME & (0xffff0000 | CONTACTS));

  ctx.flowers = FLOWERS.map((f,i) => {
    const wall = ctx.walls[WALL_FOR_FLOWER[i]].body;
    const base = {x:f.x,y:f.y,z:0};
    // Resolve the light bracket against the much heavier panel and robot.
    const body = world.createRigidBody(support(R,1.2,FLOWER_INERTIA)
      .setAdditionalSolverIterations(2).setTranslation(f.x,f.y,0));
    attachBoxes(ctx,body,flowerBoxes(f),(0x0080 << 16) | CONTACTS);
    // A contact on the flower loads its wall. The top can flex independently
    // of the lower mounting point in either horizontal direction.
    const joint = ctx.tuning.flowerSpring === 0 ?
      R.JointData.fixed(sub(base,wall.translation()),IDENTITY,ZERO,IDENTITY) :
      R.JointData.spherical(sub(base,wall.translation()),ZERO);
    world.createImpulseJoint(joint,wall,body,true);
    return {...f, body, base, direction:f.open};
  });
}

// Return toward the installed orientation, with progressive resistance at
// the limits of the mount. No scripted displacement or time-based animation.
function restore(body,k,inertia,limit,h,dampingRatio) {
  if (!k || body.isSleeping()) return;
  const q = body.rotation(), w = body.angvel();
  const s = Math.hypot(q.x,q.y,q.z);
  const angle = 2*Math.atan2(s,Math.abs(q.w));
  const torque = k*(angle+4*Math.max(0,angle-limit));
  const factor = s ? -Math.sign(q.w)*torque/s : 0;
  const drag = 2*dampingRatio*Math.sqrt(k*inertia);
  body.applyTorqueImpulse({x:h*(factor*q.x-drag*w.x),y:h*(factor*q.y-drag*w.y),
    z:h*(factor*q.z-drag*w.z)},false);
}

// A side blow pins a light bracket between a heavy chassis and a panel
// that cannot move along its rail. Resolve the joint and contact together
// before advancing time. Too few constraint passes can amplify the rebound.
export function resolveFlowerContacts(ctx) {
  const {body,config}=ctx.robot, p=body.translation();
  const reach=Math.hypot(config.length,config.width)/2+.14;
  const near=ctx.flowers.some(f=>(f.x-p.x)**2+(f.y-p.y)**2<reach*reach);
  ctx.world.numInternalPgsIterations=near ? 10 : ctx.normalIterations;
}

export function springMounts(ctx,h) {
  restore(ctx.support,ctx.tuning.frameSpring,FRAME_INERTIA,.035,h,.42);
  for (const f of ctx.flowers) restore(f.body,ctx.tuning.flowerSpring,FLOWER_INERTIA,.055,h,.68);
}

// Retain the same object for a stack across substeps, including while a
// piece is being lifted. The intake needs its live opening direction.
export function updateFlowers(ctx) {
  for (const f of ctx.flowers) {
    const t=f.body.translation(), q=f.body.rotation();
    const open=rotate(q,{x:f.direction[0],y:f.direction[1],z:0});
    f.x=t.x; f.y=t.y; f.position=t; f.rotation=q;
    f.open=[open.x,open.y];
  }
}

export function flowerState(ctx) {
  return ctx.flowers.map(({body}) => {
    const p=body.translation(), q=body.rotation();
    return [p.x,p.y,p.z,q.w,q.x,q.y,q.z].map(r4);
  });
}
