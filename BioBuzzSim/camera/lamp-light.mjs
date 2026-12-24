// Two moving shadow maps for direct light. Diffuse spill is softer and
// omnidirectional. Both paths use the same distances as the desktop viewer.
import {bioBuzzLamp as lamp, bioBuzzColors} from './floodlights.mjs';
import {intrinsics, toCamera, turnToCamera, viewFrom} from './pinhole.mjs';
import {createCanvas, drawBall, fillDepth} from './raster.mjs';
import {POLLEN_RADIUS, NECTAR_RADIUS} from '../physics/constants.mjs';

const SIDE=192, K=intrinsics(SIDE,SIDE,lamp.angle*360/Math.PI);
const OUTER=Math.cos(lamp.angle), INNER=Math.cos(lamp.angle*(1-lamp.penumbra));
const BLACK=[0,0,0], zero=()=>0;
const maps=new WeakMap();
const EXPOSURE=.23;

function cutoff(d2,range) {
  const q=d2/(range*range), t=Math.max(0,1-q*q);
  return t*t;
}

// The cone ends above the foam. The diffuse part alone reaches the
// ground, so tabulate one radial footprint and stamp it twice per frame.
const footprints=new Map();
function addSpill(floor,width,scale,x,y) {
  const r=Math.ceil(lamp.spillRange*scale), size=2*r+1;
  let table=footprints.get(scale);
  if(!table) {
    table=new Uint16Array(size*size);
    for(let dy=-r;dy<=r;dy++) for(let dx=-r;dx<=r;dx++) {
      const d2=(dx*dx+dy*dy)/(scale*scale)+lamp.z*lamp.z;
      const e=EXPOSURE*lamp.spill*lamp.z*cutoff(d2,lamp.spillRange)/(d2*Math.sqrt(d2));
      // The two sources share the top byte. Saturate at 127 per emitter.
      table[(dy+r)*size+dx+r]=Math.min(127,Math.round(100*e))<<8;
    }
    footprints.set(scale,table);
  }
  const col=Math.floor(width/2+x*scale)-r, row=Math.floor(width/2-y*scale)-r;
  for(let v=Math.max(1-row,0);v<Math.min(width-1-row,size);v++) {
    const offset=(row+v)*width+col;
    for(let u=Math.max(1-col,0);u<Math.min(width-1-col,size);u++)
      floor[offset+u]+=table[v*size+u];
  }
}

function emitter(map,side,world,faces) {
  const view=viewFrom(world.robot,{x:lamp.x,y:side*lamp.y,z:lamp.z,
    yaw:0,pitch:Math.atan2(lamp.up,lamp.forward),roll:0});
  const [x,y,z]=view.at, {forward,right,down}=view;
  map.depth.fill(0);
  for(const face of faces) {
    if(face.part==='robot') continue; // coarse chassis box encloses the two emitters
    fillDepth(map,face.points.map(p=>toCamera(view,p)),turnToCamera(view,face.normal));
  }
  for(const list of [world.pollen,world.redNectar,world.blueNectar]) {
    const r=list===world.pollen ? POLLEN_RADIUS : NECTAR_RADIUS;
    for(const p of list) drawBall(map,toCamera(view,p),r,BLACK,zero);
  }

  // Camera exposure is estimated relative to the white venue lights. Softening
  // near the lens prevents a point-source singularity inside the diffuser.
  function power(a,b,c,d2,radius) {
    if (d2>=lamp.range*lamp.range) return 0;
    const d=Math.sqrt(d2), depth=a*forward[0]+b*forward[1]+c*forward[2];
    let intensity=lamp.spill*cutoff(d2,lamp.spillRange);
    if(depth>OUTER*d) {
      const u=Math.floor(K.cx+K.fx*(a*right[0]+b*right[1])/depth);
      const v=Math.floor(K.cy+K.fy*(a*down[0]+b*down[1]+c*down[2])/depth);
      if(map.depth[v*SIDE+u]*(depth*(1-radius/d)-.012)<=1) {
        const t=Math.min(1,(depth/d-OUTER)/(INNER-OUTER));
        intensity+=lamp.beam*t*t*(3-2*t)*cutoff(d2,lamp.range);
      }
    }
    return EXPOSURE*intensity/(Math.max(.01,d2)*Math.max(.001,d));
  }
  return {
    stamp(floor,width,scale) {addSpill(floor,width,scale,x,y);},
    surface(px,py,pz,n) {
      const a=px-x,b=py-y,c=pz-z, incidence=-(n[0]*a+n[1]*b+n[2]*c);
      return incidence<=0 ? 0 : incidence*power(a,b,c,a*a+b*b+c*c,0);
    },
    ray(camera,p,r) {
      const a=p[0]-x,b=p[1]-y,c=p[2]-z;
      const gain=power(a,b,c,a*a+b*b+c*c,r);
      return turnToCamera(camera,[-a*gain,-b*gain,-c*gain]);
    }
  };
}

export function lampLighting(canvas,world,faces) {
  const rgb=bioBuzzColors[world.lamp];
  if (!world.robot || !rgb) return null;
  if(!maps.has(canvas)) maps.set(canvas,[createCanvas(K),createCanvas(K)]);
  const [a,b]=maps.get(canvas);
  const left=emitter(a,1,world,faces), right=emitter(b,-1,world,faces);
  return {
    rgb,
    stamp(floor,width,scale) {left.stamp(floor,width,scale); right.stamp(floor,width,scale);},
    near(center,corner) {
      const dx=center[0]-world.robot.x,dy=center[1]-world.robot.y;
      const radius=Math.hypot(center[0]-corner[0],center[1]-corner[1],center[2]-corner[2]);
      return dx*dx+dy*dy < (lamp.range+Math.hypot(lamp.x,lamp.y)+radius)**2;
    },
    surface(x,y,z,n) {return left.surface(x,y,z,n)+right.surface(x,y,z,n);},
    sphere(view,p,radius) {
      const a=left.ray(view,p,radius),b=right.ray(view,p,radius);
      return {rgb,power:(x,y,z)=>Math.max(0,x*a[0]+y*a[1]+z*a[2])+Math.max(0,x*b[0]+y*b[1]+z*b[2])};
    }
  };
}
