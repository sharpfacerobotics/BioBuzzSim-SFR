// White ceiling lights aligned with AdvantageScope's FTC scene. All three
// maps are rendered from live poses before the camera sees the field.
import {createCanvas, drawBall, fillDepth} from './raster.mjs';
import {lampLighting} from './lamp-light.mjs';
import {turnToCamera} from './pinhole.mjs';
import {POLLEN_RADIUS, NECTAR_RADIUS} from '../physics/constants.mjs';

const HEIGHT = 4, SIDE = 384, SCALE = SIDE/4, HALF = SIDE/2;
const FILL = .62; // diffuse bounce from the venue, in camera brightness units
const BLACK = [0,0,0], unlit = () => 0;
const cache = new WeakMap();

class CeilingLight {
  constructor(x,y) {
    this.x = x;
    this.y = y;
    // Off-axis projection. The floor maps to the same texels from all
    // lamps, so we can precompute incidence and distance falloff once.
    this.map = createCanvas({width:SIDE,height:SIDE,fx:HEIGHT*SCALE,fy:HEIGHT*SCALE,
      cx:HALF+x*SCALE,cy:HALF-y*SCALE});
    this.power = new Float32Array(SIDE*SIDE);
    for(let v=0; v<SIDE; v++) for(let u=0; u<SIDE; u++) {
      const dx = (u+.5-HALF)/SCALE-x, dy = (HALF-v-.5)/SCALE-y;
      const d2 = dx*dx+dy*dy+HEIGHT*HEIGHT;
      this.power[v*SIDE+u] = 3*HEIGHT/(d2*Math.sqrt(d2));
    }
  }

  render(faces,world) {
    const {x,y,map} = this;
    map.depth.fill(0);
    const local = p => [p[0]-x,y-p[1],HEIGHT-p[2]];
    for(const {points,normal:n} of faces) {
      const p = points[0];
      if ((x-p[0])*n[0]+(y-p[1])*n[1]+(HEIGHT-p[2])*n[2] <= 0) continue;
      fillDepth(map,points.map(local),[n[0],-n[1],-n[2]]);
    }
    for(const list of [world.pollen,world.blueNectar,world.redNectar]) {
      const radius = list===world.pollen ? POLLEN_RADIUS : NECTAR_RADIUS;
      for(const p of list) drawBall(map,local(p),radius,BLACK,unlit);
    }
  }

  // Compare depth along a ray toward this lamp. Bias rejects self-shadowing.
  // For a ball, test its lit surface rather than the occluded center.
  sample(p,radius=0) {
    const x=this.x-p[0], y=this.y-p[1], z=HEIGHT-p[2];
    if (z<=0) return [0,0,0];
    const d2=x*x+y*y+z*z, d=Math.sqrt(d2);
    const k=this.map.k;
    const u=Math.floor(k.cx-k.fx*x/z), v=Math.floor(k.cy+k.fy*y/z);
    if(u>=0 && v>=0 && u<SIDE && v<SIDE &&
       this.map.depth[v*SIDE+u]*(z-radius*z/d-.014)>1) return [0,0,0];
    const gain = Math.min(.23,3/d2)/d;
    return [gain*x,gain*y,gain*z];
  }
}

function illumination(rays,x,y,z) {
  let s=FILL;
  for (let i=0;i<rays.length;i++) {
    const r=rays[i];
    s+=Math.max(0,x*r[0]+y*r[1]+z*r[2]);
  }
  return Math.min(1.08,s);
}

export function lighting(canvas,faces,world) {
  let state=cache.get(canvas);
  if(!state) {
    state={lights:[new CeilingLight(0,0),new CeilingLight(2,-1.5),new CeilingLight(-2,1.5)],
      energy:new Float32Array(SIDE*SIDE), floor:new Uint16Array(SIDE*SIDE)};
    cache.set(canvas,state);
  }
  const {lights,energy,floor}=state;
  energy.fill(FILL);
  for(const light of lights) {
    light.render(faces,world);
    const {depth}=light.map;
    for(let i=0;i<depth.length;i++) if(depth[i]<=1/HEIGHT) energy[i]+=light.power[i];
  }
  // Filter visibility in tile space. Three distinct shadows overlap where
  // multiple light paths are blocked. The 2 m border is outside the field.
  for(let i=SIDE+1;i<energy.length-SIDE-1;i++) {
    floor[i]=Math.round(200*(4*energy[i]+2*(energy[i-1]+energy[i+1]+energy[i-SIDE]+energy[i+SIDE])
      +energy[i-SIDE-1]+energy[i-SIDE+1]+energy[i+SIDE-1]+energy[i+SIDE+1])/16);
  }
  const lamp=lampLighting(canvas,world,faces);
  // Top byte is the colored spill and low byte is ceiling brightness.
  lamp?.stamp(floor,SIDE,SCALE);
  return {
    lamp,
    tile(x,y) { return floor[Math.floor(HALF-y*SCALE)*SIDE+Math.floor(HALF+x*SCALE)]; },
    surface(p,n) { return illumination(lights.map(l=>l.sample(p)),n[0],n[1],n[2]); },
    sphere(view,p,radius) {
      const rays=lights.map(l=>turnToCamera(view,l.sample(p,radius)));
      return (x,y,z) => illumination(rays,x,y,z);
    }
  };
}
