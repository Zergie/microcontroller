import {forward,inverse,fromPulses,toPulses,maxReach} from './kinematics.js';
import {geometry} from './arm-geometry.js';

// Follow the requested Cartesian direction until a configured joint rate or
// workspace boundary is reached. The geometric units set direction, not a cap.
export function jogTargets(axes,calibration,direction,seconds,strength=1) {
  if(!calibration||!Number.isFinite(seconds)||seconds<=0||!Number.isFinite(strength)||strength<=0||strength>1||
    !['turn','reach','height'].every(key=>Number.isFinite(direction[key])&&Math.abs(direction[key])<=1)||
    !['turn','reach','height'].some(key=>direction[key]))return null;
  const joints=axes.slice(0,3),angles=fromPulses(joints,calibration),current=forward(angles);
  const budget=joints.map(a=>a.step_us*50*Math.min(seconds,.1)*strength);
  if(budget.some(n=>!Number.isFinite(n)||n<=0))return null;
  const radius=Math.hypot(current.x,current.y),yaw=Math.atan2(current.y,current.x);
  function at(distance){
    const reach=radius+direction.reach*40*distance,turn=yaw+direction.turn*45*distance*Math.PI/180;
    const point={x:reach*Math.cos(turn),y:reach*Math.sin(turn),height:current.height+direction.height*40*distance};
    if(reach<0||point.height<0||point.height>geometry.shoulderHeight+maxReach)return null;
    const solutions=inverse(point).map(solution=>({angles:solution,pulses:toPulses(solution,joints,calibration)}))
      .filter(solution=>solution.pulses).sort((a,b)=>a.angles.reduce((n,v,i)=>n+(v-angles[i])**2,0)-b.angles.reduce((n,v,i)=>n+(v-angles[i])**2,0));
    const pulses=solutions[0]?.pulses;
    return pulses&&pulses.every((p,i)=>Math.abs(p-joints[i].current_us)<=budget[i]+1e-8)?{point,pulses}:null;
  }
  // Avoid a complete yaw revolution making a later point look reachable again.
  const horizon=Math.min(direction.turn?2/Math.abs(direction.turn):Infinity,
    direction.reach?2*maxReach/(40*Math.abs(direction.reach)):Infinity,
    direction.height?2*maxReach/(40*Math.abs(direction.height)):Infinity);
  if(!at(0))return null;
  let low=0,high=Math.min(seconds,horizon),best=null;
  while(high<horizon){
    const candidate=at(high);if(!candidate)break;
    low=high;best=candidate;high=Math.min(high*2,horizon);
  }
  for(let i=0;i<24;++i){const middle=(low+high)/2,candidate=at(middle);if(candidate){low=middle;best=candidate;}else high=middle;}
  return best&&best.pulses.some((p,i)=>p!==joints[i].current_us)?best:null;
}
