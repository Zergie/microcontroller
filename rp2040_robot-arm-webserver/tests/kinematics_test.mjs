import assert from 'node:assert/strict';
import {forward,inverse,toPulses,maxReach} from '../web/kinematics.js';
const axes=Array.from({length:3},()=>({min_us:500,max_us:2500}));
const calibration=[{low:-90,high:90},{low:-90,high:90},{low:-160,high:160}];
let checked=0;
for(const yaw of [-80,-30,0,45,80])for(const shoulder of [-20,0,20,40,60,90,100])for(const elbow of [-80,-30,20]){
  const point=forward([yaw,shoulder,elbow]);
  const solutions=inverse(point);
  assert(solutions.length);
  assert(solutions.some(angles=>angles.every((a,i)=>Math.abs(a-[yaw,shoulder,elbow][i])<1e-6)));
  for(const angles of solutions){
    const actual=forward(angles);
    for(const key of ['x','y','height'])assert(Math.abs(actual[key]-point[key])<1e-6);
  }
  checked++;
}
assert(checked>50);
assert.deepEqual(inverse({x:maxReach+100,y:0,height:36.4}),[]);
assert(inverse({x:-100,y:0,height:80}).every(angles=>toPulses(angles,axes,calibration)===null));
assert(inverse(forward([0,90,0])).some(angles=>angles.every((angle,i)=>Math.abs(angle-[0,90,0][i])<1e-6)));
assert.deepEqual(inverse({x:NaN,y:0,height:80}),[]);
assert.deepEqual(toPulses([0,0,0],axes,calibration),[1500,1500,1500]);
assert.equal(toPulses([100,0,0],axes,calibration),null);
assert.equal(toPulses([0,0,0],axes,null),null);
assert.equal(toPulses([0,0,0],axes,[{low:0,high:0},...calibration.slice(1)]),null);
assert.deepEqual(toPulses([90,0,0],axes,[{low:90,high:-90},...calibration.slice(1)]),[500,1500,1500]);
console.log(`kinematics tests passed (${checked} forward/inverse round trips)`);
