import assert from 'node:assert/strict';
import {jogTargets} from '../web/jog-targets.js';
const calibration=[{low:-90,high:90},{low:-90,high:90},{low:-180,high:0}];
const axes=[1500,2167,1500].map((pulse,id)=>({id,min_us:500,max_us:2500,current_us:pulse,step_us:50}));
const turn={turn:1,reach:0,height:0};
for(const step of [1,10,50,150]){
  axes[0].step_us=step;
  const result=jogTargets(axes,calibration,turn,.08);
  assert(result);assert.equal(result.pulses[0]-1500,step*50*.08,'Full deflection must reach the configured base speed');
}
assert.equal(jogTargets(axes,calibration,turn,.08,.25).pulses[0]-1500,150,'Precision uses one quarter of configured speed');
assert.equal(jogTargets(axes,calibration,turn,.08,.5).pulses[0]-1500,300);
axes[1].step_us=10;axes[2].step_us=25;
const combined=jogTargets(axes,calibration,{turn:1,reach:.5,height:.5},.08);
assert(combined);
const ratios=combined.pulses.map((pulse,i)=>Math.abs(pulse-axes[i].current_us)/(axes[i].step_us*50*.08));
assert(ratios.every(r=>r<=1));assert(Math.max(...ratios)>.98,'One limiting joint should reach its configured rate');
axes[0].current_us=2498;
assert.equal(jogTargets(axes,calibration,turn,.08).pulses[0],2500,'A servo limit takes priority over speed');
assert.equal(jogTargets(axes,calibration,{turn:NaN,reach:0,height:0},.08),null);
assert.equal(jogTargets(axes,calibration,turn,0),null);
console.log('configured joystick rates, proportional input, precision and limit tests passed');
