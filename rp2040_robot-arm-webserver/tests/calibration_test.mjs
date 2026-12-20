import assert from 'node:assert/strict';
import {ManualCalibration,calibrationSignature,anglesFromReferences} from '../web/manual-calibration.js';
const state={enabled:false,axes:[0,1,2,3].map(id=>({gpio:id+16,min_us:500,max_us:2500,current_us:1500,target_us:1500,enabled:false}))};
const model=new ManualCalibration();assert.equal(model.read(state.axes),null);
assert.throws(()=>model.capture(1,'upright',state));
function capture(id,key,pulse){state.enabled=true;state.axes.forEach((a,i)=>{a.enabled=i===id;});state.axes[id].current_us=state.axes[id].target_us=pulse;model.capture(id,key,state);}
// Independent reference capture: elbow before shoulder, either order per joint.
capture(2,'bent',500);assert.throws(()=>model.read(state.axes));capture(2,'straight',1500);
capture(1,'horizontal',500);capture(1,'upright',1500);
assert.deepEqual(model.read(state.axes),[{low:-90,high:90},{low:0,high:180},{low:-90,high:90}]);
const saved={signature:calibrationSignature(state.axes),angles:model.read(state.axes)};
const fresh=new ManualCalibration(saved);assert.deepEqual(fresh.read(state.axes),saved.angles);
const baseChanged=state.axes.map(a=>({...a}));baseChanged[0].min_us=800;
assert.deepEqual(fresh.read(baseChanged),saved.angles);
state.axes[1].enabled=state.axes[2].enabled=true;assert.throws(()=>model.capture(1,'upright',state));
assert.throws(()=>model.capture(3,'upright',state),'Gripper needs no angle reference');
state.axes[1].enabled=false;state.axes[2].target_us=1600;assert.throws(()=>model.capture(2,'straight',state));
assert.deepEqual(anglesFromReferences(state.axes[1],{pulse:500,angle:90},{pulse:1500,angle:0}),{low:90,high:-90});
assert.throws(()=>anglesFromReferences(state.axes[1],{pulse:1500,angle:90},{pulse:1501,angle:0}));
console.log('manual reference calibration tests passed');
