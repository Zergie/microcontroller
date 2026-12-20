import assert from 'node:assert/strict';
import {createJoystickControl,stickVector} from '../web/joystick-control.js';
assert.deepEqual(stickVector(.05,.05),{x:0,y:0});
assert.equal(Math.hypot(...Object.values(stickVector(2,2))),1);
assert.deepEqual(stickVector(1,0),{x:1,y:0});
class Element {
  disabled=false;value=50;min=0;max=100;step=1;style={};captures=new Set();attrs={};
  constructor(){this.thumb={style:{}};}
  querySelector(){return this.thumb;}
  getBoundingClientRect(){return {left:0,top:0,width:200,height:200,bottom:200};}
  focus(){if(focused!==this){focused?.onblur?.();focused=this;}}
  setPointerCapture(id){this.captures.add(id);}
  hasPointerCapture(id){return this.captures.has(id);}
  releasePointerCapture(id){this.captures.delete(id);}
  setAttribute(name,value){this.attrs[name]=value;}
  dispatchEvent(event){this.oninput?.(event);}
}
let focused,now=0,halted=0,gripHalted=0,calibrated=true,calibrating=false;
const nodes=new Map(['joystick-left','joystick-right','joystick-gripper','joystick-gripper-value','joystick-status','joystick-precision'].map(id=>[id,new Element()]));
const events={},windowEvents={},frames=new Map(),moves=[],grips=[];
let next=0;
const doc={hidden:false,getElementById:id=>nodes.get(id),addEventListener:(name,fn)=>{events[name]=fn;}};
const control=createJoystickControl({move:(v,dt,strength)=>{moves.push({v,dt,strength});return true;},halt:()=>{halted++;},haltGrip:()=>{gripHalted++;},grip:p=>grips.push(p),calibrated:()=>calibrated,isCalibrating:()=>calibrating},
  {document:doc,window:{addEventListener:(name,fn)=>{windowEvents[name]=fn;}},now:()=>now,schedule:fn=>{frames.set(++next,fn);return next;},unschedule:id=>frames.delete(id)});
const state={axes:[0,1,2,3].map(id=>({id,enabled:true,min_us:500,max_us:2500,current_us:1500,target_us:1500,step_us:50}))};
const left=nodes.get('joystick-left'),right=nodes.get('joystick-right');
const pointer=(pointerId,x,y)=>({pointerId,clientX:x,clientY:y,pointerType:'touch',preventDefault(){}});
const key=key=>({key,preventDefault(){}});
function frame(ms=80){now+=ms;const [id,fn]=frames.entries().next().value;frames.delete(id);fn();}
control.update(state);control.enter();
left.onpointerdown(pointer(1,100,0));right.onpointerdown(pointer(2,100,0));frame();
assert.equal(moves.at(-1).v.reach,1);assert.equal(moves.at(-1).v.height,1);
assert(left.captures.has(1),'Focusing the other joystick must not release the first finger');
assert.equal(moves.at(-1).dt,.08);
nodes.get('joystick-precision').onclick();frame();assert.equal(moves.at(-1).strength,.25);
left.onpointerup(pointer(1,100,0));assert.equal(halted,0);frame();
assert.equal(moves.at(-1).v.reach,0);assert.equal(moves.at(-1).strength,.25);
right.onpointercancel(pointer(2,100,0));assert.equal(halted,1);assert.equal(frames.size,0);
left.onpointerdown(pointer(3,200,100));frame(3000);assert.equal(moves.at(-1).dt,.1,'A paused frame cannot produce a large jump');
assert.equal(moves.at(-1).v.turn,-1);
right.onpointerdown(pointer(5,200,100));frame();assert.equal(grips.at(-1),1550);
assert.equal(moves.at(-1).v.turn,-1,'Gripper movement can run alongside left-stick movement');
right.onpointermove(pointer(5,0,0));frame();assert(grips.at(-1)<1500);assert(moves.at(-1).v.height>0,'Diagonal right-stick input controls height and gripper');
right.onpointerup(pointer(5,0,0));assert.equal(gripHalted,1);assert.equal(halted,1,'Releasing the gripper must not stop the left stick');
state.axes[3].current_us=2495;right.onpointerdown(pointer(6,200,100));frame();assert.equal(grips.at(-1),2500);
right.onpointerup(pointer(6,200,100));state.axes[3].current_us=1500;
control.leave();assert.equal(frames.size,0);assert.equal(halted,2);
left.onpointermove(pointer(3,0,100));assert.equal(frames.size,0);
control.enter();left.onkeydown(key('ArrowUp'));frame();assert.equal(moves.at(-1).strength,.25);
left.onkeyup(key('ArrowUp'));assert.equal(frames.size,0);
right.onkeydown(key('ArrowUp'));doc.hidden=true;events.visibilitychange();assert.equal(frames.size,0);
doc.hidden=false;left.onpointerdown(pointer(4,100,0));control.offline();assert.equal(frames.size,0);assert.equal(left.disabled,true);
control.update(state);nodes.get('joystick-precision').onclick();state.axes[3].step_us=150;
right.onpointerdown(pointer(7,200,100));frame();assert.equal(grips.at(-1),2100,'Full deflection uses the configured 7500 us/s');
state.axes[3].current_us=2100;control.update(state);frame();assert.equal(grips.at(-1),2500,'Successive frames must advance rather than repeat a stale current pulse');
state.axes[3].current_us=1500;
right.onpointerup(pointer(7,200,100));right.onpointerdown(pointer(8,156,100));frame();assert.equal(grips.at(-1),1800,'Half deflection uses half of configured speed');
right.onpointerup(pointer(8,156,100));state.axes[3].step_us=1;
right.onpointerdown(pointer(9,200,100));frame();assert.equal(grips.at(-1),1504,'The minimum configured gripper speed remains usable');
right.onpointerup(pointer(9,200,100));
calibrated=false;control.update(state);assert.equal(left.disabled,true);assert.match(nodes.get('joystick-status').textContent,/Calibrate/);
calibrated=true;calibrating=true;control.update(state);assert.equal(right.disabled,true);
console.log('dual joysticks, pointer ownership, precision, keyboard and cancellation tests passed');
