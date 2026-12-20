import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';

class Element {
  constructor(){this.value='';this.min='';this.max='';this.disabled=false;this.hidden=false;this.children=[];this.selectors=new Map();}
  set id(value){this._id=value;nodes.set(value,this);}
  get id(){return this._id;}
  querySelector(selector){if(!this.selectors.has(selector))this.selectors.set(selector,new Element());return this.selectors.get(selector);}
  querySelectorAll(selector){return selector==='input'?[this.querySelector('input')]:[];}
  append(...children){this.children.push(...children);}
  setAttribute(){}
  add(){}
}
const nodes=new Map();
const node=id=>{if(!nodes.has(id))nodes.set(id,new Element());return nodes.get(id);};
node('position-control').hidden=true;
let pollIO, current, preview=[1600,1700,1800,1900],poseInput,gripInput,releaseRequest;
let holdRequest=false;
const timers=[];
const requests=[];
const state=enabled=>({enabled,axes:[0,1,2,3].map(id=>({id,name:'Servo '+id,gpio:16+id,min_us:500,max_us:2500,current_us:1500,target_us:1500,step_us:50,enabled}))});
current=state(false);
const context=vm.createContext({
  createDeviceStorage:async()=>({}),
  document:{getElementById:id=>nodes.get(id)??(id.startsWith('axis-')?null:node(id)),createElement:()=>new Element(),querySelectorAll:()=>[]},
  Option:class{},setTimeout:(callback,delay)=>{timers.push({callback,delay});return timers.length;},clearTimeout:()=>{},AbortSignal,Date,Promise,
  bindRangePointer:()=>({active:false,cancel(){}}),
  createJoystickControl:()=>({update(){},offline(){},cancel(){},enter(){},leave(){}}),
  createPositionControl:(send,run,grip)=>{poseInput=send;gripInput=grip;return {update(){},offline(){},cancelPointers(){},initialPulses:[1500,564,1710,1500],get calibrating(){return false;},enablePulses:()=>preview,enter(){}};},
  createSavedPositions:()=>({update(){},offline(){}}),
  pollArm:async io=>{pollIO=io;io.render(current);},
  fetch:async(path,options)=>{
    requests.push([path,options.method]);
    if(path.startsWith('/api/arm/pose/'))path.slice('/api/arm/pose/'.length).split('/').map(Number).forEach((pulse,id)=>{current.axes[id].target_us=pulse;});
    const response=structuredClone(current);
    if(holdRequest)await new Promise(resolve=>{releaseRequest=resolve;});
    return {ok:true,json:async()=>response};
  },
});
const source=readFileSync(new URL('../web/app.js',import.meta.url),'utf8').replace(/^import .*;\r?\n/gm,'');
await vm.runInContext('(async()=>{'+source+'})()',context);
assert.deepEqual([0,1,2,3].map(id=>Number(node('axis-'+id).querySelector('input').value)),[1500,564,1710,1500]);
assert.deepEqual(requests,[],'Fresh startup sets UI targets without POST commands');
// A displayed target must survive Disable and subsequent OFF status polls.
const displayed=[1650,1750,1850,1950];
for(let id=0;id<4;id++)node('axis-'+id).querySelector('input').value=displayed[id];
current=state(false);pollIO.render(current);pollIO.render(current);
assert.deepEqual([0,1,2,3].map(id=>Number(node('axis-'+id).querySelector('input').value)),displayed);
node('enable').onclick();await new Promise(resolve=>setImmediate(resolve));
assert.equal(requests.at(-1)[0],'/api/arm/enable-pose/1650/1750/1850/1950');
// Position preview supplies its own displayed Cartesian target plus gripper.
node('position-control').hidden=false;node('enable').onclick();await new Promise(resolve=>setImmediate(resolve));
assert.equal(requests.at(-1)[0],'/api/arm/enable-pose/1600/1700/1800/1900');
// Clicking during a status request must queue the captured target.
pollIO.setBusy(true);preview=[1700,1800,1900,2000];const before=requests.length;
node('enable').onclick();assert.equal(requests.length,before);
pollIO.setBusy(false);pollIO.flushControl();await new Promise(resolve=>setImmediate(resolve));
assert.equal(requests.at(-1)[0],'/api/arm/enable-pose/1700/1800/1900/2000');
async function sendFrame(){const index=timers.findIndex(t=>t.delay===80);assert(index>=0);const [{callback}]=timers.splice(index,1);return callback();}
current=state(true);pollIO.render(current);
// Two independently adjusted servo sliders share a single four-axis command.
for(const [id,pulse] of [[0,1600],[1,1700]]){const slider=node('axis-'+id).querySelector('input');slider.value=pulse;slider.oninput();}
await sendFrame();assert.equal(requests.at(-1)[0],'/api/arm/pose/1600/1700/1500/1500');
// Continuous XYZ input cannot starve the gripper; newest values win per frame.
poseInput([1600,1700,1800]);gripInput(1900);poseInput([1610,1710,1810]);
await sendFrame();assert.equal(requests.at(-1)[0],'/api/arm/pose/1610/1710/1810/1900');
holdRequest=true;poseInput([1620,1720,1820]);const inFlight=sendFrame();
gripInput(2000);poseInput([1630,1730,1830]);
const slider=node('axis-0').querySelector('input');slider.value=1630;
holdRequest=false;releaseRequest();await inFlight;
assert.equal(Number(slider.value),1630,'A response must not overwrite a newer queued touch value');
await sendFrame();assert.equal(requests.at(-1)[0],'/api/arm/pose/1630/1730/1830/2000');
poseInput([1640,1740,1840]);await node('stop').onclick();
const afterStop=requests.length;await sendFrame();assert.equal(requests.length,afterStop,'Stop discards pending multi-touch movement');
console.log('displayed position, multi-axis batching, in-flight input and Stop tests passed');
