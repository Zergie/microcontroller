// Exercise the real position-controller/guide seam with a small DOM fixture.
import assert from 'node:assert/strict';
import {createPositionControl} from '../web/position-control.js';
import {calibrationSignature} from '../web/manual-calibration.js';
const nodes=new Map();
class Element {
  constructor(tag='div'){this.tag=tag;this.children=[];this.disabled=false;this.hidden=false;this.value='';}
  set id(value){this._id=value;nodes.set(value,this);}
  get id(){return this._id;}
  set innerHTML(html){
    this.children=[];
    for(const match of html.matchAll(/<(\w+)\b([^>]*)>/g)){
      const id=/\bid="([^"]+)"/.exec(match[2]);
      if(id){const element=new Element(match[1]);element.id=id[1];element.disabled=/\bdisabled\b/.test(match[2]);this.children.push(element);}
    }
  }
  append(...children){this.children.push(...children);}
  after(...children){this.children.push(...children);}
  querySelectorAll(selector){return this.children.filter(child=>selector.split(',').some(tag=>child.tag===tag.trim()));}
  getContext(){return new Proxy({}, {get:()=>()=>{},set:()=>true});}
  focus(){}
  setPointerCapture(id){(this.captures??=new Set()).add(id);}
  hasPointerCapture(id){return this.captures?.has(id)??false;}
  releasePointerCapture(id){this.captures.delete(id);}
  getBoundingClientRect(){return {left:0,top:0,width:320,height:320,bottom:320};}
  dispatchEvent(event){this.oninput?.(event);}
}
globalThis.document={getElementById:id=>nodes.get(id),createElement:tag=>new Element(tag)};
globalThis.localStorage={getItem:()=>null,setItem:()=>{}};
for(const id of ['position-pad','position-height','position-height-value','position-coordinates','position-status','position-calibration','pin-cards','position-gripper','position-gripper-value']){
  const element=new Element();element.id=id;
}
const commands=[];
const state={enabled:false,axes:['Base','Shoulder','Elbow','Gripper'].map((name,id)=>({name,id,gpio:16+id,min_us:500,max_us:2500,current_us:1500,target_us:1500,enabled:false,step_us:50}))};
let position;
async function run(command){
  commands.push(command);
  if(command.startsWith('enable/')){state.enabled=true;state.axes.forEach((a,i)=>{a.enabled=i===Number(command.split('/')[1]);});}
  if(command==='disable'){state.enabled=false;state.axes.forEach(a=>{a.enabled=false;});}
  if(command.startsWith('move/')){const [,id,pulse]=command.split('/');state.axes[Number(id)].current_us=state.axes[Number(id)].target_us=Number(pulse);}
  position.update(structuredClone(state));return state;
}
const grips=[];
position=createPositionControl(()=>assert.fail('Status updates must not move hardware'),run,pulse=>grips.push(pulse),globalThis.localStorage);
position.update(structuredClone(state));
assert.throws(()=>position.enablePulses(),/Calibrate/);
assert.equal(nodes.get('calibration-elbow').disabled,false);
assert.equal(nodes.get('calibration-disable').disabled,true);
assert.deepEqual(commands,[]);
state.axes[3].enabled=true;state.axes[3].min_us=900;state.axes[3].max_us=2100;
position.update(structuredClone(state));nodes.get('position-gripper').value='75';nodes.get('position-gripper').oninput();
assert.deepEqual(grips,[1800],'Position-mode gripper must use its saved limits');
assert.deepEqual(commands,[],'Gripper input must not change XYZ targets');
state.axes[3].enabled=false;position.update(structuredClone(state));
assert.equal(nodes.get('position-gripper').disabled,true);
await nodes.get('calibration-elbow').onclick();
assert.deepEqual(commands,['enable/2']);
assert.equal(state.axes.filter(a=>a.enabled).length,1);
assert.equal(nodes.get('calibration-slider').disabled,false);
nodes.get('reference-first').onclick();
assert.match(nodes.get('reference-first').textContent,/✓/);
assert.deepEqual(commands,['enable/2'],'Recording must not move another joint or advance a sequence');
nodes.get('calibration-slider').value='1600';nodes.get('calibration-slider').oninput();
for(let i=0;i<40&&commands.length<2;i++)await new Promise(resolve=>setTimeout(resolve,25));
assert.deepEqual(commands,['enable/2','move/2/1600']);
position.offline();
assert.equal(nodes.get('calibration-elbow').disabled,true);
state.enabled=false;state.axes.forEach(a=>{a.enabled=false;});position.update(structuredClone(state));
assert.equal(nodes.get('calibration-slider').disabled,true);
assert.match(nodes.get('reference-first').textContent,/✓/,'Connection loss must retain confirmed references');
assert.equal(commands.length,2,'Reconnection must not enable or move servos');
assert.equal(nodes.get('calibration-gripper'),undefined);
assert.equal(nodes.get('calibration-min'),undefined);
assert.equal(nodes.get('calibration-max'),undefined);
const legacy=structuredClone(state);legacy.axes.forEach(a=>{delete a.enabled;});
position.update(legacy);
assert.equal(nodes.get('calibration-shoulder').disabled,true,'Old firmware must not fall back to enabling all servos');
assert.match(nodes.get('calibration-message').textContent,/Update firmware/);
const savedAngles={signature:calibrationSignature(state.axes),angles:[{low:-90,high:90},{low:-180,high:180},{low:-180,high:180}]};
globalThis.localStorage.getItem=()=>JSON.stringify(savedAngles);
const preview=createPositionControl(()=>assert.fail('An OFF preview must not move hardware'),run,()=>{},globalThis.localStorage);
preview.update(structuredClone(state));
const displayed=preview.enablePulses();
assert.deepEqual(displayed.slice(0,3),[1500,2000,1000],'A fresh disabled UI starts with a centered base, vertical shoulder and elbow bent forward 90 degrees');
assert.equal(displayed.length,4);
assert.equal(displayed[3],state.axes[3].target_us);
const otherOutput=structuredClone(state);otherOutput.axes[3].target_us=otherOutput.axes[3].current_us=900;
preview.update(otherOutput);preview.enter();
assert.deepEqual(preview.enablePulses(),displayed,'OFF polling and entering Position preserve the displayed preview');
assert.equal(commands.length,2,'Initializing an upright preview must never issue movement or enable commands');
const multiMoves=[],multiGrip=[];
const multi=createPositionControl(p=>multiMoves.push(p),run,p=>multiGrip.push(p),globalThis.localStorage);
const powered=structuredClone(state);powered.enabled=true;powered.axes.forEach(a=>{a.enabled=true;});
multi.update(powered);
const pointer=(pointerId,clientX,clientY)=>({pointerId,clientX,clientY,pointerType:'touch',preventDefault(){}});
const pad=nodes.get('position-pad'),heightSlider=nodes.get('position-height'),gripSlider=nodes.get('position-gripper');
gripSlider.min=0;gripSlider.max=100;gripSlider.step=1;
pad.onpointerdown(pointer(41,160,90));
const afterPad=multiMoves.length;assert(afterPad>0);
const heightY=320-14-85/Number(heightSlider.max)*(320-28);
heightSlider.onpointerdown(pointer(42,160,heightY));
assert(multiMoves.length>afterPad,'Height must remain usable while a finger owns the pad');
gripSlider.onpointerdown(pointer(43,14+.75*(320-28),160));
assert.equal(multiGrip.at(-1),1800,'A third finger controls the gripper independently');
const displayedGrip=Number(gripSlider.value);multi.update(powered);
assert.equal(Number(gripSlider.value),displayedGrip,'Status updates must not overwrite an actively touched slider');
pad.onpointerup(pointer(42,160,90)); // A different finger cannot release the pad.
const beforePadMove=multiMoves.length;pad.onpointermove(pointer(41,160,85));
assert(multiMoves.length>beforePadMove);
multi.cancelPointers();const stopped=multiMoves.length;
pad.onpointermove(pointer(41,160,70));assert.equal(multiMoves.length,stopped);
powered.axes[1].current_us=powered.axes[1].target_us=1833;
powered.axes[2].current_us=powered.axes[2].target_us=1000;
multi.update(powered);
assert.equal(multi.jog({turn:1,reach:0,height:0},.08),true);
assert.equal(multiMoves.at(-1).length,3,'Joystick motion leaves the gripper independent');
assert.equal(multiMoves.at(-1)[0],1700);
multi.jog({turn:1,reach:0,height:0},.08);assert.equal(multiMoves.at(-1)[0],1900);
multi.jog({turn:1,reach:0,height:0},.08);assert.equal(multiMoves.at(-1)[0],1900,'Unacknowledged movement must not accumulate an unbounded target');
powered.axes[0].current_us=1700;powered.axes[0].target_us=1900;multi.update(powered);
multi.jog({turn:1,reach:0,height:0},.08);assert.equal(multiMoves.at(-1)[0],2100,'Acknowledged movement keeps progressing at configured speed');
const beforeLimit=multiMoves.length;
assert.equal(multi.jog({turn:0,reach:0,height:NaN},.08),false);
assert.equal(multiMoves.length,beforeLimit,'Unreachable joystick motion must not send pulses');
powered.axes[1].enabled=false;multi.update(powered);
assert.equal(multi.jog({turn:1,reach:0,height:0},.08),false);
console.log('manual calibration connection integration tests passed');
