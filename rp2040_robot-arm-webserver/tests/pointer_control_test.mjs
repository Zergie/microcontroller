import assert from 'node:assert/strict';
import {bindPointerDrag,bindRangePointer} from '../web/pointer-control.js';
class Control {
  min=500;max=2500;step=1;value=1500;disabled=false;captures=new Set();inputs=[];
  focus(){}
  setPointerCapture(id){this.captures.add(id);}
  hasPointerCapture(id){return this.captures.has(id);}
  releasePointerCapture(id){this.captures.delete(id);this.onlostpointercapture?.({pointerId:id});}
  getBoundingClientRect(){return {left:0,top:0,width:228,height:228,bottom:228};}
  dispatchEvent(event){this.inputs.push(Number(this.value));this.oninput?.(event);}
}
const event=(pointerId,x=114,y=114)=>({pointerId,clientX:x,clientY:y,pointerType:'touch',preventDefault(){}});
const first=new Control(), second=new Control(),height=new Control();
const a=bindRangePointer(first),b=bindRangePointer(second),h=bindRangePointer(height,true);
first.onpointerdown(event(1,64));second.onpointerdown(event(2,164));height.onpointerdown(event(3,114,14));
assert.equal(Number(first.value),1000);assert.equal(Number(second.value),2000);assert.equal(Number(height.value),2500);
first.onpointerdown(event(4,214));first.onpointermove(event(4,214));first.onpointerup(event(4,214));
assert.equal(Number(first.value),1000);assert.equal(a.active,true,'Another finger cannot steal or release a control');
first.onpointermove(event(1,214));second.onpointermove(event(2,14));height.onpointermove(event(3,114,214));
assert.equal(Number(first.value),2500);assert.equal(Number(second.value),500);assert.equal(Number(height.value),500);
first.onpointercancel(event(1));first.onpointermove(event(1,14));assert.equal(Number(first.value),2500);
assert.equal(a.active,false);assert.equal(b.active,true);assert.equal(h.active,true);
second.disabled=true;second.onpointermove(event(2,214));assert.equal(Number(second.value),500);assert.equal(b.active,false);
h.cancel();assert.equal(height.captures.size,0);
const pad=new Control(),points=[];const drag=bindPointerDrag(pad,e=>points.push([e.pointerId,e.clientX]));
pad.onpointerdown(event(10,40));pad.onpointermove(event(11,90));pad.onpointerup(event(11,90));pad.onpointermove(event(10,60));
assert.deepEqual(points,[[10,40],[10,60]]);assert.equal(drag.active,true);
pad.onlostpointercapture(event(10));assert.equal(drag.active,false);
// Keyboard and native accessibility input are left intact.
first.value=1600;first.dispatchEvent(new Event('input'));assert.equal(first.inputs.at(-1),1600);
console.log('independent touch pointers, slider directions and cancellation tests passed');
