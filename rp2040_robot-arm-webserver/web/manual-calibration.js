import {geometry} from './arm-geometry.js';
const $=id=>document.getElementById(id);
export const baseCalibration=Object.freeze({low:geometry.baseMin,high:geometry.baseMax});
export const calibrationSignature=axes=>axes.slice(1,3).map(a=>[a.gpio,a.min_us,a.max_us].join(':')).join('/');
export function anglesFromReferences(axis,first,second){
  if(!first||!second||Math.abs(second.pulse-first.pulse)<10)throw Error('Use two different positions.');
  const slope=(second.angle-first.angle)/(second.pulse-first.pulse);
  const at=p=>first.angle+(p-first.pulse)*slope;
  const result={low:at(axis.min_us),high:at(axis.max_us)};
  if(!Number.isFinite(slope)||Math.abs(slope)<1e-6||Math.abs(result.low)>360||Math.abs(result.high)>360)
    throw Error('Check both reference positions.');
  return result;
}
const poses={1:[{key:'upright',angle:90,label:'Upper arm upright'},{key:'horizontal',angle:0,label:'Upper arm horizontal'}],
  2:[{key:'straight',angle:0,label:'Both links in line'},{key:'bent',angle:-90,label:'Elbow bent forward 90°'}]};
export class ManualCalibration{
  constructor(saved=null){this.saved=saved;this.samples={};this.signature=null;}
  clear(){this.samples={};this.signature=null;}
  capture(id,key,state){
    const reference=poses[id]?.find(p=>p.key===key);
    if(!reference)throw Error('This servo needs no angle calibration.');
    if(!state.axes[id].enabled||state.axes.some((a,i)=>i!==id&&a.enabled))throw Error('Activate only the selected servo.');
    const axis=state.axes[id];
    if(axis.current_us!==axis.target_us)throw Error('Wait until movement stops.');
    const signature=calibrationSignature(state.axes);
    if(this.signature&&this.signature!==signature)throw Error('Servo configuration changed. Clear measurements.');
    const samples={...this.samples,[id]:{...this.samples[id],[key]:{pulse:axis.current_us,angle:reference.angle}}};
    const pair=poses[id].map(p=>samples[id][p.key]);
    if(pair.every(Boolean))anglesFromReferences(axis,...pair);
    this.samples=samples;this.signature=signature;
  }
  read(axes){
    const signature=calibrationSignature(axes);
    const saved=this.saved?.signature===signature?this.saved.angles:null;
    if(!Object.keys(this.samples).length)return saved?[{...baseCalibration},...saved.slice(1)]:null;
    if(this.signature!==signature)throw Error('Servo limits changed. Clear measurements.');
    return [{...baseCalibration},...[1,2].map(id=>{
      if(!this.samples[id]&&saved)return saved[id];
      const pair=poses[id].map(p=>this.samples[id]?.[p.key]);
      if(!pair.every(Boolean))throw Error('Capture both shoulder and elbow reference positions.');
      return anglesFromReferences(axes[id],...pair);
    })];
  }
}
export function createManualCalibration(saved,run){
  const model=new ManualCalibration(saved);
  let state,selected=1,engaged=false,working=false,message='',pending,timer,pulse=1500;
  $('position-calibration').innerHTML=`<p>Only the selected servo is powered. Support the other joints.</p><div class="calibration-actions"><button id="calibration-shoulder">Activate shoulder</button><button id="calibration-elbow">Activate elbow</button><button id="calibration-disable">All off</button></div><h3 id="calibration-title"></h3><label class="calibration-angle">Position <output id="calibration-slider-value"></output><input id="calibration-slider" type="range" step="1"></label><p id="calibration-hint"></p><div class="calibration-actions"><button id="reference-first"></button><button id="reference-second"></button></div><div class="calibration-actions"><button id="calibration-clear">Clear measurements</button></div><p id="calibration-message" role="status"></p>`;
  const slider=$('calibration-slider');
  const exclusive=()=>!!state?.axes[selected].enabled&&!state.axes.some((a,i)=>i!==selected&&a.enabled);
  const supported=()=>state?.axes.every(a=>typeof a.enabled==='boolean');
  function clearPending(){pending=undefined;clearTimeout(timer);timer=undefined;}
  function draw(){
    $('calibration-message').textContent=message||(!state?'Disconnected':!supported()?'Update firmware for single-servo control.':'');
    for(const name of ['shoulder','elbow'])$('calibration-'+name).disabled=!supported()||working;
    $('calibration-disable').disabled=!state?.enabled||working;
    const axis=state?.axes[selected];
    $('calibration-title').textContent=axis?.name??'';
    if(axis){slider.min=axis.min_us;slider.max=axis.max_us;slider.value=pulse;}
    slider.disabled=!exclusive();$('calibration-slider-value').value=`${pulse} µs`;
    $('calibration-hint').textContent=selected===2?'Support the upper arm upright.':'';
    for(const [index,buttonId] of ['reference-first','reference-second'].entries()){
      const pose=poses[selected]?.[index],button=$(buttonId);
      button.hidden=!pose;
      if(pose)button.textContent=pose.label+(model.samples[selected]?.[pose.key]?' ✓':'');
      button.disabled=working||!!pending||!exclusive()||axis?.current_us!==pulse||axis?.target_us!==pulse;
    }
    $('calibration-clear').disabled=working;
  }
  async function action(fn){if(working)return;working=true;message='';draw();try{await fn();}catch(error){message=error.message;}finally{working=false;draw();schedule();}}
  function schedule(){
    if(timer||!pending)return;
    timer=setTimeout(async()=>{
      timer=undefined;
      if(!exclusive()){clearPending();return;}
      if(working){schedule();return;}
      const request=pending;pending=undefined;
      if(request.id!==selected)return;
      await action(()=>run(`move/${request.id}/${request.pulse}`));
    },80);
  }
  for(const [id,name] of [[1,'shoulder'],[2,'elbow']])$('calibration-'+name).onclick=()=>action(async()=>{
    clearPending();selected=id;pulse=state.axes[id].current_us;
    await run(`enable/${id}`);engaged=true;
  });
  slider.oninput=()=>{if(!exclusive())return;pulse=Number(slider.value);pending={id:selected,pulse};draw();schedule();};
  for(const [index,buttonId] of ['reference-first','reference-second'].entries())$(buttonId).onclick=()=>{
    if(working||pending||!exclusive())return;
    try{model.capture(selected,poses[selected][index].key,state);message='Reference recorded. Save configuration when ready.';}
    catch(error){message=error.message;}draw();
  };
  $('calibration-disable').onclick=()=>action(async()=>{clearPending();await run('disable');engaged=false;});
  $('calibration-clear').onclick=()=>{model.clear();message='Measurements cleared.';draw();};
  draw();
  return{
    get active(){return engaged&&!!state?.enabled;},
    read:axes=>model.read(axes),
    saved(value){model.saved=value;model.clear();message='Calibration saved.';draw();},
    update(data){
      const reconnected=!state;
      state=data;
      if(reconnected)message='';
      if(model.signature&&model.signature!==calibrationSignature(data.axes)){model.clear();message='Limits changed. Measurements cleared.';}
      if(!data.enabled)clearPending();
      draw();
    },
    offline(){clearPending();state=undefined;working=false;engaged=false;message='Disconnected. Measurements kept.';draw();},
  };
}
