import {createManualCalibration,calibrationSignature as signature,baseCalibration} from './manual-calibration.js';
import {geometry} from './arm-geometry.js';
import {inverse, forward, toPulses, fromPulses, maxReach} from './kinematics.js';
import {bindPointerDrag,bindRangePointer} from './pointer-control.js';
import {jogTargets} from './jog-targets.js';
import {shoulderUprightStartupPose} from './startup-pose.js';

const $ = id => document.getElementById(id);
export function createPositionControl(send, runCalibration,sendGripper,storage) {
  const canvas = $('position-pad'), ctx = canvas.getContext('2d'), height = $('position-height');
  let state, calibration, target = {x:90,y:0,height:80};
  let stored;
  let jogReference,jogDirection;
  let initialPulses,targetPulses;
  const gripper=$('position-gripper');
  let gripperDraft;
  let initialized = false;
  gripper.oninput=()=>{
    const axis=state?.axes[3];
    if(!axis?.enabled||guide.active)return;
    gripperDraft=Math.round(axis.min_us+Number(gripper.value)/100*(axis.max_us-axis.min_us));
    $('position-gripper-value').value=`${gripper.value}%`;
    if(sendGripper)sendGripper(gripperDraft);
  };
  try { stored = JSON.parse(storage.getItem('scout-cartesian-calibration')); } catch { /* Missing calibration leaves preview available. */ }
  if (!Array.isArray(stored?.angles) || stored.angles.length!==3 || stored.angles.some(a=>
    !Number.isFinite(a?.low)||!Number.isFinite(a?.high)||Math.abs(a.high-a.low)<0.01)) stored=null;
  if(stored){
    stored.angles[0]={...baseCalibration};
    // Preserve existing shoulder/elbow measurements from the three-axis guide.
    if(stored.signature?.split('/').length===3)stored.signature=stored.signature.split('/').slice(1).join('/');
  }
  const guide=createManualCalibration(stored,runCalibration);
  height.min = 0; height.max = Math.ceil(geometry.shoulderHeight + maxReach); height.value = target.height;
  function readCalibration(axes=state?.axes) { return axes ? guide.read(axes) : null; }
  function solutions(point) {
    const joints = inverse(point);
    if (!calibration) return joints.map(angles => ({angles}));
    const current = fromPulses(state.axes, calibration);
    return joints.map(angles => ({angles, pulses:toPulses(angles,state.axes,calibration),
      distance:angles.reduce((n,a,i)=>n+(a-current[i])**2,0)}))
      .filter(s=>s.pulses).sort((a,b)=>a.distance-b.distance);
  }
  function paint() {
    const size=320, center=160, scale=140/maxReach;
    ctx.clearRect(0,0,size,size);
    ctx.fillStyle='#252c36';
    ctx.beginPath(); ctx.moveTo(center,center);
    ctx.arc(center,center,140,-Math.PI/2-3*Math.PI/4,-Math.PI/2+3*Math.PI/4); ctx.closePath(); ctx.fill();
    for (let x=24;x<300;x+=9) for (let y=24;y<300;y+=9) {
      const point={x:(center-y)/scale,y:(center-x)/scale,height:target.height};
      if (Math.hypot(point.x,point.y)>maxReach || Math.abs(Math.atan2(point.y,point.x))>3*Math.PI/4) continue;
      ctx.fillStyle=solutions(point).length?'#40675f':'#303743'; ctx.fillRect(x,y,4,4);
    }
    ctx.strokeStyle='#647184'; ctx.lineWidth=1;
    for (const r of [70,140]) { ctx.beginPath();ctx.arc(center,center,r,-Math.PI/2-3*Math.PI/4,-Math.PI/2+3*Math.PI/4);ctx.stroke(); }
    ctx.fillStyle='#b6c0cc';ctx.font='12px system-ui';ctx.textAlign='center';ctx.fillText('Front',160,14);
    ctx.fillText('270° workspace',160,310);
    ctx.beginPath();ctx.arc(center,center,6,0,Math.PI*2);ctx.fill();
    ctx.strokeStyle='#93ceff';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(center,center);
    ctx.lineTo(center-target.y*scale,center-target.x*scale);ctx.stroke();
    ctx.fillStyle='#93ceff';ctx.beginPath();ctx.arc(center-target.y*scale,center-target.x*scale,7,0,Math.PI*2);ctx.fill();
    $('position-height-value').value=`${target.height.toFixed(0)} mm`;
    $('position-coordinates').textContent=`Reach ${Math.hypot(target.x,target.y).toFixed(0)} mm · Height ${target.height.toFixed(0)} mm`;
  }
  function select(point) {
    const solution = solutions(point)[0];
    if (!solution) { $('position-status').textContent='Outside the reachable workspace at this height.'; return; }
    target=point;targetPulses=solution.pulses; height.value=target.height; paint();
    if (!calibration) { $('position-status').textContent='Preview only — calibrate joint angles in Config to enable position control.'; return; }
    if (!state?.enabled) { $('position-status').textContent='Preview — enable servos to move.'; return; }
    $('position-status').textContent='Moving to selected position.';
    if(!guide.active)send(solution.pulses);
  }
  function pointer(event) {
    const rect=canvas.getBoundingClientRect();
    const sx=(event.clientX-rect.left)/rect.width*320-160;
    const sy=(event.clientY-rect.top)/rect.height*320-160;
    if (Math.hypot(sx,sy)>140 || Math.abs(Math.atan2(sx,-sy))>3*Math.PI/4) return;
    select({x:-sy*maxReach/140,y:-sx*maxReach/140,height:target.height});
  }
  const padPointer=bindPointerDrag(canvas,pointer);
  const heightPointer=bindRangePointer(height,true);
  const gripperPointer=bindRangePointer(gripper);
  function cancelPointers(){jogReference=jogDirection=undefined;for(const control of [padPointer,heightPointer,gripperPointer])control.cancel();}
  canvas.onkeydown=e=>{
    const delta={ArrowUp:[5,0],ArrowDown:[-5,0],ArrowLeft:[0,5],ArrowRight:[0,-5]}[e.key];
    if(delta){e.preventDefault();select({...target,x:target.x+delta[0],y:target.y+delta[1]});}
  };
  height.oninput=()=>{select({...target,height:Number(height.value)});height.value=target.height;};
  paint();
  return {
    cancelPointers,
    get initialPulses(){return initialPulses;},
    resetJog(){jogReference=jogDirection=undefined;},
    get calibrated(){return !!calibration;},
    jog(velocity,seconds,strength=1) {
      if(!calibration || guide.active || !state?.axes.slice(0,3).every(a=>a.enabled))return false;
      if(jogDirection&&['turn','reach','height'].some(key=>jogDirection[key]&&Math.sign(jogDirection[key])!==Math.sign(velocity[key])))jogReference=undefined;
      // Advance our own requested pose rather than repeating a stale pre-motion
      // snapshot. Bound the reference lead to one frame while a request is busy.
      const axes=state.axes.map((axis,i)=>{
        const budget=axis.step_us*50*Math.min(seconds,.1)*strength;
        return {...axis,current_us:Math.round(Math.max(axis.current_us-budget,
          Math.min(axis.current_us+budget,jogReference?.[i]??axis.current_us)))};
      });
      const solution=jogTargets(axes,calibration,velocity,seconds,strength);
      if(!solution)return false;
      jogReference=solution.pulses;
      jogDirection={...velocity};
      target=solution.point;targetPulses=solution.pulses;height.value=target.height;paint();send(solution.pulses);return true;
    },
    enablePulses() {
      if (!calibration) throw Error('Calibrate joint angles in Config before enabling this position.');
      const pulses = targetPulses || solutions(target)[0]?.pulses;
      if (!pulses) throw Error('The displayed position is outside the current servo limits.');
      if(pulses.some((pulse,i)=>pulse<state.axes[i].min_us||pulse>state.axes[i].max_us))throw Error('The displayed position is outside the current servo limits.');
      const grip = state.axes[3];
      return [...pulses,Math.round(grip.min_us + Number(gripper.value)/100*(grip.max_us-grip.min_us))];
    },
    validate:readCalibration,
    get calibrating(){return guide.active;},
    offline(){cancelPointers();gripper.disabled=true;gripperDraft=undefined;guide.offline();},
    async save(axes) {
      const angles=readCalibration(axes);
      const next=angles?{angles,signature:signature(axes)}:null;
      await storage.setItem('scout-cartesian-calibration',JSON.stringify(next));
      stored=next;
      guide.saved(stored);
      initialPulses=undefined;
      targetPulses=angles?axes.slice(0,3).map(axis=>axis.current_us):undefined;
      if(angles){target=forward(fromPulses(axes,angles));height.value=target.height;}
    },
    update(data) {
      state=data;
      calibration=stored?.signature===signature(data.axes)?stored.angles:null;
      if(!initialized){
        const startup=shoulderUprightStartupPose(data.axes,calibration);
        if(startup){initialPulses=startup.pulses;targetPulses=startup.pulses.slice(0,3);target=startup.point;height.value=target.height;}
      }
      if(!data.enabled || guide.active)cancelPointers();
      const grip=data.axes[3];
      gripper.disabled=!grip.enabled||guide.active;
      if(!grip.enabled||grip.target_us===gripperDraft)gripperDraft=undefined;
      if(!gripperPointer.active && gripperDraft===undefined && (!initialized || grip.enabled)){
        gripper.value=Math.round((grip.target_us-grip.min_us)/(grip.max_us-grip.min_us)*100);
        $('position-gripper-value').value=`${gripper.value}%`;
      }
      initialized = true;
      guide.update(data);
      $('position-status').textContent=calibration?'Select reach and direction, then adjust height.':'Preview only — calibrate joint angles in Config to enable position control.';
      paint();
    },
    enter() {
      if(calibration&&state?.enabled){
        const point=forward(fromPulses(state.axes,calibration));
        if(point.height>=0&&point.height<=Number(height.max)){target=point;targetPulses=state.axes.slice(0,3).map(axis=>axis.current_us);height.value=target.height;}
      }
      paint();
    },
  };
}
