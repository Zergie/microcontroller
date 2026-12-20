import {bindPointerDrag} from './pointer-control.js';

export function stickVector(x,y) {
  const length=Math.hypot(x,y);
  if(length<=0.12)return {x:0,y:0};
  const strength=(Math.min(1,length)-0.12)/0.88;
  return {x:x/length*strength,y:y/length*strength};
}

export function createJoystickControl({move,halt,grip,haltGrip,calibrated,isCalibrating},
  env={document,window,now:()=>performance.now(),schedule:callback=>setTimeout(callback,80),unschedule:clearTimeout}) {
  const $=id=>env.document.getElementById(id);
  let ready=false,visible=false,precision=false,timer,last=0,suppress=false,draft,gripReference,state;
  const vectors=[{x:0,y:0},{x:0,y:0}],keys=[new Set(),new Set()];
  const controls=[$('joystick-left'),$('joystick-right')];
  for(const element of controls){element.disabled=true;element.tabIndex=-1;}
  const moving=()=>vectors.some(v=>v.x||v.y);
  function paint(index){
    const v=vectors[index];
    controls[index].querySelector('.joystick-thumb').style.transform=`translate(${v.x*88}%,${-v.y*88}%)`;
  }
  function frame(){
    timer=undefined;
    if(!ready||!visible||!moving())return;
    const now=env.now(),dt=Math.min(0.1,Math.max(0,(now-last)/1000));last=now;
    const scale=precision?0.25:1;
    const positional=!!(vectors[0].x||vectors[0].y||vectors[1].y);
    const strength=Math.max(Math.hypot(vectors[0].x,vectors[0].y),Math.abs(vectors[1].y))*scale;
    const accepted=!positional||move({turn:-vectors[0].x,reach:vectors[0].y,height:vectors[1].y},dt,strength);
    if(vectors[1].x){
      const axis=state.axes[3];
      const budget=Math.abs(vectors[1].x)*axis.step_us*50*scale*dt;
      const reference=vectors[1].x>0?Math.max(axis.current_us,Math.min(axis.current_us+budget,gripReference??axis.current_us)):
        Math.min(axis.current_us,Math.max(axis.current_us-budget,gripReference??axis.current_us));
      draft=Math.round(Math.max(axis.min_us,Math.min(axis.max_us,reference+Math.sign(vectors[1].x)*budget)));
      gripReference=draft;
      $('joystick-gripper-value').value=`${Math.round((draft-axis.min_us)/(axis.max_us-axis.min_us)*100)}%`;
      grip(draft);
    }
    $('joystick-status').textContent=accepted?'':'Movement limit reached.';
    timer=env.schedule(frame);
  }
  function set(index,value){
    const wasGripping=!!vectors[1].x;
    if(index===1&&Math.sign(vectors[1].x)!==Math.sign(value.x))gripReference=undefined;
    const wasPositioning=!!(vectors[0].x||vectors[0].y||vectors[1].y);
    vectors[index]=value;paint(index);
    if(wasGripping&&!vectors[1].x){draft=undefined;gripReference=undefined;if(!suppress)haltGrip();}
    if(wasPositioning&&!(vectors[0].x||vectors[0].y||vectors[1].y)&&!suppress)halt();
    if(!moving()){
      if(timer!==undefined)env.unschedule(timer);timer=undefined;
    }else if(timer===undefined&&ready&&visible){last=env.now();timer=env.schedule(frame);}
  }
  const pointers=controls.map((element,index)=>{
    const pointer=bindPointerDrag(element,event=>{
      if(!ready||!visible)return;
      keys[index].clear();
      const rect=element.getBoundingClientRect();
      set(index,stickVector((event.clientX-rect.left-rect.width/2)/(rect.width/2),
        (rect.top+rect.height/2-event.clientY)/(rect.height/2)));
    },()=>set(index,{x:0,y:0}));
    function keyboard(){
      set(index,stickVector(Number(keys[index].has('ArrowRight'))-Number(keys[index].has('ArrowLeft')),
        Number(keys[index].has('ArrowUp'))-Number(keys[index].has('ArrowDown'))));
    }
    element.onkeydown=event=>{
      if(event.key==='Escape'){event.preventDefault();cancel();return;}
      if(!ready||!visible||!event.key.startsWith('Arrow')||pointer.active)return;
      event.preventDefault();keys[index].add(event.key);keyboard();
    };
    element.onkeyup=event=>{if(keys[index].delete(event.key)){event.preventDefault();keyboard();}};
    element.onblur=()=>{keys[index].clear();if(!pointer.active)set(index,{x:0,y:0});};
    return pointer;
  });
  function cancel(sendHalt=true){
    const wasPositioning=!!(vectors[0].x||vectors[0].y||vectors[1].y),wasGripping=!!vectors[1].x;suppress=true;
    for(const pointer of pointers)pointer.cancel();
    keys.forEach(k=>k.clear());
    set(0,{x:0,y:0});set(1,{x:0,y:0});suppress=false;
    if(sendHalt&&wasGripping)haltGrip();
    if(sendHalt&&wasPositioning)halt();
  }
  $('joystick-precision').onclick=()=>{
    precision=!precision;$('joystick-precision').setAttribute('aria-pressed',String(precision));
  };
  env.document.addEventListener('visibilitychange',()=>{if(env.document.hidden)cancel();});
  env.window.addEventListener('blur',()=>cancel());
  return {
    cancel,
    enter(){visible=true;},
    leave(){cancel();visible=false;},
    offline(){cancel(false);ready=false;for(const element of controls){element.disabled=true;element.setAttribute('aria-disabled','true');}},
    update(data){
      state=data;ready=calibrated()&&!isCalibrating()&&data.axes.every(a=>a.enabled);
      if(!ready)cancel(false);
      for(const element of controls){element.disabled=!ready;element.tabIndex=ready?0:-1;element.setAttribute('aria-disabled',String(!ready));}
      if(draft===data.axes[3].target_us||!data.axes[3].enabled)draft=undefined;
      if(!vectors[1].x&&draft===undefined){
        const axis=data.axes[3];
        $('joystick-gripper-value').value=`${Math.round((axis.target_us-axis.min_us)/(axis.max_us-axis.min_us)*100)}%`;
      }
      if(!ready)$('joystick-status').textContent=calibrated()?'Enable all servos.':'Calibrate joint angles in Config.';
      else if(!moving())$('joystick-status').textContent='Release to stop. Arrow keys also work.';
    },
  };
}
