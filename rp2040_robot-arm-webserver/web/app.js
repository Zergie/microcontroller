import {createPositionControl} from './position-control.js';
import {pollArm} from './arm-poll.js';
import {createSavedPositions} from './saved-positions.js';
import {createDeviceStorage} from './device-storage.js';
import {bindRangePointer} from './pointer-control.js';
import {createJoystickControl} from './joystick-control.js';
let deviceStorage;
try { deviceStorage = await createDeviceStorage(); }
catch(error) { document.getElementById('status').textContent = error.message; throw error; }
const $ = id => document.getElementById(id);
let state, busy = false;
const pendingMoves = new Map();
const servoPointers = new Map();
const position = createPositionControl(pulses => {
  if(!state?.enabled)return;
  for(const id of [0,1,2])pendingMoves.set(id,Number(pulses[id]));
  scheduleMoves();
}, runCalibrationCommand,pulse=>queueMove(3,pulse),deviceStorage);
let moveTimer;
let pendingControl;
const pendingLimits=[];
const joysticks=createJoystickControl({
  move:(velocity,seconds,strength)=>position.jog(velocity,seconds,strength),
  halt:()=>command('stop-position'),
  grip:pulse=>queueMove(3,pulse),
  haltGrip:()=>command('stop-gripper'),
  calibrated:()=>position.calibrated,
  isCalibrating:()=>position.calibrating,
});
const savedPositions = createSavedPositions({
  storage:deviceStorage,
  capture:() => runCalibrationCommand(null),
  run:runCalibrationCommand,
  isPending:() => !!(pendingMoves.size || pendingControl || pendingLimits.length),
  isCalibrating:() => position.calibrating,
});
function queueMove(id, pulse) {
  if (!state?.axes[id]?.enabled) return;
  pendingMoves.set(id, Number(pulse));
  scheduleMoves();
}
function scheduleMoves() {
  if (moveTimer || !pendingMoves.size) return;
  moveTimer = setTimeout(async () => {
    moveTimer = undefined;
    if (!pendingMoves.size) return;
    if (!state?.enabled) { pendingMoves.clear(); return; }
    if (!busy) {
      if (state.axes.every(axis=>axis.enabled)) {
        const pulses=state.axes.map(axis=>pendingMoves.get(axis.id)??axis.target_us);
        pendingMoves.clear();
        await command('pose/'+pulses.join('/'));
      } else if (pendingMoves.size) {
      const [id, pulse] = pendingMoves.entries().next().value;
      pendingMoves.delete(id);
      await command(`move/${id}/${pulse}`);
      }
    }
    scheduleMoves();
  }, 80);
}
async function request(path, method = 'GET', timeout=1800) {
  const response = await fetch(path, {method, cache: 'no-store', signal: AbortSignal.timeout(timeout)});
  const data = await response.json();
  if (!response.ok) {const error=Error(data.error || `HTTP ${response.status}`);error.status=response.status;throw error;}
  return data;
}
function render(data) {
  state = data;
  if (!data.enabled) {pendingMoves.clear();for(const pointer of servoPointers.values())pointer.cancel();}
  position.update(data);
  joysticks.update(data);
  savedPositions.update(data);
  $('status').textContent = data.enabled ? 'Connected · Servos enabled' : 'Connected · Pulses disabled';
  $('enable').disabled = data.enabled;
  $('stop').disabled = $('disable').disabled = !data.enabled;
  $('save-config').disabled = data.enabled || position.calibrating;
  for(const mode of ['servos','position','joysticks','saved'])$('mode-'+mode).disabled=position.calibrating;
  for (const axis of data.axes) {
    let card = $(`axis-${axis.id}`);
    if (!card) {
      card = document.createElement('article'); card.id = `axis-${axis.id}`;
      card.innerHTML = `<h2></h2><label>Target pulse <output></output><input type="range"></label><div class="limit-shortcuts"><button class="set-min" title="Save the current output pulse as the minimum">Min</button><button class="set-max" title="Save the current output pulse as the maximum">Max</button><button class="set-reset" title="Restore the full 500–2500 microsecond range">Reset</button><span></span></div><div class="pin-controls"><label>Servo GPIO <select></select></label></div><p></p>`;
      card.querySelector('h2').textContent = axis.name;
      const slider = card.querySelector('input');
      slider.min = axis.min_us; slider.max = axis.max_us; slider.step = 1; slider.value = position.initialPulses?.[axis.id]??axis.target_us;
      slider.oninput = () => {
        card.querySelector('output').value = `${slider.value} µs`;
        queueMove(axis.id, slider.value);
      };
      servoPointers.set(axis.id,bindRangePointer(slider));
      for (const endpoint of ['min','max','reset']) card.querySelector('.set-'+endpoint).onclick=()=>{
        pendingMoves.clear();
        void command(`limit/${axis.id}/${endpoint}`);
      };
      const select = card.querySelector('select');
      select.id = 'pin-' + axis.id;
      for (const pin of [16, 17, 18, 19, 20, 21]) {
        select.add(new Option('GP' + pin, pin));
      }
      select.value = axis.gpio;
      const config = document.createElement('article');
      config.id = 'config-' + axis.id;
      const heading = document.createElement('h2');
      heading.textContent = axis.name;
      const limits = document.createElement('div');
      limits.className = 'limit-controls';
      limits.innerHTML = `<label>Speed <output id="speed-value-${axis.id}"></output><input id="speed-${axis.id}" type="range" min="50" max="7500" step="50" value="2500"></label>`;
      config.append(heading, card.querySelector('.pin-controls'), limits);
      const speed = limits.querySelector(`#speed-${axis.id}`);
      speed.value = Number.isFinite(axis.step_us) ? axis.step_us * 50 : 2500;
      speed.oninput = () => {
        limits.querySelector(`#speed-value-${axis.id}`).value = `${speed.value} µs/s`;
      };
      speed.oninput();
      $('pin-cards').append(config);
      $('axes').append(card);
      card.querySelector('output').value = `${slider.value} µs`;
    }
    card.querySelector('h2').textContent = axis.name;
    for (const control of card.querySelectorAll('input')) control.disabled = !(axis.enabled??data.enabled) || position.calibrating;
    card.querySelector('.set-min').disabled=position.calibrating||axis.current_us>=axis.max_us;
    card.querySelector('.set-max').disabled=position.calibrating||axis.current_us<=axis.min_us;
    card.querySelector('.set-reset').disabled=position.calibrating;
    card.querySelector('.limit-shortcuts span').textContent=`${axis.min_us}–${axis.max_us} µs`;
    for (const input of $('config-' + axis.id).querySelectorAll('input, select')) input.disabled = data.enabled || position.calibrating;
    const slider = card.querySelector('input');
    if (Number(slider.min) !== axis.min_us || Number(slider.max) !== axis.max_us) {
      const displayed = Number(slider.value);
      slider.min = axis.min_us; slider.max = axis.max_us;
      slider.value = Math.max(axis.min_us, Math.min(axis.max_us, displayed));
      card.querySelector('output').value = `${slider.value} µs`;
    }
    $('pin-' + axis.id).disabled = data.enabled || position.calibrating;
    card.querySelector('p').textContent = `Output ${axis.current_us} µs`;
  }
}
function failed(error) {
  state = undefined;
  position.offline();
  joysticks.offline();
  savedPositions.offline();
  pendingMoves.clear();
  for(const pointer of servoPointers.values())pointer.cancel();
  pendingLimits.length=0;
  $('status').textContent = `Connection/request failed: ${error.message}`;
  for (const control of document.querySelectorAll('.actions button, #save-config, article button, article input, article select')) control.disabled = true;
}
async function command(action) {
  if (action === 'stop' || action === 'disable') {
    pendingMoves.clear();position.cancelPointers();joysticks.cancel(false);
    for(const pointer of servoPointers.values())pointer.cancel();
  }
  if(action==='stop-position'){position.resetJog();for(const id of [0,1,2])pendingMoves.delete(id);}
  if(action==='stop-gripper')pendingMoves.delete(3);
  if (busy) {
    if (action === 'stop' || action === 'disable') pendingControl = action;
    else if ((action==='stop-position'||action==='stop-gripper') && pendingControl!=='stop' && pendingControl!=='disable')
      pendingControl=pendingControl && pendingControl!==action && pendingControl.startsWith('stop-')?'stop':action;
    else if (action.startsWith('limit/')) pendingLimits.push(action);
    else if ((action.startsWith('config-speed/') || action.startsWith('enable-pose/')) && !pendingControl) pendingControl = action;
    return;
  }
  busy = true;
  try {
    const data=await request(`/api/arm/${action}`, 'POST');
    if(action.startsWith('config-speed/'))await position.save(data.axes);
    render(data);
    if(action.startsWith('pose/') || action.startsWith('enable-pose/') || action.startsWith('config-speed/'))for(const axis of data.axes){
      if(servoPointers.get(axis.id)?.active || pendingMoves.has(axis.id))continue;
      const card=$('axis-'+axis.id);
      card.querySelector('input').value=axis.target_us;
      card.querySelector('output').value=`${axis.target_us} µs`;
    }
    if(action.startsWith('limit/')){
      const id=Number(action.split('/')[1]), axis=data.axes[id];
      $('axis-'+id).querySelector('input').value=axis.target_us;
      $('axis-'+id).querySelector('output').value=`${axis.target_us} µs`;
      $('status').textContent=`${axis.name}: ${action.endsWith('/min')?'minimum':'maximum'} saved at ${action.endsWith('/min')?axis.min_us:axis.max_us} µs.`;
      if(action.endsWith('/reset'))$('status').textContent=`${axis.name}: full 500–2500 µs range restored and saved.`;
    }
    return data;
  }
  catch (error) { if(error.status)$('status').textContent=error.message;else failed(error); }
  finally { busy = false; flushControl(); }
}
async function runCalibrationCommand(action) {
  pendingMoves.clear();
  const deadline=Date.now()+3000;
  while(busy && Date.now()<deadline)await new Promise(resolve=>setTimeout(resolve,25));
  if(busy)throw Error('The device is busy. Try again after the current request finishes.');
  if(!state)throw Error('Connect to the device first.');
  if(action === null) {
    busy = true;
    try { const data = await request('/api/arm.json'); render(data); return data; }
    finally { busy = false; flushControl(); }
  }
  const data=await command(action);
  if(!data)throw Error('Command not accepted. Check device status.');
  return data;
}
function flushControl() {
  const action = pendingControl || pendingLimits.shift();
  if (!action) return;
  pendingControl = undefined;
  void command(action);
}
for (const action of ['stop', 'disable']) $(action).onclick = () => command(action);
$('enable').onclick = () => {
  try {
    const pulses = !$('position-control').hidden ? position.enablePulses() :
      state.axes.map(axis => Number($('axis-'+axis.id).querySelector('input').value));
    void command('enable-pose/' + pulses.join('/'));
  } catch(error) { $('status').textContent = error.message; }
};
$('save-config').onclick = () => {
  if (!state || state.enabled) return;
  try { position.validate(); } catch(error) { $('status').textContent=error.message;return; }
  const config = state.axes.map(axis => ({
    pin: Number($('pin-' + axis.id).value),
    min: axis.min_us,
    max: axis.max_us,
    speed: Number($('speed-' + axis.id).value),
  }));
  if (config.some(c => !Number.isInteger(c.min) || !Number.isInteger(c.max) ||
      c.min < 500 || c.max > 2500 || c.min >= c.max)) {
    $('status').textContent = 'Limits must be whole microseconds: 500 ≤ minimum < maximum ≤ 2500.';
    return;
  }
  if (new Set(config.map(c => c.pin)).size !== config.length) {
    $('status').textContent = 'Select a different GPIO for each servo.';
    return;
  }
  if (config.some(c => !Number.isInteger(c.speed) || c.speed < 50 || c.speed > 7500 || c.speed % 50)) {
    $('status').textContent = 'Speed must be 50–7500 µs/s in steps of 50.';
    return;
  }
  void command('config-speed/' + config.flatMap(c => [c.pin, c.min, c.max, c.speed / 50]).join('/'));
};
async function poll() {
  await pollArm({isBusy:()=>busy,setBusy:value=>{busy=value;},request,render,failed,flushControl});
  setTimeout(poll, 700);
}
poll();

for (const mode of ['servos','position','joysticks','saved']) $('mode-'+mode).onclick=()=>{
  joysticks.leave();
  pendingMoves.clear();position.cancelPointers();
  for(const pointer of servoPointers.values())pointer.cancel();
  $('axes').hidden=mode!=='servos';$('position-control').hidden=mode!=='position';
  $('saved-positions').hidden=mode!=='saved';
  $('joystick-control').hidden=mode!=='joysticks';
  for(const name of ['servos','position','joysticks','saved'])$('mode-'+name).setAttribute('aria-pressed',String(name===mode));
  if(mode==='position')position.enter();
  if(mode==='joysticks')joysticks.enter();
};

for (const view of ['control', 'config']) {
  $(view + '-tab').onclick = () => {
    if(view==='config')joysticks.leave();
    else if(!$('joystick-control').hidden)joysticks.enter();
    position.cancelPointers();for(const pointer of servoPointers.values())pointer.cancel();
    for (const name of ['control', 'config']) {
      $(name + '-view').hidden = name !== view;
      $(name + '-tab').setAttribute('aria-pressed', String(name === view));
    }
    document.body.classList.toggle('config-open', view === 'config');
  };
}
