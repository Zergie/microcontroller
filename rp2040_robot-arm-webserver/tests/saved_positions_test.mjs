import assert from 'node:assert/strict';
import {capturePosition,recallPosition,createPositionStore,createSavedPositions} from '../web/saved-positions.js';
const values = new Map();
const storage = {getItem:key=>values.get(key)??null,setItem:(key,value)=>values.set(key,value)};
globalThis.localStorage = storage;
const browserCrypto = globalThis.crypto;
Object.defineProperty(globalThis,'crypto',{value:{getRandomValues:array=>browserCrypto.getRandomValues(array)},configurable:true});
const state = {enabled:true,axes:[1400,1600,1800,2000].map((pulse,id)=>({id,gpio:16+id,enabled:true,current_us:pulse,target_us:pulse,min_us:500,max_us:2500}))};
const store = createPositionStore(storage);
store.save('Home',state);
const home = store.list()[0];
assert.deepEqual(home.pulses,[1400,1600,1800,2000]);
assert.equal(recallPosition(home,state),'pose/1400/1600/1800/2000');
assert.deepEqual(createPositionStore(storage).list(),store.list(),'Reload retains saved positions');
assert.throws(()=>store.save('home',state),/different name/);
assert.throws(()=>store.save(' ',state),/name/);
const moving = structuredClone(state); moving.axes[1].target_us=1700;
assert.throws(()=>capturePosition(moving),/movement finishes/);
const disabled = structuredClone(state); disabled.axes[3].enabled=false;
assert.throws(()=>capturePosition(disabled),/Enable all/);
assert.throws(()=>recallPosition(home,disabled),/Enable all/);
const limited = structuredClone(state); limited.axes[3].max_us=1900;
assert.throws(()=>recallPosition(home,limited),/limits/);
const rewired = structuredClone(state); rewired.axes[0].gpio=20;
assert.throws(()=>recallPosition(home,rewired),/pins changed/);
assert.throws(()=>recallPosition({...home,pulses:[1400,1600,NaN,2000]},state),/Invalid/);
const changed = structuredClone(state); changed.axes[3].current_us=changed.axes[3].target_us=2100;
store.save('Home',changed,home.id);
assert.equal(store.list()[0].pulses[3],2100);
const failing = createPositionStore({getItem:()=>null,setItem:()=>{throw Error('Storage full');}});
assert.throws(()=>failing.save('Home',state),/Storage full/);
assert.deepEqual(failing.list(),[],'Failed storage writes must not appear saved');
assert.throws(()=>createPositionStore({getItem:()=>'{broken'}));

class Element {
  children=[];disabled=false;hidden=false;value='';textContent='';
  append(...items){this.children.push(...items);}
  replaceChildren(...items){this.children=items;}
  setAttribute(){}
}
const nodes=new Map(['saved-position-status','save-position','saved-position-list','saved-position-empty','position-name'].map(id=>[id,new Element()]));
globalThis.document={getElementById:id=>nodes.get(id),createElement:()=>new Element()};
let pending=false,calibrating=false,captures=0;
const commands=[];
const ui=createSavedPositions({storage,capture:async()=>{captures++;return state;},run:async action=>commands.push(action),isPending:()=>pending,isCalibrating:()=>calibrating});
ui.update(state);
const buttons=()=>nodes.get('saved-position-list').children[0].children[1].children;
assert.equal(buttons()[0].disabled,false);
await buttons()[0].onclick();
assert.deepEqual(commands,['pose/1400/1600/1800/2100']);
ui.update(limited);assert.equal(buttons()[0].disabled,true);
ui.offline();assert.equal(buttons()[0].disabled,true);assert.equal(nodes.get('save-position').disabled,true);
ui.update(state);pending=true;ui.update(state);assert.equal(nodes.get('save-position').disabled,true);
nodes.get('position-name').value='Waiting';await nodes.get('save-position').onclick();assert.equal(captures,0);
pending=false;calibrating=true;ui.update(state);assert.equal(buttons()[0].disabled,true);
calibrating=false;ui.update(state);nodes.get('position-name').value='<Home & Away>';
await nodes.get('save-position').onclick();
assert.equal(nodes.get('saved-position-list').children[1].children[0].textContent,'<Home & Away>','Names are rendered as text');
await buttons()[1].onclick();assert.equal(createPositionStore(storage).list()[0].pulses[3],2000);
await buttons()[2].onclick();assert.equal(createPositionStore(storage).list().length,1);
console.log('saved position storage, controls and recall tests passed');
