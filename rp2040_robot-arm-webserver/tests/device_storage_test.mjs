import assert from 'node:assert/strict';
import {createDeviceStorage} from '../web/device-storage.js';
import {createPositionStore} from '../web/saved-positions.js';
let snapshot={revision:0,values:[null,null]},upload,fail=false;
const requests=[];
const request=async(path,method='GET')=>{
  requests.push([path,method]);
  if(method==='GET')return structuredClone(snapshot);
  if(fail)throw Error('Device disconnected');
  const parts=path.split('/');
  if(parts[4]==='begin'){
    const [key,length,revision,token]=parts.slice(5).map(Number);
    assert.equal(revision,snapshot.revision);upload={key,length,token,hex:''};
  }else if(parts[4]==='part'){
    assert.equal(Number(parts[5]),upload.token);assert.equal(Number(parts[6]),upload.hex.length/2);upload.hex+=parts[7];
  }else if(parts[4]==='save'){
    assert.equal(upload.hex.length/2,upload.length);snapshot.values[upload.key]=upload.hex;snapshot.revision++;
    return structuredClone(snapshot);
  }else assert.fail(path);
  return {enabled:true};
};
const storage=await createDeviceStorage(request);
assert.equal(storage.getItem('scout-saved-positions-v1'),null);
const positions=JSON.stringify([{name:'Grüße 🤖',padding:'x'.repeat(250)}]);
await storage.setItem('scout-saved-positions-v1',positions);
assert.equal(storage.getItem('scout-saved-positions-v1'),positions);
await storage.setItem('scout-cartesian-calibration','{"angles":[1,2,3]}');
const anotherBrowser=await createDeviceStorage(request);
assert.equal(anotherBrowser.getItem('scout-saved-positions-v1'),positions);
assert.equal(anotherBrowser.getItem('scout-cartesian-calibration'),'{"angles":[1,2,3]}');
fail=true;
await assert.rejects(storage.setItem('scout-saved-positions-v1','[]'),/disconnected/);
assert.equal(storage.getItem('scout-saved-positions-v1'),positions,'A failed save must retain the acknowledged value');
assert(requests.filter(([,method])=>method==='POST').every(([path])=>path.length<256));
// The position model commits only after device acknowledgement, including failures.
let release;
const model=createPositionStore({getItem:()=>null,setItem:()=>new Promise(resolve=>{release=resolve;})});
const state={axes:[0,1,2,3].map(id=>({enabled:true,gpio:16+id,current_us:1500,target_us:1500}))};
const saving=model.save('Home',state);assert.deepEqual(model.list(),[]);release();await saving;assert.equal(model.list().length,1);
const rejected=createPositionStore({getItem:()=>null,setItem:async()=>{throw Error('Flash failed');}});
await assert.rejects(rejected.save('Home',state),/Flash failed/);assert.deepEqual(rejected.list(),[]);
console.log('device storage transport, UTF-8, shared data and acknowledgement tests passed');
