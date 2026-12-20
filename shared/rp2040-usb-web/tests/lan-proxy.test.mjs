import assert from 'node:assert/strict';
import http from 'node:http';
import {createLanProxy} from '../tools/lan-proxy.mjs';
const listen=server=>new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
const close=server=>new Promise(resolve=>{server.closeAllConnections();server.close(resolve);});
const upstream=http.createServer((req,res)=>{res.setHeader('content-type','application/json');res.end(JSON.stringify({method:req.method,path:req.url}));});
await listen(upstream);
const proxy=createLanProxy(`http://127.0.0.1:${upstream.address().port}`);await listen(proxy);
const base=`http://127.0.0.1:${proxy.address().port}`;
try {
  assert.deepEqual(await (await fetch(base+'/api/arm.json')).json(),{method:'GET',path:'/api/arm.json'});
  assert.deepEqual(await (await fetch(base+'/api/arm/stop',{method:'POST',headers:{origin:base}})).json(),{method:'POST',path:'/api/arm/stop'});
  assert.equal((await fetch(base+'/api/arm/stop',{method:'POST',headers:{origin:'http://another-site.invalid'}})).status,403);
  assert.equal((await fetch(base+'/',{method:'DELETE'})).status,405);
  await close(upstream);assert.equal((await fetch(base+'/api/arm.json')).status,502);
  assert.throws(()=>createLanProxy('http://example.invalid/path'));
  console.log('LAN proxy page/API forwarding, origin and failure tests passed');
} finally {await close(proxy);if(upstream.listening)await close(upstream);}
