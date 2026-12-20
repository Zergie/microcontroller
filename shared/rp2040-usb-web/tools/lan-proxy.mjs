import http from 'node:http';
import path from 'node:path';
import {fileURLToPath} from 'node:url';

export function createLanProxy(target='http://192.168.7.1') {
  const upstream=new URL(target);
  if(upstream.protocol!=='http:'||upstream.username||upstream.password||upstream.pathname!=='/'||upstream.search||upstream.hash)
    throw Error('Target must be an HTTP base URL without credentials or a path.');
  return http.createServer((request,response)=>{
    const fail=(status,message)=>{
      if(response.headersSent){response.destroy();return;}
      response.writeHead(status,{'content-type':'application/json','cache-control':'no-store'});
      response.end(JSON.stringify({error:message}));
    };
    if(!['GET','HEAD','POST'].includes(request.method)){fail(405,'Method not allowed.');return;}
    if(request.headers.origin&&request.headers.origin!==`http://${request.headers.host}`){fail(403,'Request origin is not allowed.');return;}
    if(!request.url.startsWith('/')||request.url.startsWith('//')){fail(400,'Invalid request path.');return;}
    const headers={host:upstream.host,connection:'close'};
    for(const key of ['content-type','content-length','accept','accept-encoding'])
      if(request.headers[key])headers[key]=request.headers[key];
    const remote=http.request({hostname:upstream.hostname,port:upstream.port||80,path:request.url,
      method:request.method,headers,timeout:10000},incoming=>{
      const outgoing={...incoming.headers,'cache-control':'no-store'};
      for(const key of ['connection','keep-alive','transfer-encoding'])delete outgoing[key];
      response.writeHead(incoming.statusCode,outgoing);
      incoming.on('error',()=>response.destroy());incoming.pipe(response);
    });
    remote.on('timeout',()=>remote.destroy(Error('Device request timed out.')));
    remote.on('error',()=>fail(502,'Device unavailable. Check its USB connection.'));
    request.on('aborted',()=>remote.destroy());response.on('close',()=>remote.destroy());
    request.pipe(remote);
  });
}

if(process.argv[1]&&path.resolve(process.argv[1])===fileURLToPath(import.meta.url)){
  let host,port=8080,target='http://192.168.7.1';
  for(let i=2;i<process.argv.length;i+=2){
    const value=process.argv[i+1];
    if(process.argv[i]==='--host')host=value;
    else if(process.argv[i]==='--port')port=Number(value);
    else if(process.argv[i]==='--target')target=value;
    else throw Error('Unknown proxy option.');
  }
  if(!host||!Number.isInteger(port)||port<1||port>65535)throw Error('Provide --host LAN_IP and a valid --port.');
  const server=createLanProxy(target);
  server.on('error',error=>{console.error(error.message);process.exitCode=1;});
  server.listen(port,host,()=>console.log(`LAN proxy: http://${host}:${port}/ -> ${target}`));
  for(const signal of ['SIGINT','SIGTERM'])process.on(signal,()=>{server.closeAllConnections();server.close();});
}
