// Local UI fixture. Never forwards commands to hardware.
import http from 'node:http';
import {readFile} from 'node:fs/promises';
const state={enabled:false,axes:['Base','Shoulder','Elbow','Gripper'].map((name,id)=>({
  id,name,gpio:16+id,min_us:500,max_us:2500,current_us:1500,target_us:1500,step_us:50,enabled:false,
}))};
const commands=[];
const storage={revision:0,values:[null,null]};
let upload;
http.createServer(async(req,res)=>{
  if(req.url==='/test/commands'){res.setHeader('Content-Type','application/json');res.end(JSON.stringify(commands));return;}
  if(req.url.startsWith('/api/')){
    if(req.url==='/api/arm/storage.json' || req.url.startsWith('/api/arm/storage/')){
      if(req.method==='POST'){
        const parts=req.url.split('/');
        if(parts[4]==='begin'){
          const [key,length,revision,token]=parts.slice(5).map(Number);
          if(revision!==storage.revision){res.writeHead(409);res.end('{}');return;}
          upload={key,length,token,hex:''};
        }else if(parts[4]==='part' && upload?.token===Number(parts[5]) && upload.hex.length/2===Number(parts[6]))upload.hex+=parts[7];
        else if(parts[4]==='save' && upload?.token===Number(parts[5]) && upload.hex.length/2===upload.length){
          storage.values[upload.key]=upload.hex;storage.revision++;upload=undefined;
        }else{res.writeHead(400);res.end('{}');return;}
      }
      res.setHeader('Content-Type','application/json');res.end(JSON.stringify(storage));return;
    }
    if(req.method==='POST'){
      commands.push(req.url);
      if(req.url.endsWith('/enable')){state.enabled=true;state.axes.forEach(a=>{a.enabled=true;});}
      if(req.url.endsWith('/disable')){state.enabled=false;state.axes.forEach(a=>{a.enabled=false;a.target_us=a.current_us;});}
      if(req.url.endsWith('/stop-position'))state.axes.slice(0,3).forEach(a=>{a.target_us=a.current_us;});
      if(req.url.endsWith('/stop-gripper'))state.axes[3].target_us=state.axes[3].current_us;
      if(req.url.startsWith('/api/arm/enable/')){
        const id=Number(req.url.split('/').at(-1));state.enabled=true;
        state.axes.forEach(a=>{a.enabled=a.id===id;a.target_us=a.current_us;});
      }
      if(req.url.startsWith('/api/arm/move/')){
        const [id,pulse]=req.url.slice('/api/arm/move/'.length).split('/').map(Number);
        if(state.axes[id]?.enabled)state.axes[id].current_us=state.axes[id].target_us=pulse;
      }
      if(req.url.startsWith('/api/arm/limit/')){
        const [id,endpoint]=req.url.slice('/api/arm/limit/'.length).split('/');
        const axis=state.axes[Number(id)];
        if(axis && ['min','max'].includes(endpoint)){
          axis[endpoint+'_us']=axis.current_us;axis.target_us=axis.current_us;
        }
        if(axis && endpoint==='reset'){axis.min_us=500;axis.max_us=2500;axis.target_us=axis.current_us;}
      }
      if(req.url.startsWith('/api/arm/config-speed/')){
        const values=req.url.slice('/api/arm/config-speed/'.length).split('/').map(Number);
        state.axes.forEach((a,i)=>{[a.gpio,a.min_us,a.max_us,a.step_us]=values.slice(i*4,i*4+4);});
      }
      if(req.url.startsWith('/api/arm/pose/'))req.url.slice('/api/arm/pose/'.length).split('/').map(Number).forEach((p,i)=>{state.axes[i].target_us=state.axes[i].current_us=p;});
    }
    res.setHeader('Content-Type','application/json');res.end(JSON.stringify(state));return;
  }
  try{
    const path=req.url==='/'?'index.html':req.url.slice(1);
    if(!/^[a-z0-9.-]+$/.test(path))throw Error('Invalid asset');
    const data=await readFile(new URL('../web/'+path,import.meta.url));
    res.setHeader('Content-Type',path.endsWith('.js')?'text/javascript':path.endsWith('.css')?'text/css':'text/html');res.end(data);
  }catch{res.writeHead(404);res.end();}
}).listen(5178,'127.0.0.1',()=>console.log('UI fixture http://127.0.0.1:5178 (no hardware)'));
