async page => {
  if(new URL(page.url()).hostname!=='127.0.0.1')throw Error('Run this check against the isolated UI fixture.');
  const marker=await page.request.get(new URL('/test/commands',page.url()).href);
  if(!marker.ok()||!Array.isArray(await marker.json()))throw Error('The isolated UI fixture is required; never run against hardware.');
  await page.waitForSelector('#axis-3',{state:'attached'});
  await page.evaluate(async()=>{
    const {createDeviceStorage}=await import('./device-storage.js');
    const storage=await createDeviceStorage();
    await storage.setItem('scout-saved-positions-v1',JSON.stringify(['Long saved position label with forty chars','🤖'.repeat(20)].map((name,i)=>({id:'layout-'+i,name:name.slice(0,40),pulses:[1500,1500,1500,1500],pins:[16,17,18,19]}))));
  });
  await page.reload();await page.waitForSelector('#axis-3',{state:'attached'});
  const results=[];
  for(const safeArea of [false,true]){
  for(const [width,height] of [[320,568],[375,667],[390,664],[430,740],[568,320],[667,375],[844,390],[932,430]]) {
    await page.setViewportSize({width,height});
    await page.evaluate(({safeArea,landscape})=>{
      const insets=safeArea?(landscape?[0,44,21,44]:[47,0,34,0]):[0,0,0,0];
      ['top','right','bottom','left'].forEach((edge,i)=>document.documentElement.style.setProperty('--safe-'+edge,insets[i]+'px'));
    },{safeArea,landscape:width>height});
    await page.locator('#control-tab').click();
    for(const mode of ['servos','position','joysticks','saved','config']){
      await page.locator(mode==='config'?'#config-tab':'#mode-'+mode).click();
      const result=await page.evaluate(()=>{
        const visible=e=>e.getClientRects().length&&getComputedStyle(e).visibility!=='hidden';
        const label=e=>e.id||e.tagName.toLowerCase()+'.'+e.className;
        const main=document.querySelector('main'),box=main.getBoundingClientRect(),style=getComputedStyle(main);
        const left=box.left+parseFloat(style.paddingLeft),right=box.right-parseFloat(style.paddingRight);
        const horizontal=[...document.querySelectorAll('main *')].filter(visible).filter(e=>{
          const r=e.getBoundingClientRect();return r.width>0&&(r.left<left-.5||r.right>right+.5);
        }).map(label);
        const cardOverflow=[...document.querySelectorAll('#axes article')].filter(visible).filter(card=>{
          const r=card.getBoundingClientRect();return [...card.querySelectorAll('button,input,output,h2')].some(e=>{
            const child=e.getBoundingClientRect();return child.top<r.top-.5||child.bottom>r.bottom+.5;
          });
        }).map(label);
        const joysticks=[...document.querySelectorAll('.joystick-pad')].filter(visible).map(e=>{
          const r=e.getBoundingClientRect(),area=document.querySelector('#joystick-control').getBoundingClientRect();
          return {id:e.id,width:r.width,height:r.height,clipped:r.top<area.top-.5||r.bottom>area.bottom+.5};
        });
        const scrollAreas=[...document.querySelectorAll('main section')].filter(visible).filter(e=>e.scrollHeight>e.clientHeight+1).map(e=>({id:e.id,overflow:getComputedStyle(e).overflowY,client:e.clientHeight,scroll:e.scrollHeight}));
        const fullControls=['position-control','joystick-control'].filter(id=>{
          const area=document.getElementById(id);return visible(area)&&area.scrollHeight>area.clientHeight+1;
        });
        const canvas=document.getElementById('position-pad'),canvasRect=canvas.getBoundingClientRect();
        const distortedCanvas=visible(canvas)&&Math.abs(canvasRect.width-canvasRect.height)>1;
        return {horizontal:[...new Set(horizontal)],cardOverflow,joysticks,scrollAreas,fullControls,distortedCanvas};
      });
      results.push({width,height,safeArea,mode,...result});
    }
  }
  }
  const failures=results.filter(r=>r.horizontal.length||r.cardOverflow.length||r.joysticks.some(j=>j.clipped)||r.fullControls.length||r.distortedCanvas);
  if(failures.length)throw Error(JSON.stringify(failures));
  return {passed:true,checks:results.length,viewports:8,safeAreaProfiles:2};
}
