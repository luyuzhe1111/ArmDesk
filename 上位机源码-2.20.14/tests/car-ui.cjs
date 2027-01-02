'use strict';
// node tests/car-ui.cjs [ArmDesk.html]. Actual offline WebGL, no user profile or physical serial ports.
const {chromium}=require('playwright-core');
const assert=require('node:assert/strict'),path=require('node:path');
const url=require('node:url').pathToFileURL(path.resolve(process.argv[2]||path.join(__dirname,'../ArmDesk.html'))).href;
const screens=[[1440,900],[1366,768],[1280,720],[1024,700],[900,620],[831,650],[768,640],[640,480],[390,740],[320,568]];
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true,args:[
   '--disable-blink-features=Serial','--disable-background-networking','--enable-unsafe-swiftshader']});
 try{
  const page=await browser.newPage({offline:true,viewport:{width:1440,height:900}});
  const errors=[];
  page.on('pageerror',e=>errors.push(String(e)));
  page.on('request',r=>{if(/^https?:/i.test(r.url()))errors.push(r.url())});
  page.setDefaultTimeout(10000);
  await page.goto(url);
  const el=id=>page.locator('#'+id),click=id=>el(id).click(),run=f=>page.evaluate(f);
  const frame=()=>run(()=>new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(()=>r(true)))));
  const state=()=>run(()=>ArmStudio.cadView().vehicleState());
  const joints=()=>run(()=>[0,1,2,3].map(i=>$('joint'+i).valueAsNumber));
  const saved=()=>run(()=>({storage:Object.fromEntries(Object.entries(localStorage)),cfg:readCfg(),
    model:ArmStudio.modelSettings(),travel:TravelDesk.wsRead(),route:RouteDesk.wsRead()}));
  const idle=()=>run(()=>!('serial' in navigator)&&!port&&!opening&&!ready&&!fake&&locked&&tx===0&&rx===0);
  const world=page.locator('#world canvas').first();
  // Compare cropped renderings, not the text readouts or the selector. No screenshot is written to disk.
  async function capture(){
   await frame();assert(await world.isVisible());
   const r=await world.boundingBox();assert(r.width>300&&r.height>260);
   const clip={x:Math.ceil(r.x+80),y:Math.ceil(r.y+68),width:Math.floor(r.width-160),height:Math.floor(r.height-136)};
   return (await page.screenshot({clip})).toString('base64')
  }
  async function difference(a,b){
   return page.evaluate(async images=>{
    const get=async png=>{
     const img=new Image();img.src='data:image/png;base64,'+png;await img.decode();
     const c=document.createElement('canvas');c.width=img.width;c.height=img.height;
     const ctx=c.getContext('2d');ctx.drawImage(img,0,0);
     return ctx.getImageData(0,0,c.width,c.height).data
    };
    const [x,y]=await Promise.all(images.map(get));
    if(x.length!==y.length)throw Error('Viewport changed during pose check');
    let count=0;
    for(let i=0;i<x.length;i+=4)if(Math.abs(x[i]-y[i])+Math.abs(x[i+1]-y[i+1])+Math.abs(x[i+2]-y[i+2])>45)count++;
    return count
   },[a,b])
  }
  const mode=async value=>{
   await el('vehicleMode').selectOption(value);await frame();
   assert.equal((await state()).mode,value);assert.equal(await el('vehicleMode').inputValue(),value)
  };
  const layouts=async panel=>{
   for(const [width,height] of screens){
    await page.setViewportSize({width,height});await frame();
    const bad=await page.evaluate(panel=>{
     const issues=[];
     if(document.documentElement.scrollWidth>innerWidth+1)issues.push('page overflow');
     const area=$('world').parentElement.getBoundingClientRect();
     const buttons=[...document.querySelectorAll('#tab5 .viewControls button,#vehicleMode')].filter(e=>e.getClientRects().length);
     if(!panel&&!buttons.includes($('vehicleMode')))issues.push('missing model switch');
     for(const [i,e] of buttons.entries()){
      const r=e.getBoundingClientRect(),id=e.id||e.textContent;
      if(!r.width||r.left<area.left-1||r.right>area.right+1||r.top<area.top-1||r.bottom>area.bottom+1)issues.push(id+' outside viewport');
      for(const b of buttons.slice(0,i)){
       const s=b.getBoundingClientRect();
       if(Math.min(r.right,s.right)-Math.max(r.left,s.left)>1&&Math.min(r.bottom,s.bottom)-Math.max(r.top,s.top)>1)
        issues.push(id+' overlaps '+(b.id||b.textContent))
      }
     }
     for(const id of panel?['vehicleOriginal','cadExit','cadSelect']:['vehicleMode','cadOpen','gridToggle','focusView']){
      const e=$(id),r=e.getBoundingClientRect();
      if(!r.width||r.left<-.5||r.right>innerWidth+.5||e.scrollWidth>e.clientWidth+2)issues.push(id+' clipped')
     }
     return issues
    },panel);
    assert.deepEqual(bad,[],(panel?'CAD':'Studio')+' '+width+' × '+height+': '+bad.join(', '))
   }
   await page.setViewportSize({width:1440,height:900});await frame()
  };
  await frame();assert.deepEqual(errors,[]);assert(await idle());
  const start=await saved(),home=await joints(),first=await state();
  const reference=await run(()=>jobSequence(readCfg(),1).start);
  assert.deepEqual(home,[-67.7,-188.4,-120.8,74.9]);
  assert.deepEqual([first.grip,first.turn],[74.9,reference[4]]);
  assert.deepEqual(reference.slice(0,3),[0,0,0]);
  assert.deepEqual(await run(()=>Array.from('XYZ',c=>+$('arm'+c).textContent)),[135.6,-111.5,163.5]);
  assert.equal(first.mode,'real');assert.equal(first.original,false);
  assert.equal(await el('vehicleMode').inputValue(),'real');
  assert.equal(first.parts,149);assert(Number.isSafeInteger(first.faces)&&first.faces>10000);
  assert(await el('viewWarning').isHidden());
  const mesh=await run(()=>{
   const doc=JSON.parse($('assemblyMesh').textContent),groups=new Set();
   let total=0,live=0;
   for(const [name,shade,n,encoded] of doc.batches){
    const {buffer}=Uint8Array.from(atob(encoded),c=>c.charCodeAt(0));
    const triangles=new Uint16Array(buffer,6*n);
    if(!/^[a-f\d]{6}$/i.test(shade)||n<3||!triangles.length||triangles.length%3||triangles.some(i=>i>=n))
     throw Error('Invalid embedded mesh in '+name);
    groups.add(name);total+=triangles.length/3;
    if(name!=='overlap')live+=triangles.length/3
   }
   return {total,live,raw:doc.raw,faces:doc.faces,groups:[...groups].sort()}
  });
  assert.equal(mesh.total,mesh.faces);assert.equal(mesh.live,first.faces);
  assert(mesh.raw>mesh.total&&mesh.total>mesh.live);
  // Loose floor and tray workpieces are intentionally excluded, even in original assembly mode.
  assert.deepEqual(mesh.groups,['beam','chassis','jawL','jawR','overlap','slide','tower','turn']);
  console.log('PASS offline vehicle default, '+first.parts+' part instances, '+first.faces+' faces');

  let previous=await capture();
  const input=home.slice();
  for(const [i,value] of [180,-200,180,0].entries()){
   input[i]=value;
   await el('joint'+i).fill(String(value));await el('joint'+i).blur();
   const picture=await capture(),s=await state();
   assert.deepEqual(await joints(),input);
   assert.deepEqual([s.r,s.z,s.a,s.grip,s.turn],[236+76*input[0]/360,184.41+40*input[1]/360,input[2]/4,i===3?input[3]:74.9,reference[4]]);
   assert(await difference(previous,picture)>25,'no visible movement for joint '+i);
   previous=picture
  }
  console.log('PASS M1, M2, M3 and gripper each changed the rendered vehicle and match existing arm coordinates');
  const moved=await state();
  await mode('simple');assert.deepEqual(await joints(),input);
  const simple=await capture();
  assert(await difference(previous,simple)>1000,'assembly and reference vehicle look identical');
  await mode('real');assert.deepEqual(await state(),moved);assert.deepEqual(await joints(),input);
  assert(await difference(previous,await capture())<100,'real model changed when switching back');
  console.log('PASS reversible model selection at a nonzero posture');

  await click('cadOpen');await click('vehicleOriginal');await frame();
  assert.equal((await state()).original,true);assert.deepEqual(await joints(),input);
  assert.equal((await state()).faces,mesh.total);
  await click('vehicleOriginal');await frame();
  assert.deepEqual(await state(),moved);
  await click('vehicleOriginal');await click('cadExit');await frame();
  assert(await el('cadPanel').isHidden());assert.deepEqual(await state(),moved);
  await mode('simple');await click('cadOpen');await click('vehicleOriginal');
  assert.equal((await state()).original,true);
  await click('cadExit');await frame();
  assert.equal((await state()).mode,'simple');assert.equal((await state()).original,false);
  assert.deepEqual(await joints(),input);await mode('real');await click('resetPose');
  await frame();assert.deepEqual(await joints(),home);
  await click('nextStep');await click('prevStep');await frame();
  assert.deepEqual(await joints(),home);
  await click('resetPose');await frame();
  assert.deepEqual(await joints(),home);assert.deepEqual(await state(),first);
  await click('ikOpen');await click('ikCancel');await frame();
  assert.deepEqual(await joints(),home);
  await page.reload();await frame();
  assert.deepEqual(await joints(),home);assert.deepEqual(await state(),first);
  console.log('PASS power pose, XYZ, plan baseline, reset, IK and reload');
  console.log('PASS original assembly preview, repeated toggles and CAD exit restore the prior model and posture');
  await layouts(false);await click('cadOpen');await layouts(true);await click('cadExit');
  assert.deepEqual(await saved(),start);assert(await idle());assert.deepEqual(errors,[]);
  console.log('PASS ten viewport sizes in both panels, unchanged stored settings, no network or hardware traffic')
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
