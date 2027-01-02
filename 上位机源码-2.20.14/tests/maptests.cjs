const {chromium}=require('playwright-core'),assert=require('node:assert/strict'),path=require('node:path'),fs=require('node:fs');
const url=require('node:url').pathToFileURL(path.resolve(process.argv[2]||path.join(__dirname,'../ArmDesk.html'))).href;
const folder=process.env.ARM_SHOTS||'inspect';
fs.mkdirSync(folder,{recursive:true});
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true,args:['--disable-blink-features=Serial','--disable-background-networking','--enable-unsafe-swiftshader']});
 const p=await browser.newPage({offline:true,viewport:{width:1450,height:930}}),errs=[];
 p.on('pageerror',e=>{errs.push(String(e));console.error(e.stack?.slice(0,460))});
 p.on('request',r=>{if(/^https?:/.test(r.url()))errs.push(r.url())});
 p.setDefaultTimeout(5500);
 const $=id=>p.locator('#'+id),click=id=>$(id).click(),wait=(f,t=8000)=>p.waitForFunction(f,null,{timeout:t}),shot=async name=>{await p.waitForTimeout(240);await p.screenshot({path:path.join(folder,name+'.png')})};
 const tx=()=>p.evaluate(()=>rows.filter(r=>r.type==='TX'&&/^(DRIVE|JOG|SERVO|RUN|HOME|STOP|SET),?/.test(r.msg)).map(r=>r.msg));
 const idle=()=>wait(()=>!pending&&!working&&!ownStop&&!ArmStudio.flowBusy()&&!RouteDesk.active()&&!status[1]&&canSelectMotion());
 const input=async(k,v)=>{await $(k).fill(String(v));await $(k).blur()};
 const info=async()=>p.evaluate(()=>({state:$('state').textContent,tip:$('mvHint').textContent,tag:$('mvState').textContent,vel:$('mvSpeed').textContent,xy:[$('mvX').textContent,$('mvY').textContent],goal:[$('mvXto').value,$('mvYto').value],busy:RouteDesk.active(),pending:pending?.op,notice:$('notice').textContent,focus:document.hasFocus(),demo:fake,lock:locked,base:$('teachNote').textContent}));
 async function connect(){await click('demo');await wait(()=>ready&&current&&locked&&status.length&&status[16])}
 async function unlock(){await wait(()=>!pending&&!ownStop&&!working&&canSelectMotion());assert(await $('arm').isHidden())}
 try{
  await p.goto(url);await p.waitForTimeout(250);assert.deepEqual(errs,[]);
  assert(await p.evaluate(()=>!('serial' in navigator)&&!port&&!opening&&!ready&&!fake&&locked&&tx===0));
    await click('nav6');const route=await p.evaluate(()=>RouteDesk.wsRead());
  await click('fpRealtime');assert(await $('rdBg').isHidden());assert(await $('mvExport').isVisible());
  for(const k of ['mvGo','mvOnce','mvD1','mvD2','mvD3','mvD4'])assert(await $(k).isDisabled());
  const mapClick=async (x,y)=>{
    const {x:l,y:t,width:w,height:h}=await $('rdMap').boundingBox();
    const k=Math.min((w-54)/route.width,(h-45)/route.height);
    await p.mouse.click(l+(w+route.width*k)/2-7-k*x,t+(h-route.height*k)/2+5+k*y)
  };
  await shot('map-offline');
  await mapClick(300,1240);assert.deepEqual((await info()).goal,['300','1240']);
  assert.deepEqual(await tx(),[]);assert.deepEqual(await p.evaluate(()=>RouteDesk.wsRead()),route);
  await click('fpAuto');assert(await $('mvGo').isHidden());await click('fpDock');await click('fpRealtime');
  assert.deepEqual((await info()).goal,['300','1240']);
  await connect();await wait(()=>$('mvX').textContent==='300');
  assert.deepEqual((await info()).goal,['','']);assert(await $('mvD1').isEnabled());assert(await p.evaluate(()=>locked));
  await click('mvAdjust');await input('mvRefX',650);await input('mvRefY',850);await click('mvApply');
  assert.deepEqual((await info()).xy,['650','850']);assert.deepEqual(await tx(),[]);
  console.log('PASS offline map selection, locked reference, preserving editor');
  await input('mvFactor',1);
  await unlock();await wait(()=>!$('mvD1').disabled);
  await mapClick(1200,1240);await shot('map-real');assert.deepEqual((await info()).goal,['1200','1240']);
  assert.deepEqual(await tx(),[]);
  await p.evaluate(()=>$('mvGo').click());assert(await $('modal').isHidden());
  await click('mvGo');assert.match(await $('modalBody').innerText(),/无自动避障/);await click('cancel');
  assert.deepEqual(await tx(),[]);
  await input('mvXto',-1);assert(await $('mvGo').isDisabled());await input('mvXto',2500);assert(await $('mvOnce').isDisabled());
  await input('mvXto',651);await input('mvYto',850);assert(await $('mvGo').isDisabled());
  await input('mvXto',660);await input('mvYto',856);
  await click('mvGo');await p.evaluate(()=>{$('mvXto').value='688';$('mvXto').dispatchEvent(new Event('input'))});await click('ok');assert.deepEqual(await tx(),[]);
  await input('mvXto',660);await click('mvOnce');await click('ok');await idle();
  assert.deepEqual((await info()).xy,['650','856']);assert.deepEqual(await tx(),['DRIVE,1,20,300']);
  await click('mvGo');await click('ok');await idle();
  assert.deepEqual((await info()).xy,['660','856']);
  console.log('PASS trusted confirm, canceled and changed goals, out-of-bounds guards and one-step approach');
  for(const [angle,delta] of [['0',[0,5]],['90',[-5,0]],['180',[0,-5]],['-90',[5,0]]]){
    await $('mvAngle').selectOption(angle);await $('mvStep').selectOption('5');
    assert.equal(await $('mvHeading').inputValue(),angle);
    const pos=(await info()).xy.map(Number);
    await click('mvD1');await click('ok');await idle();
    assert.deepEqual((await info()).xy.map(Number),pos.map((n,i)=>n+delta[i]));
    await click('mvD2');await click('ok');await idle();assert.deepEqual((await info()).xy.map(Number),pos);
    console.log('PASS odometry aligned to',angle);
  }
  await $('mvAngle').selectOption('0');await $('mvOrder').selectOption('x');
  await $('mvRate').selectOption('40');await input('mvXto',735);await input('mvYto',900);
  const n=(await tx()).length;
  await click('mvGo');await click('ok');await wait(()=>RouteDesk.active());await idle();
  const segment=(await tx()).slice(n);console.log(segment,await info());
  assert.deepEqual(segment,['DRIVE,4,40,750','DRIVE,4,40,750','DRIVE,4,40,370','DRIVE,1,40,750','DRIVE,1,40,350']);
  assert.deepEqual((await info()).xy,['735','900']);assert(await $('mvGo').isDisabled());
  let dl=p.waitForEvent('download');await click('mvExport');
  const file=await dl,body=fs.readFileSync(await file.path(),'utf8');
  assert(body.includes('地图X_mm')&&body.includes(',735,900,')&&body.includes(',650,850,'));
  await click('mvClearTrace');assert.deepEqual((await info()).xy,['735','900']);assert.match(await $('mvTotal').innerText(),/0 mm/);
  console.log('PASS X-first, five feedback-controlled steps, confirmed target, CSV history and trace clear');
  let count=(await tx()).length;
  await input('mvXto',1200);await click('mvGo');await click('ok');await wait(()=>RouteDesk.active()&&pending?.started);
  await p.keyboard.press('Escape');await wait(()=>locked&&!ownStop&&!RouteDesk.active());await p.waitForTimeout(750);
  assert.equal((await tx()).slice(count).filter(v=>v.startsWith('DRIVE,')).length,1);assert((await tx()).includes('STOP'));
  await unlock();count=(await tx()).length;await click('mvGo');await click('ok');await wait(()=>RouteDesk.active());await click('fpManual');
  await wait(()=>locked&&!ownStop&&!RouteDesk.active());await p.waitForTimeout(500);
  assert.equal((await tx()).slice(count).filter(v=>v.startsWith('DRIVE,')).length,1);assert(await $('rdBg').isVisible());
  assert.deepEqual(await p.evaluate(()=>RouteDesk.wsRead().points),route.points);
  console.log('PASS Esc & switching pages halt the run without additional movements');
  await click('fpRealtime');await unlock();await click('mvGo');await click('ok');await wait(()=>RouteDesk.active());
  await p.evaluate(()=>{demoS[16]=0;mock(0,'T,'+demoS.join(','))});
  await wait(()=>locked&&!ownStop&&!RouteDesk.active());assert(await $('mvGo').isDisabled());
  await p.evaluate(()=>{demoS[16]=1;demoS[19]+=650;mock(0,'T,'+demoS.join(','))});
  assert(await $('mvD1').isDisabled());assert.match(await $('mvState').innerText(),/校准/);
  await click('demo');await wait(()=>!ready&&!fake);
  assert.deepEqual((await info()).xy,['—','—']);assert.deepEqual((await info()).goal,['','']);
  console.log('PASS loss of odometry, large jumps, and cleanup on disconnect');
  assert.deepEqual(errs,[]);
 }catch(e){console.log('ERROR',String(e));console.log(await info().catch(()=>null),await tx().catch(()=>null));await shot('failure-'+path.basename(process.argv[1]));throw e}
 finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})