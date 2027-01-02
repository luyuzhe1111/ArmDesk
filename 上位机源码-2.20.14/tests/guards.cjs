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
    await click('nav6');await click('fpRealtime');await connect();await input('mvFactor',1);await unlock();
  await $('mvStep').selectOption('5');
  const dirs={'0':[0,5],'90':[-5,0],'180':[0,-5],'-90':[5,0]};
  for(const a of Object.keys(dirs)){
    await $('mvAngle').selectOption(a);
    for(const b of Object.keys(dirs)){
      const pos=(await info()).xy.map(Number);await $('mvHeading').selectOption(b);
      await click('mvD1');await click('ok');await wait(()=>!pending&&!RouteDesk.active()&&!ownStop);
      assert.deepEqual((await info()).xy.map(Number),pos.map((v,i)=>v+dirs[b][i]));
      assert.equal((await info()).lock,false)
    }
    console.log('PASS calibrated odometry direction',a,'with four independent headings')
  }
  assert.equal((await tx()).length,16);
  await $('mvAngle').selectOption('0');await $('mvHeading').selectOption('90');
  await input('mvXto',305);await input('mvYto',343);
  await click('mvGo');await click('ok');await idle();
  assert.deepEqual((await info()).xy,['305','343']);
  assert.deepEqual((await tx()).slice(-2),['DRIVE,3,20,350','DRIVE,2,20,250']);
  console.log('PASS two-axis destination, rotated chassis');
  async function runFailure(name,change){
    if((await info()).lock)await unlock();
    await wait(()=>!$('mvGo').disabled);
    const start=(await tx()).length;
    await click('mvGo');await click('ok');await wait(()=>RouteDesk.active()&&pending?.started);
    await p.evaluate(change);await wait(()=>locked&&!ownStop&&!RouteDesk.active());
    await p.waitForTimeout(380);
    const extra=(await tx()).slice(start);
    assert.equal(extra.filter(s=>s.startsWith('DRIVE,')).length,1);
    assert(extra.includes('STOP'));console.log('PASS fail-stop',name)
  }
  await input('mvXto',485);await input('mvYto',784);
  await runFailure('duplicate START',()=>mock(pending.k,'START,DRIVE'));
  await runFailure('mismatched DONE',()=>mock(pending.k,'DONE,S'));
  await runFailure('hardware fault',()=>{const d=demoS.slice();d[5]=2;mock(0,'T,'+d.join(','))});
  await runFailure('bad frame',()=>receive('$999,1,T,29*AA00'));
  await runFailure('focus lost',()=>window.dispatchEvent(new Event('blur')));
  await runFailure('no more odometry',()=>clearInterval(simTimer));
  await click('demo');await wait(()=>!ready&&!fake);
  assert(await p.evaluate(()=>!port&&!writer&&!pending&&!working&&locked));
  console.log('PASS all closed-loop guards and shutdown');
  assert.deepEqual(errs,[]);
 }catch(e){console.log('ERROR',String(e));console.log(await info().catch(()=>null),await tx().catch(()=>null));await shot('failure-'+path.basename(process.argv[1]));throw e}
 finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})