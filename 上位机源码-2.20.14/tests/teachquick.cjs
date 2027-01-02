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
  
  await connect();await click('nav5');await click('liveAll');await wait(()=>!pending&&!LinkDesk.scanning());await unlock();
  await click('teachRecord');await idle();await shot('recording');
  for(let j=1;j<=4;j++){
    await click('baseD'+j);await click('ok');
    await p.waitForFunction(n=>!pending&&!ArmStudio.flowBusy()&&$('teachCount').textContent.includes(n+' 点'),j,{timeout:4000});
    console.log(await info());assert(await $('auxSkip').isHidden());
  }
  await click('teachReview');await shot('recorded');
  await click('teachSave');await $('teachName').fill('底盘细调与里程');await click('teachConfirm');
  const lib=await p.evaluate(()=>JSON.parse(localStorage['ArmDesk.waypoints.PC12.v3.demo'])[0]);
  assert.deepEqual(lib.points.map(s=>s.drive),[1,2,3,4].map(i=>[i,15,200]));
  assert.deepEqual(lib.points.map(s=>s.xy),[[3,0],[0,0],[0,3],[0,0]]);
  assert(lib.points.every(s=>s.singleJog));
  assert.equal(lib.steps.length,4);
  const expected=[1,2,3,4].map(i=>'DRIVE,'+i+',15,200');assert.deepEqual(await tx(),expected);
  await p.reload();await connect();await click('nav5');await click('liveAll');await wait(()=>!pending&&!LinkDesk.scanning());await unlock();
  await click('teachRun');await click('ok');await idle();assert.deepEqual(await tx(),expected);
  assert.match(await $('teachNote').innerText(),/已完成/);
  console.log('PASS 4 verified automatic chassis points and exact replay after restart');

  assert.deepEqual(errs,[]);
 }catch(e){console.log('ERROR',String(e));console.log(await info().catch(()=>null),await tx().catch(()=>null));await shot('failure-'+path.basename(process.argv[1]));throw e}
 finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})