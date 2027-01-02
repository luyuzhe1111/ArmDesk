const {chromium}=require('playwright-core'),assert=require('node:assert/strict'),path=require('path'),{pathToFileURL}=require('url');
(async()=>{
 const b=await chromium.launch({channel:'chrome',headless:true,args:['--disable-background-networking','--disable-blink-features=Serial','--enable-unsafe-swiftshader']});
 const p=await b.newPage({offline:true,viewport:{width:1320,height:860}}),errs=[];
 p.on('pageerror',e=>errs.push(String(e)));p.setDefaultTimeout(4500);
 const $=id=>p.locator('#'+id),click=id=>$(id).click(),wait=f=>p.waitForFunction(f,null,{timeout:24000});
 await p.addInitScript((processTrunc)=>{
    let sink,timer,d=[0,0,0,0,0,0,0,3,0,80,80,2,54,11,0,0,0,0,0,0,0,0,0,0,0,0,0,0,11];
    window.tlm=d;window.dev=[50.4,116.1,-67.8];window.sent=[];window.fault='';
    Object.defineProperty(navigator,'serial',{value:{requestPort:async()=>({name:'Offline v1 mock',open:async()=>{},close:async()=>clearInterval(timer),
     readable:new ReadableStream({start(c){sink=c}}),writable:new WritableStream({write(data){
        const s=new TextDecoder().decode(data),body=s.slice(1,-6);assertPacket(s,body);
        function assertPacket(wire,payload){if(pack('@',payload)!==wire)throw Error('bad crc')}
        const [key,seq,op,...args]=body.split(',');if(op==='HB')return;
        sent.push([op,...args].join(','));
        const tx=(msg,delay=8,i=seq)=>{const bytes=new TextEncoder().encode(pack('$',[key,i,msg].join(',')));setTimeout(()=>{try{sink.enqueue(bytes.slice(0,5));sink.enqueue(bytes.slice(5))}catch{}},delay)};
        if(op==='HELLO'){tx('HELLO,1,115200');timer=setInterval(()=>!window.noT&&tx('T,'+d.join(','),1,0),100)}
        else if(op==='GET')tx('CFG,0,'+defaults.join(','));
        else if(['LOCK','STOP','ARM'].includes(op)){d[0]=+(op==='ARM');d[1]=0;tx('OK,'+op)}
        else if(['POS','JOG'].includes(op)){
            const j=+args[0]-1;tx('START,'+op);
            if(fault==='missing'&&j===1&&op==='POS')return tx('DONE,P',30);
            if(fault==='readError')return tx('ERR,FAILED,1,1,3',25);
            if(fault==='drift'&&op==='POS')dev[j]+=1;
            const count=sent.filter(x=>x.startsWith('JOG,')).length;
            let extra=0;
            if(op==='POS'&&count===3&&j===2&&['transient','persistent','severe'].includes(fault)){
              extra=fault==='severe'?25:7;
              if(fault==='transient')window.fault=''
            }
            const report=delay=>tx('POS,'+args[0]+','+((window.truncate?Math.trunc(dev[j]*10):(processTrunc?Math.trunc(dev[j]*10):Math.round(dev[j]*10)))+extra),delay);
            report(12);
            if(op==='JOG'&&window.simErr&&j===1&&args[1]>20){
               if(window.simErr==='faultT'){d[0]=0;d[5]=4;d[6]=2;d[2]=14;tx('T,'+d.join(','),18,0);return}
               tx('ERR,FAILED,4,2,0',30);d[0]=0;return
            }
            if(op==='JOG'){
              if(fault!=='stall')dev[j]+=+args[1]*360/3200;
              if(j===1)window.peak=Math.max(window.peak||0,dev[1]);
              report(23)
            }
            tx('DONE,'+op[0],36)
        }else if(op==='SERVO'){
            tx('START,SERVO');
            if(fault==='badReply')return tx('DONE,J',31);
            if(fault==='timeout')return;
            if(fault==='servoError')return tx('ERR,FAILED,2,1,3',30);
            tx('DONE,S',80)
        }
     }})})}})
 },process.argv[4]==='trunc');
 const moves=()=>p.evaluate(()=>sent.filter(x=>/^(DRIVE|HOME|ZERO|JOG|SERVO|RUN),/.test(x)));
 const idle=()=>wait(()=>ready&&!!current&&!pending&&!ownStop&&!working&&!ArmStudio.flowBusy()&&!$('modal').open);
 const unlock=async()=>{await idle();await wait(()=>!$('armReturn').disabled)};
 const clear=async fault=>{await p.evaluate(f=>{window.fault=f;sent.length=0},fault)};
 try{
  await p.goto(pathToFileURL(process.argv[2]).href);
  const fs=require('node:fs'),k2='ArmDesk.waypoints.PC12.v2.device',k3=k2.replace('v2','v3');
  const setup=async pos=>{
   await p.evaluate(pos=>{dev=pos.slice();window.sent=[]},pos);
   await click('connect');await wait(()=>ready&&current&&status.length);
   await click('nav5');await unlock()
  };
  const snapshot=async name=>p.screenshot({path:path.join(__dirname,name+'.png')});
  const pin=async()=>{await click('teachPin');await idle();assert.match(await $('teachNote').innerText(),/已记录第/)};
  const save=async name=>{await click('teachSave');await $('teachName').fill(name);await click('teachConfirm');await wait(()=>!$('teachRecord').hidden)};
  const start=async()=>{await click('teachRecord');await idle()};
  const run=async()=>{await click('teachRun');await wait(()=>$('modal').open||!ArmStudio.flowBusy());assert(await $('modal').isVisible(),await $('teachNote').innerText());await click('ok');await idle()};
  const library=async()=>p.evaluate(k=>JSON.parse(localStorage.getItem(k)),k3);


  const [old]=JSON.parse(fs.readFileSync(process.argv[3],'utf8'));
  const [task]=JSON.parse(fs.readFileSync(process.argv[4],'utf8'));
  const shot=n=>p.screenshot({path:path.join(process.env.ARM_SHOTS,n+'.png')});
  const load=async file=>{await $('teachFile').setInputFiles(file);await wait(()=>$('modal').open);await click('ok');await idle()};
  await setup([0,0,0]);await clear('');
  await load(process.argv[3]);
  assert(await $('teachRun').isDisabled());assert.match(await $('taskAudit').innerText(),/P07.*249.9.*230.*9 个越界点/);
  await click('auditAction');assert.equal(await p.locator('#teachList li[data-out="1"]').count(),9);
  await shot('limit');
  assert.deepEqual(await moves(),[]);assert(!await p.evaluate(()=>sent.includes('ARM')));
  console.log('PASS old 249.9 degree task cannot arm, lists nine points, P07 first');
  await load(process.argv[4]);assert(await $('teachRun').isEnabled());
  assert.equal(await p.locator('#teachList li[data-out="1"]').count(),0);
  assert.match(await $('teachList').innerText(),/未记录底盘坐标/);
  assert.doesNotMatch(await $('teachList').innerText(),/里程计离线/);
  await click('teachReview');await p.locator('#wireStatus summary').click();
  assert.match(await $('wireTitle').innerText(),/主板在线.*本次未收到/);assert(await $('baseD1').isDisabled());
  await shot('no-odom');
  await p.evaluate(()=>{tlm[16]=1;tlm[19]=123;tlm[20]=-30});await wait(()=>!$('baseD1').disabled);
  assert.match(await $('baseTag').innerText(),/123.*-30/);
  await p.evaluate(()=>tlm[17]=40);await wait(()=>$('baseD1').disabled);
  assert.match(await $('auxRead').innerText(),/底盘运动中/);
  await p.evaluate(()=>{tlm[16]=0;tlm[17]=0});await wait(()=>$('wireTitle').innerText.includes('里程回传中断'));
  assert(await $('baseD1').isDisabled());assert.match(await $('wireOdom').innerText(),/上次有效/);
  await p.evaluate(()=>tlm[16]=1);await wait(()=>!$('baseD1').disabled);
  await p.evaluate(()=>window.noT=true);await wait(()=>$('wireTitle').innerText.includes('主板回传中断'));
  assert(await $('baseD1').isDisabled());
  await p.evaluate(()=>window.noT=false);await wait(()=>!$('baseD1').disabled);
  assert(await p.evaluate(()=>locked&&!sent.includes('ARM')));assert.deepEqual(await moves(),[]);
  console.log('PASS absent telemetry, stationary, moving, drops, stale board, recovery, history; no motion traffic');
  await click('liveAll');await wait(()=>!pending&&!LinkDesk.scanning());
  await click('absoluteBtn');for(const v of [230.1,249.9,600,-950.1]){
    await $('degreeValue1').fill(''+v);assert(await $('degreeMove1').isDisabled());
  }
  await $('degreeValue1').fill('230');assert(await $('degreeMove1').isEnabled());
  await click('liftOpen');assert.equal(await $('liftUpper').inputValue(),'230');
  await $('liftUpper').fill('231');await $('liftVerified').check();assert(await $('liftApply').isDisabled());
  await click('liftClose');
  await p.evaluate(()=>dev[1]=20);await $('teachMode').selectOption('relative');await click('teachRun');await idle();
  assert.match(await $('teachNote').innerText(),/上限|超出/);assert.deepEqual(await moves(),[]);
  console.log('PASS manual guard, limit dialog, shifted playback refused before activation');
  for(const fault of ['faultERR','faultT']){
    await p.reload();await setup([0,0,0]);await clear('');
    assert(await $('teachRun').isEnabled());assert.match(await $('wireTitle').innerText(),/本次未收到/);
    await p.evaluate(t=>window.simErr=t,fault);
    await run();await wait(()=>locked&&!ownStop);
    const msg=await $('teachNote').innerText();
    console.log(fault,msg);assert.match(msg,/点位目标 230°，本段目标/);assert.match(msg,/P06.*M2 未到位.*目标 -34.9|P06.*M2 未到位.*目标 -35/);
    assert(!msg.includes('。。'));assert.equal(await p.locator('#teachList li[data-interrupted="1"]').count(),1);
    assert.equal((await moves()).filter(c=>c.startsWith('JOG,2,')&&Number(c.split(',')[2])>20).length,1);
    assert(!(await moves()).some(c=>c.startsWith('SERVO,4,')));assert(await p.evaluate(()=>sent.includes('STOP')));
    await p.waitForTimeout(220);
    assert.equal(await $('back1').innerText(),'待复核');
    assert(await $('teachRun').isDisabled());
    await shot(fault);
    await p.evaluate(()=>{tlm[5]=0;tlm[6]=0;tlm[2]=0;});
    await wait(()=>!status[5]&&!$('liveAll').disabled);
    assert(await $('teachRun').isDisabled());
    await click('liveAll');await idle();await wait(()=>!LinkDesk.scanning()&&!$('teachRun').disabled);
    assert.notEqual(await $('back1').innerText(),'待复核');
  }
  assert.deepEqual(errs,[]);console.log('PASS fault packet + fault telemetry, no retries, active point, STOP retained');
 }catch(e){console.error(e);console.log(await p.evaluate(()=>({note:$('teachNote').innerText,notice:$('notice').innerText,dev,sent:sent.slice(-14)})));throw e}
 finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})


