const {chromium}=require('playwright-core'),assert=require('node:assert/strict'),path=require('path'),{pathToFileURL}=require('url');
(async()=>{
 const b=await chromium.launch({channel:'chrome',headless:true,args:['--disable-background-networking','--disable-blink-features=Serial','--enable-unsafe-swiftshader']});
 const p=await b.newPage({offline:true,viewport:{width:1320,height:860}}),errs=[];
 p.on('pageerror',e=>errs.push(String(e)));p.setDefaultTimeout(4500);
 const $=id=>p.locator('#'+id),click=id=>$(id).click(),wait=f=>p.waitForFunction(f,null,{timeout:24000});
 await p.addInitScript(()=>{
    let sink,timer,d=[0,0,0,0,0,0,0,3,0,80,80,2,54,11,0,0,0,0,0,0,0,0,0,0,0,0,0,0,11];
    window.dev=[50.4,116.1,-67.8];window.sent=[];window.fault='';
    Object.defineProperty(navigator,'serial',{value:{requestPort:async()=>({name:'Offline v1 mock',open:async()=>{},close:async()=>clearInterval(timer),
     readable:new ReadableStream({start(c){sink=c}}),writable:new WritableStream({write(data){
        const s=new TextDecoder().decode(data),body=s.slice(1,-6);assertPacket(s,body);
        function assertPacket(wire,payload){if(pack('@',payload)!==wire)throw Error('bad crc')}
        const [key,seq,op,...args]=body.split(',');if(op==='HB')return;
        sent.push([op,...args].join(','));
        const tx=(msg,delay=8,i=seq)=>{const bytes=new TextEncoder().encode(pack('$',[key,i,msg].join(',')));setTimeout(()=>{try{sink.enqueue(bytes.slice(0,5));sink.enqueue(bytes.slice(5))}catch{}},delay)};
        if(op==='HELLO'){tx('HELLO,1,115200');timer=setInterval(()=>tx('T,'+d.join(','),1,0),100)}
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
            const report=delay=>tx('POS,'+args[0]+','+((window.truncate?Math.trunc(dev[j]*10):Math.round(dev[j]*10))+extra),delay);
            report(12);
            if(op==='JOG'){
              if(fault!=='stall')dev[j]+=+args[1]*360/3200;
              if(fault==='reverse')dev[j]-=2*(+args[1])*360/3200;
              if(typeof window.inject==='number'&&count===1)dev[j]+=window.inject;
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
 });
 const moves=()=>p.evaluate(()=>sent.filter(x=>/^(DRIVE|HOME|ZERO|JOG|SERVO|RUN),/.test(x)));
 const idle=()=>wait(()=>ready&&!!current&&!pending&&!ownStop&&!working&&!ArmStudio.flowBusy()&&!$('modal').open);
 const unlock=async()=>{await idle();await wait(()=>!$('armReturn').disabled)};
 const clear=async fault=>{await p.evaluate(f=>{window.fault=f;sent.length=0},fault)};
 try{
  await p.goto(pathToFileURL(path.resolve(process.argv[2]||path.join(__dirname,'../ArmDesk.html'))).href);
  const fs=require('node:fs'),k2='ArmDesk.waypoints.PC12.v2.device',k3=k2.replace('v2','v3');
  const setup=async pos=>{
   await p.evaluate(pos=>{dev=pos.slice();window.sent=[]},pos);
   await click('connect');await wait(()=>ready&&current&&status.length);
   await click('nav5');await read();await unlock()
  };
  const snapshot=async name=>p.screenshot({path:path.join(process.env.ARM_SHOTS||process.cwd(),name+'.png')});
  const pin=async()=>{await click('teachPin');await idle();assert.match(await $('teachNote').innerText(),/已记录第/)};
  const save=async name=>{await click('teachSave');await $('teachName').fill(name);await click('teachConfirm');await wait(()=>!$('teachRecord').hidden)};
  const start=async()=>{await click('teachRecord');await idle()};
  const run=async()=>{await click('teachRun');await wait(()=>$('modal').open||!ArmStudio.flowBusy());assert(await $('modal').isVisible(),await $('teachNote').innerText());await click('ok');await idle()};
  const library=async()=>p.evaluate(k=>JSON.parse(localStorage.getItem(k)),k3);


  const startPos=[-116.5,-493.6,-554.8];
  const read=async()=>{await click('liveAll');await wait(()=>!pending&&!LinkDesk.scanning())};
  const noMotion=async()=>assert.deepEqual(await moves(),[]);
  const lock=async()=>{if(!await p.evaluate(()=>locked))await click('liveLock');await wait(()=>locked&&!pending&&!status[0])};
  await setup(startPos);await clear('');
  await click('liftOpen');assert(await $('liftLockNow').isHidden());assert(await $('liftInput').isEnabled());
  await click('liftClose');await read();
  assert.match(await $('liftOpen').innerText(),/-950.*\+230/);
  assert.match(await $('baseStatus').innerText(),/里程离线/);assert(await $('baseD1').isDisabled());
  await snapshot('panelAt493');
  await click('lift900');assert.equal(await $('degreeValue1').inputValue(),'-900');await noMotion();
  await click('liftOpen');await p.locator('[data-floor="-900"]').click();assert.equal(await $('liftInput').inputValue(),'-900');
  assert.match(await $('liftDistance').innerText(),/45\.2 mm/);
  await p.locator('[data-floor="-800"]').click();
  assert.match(await $('liftDistance').innerText(),/34\.0 mm/);
  assert(await $('liftApply').isDisabled());
  await p.locator('[data-floor="-900"]').click();
  await $('liftGap').fill('40');assert.match(await $('liftCalcNote').innerText(),/-853\.6/);
  assert(await $('liftFill').isEnabled());await snapshot('setFloor');
  await $('liftVerified').check();await click('liftApply');await click('ok');
  assert.match(await $('liftOpen').innerText(),/-900/);
  await click('liftOpen');await $('liftGap').fill('45.2');
  assert(await $('liftFill').isDisabled());await $('liftGap').fill('40');
  await click('liftFill');assert.equal(await $('degreeValue1').inputValue(),'-853.6');await noMotion();
  console.log('PASS exact photo -493.6, locked -900/-800 setting and gap calculator, no motion');
  await unlock();await click('relativeBtn');await $('degreeValue1').fill('-400');await click('degreeMove1');await click('ok');await idle();
  assert(Math.abs((await p.evaluate(()=>dev[1]))+893.6)<.15);
  assert.equal((await moves()).length,1);
  console.log('PASS -400 relative from -493.6 reaches -893.6 within one pulse');
  await click('liftOpen');assert(await $('liftLockNow').isVisible());assert(await $('liftInput').isDisabled());
  await click('liftLockNow');await wait(()=>locked&&!pending&&!status[0]);await click('liftClose');await read();
  await click('absoluteBtn');await $('degreeValue1').fill('-900');await click('degreeMove1');await click('ok');await idle();
  const pos=await p.evaluate(()=>dev[1]);console.log('M2 actual (simulated)',pos);
  assert(Math.abs(pos+900)<.16);
  await $('degreeValue1').fill('-900.1');assert.equal(await $('degreeMove1').innerText(),'设下限');
  const noChange=await moves();await click('degreeMove1');assert(await $('liftDialog').isVisible());await click('liftClose');assert.deepEqual(await moves(),noChange);
  await $('degreeValue1').fill('-950.1');assert(await $('degreeMove1').isDisabled());
  assert((await moves()).every(x=>x.startsWith('JOG,2,')&&Math.abs(+x.split(',')[2])<=3840));
  console.log('PASS absolute -900 and protected lower edge, no other axis');
  await p.evaluate(()=>dev[1]=-500);await lock();await read();await unlock();await clear('');
  await click('relativeBtn');await $('degreeValue1').fill('-400');await click('degreeMove1');await click('ok');await idle();
  const end=await p.evaluate(()=>dev[1]);assert(end>=-900&&end<-899.85);assert.equal((await moves()).length,1);
  console.log('PASS -500 minus 400 degrees, rounding inward at -900 without overshooting');
  await p.reload();await setup([-109.4,200.2,-441.3]);
  await lock();await p.evaluate(()=>dev[1]=-200.2);await read();await unlock();await clear('');
  assert.match(await $('liftOpen').innerText(),/-950.*\+230/);
  await $('degreeValue1').fill('-100');
  assert.equal(await $('degreeMove1').innerText(),'移动');assert(await $('degreeMove1').isEnabled());
  await click('degreeMove1');await click('ok');await idle();
  assert(Math.abs(await p.evaluate(()=>dev[1])+300.2)<.1);
  console.log('PASS +200.2 first reading, -200.2 minus 100 no longer blocked at -299.8');
  await lock();await click('liftOpen');await $('liftInput').fill('-500');await $('liftVerified').check();await click('liftApply');await click('ok');await unlock();
  await clear('');await $('degreeValue1').fill('-400');
  assert.equal(await $('degreeMove1').innerText(),'设下限');await click('degreeMove1');await noMotion();
  assert(await $('liftLockNow').isHidden());assert(await $('liftInput').isEnabled());
  await p.locator('[data-floor="-900"]').click();await $('liftVerified').check();await click('liftApply');await click('ok');
  await noMotion();assert.equal(await $('degreeValue1').inputValue(),'-400');
  await unlock();assert.equal(await $('degreeMove1').innerText(),'移动');
  await click('degreeMove1');await click('ok');await idle();assert.equal((await moves()).length,1);
  assert(Math.abs(await p.evaluate(()=>dev[1])+700.2)<.25);
  console.log('PASS lock and confirm floor without motion, separate -400 from -300.2 to about -700.2');
  assert.deepEqual(errs,[]);
 }catch(e){console.error(e);console.log(await p.evaluate(()=>({sent:sent.slice(-18),note:$('teachNote').innerText,info:$('jointActionText')?.innerText,notice:$('notice')?.innerText,modal:$('modalBody')?.innerText,pending:pending?.op,locked,status})));throw e}
 finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})

