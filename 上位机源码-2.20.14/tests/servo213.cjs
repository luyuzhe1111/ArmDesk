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
            if(fault==='boardFail'&&op==='JOG'){
              d[0]=0;d[2]=14;d[5]=4;d[6]=j+1;return tx('ERR,FAILED,4,'+(j+1)+',0',25)
            }
            if(fault==='unstable'&&j===2&&op==='POS'&&sent.filter(x=>x==='POS,3').length===2)dev[0]=-.1;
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
            if(fault==='pwmFail'&&args[0]==='9')return tx('ERR,FAILED,2,1,3',32);
            if(fault==='driftAfterTray'&&args[0]==='4')dev[0]=1.4;
            d[+args[0]===1?21:+args[0]===4?22:23]=+args[0]===9?Math.round(500+args[1]/1.35):Math.floor(args[1]*5/12);
            tx('DONE,S',fault==='delayed'?500:80)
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


  const read=async()=>{await click('liveAll');await wait(()=>!pending&&!LinkDesk.scanning())};
  const openHome=async()=>{
    await click('armReturn');await wait(()=>$('modal').open||!ArmStudio.flowBusy());
    assert(await $('modal').isVisible(),await $('jointActionText').innerText());
    assert.equal(await $('homeGrip').inputValue(),'release');
    assert.match(await $('modalBody').innerText(),/转盘 0° → 雷达 180° → 夹爪 75°/);
    assert.deepEqual(await moves(),[]);
  };
  const calls=['SERVO,4,0,500','SERVO,9,1800,500','SERVO,1,750,500'];
  const runHome=async()=>{await click('ok');await idle()};
  const servos=async()=>(await moves()).filter(s=>s.startsWith('SERVO,'));
  const checkZeroGate=async()=>{
    const wire=await p.evaluate(()=>sent);
    for(const cmd of calls){
      const ix=wire.indexOf(cmd);
      if(ix!==-1)assert.deepEqual(wire.slice(ix-3,ix),['POS,1','POS,2','POS,3'])
    }
  };
  await setup([0,0,0]);await clear('');await openHome();
  await snapshot('home-213');await click('cancel');await idle();
  assert.deepEqual(await moves(),[]);assert(await p.evaluate(()=>locked&&!sent.includes('ARM')));
  await openHome();await runHome();assert.deepEqual(await moves(),calls);
  await checkZeroGate();console.log('PASS zero axes, three servos sent once after confirmation',await moves());
  assert.match(await $('jointActionText').innerText(),/归位完成.*转盘 0°、雷达 180°、夹爪 75°/);
  assert.equal(await $('auxTray').inputValue(),'0');assert.equal(await $('auxPwm').inputValue(),'180');
  assert.match(await $('auxTrayLast').innerText(),/目标 0°/);assert.match(await $('auxPwmLast').innerText(),/目标 180°/);
  await p.evaluate(()=>{dev=[-182.8,50,-761.7]});await clear('');await openHome();await runHome();
  let wire=await moves();assert.deepEqual(wire.slice(-3),calls);
  assert(wire.slice(0,-3).every(s=>s.startsWith('JOG,')));
  assert(await p.evaluate(()=>dev.every(a=>Math.abs(a)<=.5)));await checkZeroGate();
  console.log('PASS from last point of one, axes verified before all 3 servo targets',wire);
  await clear('');await openHome();await $('homeGrip').selectOption('hold');await runHome();
  assert.deepEqual(await moves(),calls.slice(0,2));await checkZeroGate();console.log('PASS hold gripper');
  await clear('');await openHome();await $('homeGrip').selectOption('axes');await runHome();
  assert.deepEqual(await moves(),[]);console.log('PASS axes only');
  await clear('');await start();await openHome();await runHome();await pin();await save('归位舵机');
  const [d]=await library();assert.deepEqual(d.points[0].servos,[750,0,1800]);
  assert.deepEqual(d.points[0].repeatServos.slice().sort(),[0,1,2]);console.log('PASS recorded all three servo targets and repeat flags');
  await clear('');await click('teachPoints');await $('peBody').waitFor();await $('pe-0-4').fill('20');await click('peCopy');await click('peClose');
  const [copy,initial]=await library();assert.equal(copy.points[0].servos[1],200);
  assert.equal(initial.points[0].servos[1],0);assert.deepEqual(await moves(),[]);console.log('PASS live point editing without movement');
  await clear('servoError');await openHome();await runHome();assert.deepEqual(await moves(),calls.slice(0,1));
  assert(await p.evaluate(()=>locked));console.log('PASS immediate servo failure prevents next command');
  for(const fault of ['badReply','timeout','driftAfterTray','pwmFail']){
    await p.reload();await setup([0,0,0]);await clear(fault);await openHome();await runHome();
    assert.deepEqual(await moves(),calls.slice(0,fault==='pwmFail'?2:1));
    assert(await p.evaluate(()=>locked));console.log('PASS no gripper release after',fault)
  }
  await p.reload();await setup([0,0,0]);await clear('delayed');await openHome();await click('ok');
  await wait(()=>pending?.op==='SERVO'&&pending.started);await p.keyboard.press('Escape');await idle();await p.waitForTimeout(650);
  assert.deepEqual(await moves(),calls.slice(0,1));assert(await p.evaluate(()=>locked));
  console.log('PASS Escape cancels remaining servo sequence');
  assert.deepEqual(errs,[]);
 }catch(e){console.error(e);console.log(await p.evaluate(()=>({sent:sent.slice(-24),note:$('teachNote').innerText,info:$('jointActionText')?.innerText,notice:$('notice')?.innerText,modal:$('modalBody')?.innerText,pending:pending?.op,locked,status})));await p.screenshot({path:path.join(process.env.ARM_SHOTS,'servo-fail.png')});throw e}
 finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
