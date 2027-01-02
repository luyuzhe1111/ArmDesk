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
        else if(op==='ARM'&&fault==='reject')tx('ERR,HEART')
        else if(op==='ARM'&&fault==='silent')d[0]=1
        else if(op==='ARM'&&fault==='unconfirmed')tx('OK,ARM')
        else if(op==='ARM'&&fault==='stale'){d[0]=1;tx('OK,ARM',10,+seq+80)}
        else if(op==='ARM'&&fault==='version'){d[0]=1;d[24]=3;tx('OK,ARM')}
        else if(op==='ARM'&&fault==='hwFault'){d[0]=1;d[5]=4;tx('OK,ARM')}
        else if(op==='ARM'&&fault==='slow'){d[0]=1;tx('OK,ARM',400)}
        else if(op==='ARM'&&fault==='ackOnly'){clearInterval(timer);tx('OK,ARM')}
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


  const read=async()=>{await click('liveAll');await wait(()=>!pending&&!LinkDesk.scanning())};
  const wire=()=>p.evaluate(()=>sent.filter(x=>!/^(POS,|GET|HELLO)/.test(x)));
  const press=async()=>{await $('degreeValue1').fill('-10');await click('degreeMove1');await wait(()=>$('modal').open)};
  const reset=async()=>{await p.reload();await setup([0,-300,0]);await clear('')};
  await setup([0,-300,0]);
  assert(await $('arm').isHidden()&&await $('liveLock').isHidden());
  assert(await p.evaluate(()=>locked&&status[0]===0&&document.body.innerText.indexOf('解锁运动')===-1));
  assert.deepEqual(await wire(),[]);
  await snapshot('direct-ready');await press();await snapshot('direct-confirm');
  await click('cancel');await idle();assert.deepEqual(await wire(),[]);
  await press();await p.evaluate(()=>$('ok').click());await idle();assert.deepEqual(await wire(),[]);
  await press();await p.evaluate(()=>$('degreeValue1').value='-5');await click('ok');await idle();assert.deepEqual(await wire(),[]);
  await press();await p.evaluate(()=>window.dispatchEvent(new Event('blur')));await idle();assert.deepEqual(await wire(),[]);
  console.log('PASS connect, read, cancel, synthetic confirmation, changed angle and blur leave controller locked');
  await press();await click('ok');await idle();
  assert.deepEqual(await wire(),['ARM','JOG,2,-89,20,200']);
  assert.deepEqual(await p.evaluate(()=>sent.slice(-3)),['ARM','POS,2','JOG,2,-89,20,200']);
  assert(await $('liveLock').isVisible());await snapshot('direct-active');
  await press();await click('ok');await idle();assert.deepEqual(await wire(),['ARM','JOG,2,-89,20,200','JOG,2,-89,20,200']);
  await click('liveLock');await wait(()=>locked&&status[0]===0&&!pending);assert(await $('liveLock').isHidden());
  await press();await click('ok');await idle();assert.deepEqual((await wire()).slice(-3),['LOCK','ARM','JOG,2,-89,20,200']);
  console.log('PASS one confirmation -> ARM, ACK, fresh T, position check then JOG, no double ARM; manual lock retained');
  for(const f of ['reject','silent','stale','unconfirmed','version','hwFault','ackOnly']){
    await reset();await clear(f);await press();await click('ok');await wait(()=>sent.includes('STOP'));
    assert((await wire()).every(v=>v==='ARM'||v==='STOP'));assert.equal((await wire()).filter(v=>v==='ARM').length,1);
    assert(await p.evaluate(()=>locked));
    console.log('PASS no motion on refused or unconfirmed activation',f)
  }
  for(const action of ['blur','esc','edit','nav','disconnect']){
    await reset();await clear('slow');await press();await click('ok');await wait(()=>pending?.op==='ARM');
    if(action==='blur')await p.evaluate(()=>window.dispatchEvent(new Event('blur')));
    if(action==='esc')await p.keyboard.press('Escape');
    if(action==='edit')await p.evaluate(()=>$('degreeValue1').value='10');
    if(action==='nav')await click('nav6');
    if(action==='disconnect')await click('connect');
    await p.waitForTimeout(620);
    assert.deepEqual(await moves(),[]);assert((await wire()).includes('STOP'));assert(await p.evaluate(()=>locked&&!pending&&!ownStop));
    console.log('PASS delayed ACK invalidated by',action)
  }
  await reset();await p.evaluate(()=>{dev=[0,0,0]});await click('armReturn');await $('homeGrip').selectOption('axes');await click('ok');await idle();
  assert.deepEqual(await wire(),[]);assert(await p.evaluate(()=>locked));console.log('PASS home with no move only reads axes');
  await reset();await click('nav0');await p.locator('#tab0 .axis').first().locator('.dir').last().click();
  assert.deepEqual(await wire(),[]);await click('ok');await idle();assert.deepEqual(await wire(),['ARM','JOG,1,44,30,200']);
  await reset();await click('nav1');await p.locator('#tab1 [data-need=move]').first().click();
  assert.deepEqual(await wire(),[]);await click('ok');await idle();assert.deepEqual(await wire(),['ARM','SERVO,1,750,500']);
  console.log('PASS classic stepper and servo use the same action confirmation');
  await reset();await click('nav2');assert(await p.locator('#tab2 [data-need=move]').first().isDisabled());assert.deepEqual(await wire(),[]);
  console.log('PASS offline odometry also blocks classic movement without ARM');
  assert.deepEqual(errs,[]);
 }catch(e){console.error(e);console.log(await p.evaluate(()=>({sent:sent.slice(-18),note:$('teachNote').innerText,info:$('jointActionText')?.innerText,notice:$('notice')?.innerText,modal:$('modalBody')?.innerText,pending:pending?.op,locked,status})));throw e}
 finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})

