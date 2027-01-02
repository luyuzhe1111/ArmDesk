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


  const init=[0,0,0],finish=[-116.5,206.3,-788];
  const moveValue=async(i,v)=>{await $('degreeValue'+i).fill(String(v));await click('degreeMove'+i);await click('ok');await idle()};
  const read=async()=>{await click('liveAll');await wait(()=>!pending&&!LinkDesk.scanning())};
  const lock=async()=>{if(!await p.evaluate(()=>locked))await click('liveLock');await wait(()=>locked&&!pending&&!status[0])};
  const zeroTx=async()=>assert.deepEqual(await moves(),[]);
  await click('ikOpen');await click('ikPick');
  console.log('Pick',await p.evaluate(()=>[$('tab5').dataset.ik,$('ikZ').value,$('ikReason').textContent]));
  await $('ikZ').fill('74');assert(await $('ikApply').isDisabled());assert.match(await $('ikReason').innerText(),/M2/);
  await $('ikZ').fill('79');assert(await $('ikApply').isEnabled());assert.equal(await p.evaluate(()=>$('tab5').dataset.ik),'near');
  await $('ikZ').fill('211');assert(await $('ikApply').isDisabled());assert.match(await $('ikReason').innerText(),/M2/);
  await $('ikZ').fill('209');assert(await $('ikApply').isEnabled());console.log('Boundary',await p.evaluate(()=>[$('tab5').dataset.ik,$('ikReason').textContent]));await click('ikCancel');
  assert.deepEqual(await p.evaluate(()=>[$('joint1').min,$('joint1').max,$('slide1').min,$('slide1').max]),['-950','230','-950','230']);
  await $('joint1').fill('-950');await $('joint1').blur();assert.equal(await $('armZ').innerText(),'78.9');
  await $('joint1').fill('230');await $('joint1').blur();assert.equal(await $('armZ').innerText(),'210.0');
  console.log('PASS M2 local range, IK boundaries and nominal endpoint heights 78.9 to 210');
  await $('joint1').fill('-900');await $('joint1').blur();
  assert.equal(await $('armZ').innerText(),'84.4');
  await snapshot('lift900');
  await click('resetPose');
  const power=()=>p.evaluate(()=>[0,1,2,3].map(i=>+$('joint'+i).value));
  for(let i=0;i<2;i++){
    await p.evaluate(()=>{$('scrub').value=11;$('scrub').dispatchEvent(new Event('input'));$('play').click();$('play').click()});
    assert.deepEqual(await power(),[-67.7,-188.4,-120.8,74.9]);
  }
  console.log('PASS local -900 and 2 playbacks from the power-on pose with the same XYZ');
  await setup(init);await clear('');
  await click('absoluteBtn');
  assert.match(await $('liftOpen').innerText(),/-950.*\+230/);
  await lock();await click('liftOpen');await $('liftInput').fill('-500');await $('liftVerified').check();await click('liftApply');await click('ok');await unlock();
  await $('degreeValue1').fill('-900');
  assert.equal(await $('degreeMove1').innerText(),'设下限');assert.match(await $('degreeTip1').innerText(),/下限/);
  await click('degreeMove1');assert(await $('liftDialog').isVisible());await click('liftClose');await zeroTx();
  await click('liftOpen');assert(await $('liftInput').isEnabled());await click('liftClose');await lock();
  await click('liftOpen');await $('liftInput').fill('-951');await $('liftVerified').check();assert(await $('liftApply').isDisabled());
  await $('liftInput').fill('-900');assert(await $('liftApply').isDisabled());await $('liftVerified').check();await snapshot('confirmLift');
  await click('liftApply');await click('cancel');assert.match(await $('liftOpen').innerText(),/-500/);
  await click('liftOpen');await $('liftInput').fill('-900');await $('liftVerified').check();await click('liftApply');await click('ok');
  assert.match(await $('liftOpen').innerText(),/-900/);await zeroTx();await unlock();
  await $('degreeValue1').fill('-900.1');assert.equal(await $('degreeMove1').innerText(),'设下限');
  const noChange=await moves();await click('degreeMove1');assert(await $('liftDialog').isVisible());await click('liftClose');assert.deepEqual(await moves(),noChange);
  await $('degreeValue1').fill('-950.1');assert(await $('degreeMove1').isDisabled());
  await $('degreeValue1').fill('-900');await click('degreeMove1');await click('cancel');await zeroTx();
  await moveValue(1,-900);
  const jogs=await moves();
  assert.deepEqual(jogs,['JOG,2,-3200,20,200','JOG,2,-3200,20,200','JOG,2,-1600,20,200']);
  assert.equal(await p.evaluate(()=>dev[1]),-900);
  await click('relativeBtn');await $('degreeValue1').fill('-1');assert.equal(await $('degreeMove1').innerText(),'设下限');
  await $('degreeValue1').fill('-51');assert(await $('degreeMove1').isDisabled());
  await click('absoluteBtn');await moveValue(1,0);assert.equal(await p.evaluate(()=>dev[1]),0);
  console.log('PASS device-mode narrowed to -500, verified session floor -900, cancel, three checked moves to -900, blocked lower, return to zero');
  await clear('');await start();await p.evaluate(pos=>dev=pos,finish);await pin();await save('三轴重跑回位');
  const saved=await library();
  assert.equal(await $('teachMode').inputValue(),'origin');
  await click('teachRun');await wait(()=>$('modal').open);assert.match(await $('modalBody').innerText(),/回到录制起点/);await snapshot('back');await click('cancel');await zeroTx();
  const expected=[221.70777778,163.47666667,-30.2];
  await p.evaluate(()=>{const v=ArmStudio.cadView();const orig=v.set;window.seenPose=[];v.set=x=>{seenPose.push([x.r,x.z,x.a]);orig(x)}});
  for(const speed of [30,40]){
    await clear('');await $('teachSpeed').selectOption(String(speed));
    await p.evaluate(()=>seenPose.length=0);await run();
    const sent=await moves(),now=await p.evaluate(()=>dev),msg=await $('teachNote').innerText();
    console.log('ROUND',speed,sent,now,msg);
    assert.match(msg,/已完成 1 点/);
    assert.equal(sent.length,8);assert(sent.slice(0,4).every(m=>m.endsWith(',20,200')));
    assert(sent.slice(4).every(m=>m.endsWith(','+speed+',200')));
    assert(sent.every(m=>m.startsWith('JOG,')&&Math.abs(+m.split(',')[2])<=3840));
    assert(now.every((x,i)=>Math.abs(x-finish[i])<.2));assert.deepEqual(await library(),saved);
    assert(await p.evaluate(target=>seenPose.some(a=>a.every((v,i)=>Math.abs(v-target[i])<.01)),expected));
  }
  await snapshot('complete');
  console.log('PASS two repeat runs from P26 angles, confirmed return to same visual origin, no extra turns, 30/40 RPM, unchanged task data');
  await clear('');await p.evaluate(()=>dev[1]=10);
  await click('teachRun');await idle();await zeroTx();assert.match(await $('teachNote').innerText(),/均不符/);
  await p.evaluate(x=>dev=x,finish);await click('teachRun');await wait(()=>$('modal').open);
  await p.evaluate(()=>dev[2]+=2);await click('ok');await idle();await zeroTx();assert.match(await $('teachNote').innerText(),/确认后/);
  await p.evaluate(x=>dev=x,finish);await clear('stall');await run();assert.equal((await moves()).length,1);assert(await p.evaluate(()=>locked));
  console.log('PASS unrelated position, drift after confirmation, stalled return locks and cancels');
  await p.reload();await setup(init);assert.match(await $('liftOpen').innerText(),/-950.*\+230/);
  assert.equal(await $('teachMode').inputValue(),'origin');await zeroTx();assert.deepEqual(await library(),saved);
  console.log('PASS session limit is cleared on reconnect, original history loads');
  await p.reload();await setup([0,10,0]);await lock();await click('liftOpen');
  assert.match(await $('liftBound').innerText(),/-950/);
  await $('liftInput').fill('-900');await $('liftVerified').check();await click('liftApply');await click('ok');
  await zeroTx();await unlock();await click('absoluteBtn');await moveValue(1,-900);
  assert(Math.abs(await p.evaluate(()=>dev[1])+900)<.2);
  assert((await moves()).every(x=>Math.abs(+x.split(',')[2])<=3840));
  console.log('PASS initial +10, fixed -950, confirmed absolute -900, three verified segments');
  assert.deepEqual(errs,[]);

 }catch(e){console.error(e);console.log(await p.evaluate(()=>({sent:sent.slice(-18),note:$('teachNote').innerText,info:$('jointActionText')?.innerText,notice:$('notice')?.innerText,modal:$('modalBody')?.innerText,pending:pending?.op,locked,status})));throw e}
 finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})

