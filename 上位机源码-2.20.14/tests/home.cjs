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
  const lock=async()=>{if(!await p.evaluate(()=>locked))await click('liveLock');await wait(()=>locked&&!pending&&!status[0])};
  const pose=[-109.4,-51.6,-441.3],first=[-109.4,-298.7,-441.3];
  const setDevice=async pos=>p.evaluate(x=>{dev=x.slice()},pos);
  const preview=async()=>{await click('armReturn');await wait(()=>$('modal').open||!ArmStudio.flowBusy());
    assert(await $('modal').isVisible(),await $('jointActionText').innerText());
    assert.equal(await $('homeGrip').inputValue(),'release');
    await $('homeGrip').selectOption('axes')};
  const finish=async()=>{await click('ok');await idle()};
  const noMotion=async()=>assert.deepEqual(await moves(),[]);
  const noUnexpected=async()=>{const commands=await moves();
    assert(!commands.some(v=>/^(ZERO|DRIVE|HOME|RUN),/.test(v)),commands.join(' '));
    for(const v of commands.filter(v=>v.startsWith('JOG,'))){
      const [,i,pulse,rpm,acc]=v.split(',');assert([1,2,3].includes(+i)&&Math.abs(+pulse)<=3840&&+pulse!==0&&+rpm===20&&+acc===200)
    }
    return commands
  };
  const atZero=async()=>{
    assert(await p.evaluate(()=>dev.every(x=>Math.abs(x)<.21)));
    assert.match(await $('jointActionText').innerText(),/归位完成/);
    const v=await p.evaluate(()=>ArmStudio.cadView().vehicleState());
    assert(Math.abs(v.r-221.70778)<.02&&Math.abs(v.z-163.48)<.02&&Math.abs(v.a+30.2)<.02,JSON.stringify(v));
    assert.deepEqual(await p.evaluate(()=>Array.from('XYZ',k=>+$('arm'+k).textContent)),[135.6,-111.5,163.5])
  };
  await setup(first);await lock();
  await click('liftOpen');await $('liftInput').fill('-900');
  await $('liftVerified').check();await click('liftApply');await click('ok');
  await setDevice(pose);await read();await unlock();await clear('');
  await preview();await noMotion();
  const text=await $('modalBody').innerText();console.log('CHECK',text);
  assert(text.includes('-51.6° → 0°')&&text.includes('-441.3° → 0°')&&text.includes('-109.4° → 0°'));
  assert(text.indexOf('M2')<text.indexOf('M1'));assert.equal(await $('homeGrip').inputValue(),'axes');
  await snapshot('home208-screen');
  await click('cancel');await idle();await noMotion();
  await preview();await finish();await atZero();
  const commands=await noUnexpected();
  assert.deepEqual(commands.map(x=>x.split(',').slice(0,2).join(',')),['JOG,2','JOG,1','JOG,3','JOG,3']);
  assert.match(await $('liftOpen').innerText(),/-900/);
  console.log('PASS screenshot -298.7 first, M2 -51.6 before home, M3 -441.3 split, cancel, verify all zeros, hold gripper',commands);
  await clear('');await preview();await finish();await atZero();await noMotion();
  console.log('PASS repeat home at zero, no extra turn and no gripper command');
  for(const z of [-900,-766.8,-500,-299.8,-250.1,-51.6,-.1]){
    await setDevice([0,z,0]);await clear('');await preview();
    if(z===-900)await snapshot('home208-at900');
    await finish();await atZero();const jogs=await noUnexpected();
    assert(jogs.every(c=>c.startsWith('JOG,2,')&&+c.split(',')[2]>0));
    if(z===-900)assert.equal(jogs.length,3);
    if(z===-.1)assert.equal(jogs.length,0);
  }
  console.log('PASS -900 ground pick to zero in three bounded segments, -766.8, -500, -299.8, -250.1, -51.6, -0.1');
  await clear('');await setDevice([0,-51.6,0]);await preview();await $('homeGrip').selectOption('release');await finish();await atZero();
  assert.equal((await moves()).at(-1),'SERVO,1,750,500');
  assert(await p.evaluate(()=>sent.slice(sent.indexOf('SERVO,1,750,500')-3,sent.indexOf('SERVO,1,750,500')).join('|')==='POS,1|POS,2|POS,3'));
  console.log('PASS explicit gripper opening only after final three-axis readback');
  await clear('');await setDevice([0,-900,0]);await preview();await setDevice([0,-895,0]);await finish();await noMotion();
  console.log('PASS drift during confirmation cancels without sending JOG');
  await unlock();await clear('stall');await setDevice([0,-900,0]);await preview();await finish();
  assert.equal((await moves()).length,1);assert(await p.evaluate(()=>locked));
  await unlock();await clear('reverse');await setDevice([0,-900,0]);await preview();await finish();
  assert.equal((await moves()).length,1);assert(await p.evaluate(()=>locked));
  console.log('PASS stalled or reversed M2 aborts before next stage, no servo command');
  await p.reload();await setup([0,-900,0]);await clear('');
  assert.match(await $('liftOpen').innerText(),/-950.*\+230/);
  const setM2=async n=>await $('degreeValue1').fill(String(n));
  const moveM2=async n=>{await setM2(n);await click('degreeMove1');await wait(()=>$('modal').open);await finish()};
  await click('absoluteBtn');
  for(const n of ['-950.1','230.1','-1029','995']){await setM2(n);assert(await $('degreeMove1').isDisabled());await noMotion()}
  for(const n of ['-950','-900.1','165.1','200','+230']){await setM2(n);assert(await $('degreeMove1').isEnabled(),n);await noMotion()}
  await click('lift900');assert.equal(await $('degreeValue1').inputValue(),'-900');await noMotion();
  console.log('PASS absolute -950 through +230 after reconnect, including -900.1 and +165.1, outside blocked and pick preset never moves');
  await lock();await click('liftOpen');
  assert.equal(await $('liftInput').inputValue(),'-950');assert.equal(await $('liftUpper').inputValue(),'230');
  await snapshot('range208');
  await $('liftUpper').fill('230.1');await $('liftVerified').check();assert(await $('liftApply').isDisabled());
  await $('liftUpper').fill('180');assert(await $('liftApply').isDisabled());await $('liftVerified').check();
  await click('liftApply');await click('cancel');await noMotion();assert.match(await $('liftOpen').innerText(),/\+230/);
  await click('liftOpen');await $('liftUpper').fill('180');await $('liftVerified').check();await click('liftApply');await click('ok');
  await setM2(230);assert(await $('jointAction').isHidden());assert.equal(await $('degreeMove1').innerText(),'设上限');await click('degreeMove1');
  assert.equal(await $('liftUpper').inputValue(),'230');await click('liftReset');await noMotion();
  await unlock();await clear('');await snapshot('range208-panel');
  await moveM2(-950);assert(Math.abs(await p.evaluate(()=>dev[1])+950)<.13);
  await clear('');await moveM2('+230');let group=await noUnexpected();
  assert.equal(group.length,4);assert(group.every(c=>c.startsWith('JOG,2,')&&+c.split(',')[2]>0));
  assert(await p.evaluate(()=>dev[1]<=230.0000001&&dev[1]>=230-(.1+.1125+.05)));
  await snapshot('atHigh208');
  console.log('PASS temporary ceiling/reset, cross full -950 to +230 in four verified moves',group);
  await clear('');await preview();await finish();await atZero();assert.equal((await noUnexpected()).length,1);
  await clear('');await click('relativeBtn');await moveM2(-950);assert(Math.abs(await p.evaluate(()=>dev[1])+950)<.2);
  await preview();await finish();await atZero();assert.equal((await noUnexpected()).length,6);
  console.log('PASS +230 home, long relative -950 and home, all M2 only');
  await clear('');await lock();await setDevice([0,-300,0]);await read();await unlock();await click('lift900');await noMotion();
  assert.equal(await $('absoluteBtn').getAttribute('aria-pressed'),'true');assert.equal(await $('degreeValue1').inputValue(),'-900');
  await click('degreeMove1');await click('cancel');await noMotion();
  await click('degreeMove1');await finish();assert(Math.abs(await p.evaluate(()=>dev[1])+900)<.15);
  console.log('PASS grab shortcut -300 to absolute -900 without accumulating, cancel sends nothing');
  await p.reload();await setup([0,230,0]);await clear('');
  await click('relativeBtn');await setM2('0.1');assert(await $('degreeMove1').isDisabled());await noMotion();
  assert.match(await p.evaluate(()=>ArmStudio.rawLiftError('JOG',['2','1'])),/上限/);
  await preview();await finish();await atZero();assert.equal((await noUnexpected()).length,1);
  await p.reload();await setup([0,-950,0]);await clear('');
  await click('relativeBtn');await setM2('-0.1');assert(await $('degreeMove1').isDisabled());await noMotion();
  assert.match(await p.evaluate(()=>ArmStudio.rawLiftError('JOG',['2','-1'])),/下限/);
  await preview();await finish();await atZero();assert.equal((await noUnexpected()).length,3);
  console.log('PASS first readings -950 or +230 cannot shift either boundary, independent stepper guard');
  // 2.20.12 requires the readback envelope even for home. Only inside it
  // may an over-target origin return with explicit confirmation.
  for(const z of [230.2,250]){
    await p.reload();await setup([0,z,0]);await clear('');
    await click('relativeBtn');await setM2(1);assert(await $('degreeMove1').isDisabled());await noMotion();
    await preview();await finish();await atZero();assert((await noUnexpected()).every(c=>+c.split(',')[2]*z<0));
  }
  console.log('PASS confirmed inward home from 230.2 and exactly 250, outward jog disabled');
  for(const z of [-980,-950.1,250.1,650]){
    await p.reload();await setup([0,z,0]);await clear('');
    await click('relativeBtn');
    for(const dir of [-1,1]){
       await setM2(dir);assert(await $('degreeMove1').isDisabled());
       assert(await p.evaluate(dir=>!!ArmStudio.rawLiftError('JOG',['2',String(dir)]),dir));
    }
    await click('armReturn');await idle();await noMotion();
    assert(!await p.evaluate(()=>sent.includes('ARM')));
    assert.match(await $('jointActionText').innerText(),/未执行归位/);
  }
  console.log('PASS no home, manual jog or ARM outside the readback envelope');
  await lock();await setDevice([0,85,0]);await read();
  await click('liftOpen');await $('liftInput').fill('10');await $('liftVerified').check();await click('liftApply');await click('ok');
  await unlock();await clear('');await click('armReturn');await idle();await noMotion();
  assert.match(await $('jointActionText').innerText(),/下限/);
  console.log('PASS explicit floor above zero blocks home, clear fault message, no motion');
  await p.reload();await setup([0,-950,0]);await clear('');
  await start();await setDevice([0,230,0]);await pin();await save('M2 两端验证');
  const tasks=await library();assert.equal(tasks[0].points[0].pos[1],230);
  assert.equal(tasks[0].start[1],-950);assert.equal(tasks[0].steps.length,3);
  await clear('');await run();assert.match(await $('teachNote').innerText(),/已完成 1 点/);
  const strokes=await moves();
  assert.equal(strokes.length,6);
  assert(strokes.every(x=>x.startsWith('JOG,2,')&&Math.abs(+x.split(',')[2])<=3840));
  assert(strokes.slice(0,3).every(x=>+x.split(',')[2]<0)&&strokes.slice(3).every(x=>+x.split(',')[2]>0));
  assert(strokes.at(-1).endsWith(',20,200'));
  assert(await p.evaluate(()=>dev[1]<=230.0000001&&dev[1]>=230-(.1+.1125+.05)));
  assert.deepEqual(await library(),tasks);
  console.log('PASS task recording, checked return and replay from -950 to +230 with unchanged points');
  await clear('');await lock();await click('liftOpen');await $('liftInput').fill('-900');await $('liftVerified').check();await click('liftApply');await click('ok');
  await unlock();await clear('');assert(await $('teachRun').isDisabled());await noMotion();
  assert.match(await $('taskAudit').innerText(),/超出.*-900/);
  console.log('PASS temporary floor blocks replay before first motion');
  await p.reload();await setup([-25,-50,0]);await clear('');
  await preview();await $('homeGrip').selectOption('release');
  await p.evaluate(()=>window.inject=.8);await finish();
  assert.equal((await moves()).length,1);assert((await moves())[0].startsWith('JOG,2,'));
  assert(await p.evaluate(()=>locked));console.log('PASS an out-of-tolerance M2 zero mismatch blocks extension, rotation and release');

  await p.reload();await setup([-.4,-900.5,-228.4]);await clear('');
  await preview();assert.match(await $('modalBody').innerText(),/±0.5°/);
  await snapshot('home209');
  await finish();const record=await noUnexpected();
  assert(!record.some(m=>m.startsWith('JOG,1')));assert.equal(record.length,4);
  assert.match(await $('jointActionText').innerText(),/归位完成/);
  assert.equal(await p.evaluate(()=>dev[0]),-.4);
  assert(await p.evaluate(()=>Math.abs(dev[1])<.2&&Math.abs(dev[2])<.2));
  console.log('PASS live residual -0.4 on M1, -900.5 M2, -228.4 M3, no M1 correction and no gripper');
  for(const z of [-.5,-.4,.3,.5]){
    await setDevice([z,z,z]);await clear('');await preview();await finish();await noMotion();
    assert.match(await $('jointActionText').innerText(),/归位完成/);
    assert.equal(await p.evaluate(()=>sent.filter(m=>m==='POS,3').length),3)
  }
  console.log('PASS stable residuals ±0.5 incl. M1 -0.4 verified twice after confirmation without a single extra JOG');
  await clear('');await setDevice([-.6,0,0]);await preview();await finish();assert.equal((await moves()).length,1);
  await atZero();console.log('PASS -0.6 outside tolerance still requires a verified move');
  await clear('unstable');await setDevice([-.4,0,-20]);await preview();await finish();await noMotion();
  assert.match(await $('jointActionText').innerText(),/不稳定/);
  console.log('PASS zero drift during repeated reads stops without turning');
  await p.reload();await setup([-30,-50,0]);await clear('');
  await preview();await $('homeGrip').selectOption('release');await p.evaluate(()=>window.inject=.4);await finish();
  assert.match(await $('jointActionText').innerText(),/归位完成/);assert.equal((await moves()).at(-1),'SERVO,1,750,500');
  assert(await p.evaluate(()=>sent.slice(-7,-1).join(',')==='POS,1,POS,2,POS,3,POS,1,POS,2,POS,3'));
  console.log('PASS successful board response with 0.4 residual still requires a stable second read before opening');
  for(const manual of [false,true]){
    await p.reload();await setup([-.4,-300,0]);await clear('boardFail');
    if(manual){await click('relativeBtn');await moveM2(-100)}
    else {await preview();await $('homeGrip').selectOption('release');await finish()}
    await wait(()=>locked&&status[5]===4);await p.waitForTimeout(240);
    const list=await moves();assert.equal(list.length,1);assert(list[0].startsWith('JOG,2,'));
    assert.match(await $('jointActionText').innerText(),/M2 未到位/);
    assert.match(await $('m0').innerText(),/M2 未到位/);assert.match(await $('m0').getAttribute('title'),/故障码 4 · 步骤 14/);
    assert(await $('armReturn').isDisabled());await snapshot(manual?'fault209manual':'fault209home')
  }
  console.log('PASS firmware ERR FAILED,4,2,0 cancels home and manual motion without retry, no gripper, clear step 14 and code 4');
  assert.deepEqual(errs,[]);

 }catch(e){console.error(e);console.log(await p.evaluate(()=>({sent:sent.slice(-18),note:$('teachNote').innerText,info:$('jointActionText')?.innerText,notice:$('notice')?.innerText,modal:$('modalBody')?.innerText,pending:pending?.op,locked,status})));throw e}
 finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})

