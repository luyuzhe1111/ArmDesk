const {chromium}=require('playwright-core'),assert=require('node:assert/strict'),path=require('path'),{pathToFileURL}=require('url');
(async()=>{
 const b=await chromium.launch({channel:'chrome',headless:true,args:['--disable-background-networking','--disable-blink-features=Serial','--enable-unsafe-swiftshader']});
 const p=await b.newPage({offline:true,viewport:{width:1320,height:860}}),errs=[];
 p.on('pageerror',e=>errs.push(String(e)));p.setDefaultTimeout(4500);
 const $=id=>p.locator('#'+id),click=id=>$(id).click(),wait=f=>p.waitForFunction(f,null,{timeout:24000});
 await p.addInitScript((processTrunc)=>{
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
            const report=delay=>tx('POS,'+args[0]+','+((window.truncate?Math.trunc(dev[j]*10):(processTrunc?Math.trunc(dev[j]*10):Math.round(dev[j]*10)))+extra),delay);
            report(12);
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

  const file=process.argv[3];
  const [doc]=JSON.parse(fs.readFileSync(file,'utf8'));
  await setup([0,0,0]);await clear('');
  assert(await $('teachImport').isVisible());
  await $('teachFile').setInputFiles(file);
  await wait(()=>$('modal').open || $('teachNote').innerText.includes('无法导入'));
  assert(await $('modal').isVisible(),await $('teachNote').innerText());
  console.log(await $('modalBody').innerText());
  await click('ok');await idle();
  const [saved]=await library();
  assert.deepEqual({...saved,id:doc.id},doc);
  await click('liveAll');await wait(()=>!pending&&!LinkDesk.scanning());
  assert((await $('liftOpen').innerText()).includes('230'));
  await p.screenshot({path:path.join(process.env.ARM_SHOTS,'task230.png')});
  const labels=await p.locator('#teachList li').allInnerTexts();
  assert.equal(labels.length,35);
  for(const j of [6,7,8,9,12,13,17,18,19,20,23,24,28,29,30,31,34,35]) {
    console.log(labels[j-1].split('\n')[0]);
    assert(labels[j-1].startsWith('P'+String(j).padStart(2,'0')));
    assert(labels[j-1].includes('M2 230°'));
  }
  assert.deepEqual(await moves(),[]);
  assert.equal(await $('teachMode').inputValue(),'origin');
  await click('teachRun');
  await wait(()=>$('modal').open||!ArmStudio.flowBusy());
  assert(await $('modal').isVisible(),await $('teachNote').innerText());
  assert.deepEqual(await moves(),[]);
  console.log('Import and preview verified; starting virtual replay');
  await click('ok');
  await wait(()=>!$('playProgress').hidden&&$('playSpot').innerText.includes('P06'));
  assert(await $('playTotal').isVisible());
  assert(await p.evaluate(()=>$('teachList').querySelector('[aria-current="step"]').innerText.includes('P06')&&$('teachNote').innerText.includes('第 6 / 35 点')));
  await p.screenshot({path:path.join(process.env.ARM_SHOTS,'running.png')});
  await p.waitForFunction(()=>ready&&!!current&&!pending&&!ownStop&&!working&&!ArmStudio.flowBusy()&&!$('modal').open,null,{timeout:55000});
  const note=await $('teachNote').innerText(),motion=await moves(),state=await p.evaluate(()=>dev);
  console.log(note,state,motion.filter(s=>s.startsWith('SERVO')));
  assert.match(note,/已完成 35 点 \/ 58 步/);
  assert.deepEqual(motion.filter(s=>s.startsWith('SERVO,4,')),[2400,1800,1200].map(x=>'SERVO,4,'+x+',500'));
  assert.deepEqual(motion.filter(s=>s.startsWith('SERVO,1,')),[750,450,750,750,450,750,750,450,750].map(x=>'SERVO,1,'+x+',500'));
  assert(motion.every(x=>x.startsWith('JOG,')||x.startsWith('SERVO,')));
  let height=0, top=0;
  for(const cmd of motion) if(cmd.startsWith('JOG,2,')){
    height+=Number(cmd.split(',')[2])*360/3200;
    top=Math.max(top,height);
    assert(height<=230.0000001 && height>=-950);
  }
  console.log('Peak M2 in pulse simulation',top);assert((await p.evaluate(()=>peak))<=230.0000001);
  assert(Math.abs(top-230)<.26);
  assert(state.every((x,i)=>Math.abs(x-doc.points.at(-1).pos[i])<.2));
  assert.deepEqual(errs,[]);
  console.log('PASS ArmDesk mock, 3 rounds, tray positions, gripper sequence and final pose');
 }catch(e){console.error(e);console.log(await p.evaluate(()=>({note:$('teachNote').innerText,notice:$('notice').innerText,dev,sent:sent.slice(-14)})));throw e}
 finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})


