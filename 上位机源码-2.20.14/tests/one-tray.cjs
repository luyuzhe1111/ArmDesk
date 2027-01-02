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
            d[+args[0]===1?21:+args[0]===4?22:23]=+args[0]===9?Math.round(500+args[1]/1.35):Math.floor(args[1]*5/12);tx('DONE,S',500)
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

  const tray=doc.steps.flatMap((s,i)=>s.i===4?[[s.point+1,i+1,s.angle/10]]:[]);
  const fixed=tray[0][0]===6;
  assert.equal(doc.points.length,30);assert.equal(doc.steps.length,48);
  assert.deepEqual(tray,fixed?[[6,10,240],[17,27,180],[27,43,120]]:[[8,12,240],[19,29,180],[28,45,120]]);
  console.log('tray [point, step, angle]',tray);
  assert.deepEqual(await moves(),[]);
  await click('teachRun');await wait(()=>$('modal').open||!ArmStudio.flowBusy());
  const message=await $('modalBody').innerText();assert(message.includes('120°'));assert(await $('modal').isVisible());
  const lines=message.split('\n').filter(v=>/^[0-9]+\. P/.test(v));
  assert.equal(lines.length,48);console.log('third round',lines.slice(39));
  await click('ok');
  await p.waitForFunction(()=>ready&&!!current&&!pending&&!ownStop&&!working&&!ArmStudio.flowBusy()&&!$('modal').open,null,{timeout:65000});
  const note=await $('teachNote').innerText(),motion=await moves(),state=await p.evaluate(()=>dev);
  console.log(note,state,motion.filter(s=>s.startsWith('SERVO')));
  assert.match(note,/已完成 30 点 \/ 48 步/);
  assert.deepEqual(motion.filter(s=>s.startsWith('SERVO,4,')),[2400,1800,1200].map(x=>'SERVO,4,'+x+',500'));
  assert.deepEqual(motion.filter(s=>s.startsWith('SERVO,1,')),[750,450,750,750,450,750,750,450,750].map(x=>'SERVO,1,'+x+',500'));
  assert(motion.every(x=>x.startsWith('JOG,')||x.startsWith('SERVO,')));
  for(const [, ,deg] of tray) {
    const idx=motion.indexOf('SERVO,4,'+(deg*10)+',500');
    console.log('order',motion.slice(idx-1,idx+4));
    if(fixed){assert(motion[idx-1].startsWith('JOG,2,'));assert(motion[idx+1].startsWith(deg===120?'JOG,1,':'JOG,3,'));}
    else assert(motion[idx-1].startsWith('JOG,3,'));
  }
  assert(state.every((x,i)=>Math.abs(x-doc.points.at(-1).pos[i])<.25));
  assert.deepEqual(errs,[]);
  console.log('PASS 30 points, 48 steps, all three servo targets and command order');
 }catch(e){console.error(e);console.log(await p.evaluate(()=>({note:$('teachNote').innerText,notice:$('notice').innerText,dev,sent:sent.slice(-14)})));throw e}
 finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
