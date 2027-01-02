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
              if(j===1&&+args[1]>1000&&dev[1]>220&&sent.filter(c=>c.startsWith('SERVO,4,')).length===1&&!window.injected){
                window.injected=[dev[1],+args[1],+window.readAt12];
                dev[1]=+window.readAt12
              }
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
  const mode=process.argv[4],at=mode==='before'?230.2:Number(mode);
  const shot=()=>p.screenshot({path:path.join(process.env.ARM_SHOTS,'p12-'+mode+'.png')});
  if(mode==='origins'){
     for(const [pos,expected] of [
       [[-130.6,230.2,-798.5],/均不符/],
       [[-130.6,250.1,-448.6],/250.1.*250°/],
       [[-130.6,250,-448.6],/均不符/],
       [[-130.6,-950.1,-448.6],/下限/],
       [[-130.6,230.2,-448.6],/回到录制起点/]
     ]){
        await p.evaluate(v=>{dev=v.slice();sent.length=0},pos);
        await click('teachRun');await wait(()=>$('modal').open||!ArmStudio.flowBusy());
        const modal=await $('modal').isVisible(),msg=await $(modal?'modalBody':'teachNote').innerText();
        console.log('Origin',pos,msg.substring(0,154));
        assert.match(msg,expected);
        if(pos[2]===-798.5)await shot();
        if(modal)await click('cancel');
        await idle();assert.deepEqual(await moves(),[]);assert(!await p.evaluate(()=>sent.includes('ARM')));
     }
     console.log('PASS origins, no implicit move, no ARM, no resume at P12, endpoint requires confirmation');
     assert.deepEqual(errs,[]);return
  }
  await p.evaluate(x=>{window.readAt12=x;sent.length=0},at);
  await run();
  const msg=await $('teachNote').innerText();
  const data=await p.evaluate(()=>({injected,stop:sent.includes('STOP'),state:dev}));
  console.log('P12 injected encoder value',data,msg);
  await shot();
  assert(data.injected[0]<=230.001&&data.injected[0]>229.5&&data.injected[1]>0);
  if(mode==='before'||at>=235){
    assert.match(msg,mode==='before'?/P12.*越过行程保护/:at>250?/P12.*250.1.*250°/:/P12.*5°/);
    assert(data.stop);assert((await moves()).at(-1).startsWith('JOG,2,'));
    console.log('PASS stop at P12 with no later motion');
  }else{
    assert.match(msg,new RegExp('已完成 35 点 / '+doc.steps.length+' 步'));assert(!data.stop);
    const motion=await moves();
    assert.deepEqual(motion.filter(s=>s.startsWith('SERVO,4,')),[2400,1800,1200].map(x=>'SERVO,4,'+x+',500'));
    assert.deepEqual(motion.filter(s=>s.startsWith('SERVO,1,')),[750,450,750,750,450,750,750,450,750].map(x=>'SERVO,1,'+x+',500'));
    assert(Math.abs(data.state[1]-230)<.26);
    console.log('PASS P12 with 230.2 feedback, 3 materials, all 35 points and gripper / tray sequence');
  }
  assert.deepEqual(errs,[]);
 }catch(e){console.error(e);console.log(await p.evaluate(()=>({note:$('teachNote').innerText,notice:$('notice').innerText,dev,sent:sent.slice(-14)})));throw e}
 finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})


