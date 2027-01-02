const {chromium}=require('playwright-core'),assert=require('node:assert/strict'),path=require('node:path'),{pathToFileURL}=require('node:url'),fs=require('node:fs');
(async()=>{
const b=await chromium.launch({channel:'chrome',headless:true,args:['--disable-background-networking','--disable-blink-features=Serial','--enable-unsafe-swiftshader']});
const page=process.argv[2]||path.resolve(__dirname,'../ArmDesk.html'),dest=process.env.ARM_SHOTS||__dirname;
const [one]=JSON.parse(fs.readFileSync(path.resolve(path.dirname(page),'../任务/one-视觉闭环.json'),'utf8'));
const [old]=JSON.parse(fs.readFileSync(path.resolve(path.dirname(page),'../任务/one-先转盘再摆臂.json'),'utf8'));
const key='ArmDesk.waypoints.PC12.v4.device',previous=key.replace('v4','v3');
const errs=[];
try{
for(const sample of process.argv.slice(3).length?process.argv.slice(3):['ok','skipAll','skip1','skip2','skip3','short','missing','badSkip','old','uncal','odom','esc','badTarget','late','overrun','tamper']){
const p=await b.newPage({offline:true,viewport:{width:1360,height:880}});
p.on('pageerror',e=>{errs.push(String(e));console.log(e.stack)});p.setDefaultTimeout(5200);
const $=id=>p.locator('#'+id),click=id=>$(id).click(),wait=f=>p.waitForFunction(f,null,{timeout:28000});
try{
await p.addInitScript(({sample,old,previous})=>{
    let sink,timer,d=[0,0,0,0,0,0,0,3,0,-1,-1,0,24,11,0,0,1,0,0,0,0,0,0,0,0,0,0,0,11];
    window.dev=[0,0,0];window.sent=[];window.gate=0;window.poses=[];window.errs=[];
    if(sample==='odom')d[16]=0;
    localStorage.setItem(previous,JSON.stringify([old]));
    Object.defineProperty(navigator,'serial',{value:{requestPort:async()=>({name:'VC1 mock',open:async()=>{},close:async()=>clearInterval(timer),
      readable:new ReadableStream({start(c){sink=c}}),writable:new WritableStream({write(data){
        const s=new TextDecoder().decode(data),body=s.slice(1,-6);
        if(pack('@',body)!==s)throw Error('bad host CRC');
        const [key,seq,op,...args]=body.split(',');if(op==='HB')return;
        sent.push([op,...args].join(','));
        const tx=(msg,delay=2,i=seq)=>{const bytes=new TextEncoder().encode(pack('$',[key,i,msg].join(',')));setTimeout(()=>{try{sink.enqueue(bytes.slice(0,5));sink.enqueue(bytes.slice(5))}catch{}},delay)};
        const tel=()=>{d[13]=(++d[28])%256;tx('T,'+d.join(','),1,0)};
        if(op==='HELLO'){tx(sample==='old'?'HELLO,1,115200':'HELLO,1,115200,VC1');timer=setInterval(tel,65)}
        else if(op==='GET'){const cfg=defaults.slice();if(sample!=='uncal')cfg.splice(45,4,20,2,-2,-20);tx('CFG,0,'+cfg.join(','))}
        else if(['LOCK','STOP','ARM'].includes(op)){d[0]=+(op==='ARM');d[1]=0;tx('OK,'+op)}
        else if(['POS','JOG','VJOG'].includes(op)){
            const j=+args[0]-1;tx(op==='VJOG'?'START,VJOG,110':'START,'+op);
            const report=delay=>tx('POS,'+args[0]+','+Math.round(dev[j]*10),delay);
            if(op==='VJOG'){
              gate++;poses.push(dev.slice());d[1]=1;d[2]=13;d[7]=11;d[8]=0;d[9]=101;d[10]=76;d[11]=1;
              const round=gate;
              if(args.length!==6||args[0]!=='2'||!(+args[1]<0)||args[4]!=='0'||+args[5]!==Math.round(dev[1]*10))errs.push('wrong VJOG');
              if(sample==='esc')return;
              setTimeout(()=>{
                d[1]=0;d[2]=0;d[7]=0;d[8]=5;d[9]=85;d[10]=82;
                if(sample==='skipAll'||sample==='skip'+round||sample==='badSkip'||sample==='late'){
                  d[7]=1;d[8]=0;d[9]=109;
                  tx(sample==='badSkip'?'SKIP,V,1,50,1,3001':'SKIP,V,1,160,9,3002');return
                }
                report(4);dev[j]+=+args[1]*360/3200;report(6);
                tx(sample==='overrun'?'DONE,V,80,80,1,5,170,3001':sample==='short'?'DONE,V,80,80,1,2,160,1700':sample==='missing'?'DONE,V':sample==='badTarget'?'DONE,V,85,85,2,5,170,1700':'DONE,V,85,82,1,5,160,1700',9)
              },sample==='late'?3170:sample==='ok'&&round===1?620:105);return
            }
            report(3);if(op==='JOG'){dev[j]+=+args[1]*360/3200;report(6)}
            tx('DONE,'+op[0],9)
        }else if(op==='SERVO'){tx('START,SERVO');tx('DONE,S',14)}
        else throw Error('Unexpected '+op)
     }})})}})
}, {sample,old,previous});
await p.goto(pathToFileURL(page).href);
await click('connect');await wait(()=>ready&&current&&status.length);
await click('nav5');await wait(()=>!$('teachVision').disabled);
await click('teachVision');assert.equal(await p.locator('#peRows tr[data-vision]').count(),3);
if(sample==='ok'){
 await p.screenshot({path:path.join(dest,'vision-editor.png')});
 for(const i of [3,14,24]){await p.locator('[data-gate="'+i+'"]').click();assert.match(await $('peOrder').innerText(),/停稳后 M2 下降/)}
}
if(sample==='tamper'){
 let wrong=structuredClone(one);delete wrong.points[14].visionBefore;
 await $('peFile').setInputFiles({name:'tamper.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify([wrong]))});
 await wait(()=>$('peMessage').innerText.includes('无法打开'));
 await $('pe-3-1').fill('10');assert(await $('peCopy').isDisabled());
 console.log('PASS',sample);continue
}
await click('peCopy');await click('peClose');
await wait(()=>!$('pointEditor').open);
const [saved]=await p.evaluate(k=>JSON.parse(localStorage.getItem(k)),key);
assert.deepEqual({...saved,time:one.time,id:one.id},one);
assert.deepEqual(await p.evaluate(k=>JSON.parse(localStorage.getItem(k)),previous),[old]);
if(['old','uncal','odom'].includes(sample)){
 assert(await $('teachRun').isDisabled());console.log('PASS',sample,await $('visionStage').textContent());continue
}
await wait(()=>!$('teachRun').disabled);await click('teachRun');await wait(()=>$('modal').open||!ArmStudio.flowBusy());
assert(await $('modal').isVisible(),await $('teachNote').innerText());assert.match(await $('modalBody').innerText(),/3 秒/);await click('ok');
if(sample==='ok'){await wait(()=>gate===1&&status[2]===13);await p.screenshot({path:path.join(dest,'vision-active.png')})}
if(sample==='esc'){await wait(()=>gate===1);await p.keyboard.press('Escape')}
await wait(()=>ready&&!!current&&!pending&&!ownStop&&!working&&!ArmStudio.flowBusy()&&!$('modal').open);
const {motion,poses,wireErr}=await p.evaluate(()=>({motion:sent.filter(x=>/^(DRIVE|JOG|VJOG|SERVO|HOME|RUN|STOP)/.test(x)),poses,wireErr:errs}));
const note=await $('teachNote').innerText();console.log(sample,note,JSON.stringify(poses));assert.deepEqual(wireErr,[]);
if(['ok','skip1','skip2','skip3','skipAll','late'].includes(sample)){
 assert.equal(poses.length,3);assert(!motion.includes('STOP'));
 const valid=[1,2,3].filter(n=>!['skipAll','late','skip'+n].includes(sample));
 const tray=valid.map(n=>'SERVO,4,'+[0,2400,1800,1200][n]+',500');
 assert.deepEqual(motion.filter(t=>t.startsWith('SERVO,4,')),tray);
 for(const a of tray){const k=motion.indexOf(a);assert(motion[k-1].startsWith('JOG,2,'));assert(motion[k+1].startsWith(a.includes('1200')?'JOG,1,':'JOG,3,'))}
 assert.equal(motion.filter(t=>t==='SERVO,1,450,500').length,valid.length);
 for(const [n,pt] of [2,13,23].entries())assert(poses[n].every((x,j)=>Math.abs(x-one.points[pt].pos[j])<.55));
 if(sample==='ok')assert.match(note,/已完成 30 点 \/ 48 步/);else assert.match(note,/跳过第/);
 if(!valid.length){assert(!motion.some(x=>x.startsWith('JOG,2,-')||x.startsWith('SERVO')))}
}else{assert.equal(poses.length,1);assert(motion.includes('STOP'));assert(!motion.some(t=>t.startsWith('SERVO')))}
assert.deepEqual(errs,[]);console.log('PASS',sample)
}catch(e){console.log(await p.evaluate(()=>({note:$('teachNote')?.innerText,notice:$('notice')?.innerText,dev,sent:sent.slice(-18),vision:$('visionStage')?.innerText})));throw e}
finally{await p.close()}
}
}finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
