const {chromium}=require('playwright-core'),path=require('path'),assert=require('assert/strict'),fs=require('fs'),{pathToFileURL}=require('url'),{spawn}=require('node:child_process'),readline=require('node:readline');
(async()=>{
const browser=await chromium.launch({channel:'chrome',headless:true,args:['--disable-background-networking','--disable-blink-features=Serial','--enable-unsafe-swiftshader']});
try{
for (const mode of [0,1,2,3,4,5]){
const p=await browser.newPage({offline:true,viewport:{width:1360,height:880}}),error=[],signals=[];
p.on('pageerror',e=>error.push(e.stack));p.setDefaultTimeout(5000);
const child=spawn(path.join(process.env.ARM_SHOTS||__dirname,'serial_sim.exe'),[String(mode)],{windowsHide:true});let buffer=[],dbg='',done,fail;
child.stderr.on('data',s=>dbg+=s);child.on('exit',(code)=>{if(code&&fail)fail(Error('sim exit '+code+' '+dbg))});
readline.createInterface({input:child.stdout}).on('line',v=>{if(v==='END'){done(buffer.join('\n')+'\n');buffer=[]}else {const out=v.replace(/^!/,'');if(/,(DONE,V|SKIP,V|ERR|START,VJOG),/.test(out))signals.push(out);buffer.push(out)}});
await p.exposeFunction('wire',data=>new Promise((res,rej)=>{done=res;fail=rej;child.stdin.write(data)}));
await p.addInitScript(()=>{
  let sink;window.sent=[];
  Object.defineProperty(navigator,'serial',{value:{requestPort:async()=>({name:'STM32 host simulation',open:async()=>{},close:async()=>{},readable:new ReadableStream({start(c){sink=c}}),
     writable:new WritableStream({async write(data){const packet=new TextDecoder().decode(data);sent.push(packet);const reply=await window.wire(packet);sink.enqueue(new TextEncoder().encode(reply))}})})}})
});
const click=id=>p.locator('#'+id).click(),wait=f=>p.waitForFunction(f,null,{timeout:23000});
try{
 await p.goto(pathToFileURL(process.argv[2]).href);await click('connect');await wait(()=>ready&&current&&status.length);
 await click('nav5');await wait(()=>!$('teachVision').disabled);await click('teachVision');await click('peCopy');await click('peClose');
 await wait(()=>!$('teachRun').disabled);await click('teachRun');await wait(()=>$('modal').open||!ArmStudio.flowBusy());await click('ok');
 await wait(()=>ready&&!!current&&!pending&&!ownStop&&!working&&!ArmStudio.flowBusy()&&!$('modal').open);
 const note=await p.evaluate(()=>$('teachNote').innerText);console.log(mode,note,signals.map(s=>s.split(',').slice(2).join(',')).join(' '));
 assert.deepEqual(error,[]);const n=mode===0?3:mode===4||mode===5?0:2;
 assert.equal(signals.filter(x=>x.includes(',DONE,V,')).length,n);
 assert.equal(signals.filter(x=>x.includes(',SKIP,V,')).length,mode===5?0:3-n);
 assert.equal((dbg.match(/servo 1 angle 45/g)||[]).length,n);assert.equal((dbg.match(/servo 4 angle/g)||[]).length,n);
 if(mode===0)assert.match(note,/已完成 30 点/);else if(mode===5)assert.match(note,/未到位|中止|取消/);else assert.match(note,/跳过/);
 assert(!(await p.evaluate(()=>sent.some(x=>/,(DRIVE|RUN),/.test(x)))));
 console.log('PASS C <-> HTML one',mode)
}catch(e){console.log(await p.evaluate(()=>[$('notice')?.textContent,$('teachNote')?.textContent,$('visionStage')?.textContent,sent.slice(-9)]),dbg.slice(-900),error,signals);throw e}
finally{fs.writeFileSync(path.join(process.env.ARM_SHOTS||__dirname,'integration-'+mode+'.txt'),dbg+signals.join('\n'));child.stdin.end();await p.close()}
}
}finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
