const {chromium}=require('playwright-core'),assert=require('node:assert/strict');
const {pathToFileURL}=require('node:url');
(async()=>{
 const b=await chromium.launch({channel:'chrome',headless:true,args:['--enable-unsafe-swiftshader']});
 try{
  const p=await b.newPage({viewport:{width:1440,height:900}});
  const errors=[];
  p.on('pageerror',e=>errors.push(e.message));
  p.setDefaultTimeout(3500);
  await p.addInitScript(()=>{
   const bus=new EventTarget();window.jobs=[];window.txBytes=[];
   window.answer=(kind,s)=>bus.dispatchEvent(new MessageEvent('message',{data:'fw|'+kind+'|'+btoa(s)}));
   bus.postMessage=x=>{
    if(x==='tools|ports')setTimeout(()=>answer('ports','COM3,COM5,COM12'),20);
    if(x==='tools|tools')setTimeout(()=>answer('tool','openocd.exe'),20);
    if(x.startsWith('tools|flash|'))jobs.push(x.split('|').slice(2,5))
   };
   window.chrome.webview=bus;
   Object.defineProperty(navigator,'serial',{value:{requestPort:async()=>({
    name:'COM5',open:async()=>{},close:async()=>{},
    readable:new ReadableStream({start(c){window.mock=c}}),
    writable:new WritableStream({write(data){txBytes.push([...data])}})
   })}});
  });
  await p.goto(pathToFileURL(require('node:path').resolve(__dirname,'../ArmDesk.html')).href);
  const click=k=>p.click('#'+k),disabled=k=>p.isDisabled('#'+k),select=(k,v)=>p.selectOption('#'+k,v);
  await click('nav12');await click('utOpen');await p.waitForFunction(()=>TerminalDesk.status().state==='raw');
  await p.fill('#utDraft','abc');await p.check('#utAllow');assert(!await disabled('utSend'));
  await click('nav11');await p.setInputFiles('#fwInput',require('node:path').resolve(__dirname,'../ArmDesk-PC67-115200.hex')); await p.waitForFunction(()=>!$('fwMap').hidden);
  assert.equal(await p.textContent('#fwWatchStatus'),'COM5 · 115200 bps');
  await select('fwProbe','uart');await p.waitForSelector('#fwCom option[value=COM5]',{state:'attached'});
  assert(await p.evaluate(()=>$('fwCom').querySelector('option[value=COM5]').disabled));
  await p.evaluate(()=>{$('fwCom').value='COM5';$('fwSafe').checked=true;$('fwBurn').click();FwDesk.refresh()});
  assert(await disabled('fwBurn'));assert.deepEqual(await p.evaluate(()=>jobs),[]);
  await select('fwCom','COM3');await p.check('#fwSafe');assert(!await disabled('fwBurn'));
  await click('fwBurn');assert.deepEqual(await p.evaluate(()=>jobs),[['uart','COM3,115200','0']]);
  await p.evaluate(()=>mock.enqueue(new TextEncoder().encode('serial console up')));
  await p.waitForFunction(()=>$('fwWatchLast').textContent.includes('serial console up'));
  await click('nav12');assert(await disabled('utSend'));assert(await disabled('utAllow'));
  await p.evaluate(()=>$('utSend').click());assert.deepEqual(await p.evaluate(()=>txBytes),[]);
  await p.evaluate(()=>answer('err','failed to verify'));assert(await disabled('utSend'));assert(!await disabled('utAllow'));
  await click('nav11');await select('fwProbe','dap');await p.check('#fwSafe');await click('fwBurn');
  assert.deepEqual((await p.evaluate(()=>jobs))[1],['dap','500','0']);
  await p.evaluate(()=>mock.enqueue(new TextEncoder().encode('restart 0123')));
  await p.waitForFunction(()=>$('fwWatchLast').textContent.includes('restart 0123'));
  await p.evaluate(()=>answer('done','verified'));await click('fwWatch');
  assert.equal(await p.textContent('#utStatus'),'串口已打开');assert(await disabled('utSend'));
  await p.check('#utAllow');await click('utSend');assert.deepEqual(await p.evaluate(()=>txBytes),[[97,98,99]]);
  await click('utOpen');await p.waitForFunction(()=>!TerminalDesk.busy());
  assert.deepEqual(errors,[]);console.log('PASS two COM ports, collision prevented, RX during UART and DAP, TX lock, resume explicitly');
 }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
