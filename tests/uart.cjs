const {chromium}=require('playwright-core'),assert=require('node:assert/strict'),fs=require('node:fs/promises');
const {pathToFileURL}=require('node:url');
(async()=>{
const browser=await chromium.launch({channel:'chrome',headless:true,args:['--enable-unsafe-swiftshader']});
try {
 const page=await browser.newPage({viewport:{width:1366,height:768},acceptDownloads:true});
 const errors=[];
 page.on('pageerror',err=>errors.push(err.message));
 page.setDefaultTimeout(5000);
 await page.addInitScript(()=>{
  window.stats={sent:[],opens:[],closed:0,requested:0};
  const serial={requestPort:async opt=>{
   stats.requested++;
   if(!opt.armDeskRaw)throw Error('not raw');
   return {name:"MOCK",open:async params=>{stats.opens.push(params)},
    readable:new ReadableStream({start(c){window.mock=c;}}),
    writable:new WritableStream({write(bytes){stats.sent.push([...bytes])}}),
    close:async()=>stats.closed++
   }
  }};
  Object.defineProperty(navigator,'serial',{value:serial});
 });
 await page.goto(pathToFileURL(require('node:path').resolve(__dirname,'../ArmDesk.html')).href);
 let click=id=>page.click('#'+id),get=id=>page.textContent('#'+id),fill=(id,v)=>page.fill('#'+id,v),disabled=id=>page.isDisabled('#'+id);
 await click('nav12');
 await fill('utBaud','0');assert(await disabled('utOpen'));await fill('utBaud','9600');
 await click('utOpen');await page.waitForFunction(()=>document.getElementById('utStatus').textContent==='串口已打开');
 await page.waitForTimeout(1270);
 let status=()=>page.evaluate(()=>stats);assert.equal((await status()).requested,1);assert.equal((await status()).opens[0].baudRate,9600);
 assert.deepEqual((await status()).sent,[]);assert(await disabled('connect'));assert(await disabled('demo'));
 await page.evaluate(()=>{mock.enqueue(new Uint8Array([228,184]));mock.enqueue(new Uint8Array([173,13,10]))});
 await page.waitForFunction(()=>document.getElementById('utRx').textContent==='5');
 assert((await get('utRows')).includes('中\\r\\n'));
 await fill('utDraft','收');await page.selectOption('#utEnd','crlf');assert.equal(await get('utPreview'),'E6 94 B6 0D 0A');
 assert(await disabled('utSend'));await page.check('#utAllow');await click('utSend');
 assert.deepEqual((await status()).sent,[[230,148,182,13,10]]);
 await click('utInputHex');await page.selectOption('#utEnd','');
 for(const bad of ['F','FF 1 2','00 GG','0x12 0xz0','000','01'.repeat(1025)]){await fill('utDraft',bad);assert(await disabled('utSend'),bad.slice(0,16))}
 await fill('utDraft','0xAA, 55 00FF');await click('utSend');assert.deepEqual((await status()).sent[1],[170,85,0,255]);
 await click('utPause');await page.evaluate(()=>mock.enqueue(new Uint8Array([170,1,0,255])));
 await page.waitForTimeout(200);assert.equal(await get('utRx'),'9');await click('utPause');await click('utHex');
 await page.selectOption('#utDir','RX');await fill('utQuery','aa 01');assert.equal(await page.locator('#utRows > div').count(),1);
 const [dl]=await Promise.all([page.waitForEvent('download'),click('utSave')]);
 let content=await fs.readFile(await dl.path(),'utf8');assert(content.includes('RX\t4\tAA 01 00 FF'));assert(content.includes('TX\t4\tAA 55 00 FF'));
 await click('utOpen');await page.waitForFunction(()=>!TerminalDesk.busy());assert.equal((await status()).closed,1);assert.equal((await status()).sent.length,2);
 assert(!(await disabled('connect')));await click('utOpen');await page.waitForFunction(()=>document.getElementById('utStatus').textContent==='串口已打开');
 assert(await disabled('utSend'));await page.evaluate(()=>mock.close());await page.waitForFunction(()=>!TerminalDesk.busy());
 assert.equal((await status()).closed,2);assert.equal((await status()).sent.length,2);
 await click('utClean');assert.equal(await get('utTx'),'0');assert.equal(await get('utRx'),'0');
 for(const [width,height] of [[1280,720],[1024,768],[850,625],[1440,900]]){
 await page.setViewportSize({width,height});
 console.log(width,await page.evaluate(()=>[document.documentElement.scrollWidth,document.querySelector('#utSend').getBoundingClientRect().right,document.querySelector('#utSend').getBoundingClientRect().bottom]));
 }
 assert.deepEqual(errors,[]);console.log('PASS raw serial receive-only, UTF-8, CRLF, HEX, filters, export, unplug and reconnect');
}finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
