const {chromium}=require('playwright-core'),assert=require('node:assert/strict'),path=require('node:path'),{pathToFileURL}=require('node:url');
(async()=>{
const b=await chromium.launch({channel:'chrome',headless:true,args:['--disable-background-networking','--disable-blink-features=Serial','--enable-unsafe-swiftshader']});
try{
const p=await b.newPage({offline:true,viewport:{width:1360,height:880}}),errs=[];
p.on('pageerror',e=>{errs.push(String(e));console.log(e.stack)});p.setDefaultTimeout(5800);
const click=id=>p.locator('#'+id).click();
await p.goto(pathToFileURL(process.argv[2]).href);await click('demo');await p.waitForFunction(()=>ready&&current&&status.length);await click('nav5');
await click('teachVision');await click('peCopy');await click('peClose');await click('teachRun');await p.waitForFunction(()=>$('modal').open);await click('ok');
await p.waitForFunction(()=>status[2]===13&&status[7]===11,null,{timeout:18000});
await p.screenshot({path:path.join(process.env.ARM_SHOTS||__dirname,'vision-demo.png')});
await p.waitForFunction(()=>ready&&!!current&&!pending&&!ownStop&&!working&&!ArmStudio.flowBusy()&&!$('modal').open,null,{timeout:130000});
const {note,moves,sim}=await p.evaluate(()=>({note:$('teachNote').innerText,moves:rows.filter(x=>x.type==='TX'&&/^(VJOG|SERVO|DRIVE|RUN|STOP)/.test(x.msg)).map(x=>x.msg),sim:simpos}));
console.log(note,moves,sim,errs);assert.match(note,/已完成 30 点/);assert.deepEqual(errs,[]);assert(!moves.some(x=>/^(DRIVE|RUN)/.test(x)));console.log('PASS 3 rounds, built-in simulator')
}finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1})