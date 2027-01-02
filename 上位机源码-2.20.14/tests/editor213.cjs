// Offline task maintenance against snapshots. No physical Web Serial access.
const {chromium}=require('playwright-core'),assert=require('node:assert/strict'),path=require('node:path'),fs=require('node:fs'),{pathToFileURL}=require('node:url');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true,args:['--disable-blink-features=Serial','--disable-background-networking','--enable-unsafe-swiftshader']});
 const p=await browser.newPage({offline:true,viewport:{width:1440,height:900},acceptDownloads:true}),errs=[];
 p.on('pageerror',e=>{errs.push(String(e));console.error(e.stack)});p.setDefaultTimeout(4800);
 const $=id=>p.locator('#'+id),click=id=>$(id).click(),shot=async n=>p.screenshot({path:path.join(process.env.ARM_SHOTS,n+'.png')});
 const key='ArmDesk.waypoints.PC12.v3.device';
 const lib=()=>p.evaluate(k=>JSON.parse(localStorage.getItem(k)),key);
 const [page,original,ordered]=process.argv.slice(2);
 const [source]=JSON.parse(fs.readFileSync(original)),[expected]=JSON.parse(fs.readFileSync(ordered));
 const peek=async()=>console.log('message',await $('peMessage').textContent());
 const nothing=async()=>assert(await p.evaluate(()=>tx===0&&!fake&&!port&&!ready&&locked&&!pending&&!('serial' in navigator)));
 try{
  await p.goto(pathToFileURL(path.resolve(page)).href);
  await nothing();await click('offlineTasks');await $('peEmpty').waitFor();
  await $('peFile').setInputFiles(original);await $('pe-27-4').waitFor();await peek();
  assert.equal(await $('pe-27-4').inputValue(),'120');assert.equal(await lib(),null);
  assert(await $('peSave').isHidden());assert(await $('peCopy').isEnabled());
  await click('peCopy');assert.deepEqual((await lib())[0].steps,source.steps);
  await p.reload();await p.evaluate(()=>tab(13));await click('linkTasks');
  await $('pe-27-4').waitFor();await peek();
  assert.equal(await $('pe-27-4').inputValue(),'120');
  for(const [from,to] of [[7,5],[18,16],[27,26]]){
    await p.locator('#peTrays button').filter({hasText:'P'+String(from+1).padStart(2,'0')}).click();
    if(from===27)await shot('editor-before');
    assert.equal(await $('peTo').inputValue(),String(to));
    await click('peAdvance');assert.equal(await $('pe-'+from+'-4').inputValue(),'');
    console.log('PASS tray',from+1,'->',to+1);
  }
  await peek();await shot('editor-after');await nothing();
  await click('peUndo');assert.equal(await $('pe-27-4').inputValue(),'120');
  await $('pe-27-4').click();await click('peAdvance');
  await click('peSave');await click('cancel');assert.deepEqual((await lib())[0].steps,source.steps);
  await click('peSave');await click('ok');await peek();
  let [newDoc,before]=await lib();assert.deepEqual(newDoc.points,expected.points);assert.deepEqual(newDoc.steps,expected.steps);
  assert.deepEqual(before.steps,source.steps);assert(before.name.includes('修改前'));
  await nothing();console.log('PASS edit reproduces the exact ordered task, cancel, replace, original saved');
  await $('pe-26-4').fill('119.5');assert.equal(await $('pe-27-4').getAttribute('placeholder'),'119.5');
  await $('pe-26-1').fill('600');assert(await $('peCopy').isDisabled());assert(await $('peSave').isDisabled());await peek();
  await $('pe-26-1').fill('229');await $('pe-26-0').fill('');assert(await $('peSave').isDisabled());
  await $('pe-26-0').fill('-130.6');await $('pe-27-2').fill('-761.55');assert(await $('peSave').isDisabled());
  await $('pe-27-2').fill('-761.5');await $('pe-27-5').fill('271');assert(await $('peSave').isDisabled());
  await $('pe-27-5').fill('180');await $('pe-25-3').fill('75');assert(await $('peSave').isDisabled());
  await $('pe-25-3').fill('44');assert(await $('peSave').isEnabled());await peek();
  await click('peCopy');const [copy,orig]=await lib();assert(copy.name.includes('副本'));
  assert.deepEqual(orig,newDoc);assert.equal(copy.points[25].grasp,440);
  assert.equal(copy.points[27].pos[2],-761.5);assert.deepEqual(copy.points[27].servos,[440,1195,1800]);
  assert.deepEqual(copy.steps.filter(s=>s.i===4).map(s=>s.angle),[2400,1800,1195]);
  assert.deepEqual(copy.steps.filter(s=>s.i===5).map(s=>s.angle),[1800]);
  const down=p.waitForEvent('download');await click('peExport');const file=await down;
  assert.deepEqual(JSON.parse(fs.readFileSync(await file.path())),[copy]);
  await $('pe-29-3').fill('66');await click('peClose');await click('cancel');assert(await $('pointEditor').isVisible());
  await click('peReset');await click('ok');assert.equal(await $('pe-29-3').inputValue(),'75');await click('peClose');
  await nothing();console.log('PASS validation, propagation of servo commands, copy, export, and reset');
  await p.reload();await click('offlineTasks');assert.equal(await $('pe-26-4').inputValue(),'119.5');
  await $('pe-26-4').fill('125');await p.evaluate(k=>localStorage.setItem(k,localStorage.getItem(k)+' '),key);
  await click('peSave');await click('ok');assert.match(await $('peMessage').textContent(),/失败/);assert.deepEqual((await lib())[0],copy);
  await click('peClose');await click('ok');
  console.log('PASS concurrent changes protected');
  await p.reload();await click('offlineTasks');
  for(const [width,height] of [[1440,900],[1024,680],[800,600],[640,480]]){
   await p.setViewportSize({width,height});await p.waitForTimeout(200);await shot('editor-'+width);
   const dims=await p.evaluate(()=>{const ed=$('pointEditor');return [ed.scrollWidth-ed.clientWidth,ed.getBoundingClientRect().width,$('peScroll').clientHeight,$('peSave').getBoundingClientRect().bottom]});
   console.log('layout',width,dims);assert(dims[0]<3&&dims[1]<width&&dims[2]>70)
  }
  await nothing();assert.deepEqual(errs,[]);console.log('PASS task editor offline, no I/O');
 }catch(e){console.error(e);await peek();await shot('editor-err');console.log(await p.evaluate(()=>({body:$('modalBody').innerText,notice:$('notice').innerText,error:document.querySelector('#peRows input[aria-invalid=true]')?.outerHTML})));throw e}
 finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})