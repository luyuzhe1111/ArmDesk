const {chromium}=require('playwright-core'),assert=require('node:assert/strict'),path=require('node:path'),fs=require('node:fs');
const url=require('node:url').pathToFileURL(path.resolve(process.argv[2]||path.join(__dirname,'../ArmDesk.html'))).href;
const folder=process.env.ARM_SHOTS||'inspect';
fs.mkdirSync(folder,{recursive:true});
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true,args:['--disable-blink-features=Serial','--disable-background-networking','--enable-unsafe-swiftshader']});
 const p=await browser.newPage({offline:true,viewport:{width:1450,height:930}}),errs=[];
 p.on('pageerror',e=>{errs.push(String(e));console.error(e.stack?.slice(0,460))});
 p.on('request',r=>{if(/^https?:/.test(r.url()))errs.push(r.url())});
 p.setDefaultTimeout(5500);
 const $=id=>p.locator('#'+id),click=id=>$(id).click(),wait=(f,t=8000)=>p.waitForFunction(f,null,{timeout:t}),shot=async name=>{await p.waitForTimeout(240);await p.screenshot({path:path.join(folder,name+'.png')})};
 const tx=()=>p.evaluate(()=>rows.filter(r=>r.type==='TX'&&/^(DRIVE|JOG|SERVO|RUN|HOME|STOP|SET),?/.test(r.msg)).map(r=>r.msg));
 const idle=()=>wait(()=>!pending&&!working&&!ownStop&&!ArmStudio.flowBusy()&&!RouteDesk.active()&&!status[1]&&canSelectMotion());
 const input=async(k,v)=>{await $(k).fill(String(v));await $(k).blur()};
 const info=async()=>p.evaluate(()=>({state:$('state').textContent,tip:$('mvHint').textContent,tag:$('mvState').textContent,vel:$('mvSpeed').textContent,xy:[$('mvX').textContent,$('mvY').textContent],goal:[$('mvXto').value,$('mvYto').value],busy:RouteDesk.active(),pending:pending?.op,notice:$('notice').textContent,focus:document.hasFocus(),demo:fake,lock:locked,base:$('teachNote').textContent}));
 async function connect(){await click('demo');await wait(()=>ready&&current&&locked&&status.length&&status[16])}
 async function unlock(){await wait(()=>!pending&&!ownStop&&!working&&canSelectMotion());assert(await $('arm').isHidden())}
 try{
  await p.goto(url);await p.waitForTimeout(250);assert.deepEqual(errs,[]);
  assert(await p.evaluate(()=>!('serial' in navigator)&&!port&&!opening&&!ready&&!fake&&locked&&tx===0));
    const breakpoints=[[1440,900],[1366,768],[1280,720],[1200,660],[1130,750],[1040,650],[960,600],[900,700],[820,620],[740,640],[665,540],[600,830],[480,740],[393,810],[320,600]];
  const issues=[];
  for(const panel of [1,2,3]){
   if(panel===1){await click('nav6');await click('fpRealtime');await connect()}
   else if(panel===2){await click('nav5');await click('controlMode')}else await p.locator('#auxPanel summary').click()
   for(const [width,height] of breakpoints){
    await p.setViewportSize({width,height});await p.waitForTimeout(80);
    const bad=await p.evaluate(panel=>{
      const problems=[];
      const list=[...document.querySelectorAll(panel===1?'#fpSwitch button,#mvPanel button,#mvPanel input,#mvPanel select,#mvBar button,#mvBar select,#mvBar input,#mvBanner button':'#teachPanel button,#chassisPad button,#baseStep,#liftOpen,#lift900,#relativeBtn,#absoluteBtn,#tab5 .viewControls button,#vehicleMode')].filter(e=>e.offsetWidth&&!e.closest('details:not([open])'));
      if(document.documentElement.scrollWidth>innerWidth+1)problems.push('page overflow '+document.documentElement.scrollWidth);
      for(const [i,e] of list.entries()){
        const r=e.getBoundingClientRect(),name=e.id;
        if(r.left<0||r.right>innerWidth+1)problems.push('outside '+name);
        if(e.tagName==='BUTTON'&&e.scrollWidth>e.clientWidth+2)problems.push('clipped '+name);
        for(const b of list.slice(0,i)){
          const s=b.getBoundingClientRect();
          if(Math.min(r.right,s.right)-Math.max(r.left,s.left)>1&&Math.min(r.bottom,s.bottom)-Math.max(r.top,s.top)>1)problems.push(name+' overlaps '+b.id)
        }
      }
      for(let i=1;i<=4;i++)if(!$(panel===1?'mvD'+i:'baseD'+i).offsetWidth)problems.push('Missing pad');
      if(panel===1&&innerWidth>1100&&innerHeight>=720&&$('mvGo').getBoundingClientRect().bottom>document.querySelector('footer').getBoundingClientRect().top)problems.push('go below fold');
      return problems
    },panel);
    if(bad.length){issues.push([width,panel,bad]);console.log(issues.at(-1))}
    if([1366,1280,1130,820,393,320].includes(width)||bad.length)await shot('width'+panel+'-'+width)
   }
   await p.setViewportSize({width:1440,height:900})
  }
  assert.deepEqual(issues,[]);console.log('PASS 45 live map and chassis layouts');
  assert.deepEqual(errs,[]);
 }catch(e){console.log('ERROR',String(e));console.log(await info().catch(()=>null),await tx().catch(()=>null));await shot('failure-'+path.basename(process.argv[1]));throw e}
 finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})