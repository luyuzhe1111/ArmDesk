// Only embedded in the desktop build. All requests use the private
// WebView2 message channel. Never select or open a serial port at startup.
(()=>{
 'use strict';
 const native=window.chrome?.webview;
 if(!native)return;
 const pending=new Map();
 let n=0,device=null,choosing=false,quitting=false;
 function command(text,limit=3000){
   return new Promise((resolve,reject)=>{
     const id=String(++n);
     const timeout=setTimeout(()=>{pending.delete(id);reject(Error('串口响应超时，请核对设备。'))},limit);
     pending.set(id,{resolve,reject,timeout});
     try{native.postMessage(id+'|'+text)}
     catch(e){clearTimeout(timeout);pending.delete(id);reject(e)}
   })
 }
 native.addEventListener('message',event=>{
   if(typeof event.data!=='string')return;
   if(event.data==='shutdown'){
     if(quitting)return;
     quitting=true;
     (async()=>{
       try{
         if(window.TerminalDesk?.busy())await window.TerminalDesk.close();
         if(typeof leave==='function')leave();
         if(typeof disconnect==='function'&&typeof port!=='undefined'&&port)await disconnect('正在关闭程序');
         if(device)await device.close()
       }finally{native.postMessage('shutdown-done')}
     })().catch(()=>{});
     return
   }
   const [id,op,data]=event.data.split('|');
   if(id==='0'){
     if(op==='lost')device?.finish();
     if(op==='rx'&&device){
       try{device.receive(Uint8Array.from(atob(data),c=>c.charCodeAt(0)))}
       catch{device.finish()}
     }
     return
   }
   const job=pending.get(id);if(!job)return;
   pending.delete(id);clearTimeout(job.timeout);
   if(op==='ok')job.resolve(data||'');else job.reject(Error(data||'串口操作失败'))
 });
 function makeDevice(name,monitor){
   let waiting=null,ended=false,opened=false,buffered=0;
   const chunks=[];
   const reader={
     read(){
       if(ended)return Promise.resolve({done:true});
       if(chunks.length){const value=chunks.shift();buffered-=value.length;return Promise.resolve({done:false,value})}
       if(waiting)return Promise.reject(Error('串口正在读取'));
       return new Promise(resolve=>waiting=resolve)
     },
     cancel(){handle.finish();return Promise.resolve()},releaseLock(){}
   };
   const writer={
     write(bytes){
       if(!opened||device!==handle)return Promise.reject(Error('串口已断开'));
       return command('write|'+btoa(String.fromCharCode(...bytes)),900)
     },releaseLock(){}
   };
   const handle={name,
     async open({baudRate}){
       if(device||quitting||!Number.isInteger(baudRate)||baudRate<1||baudRate>4000000)throw Error('请选择有效的串口和速率');
       device=handle;
       try{
         await command('open|'+name+'|'+baudRate+(monitor?'|monitor':''),5000);
         if(ended||quitting)throw Error('连接已取消');
         opened=true
       }catch(e){await handle.close();throw e}
     },
     readable:{getReader:()=>reader},writable:{getWriter:()=>writer},
     receive(value){
       if(ended)return;
       if(waiting){const resolve=waiting;waiting=null;resolve({done:false,value});return}
       if(buffered+value.length>262144){handle.finish();return}
       chunks.push(value);buffered+=value.length
     },
     finish(){
       ended=true;chunks.length=0;buffered=0;
       if(waiting){const resolve=waiting;waiting=null;resolve({done:true})}
     },
     async close(){
       handle.finish();opened=false;
       if(device!==handle)return;
       device=null;
       try{await command('close',1300)}catch{}
     }
   };
   return handle
 }
 async function requestPort(options={}){
   if(device||choosing||quitting)throw Error('已有串口会话');
   choosing=true;
   try{
     return await new Promise((resolve,reject)=>{
       const box=document.createElement('dialog');box.id='nativeDialog';
       box.setAttribute('aria-labelledby','nativeTitle');
       box.innerHTML=`<h2 id="nativeTitle">连接串口</h2>
        <p style="margin:9px 0 18px;font-size:14px;color:#55657b">无线串口接 UART5，PC12 → 模块 RX，PD2 ← 模块 TX，GND 共地。先断开雷达。连接后自动握手并读取参数，保持运动锁定。</p>
        <div class="between" style="margin-bottom:9px"><label for="nativePort">串口</label><small id="nativeBaud"></small></div>
        <div style="display:flex;gap:8px"><select id="nativePort" style="min-width:0;flex:1" aria-label="可用串口"></select>
        <button id="nativeRefresh" class="a">刷新</button></div>
        <div id="nativeInfo" role="status" style="color:#5b6a7e;font-size:13px;margin:10px 0 22px;line-height:1.55"></div>
        <div class="between"><button id="nativeCancel">取消</button><button class="p" id="nativeOpen" disabled>连接</button></div>`;
       document.body.append(box);
       const ui=k=>box.querySelector('#native'+k),list=ui('Port'),ok=ui('Open'),refresh=ui('Refresh'),info=ui('Info');
       ui('Baud').textContent=(+document.getElementById('baud').value||document.getElementById('manualBaud').value)+' bps · 8N1';
       if(options.armDeskRaw){
         ui('Title').textContent='打开原始串口';
         box.querySelector('p').textContent='选择需要监听的设备。打开后不会发送主板握手和心跳。';
         ui('Baud').textContent=options.baudRate+' bps · 8N1';ok.textContent='打开'
       }
       let chosen='';
       const scan=async()=>{
         list.disabled=ok.disabled=refresh.disabled=true;list.replaceChildren(new Option('正在查找…',''));info.textContent='正在读取本机串口列表…';
         try{
           const names=(await command('list')).split(',').filter(s=>/^COM[1-9][0-9]{0,3}$/.test(s));
           if(!box.open)return;
           list.replaceChildren(new Option(names.length?'请选择串口':'未找到串口',''),...names.map(v=>new Option(v,v)));
           list.disabled=!names.length;
           info.textContent=names.length?'发现 '+names.length+' 个串口。请核对无线 DAP 的 COM 口。SWD 下载与串口透传需要分别接线。':'请接入串口设备并安装对应驱动，然后点「刷新」。'
         }catch(e){
           list.replaceChildren(new Option('读取失败',''));info.textContent=e.message
         }finally{refresh.disabled=false}
       };
       list.onchange=()=>ok.disabled=!list.value;
       refresh.onclick=scan;
       ui('Cancel').onclick=()=>box.close();
       ok.onclick=()=>{if(list.value&&!ok.disabled){chosen=list.value;box.close()}};
       box.onclose=()=>{
         box.remove();
         if(chosen)resolve(makeDevice(chosen,!!options.armDeskRaw));
         else reject(new DOMException('已取消连接','NotFoundError'))
       };
       box.showModal();scan()
     })
   }finally{choosing=false}
 }
 Object.defineProperty(navigator,'serial',{configurable:true,value:{requestPort}});
})();
