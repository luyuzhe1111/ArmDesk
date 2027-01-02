using System;
using System.IO;
using System.Threading.Tasks;
using Microsoft.Web.WebView2.Core;
namespace ArmDesk
{
    internal sealed partial class MainWindow
    {
        async Task Check(string label,string code)
        {
            string result=await core.ExecuteScriptAsync("(()=>{try{"+code+"}catch(e){return String(e)+' '+e.stack}})()");
            Program.Log(label+" "+result);
            if(result!="true")throw new Exception(label+" "+result);
        }
        async Task Screenshot(string name)
        {
            await Task.Delay(450);
            using(var stream=File.Create(Path.Combine(Program.TestDir,name+".png")))
                await core.CapturePreviewAsync(CoreWebView2CapturePreviewImageFormat.Png,stream);
        }
        async Task SelfTest()
        {
            await Task.Delay(750);
            Program.Log(await core.ExecuteScriptAsync("[document.title,window.innerWidth,window.innerHeight,document.querySelectorAll('canvas').length,typeof navigator.serial, typeof window.FieldPlan,document.getElementById('viewWarning')?.textContent]"));
            await Check("Offline", "return !!navigator.serial && !!window.FieldPlan && !!window.ArmStudio && locked && !ready && !port && !fake && tx===0 && readCfg().length===57");
            await Check("Power pose",@"
                const state=ArmStudio.cadView().vehicleState();
                const values=()=>[0,1,2,3].map(i=>$('joint'+i).valueAsNumber).join();
                const xyz=()=>['X','Y','Z'].map(k=>$('arm'+k).textContent).join();
                const correct=()=>values()==='-67.7,-188.4,-120.8,74.9'&&xyz()==='135.6,-111.5,163.5';
                if(!correct()||state.mode!=='real'||state.grip!==74.9)return false;
                const cfg=readCfg().join();
                $('nextStep').click();$('prevStep').click();
                if(!correct())return false;
                $('joint1').value='-900';$('joint1').dispatchEvent(new Event('input'));
                if(+$('slide1').min>-900||$('armZ').textContent!=='84.4')return false;
                $('resetPose').click();
                return correct()&&cfg===readCfg().join()&&locked&&!port&&!ready&&tx===0");
            await Screenshot("studio");
            await Check("About", "document.querySelector('#brand small').click();if(!$('appAbout').open)return false;$('appAbout').close();return true");
            await Check("Vehicle preview",@"
                const v=ArmStudio.cadView().vehicleState();
                if(v.mode!=='real'||v.original||v.parts!==149||v.faces!==151657||!locked||port||tx)return false;
                const mesh=JSON.parse($('assemblyMesh').textContent);
                if(mesh.batches.some(b=>b[0]==='props'))return false;
                $('cadOpen').click();$('vehicleOriginal').click();
                const raw=ArmStudio.cadView().vehicleState();
                return raw.original && raw.faces===169539 && !port && locked && tx===0");
            await Screenshot("vehicle");
            await Check("Vehicle restore",@"
                $('cadExit').click();const select=$('vehicleMode');
                select.value='simple';select.dispatchEvent(new Event('change'));
                if(ArmStudio.cadView().vehicleState().mode!=='simple')return false;
                select.value='real';select.dispatchEvent(new Event('change'));
                const v=ArmStudio.cadView().vehicleState();
                return v.mode==='real' && !v.original && Math.abs(v.r-221.70778)<.001 && Math.abs(v.z-163.4766666667)<.001 && v.a===-30.2 && $('cadPanel').hidden &&
                    $('joint0').valueAsNumber===-67.7 && !port && locked && tx===0");
            await Check("WebGL", "return $('viewWarning').hidden && !!document.querySelector('.viewport canvas')");
            await Check("XYZ preview",@"
                $('ikOpen').click();$('ikExample').click();
                return !$('ikPanel').hidden && $('tab5').dataset.ik==='ok' && !$('ikApply').disabled &&
                    $('ikMap').width>0 && Number.parseFloat($('ikAngle0').textContent)===-33.2 &&
                    Number.parseFloat($('ikAngle1').textContent)===5.3 && Number.parseFloat($('ikAngle2').textContent)===103.6 &&
                    $('joint0').valueAsNumber===-67.7 && tx===0 && !port");
            await Screenshot("target");
            await Check("XYZ boundary",@"
                $('ikPick').click();if($('tab5').dataset.ik!=='ok'||Math.abs(+$('ikZ').value-128.86)>.1)return false;
                $('ikZ').value=74;$('ikZ').dispatchEvent(new Event('input'));
                if($('tab5').dataset.ik!=='out'||!$('ikApply').disabled||!$('ikReason').textContent.includes('M2'))return false;
                $('ikZ').value=79;$('ikZ').dispatchEvent(new Event('input'));return $('tab5').dataset.ik==='near' && !$('ikApply').disabled && tx===0");
            await Check("XYZ outside",@"
                $('ikX').value=260;$('ikY').value=0;$('ikZ').value=155;$('ikZ').dispatchEvent(new Event('input'));
                return $('tab5').dataset.ik==='out' && $('ikApply').disabled && $('ikReason').textContent.includes('M1')");
            await Screenshot("target-limit");
            await Check("XYZ restore",@"
                $('ikCancel').click();return $('ikPanel').hidden && $('joint0').valueAsNumber===-67.7 && !port && tx===0");
            await Check("XYZ apply",@"
                const saved=readCfg().join(),grip=$('joint3').valueAsNumber;
                $('ikOpen').click();$('ikExample').click();$('ikApply').click();
                const ok=$('ikPanel').hidden && $('joint2').valueAsNumber===103.6 &&
                    $('joint3').valueAsNumber===grip && +$('armX').textContent===150 &&
                    +$('armY').textContent===100 && +$('armZ').textContent===185;
                $('resetPose').click();return ok && readCfg().join()===saved && locked && tx===0 && !port");
            await Check("Choose", "$('connect').click();return $('nativeDialog').open && !$('nativePort').value && $('nativeOpen').disabled");
            await Task.Delay(550);
            await Check("List only","return !$('nativeRefresh').disabled && !$('nativePort').value && $('nativeOpen').disabled && !port && tx===0");
            await Screenshot("ports");
            await Check("Cancel","$('nativeCancel').click();return true");
            await Task.Delay(300);
            await Check("Demo","if(port||opening||tx)return false;$('demo').click();return fake");
            await Task.Delay(1000);
            await Check("Simulated link","return fake&&ready&&locked&&current.length===57&&!port");
            await Check("Link panel","tab(13);$('lkRead').click();return !port&&locked&&LinkDesk.scanning()");
            await Task.Delay(400);
            await Check("3 axes","return !LinkDesk.scanning()&&$('lkMotors b'.split(' ')[0]).innerText.includes('3 / 3')&&locked");
            await Screenshot("link");
            await Check("Control locked","tab(5);return !$('liveBar').hidden&&locked&&$('arm').hidden&&$('liveLock').hidden&&!$('live0').disabled&&!$('live3').disabled&&$('slide0').hidden");
            await Check("2x stepper, absolute gripper","return [0,1,2].every(i=>+$('live'+i).min===-10&&+$('live'+i).max===10&&+$('live'+i).step===0.2)&&+$('live3').max===240&&+$('live3').step===0.1&&$('stepDouble').offsetWidth>0");
            await Check("Joint panel locked","return locked&&!$('armReturn').disabled&&!$('graspRelease').disabled&&$('graspRun').disabled&&['armReturn','graspRun','graspRelease','auxTrayGo','auxPwmGo'].every(id=>$(id).offsetWidth>0)&&$('auxTrayRange').max==='240'&&$('auxPwmRange').max==='270'");
            await Check("Task 2.20 controls","return $('teachMode').value==='origin'&&$('teachSpeed').value==='30'&&$('liftOpen').offsetWidth>0&&$('teachImport').offsetWidth>0&&$('teachRun').disabled&&$('teachRecord').offsetWidth>0&&!!$('teachRestore')&&!!$('teachExtend')");
            await Check("Lift range and home",@"
                return locked && fake && !port && $('homeGrip').value==='hold' && $('homeGripBox').hidden &&
                    $('joint1').min==='-950' && $('joint1').max==='230' && !!$('liftUpper') &&
                    $('lift900').textContent.includes('900') && $('liftOpen').offsetWidth>0 && !$('armReturn').disabled");
            await Check("Task point editor","return !!$('pointEditor')&&!$('pointEditor').open&&$('teachPoints').disabled && $('peRows').tagName==='TBODY'&&$('peSave').textContent==='保存修改'&&$('homeGrip').options.length===3&&$('homeGrip').options[0].value==='release'");
            await Check("Vision one template",@"return fake && locked && !port && visualJogCap &&
               $('teachVision').offsetWidth>0 && !$('teachVision').disabled && !!$('peVision') &&
               $('visionBand').hidden && current.slice(42,44).join()==='80,80' &&
               current.slice(50).join()==='6,5,230,15,40,180,50' && !!$('visionCenter') &&
               $('visionConfig').textContent.includes('3 秒') && !rows.some(x=>x.type==='TX'&&/^VJOG,/.test(x.msg))");
            await Check("Base controls locked",@"
                return locked && fake && !port && $('baseStep').value==='3' &&
                    $('jointPadSlot').contains($('chassisPad')) && $('baseSerial').textContent.includes('RX') &&
                    $('baseTag').textContent.includes('X 0') && $('baseRecording').offsetWidth>0 &&
                    $('lift900').offsetWidth>0 && $('baseHalt').getBoundingClientRect().bottom<innerHeight-38 &&
                    [1,2,3,4].every(i=>!$('baseD'+i).disabled && $('baseD'+i).offsetWidth>0) && $('baseHalt').offsetWidth>0");
            await Screenshot("control");
            await Check("Live map locked",@"
                tab(6);$('fpRealtime').click();
                $('mvXto').value='1200';$('mvYto').value='1240';$('mvYto').dispatchEvent(new Event('input'));
                return !port && fake && locked && !RouteDesk.active() && !$('mvPanel').hidden &&
                 $('mvX').textContent==='300' && $('mvY').textContent==='350' && ['mvGo','mvOnce','mvD1'].every(id=>$(id).disabled===!document.hasFocus()) && !$('rdBg').offsetWidth && !!$('mvExport').offsetWidth &&
                 !rows.some(r=>r.type==='TX'&&/^(ARM|DRIVE|JOG|SERVO|HOME|RUN)(,|$)/.test(r.msg))");
            await Screenshot("livemap");
            await Check("Live map car and editor",@"
                const ok=$('rdMap').dataset.vehicle==='real' && $('mvState').textContent==='里程在线' && !port;
                $('fpManual').click();tab(5);return ok && $('mvPanel').hidden && !RouteDesk.active() && locked && !port");
            await Check("Lock guard and floating log","$('logs').click();$('logFold').click();let ok=$('logPane').getBoundingClientRect().height<50;$('logFold').click();$('closeLog').click();return ok&&$('logPane').hidden&&locked");
            await Check("Single edit","tab(4);$('c1').value='119';$('c1').dispatchEvent(new Event('change',{bubbles:true}));return pending?.op==='PARAM'&&locked");
            await Task.Delay(240);
            await Check("RAM echo","tab(14);return current[1]===119&&version===1&&locked&&!!$('mtLog').children.length");
            await Screenshot("monitor");
            await Check("Exit demo","$('demo').click();return true");
            await Task.Delay(300);
            await Check("Route","$('nav6').click();$('fpChassis').click();$('bcDemo').click();$('avOpen').click();$('fpThree').click();return !fake && !port && $('avAltDist').textContent==='18,295' && !!$('fpStage').querySelector('canvas') && !$('fpStage').hidden");
            await Screenshot("route");
            await Check("Export","$('avCsv').scrollIntoView({block:'center'});return !$('avCsv').disabled && $('avCsv').offsetWidth>0");
            await Task.Delay(500);
            await core.ExecuteScriptAsync("document.addEventListener('click',e=>{if(e.target instanceof HTMLAnchorElement)window.lastDownload=[e.target.download,navigator.userActivation.isActive,document.hasFocus()]},true)");
            Program.Log(await core.ExecuteScriptAsync("(()=>{window.addEventListener('error',e=>window.csvErr=e.message);$('avCsv').addEventListener('click',()=>window.csvClick=true);const r=$('avCsv').getBoundingClientRect();return [r.x,r.y,document.elementFromPoint(r.left+r.width/2,r.top+r.height/2)?.outerHTML?.slice(0,90)]})()"));
            var csvPoint=await core.ExecuteScriptAsync("(()=>{const r=$('avCsv').getBoundingClientRect();return {x:r.left+r.width/2,y:r.top+r.height/2}})()");
            foreach(string ev in new[]{"mousePressed","mouseReleased"})
                await core.CallDevToolsProtocolMethodAsync("Input.dispatchMouseEvent",csvPoint.TrimEnd('}')+
                    ",\"type\":\""+ev+"\",\"button\":\"left\",\"clickCount\":1}");
            await Task.Delay(400);
            Program.Log(await core.ExecuteScriptAsync("[window.csvClick,window.csvErr,document.visibilityState,window.lastDownload]"));
            if(await Task.WhenAny(saved.Task,Task.Delay(20000))!=saved.Task)throw new Exception("CSV export timed out");
            if(File.ReadAllLines(await saved.Task).Length!=9)throw new Exception("Unexpected CSV");
            await Check("Workspace open","if(port||opening||closing||fake||ready||!locked)return false;$('wsOpen').click();return $('wsDialog').open&&!$('wsExport').disabled");
            await Screenshot("workspace");
            var jsonSaved=new TaskCompletionSource<string>();
            EventHandler<CoreWebView2DownloadStartingEventArgs> watchJson=(sender,e)=>{
                if(!String.Equals(Path.GetExtension(e.ResultFilePath),".json",StringComparison.OrdinalIgnoreCase))return;
                var op=e.DownloadOperation;
                op.StateChanged+=delegate{
                    if(op.State==CoreWebView2DownloadState.Completed)jsonSaved.TrySetResult(op.ResultFilePath);
                    if(op.State==CoreWebView2DownloadState.Interrupted)jsonSaved.TrySetException(new IOException(op.InterruptReason.ToString()));
                };
            };
            string payload;
            core.DownloadStarting+=watchJson;
            try
            {
                // Send a real pointer gesture to the isolated WebView. Two script-only
                // clicks in a row are blocked as multiple automatic downloads.
                await Check("Workspace export","return !$('wsExport').disabled && $('wsExport').getBoundingClientRect().width>0");
                string point=await core.ExecuteScriptAsync("(()=>{const r=$('wsExport').getBoundingClientRect();return {x:r.left+r.width/2,y:r.top+r.height/2}})()");
                foreach(string kind in new[]{"mousePressed","mouseReleased"})
                {
                    var location=point.TrimEnd('}');
                    await core.CallDevToolsProtocolMethodAsync("Input.dispatchMouseEvent",location+
                        ",\"type\":\""+kind+"\",\"button\":\"left\",\"clickCount\":1}");
                }
                if(await Task.WhenAny(jsonSaved.Task,Task.Delay(20000))!=jsonSaved.Task)throw new Exception("Workspace export timed out");
                string jsonPath=await jsonSaved.Task;
                if(!String.Equals(Path.GetDirectoryName(jsonPath),Program.TestDir,StringComparison.OrdinalIgnoreCase)||
                    !Path.GetFileName(jsonPath).StartsWith("export-",StringComparison.Ordinal)||Path.GetExtension(jsonPath)!=".json")
                    throw new Exception("Unexpected workspace export path");
                payload=Convert.ToBase64String(File.ReadAllBytes(jsonPath));
                await Check("Workspace JSON","const w=JSON.parse(new TextDecoder().decode(Uint8Array.from(atob('"+payload+"'),c=>c.charCodeAt(0)))),s=w.sections;"+
                    "return w.format==='ArmDesk.workspace'&&w.version===1&&!!s&&['route','model','planner','dock','heights','cal','travel','cfg'].every(k=>s[k]!=null)&&Array.isArray(s.cfg)&&s.cfg.length===57&&s.cfg.every(Number.isSafeInteger)");
            }
            finally{core.DownloadStarting-=watchJson;}
            await Check("Workspace close","if($('wsDialog').open)$('wsClose').click();return !$('wsDialog').open&&!port&&!opening&&!closing&&!fake&&!ready&&locked");
            // Simulate a second computer's workspace without opening an OS file picker.
            // Keep this entirely in the temporary self-test profile.
            await Check("Workspace preview",@"
                $('nav5').click();$('wsOpen').click();
                const w=JSON.parse(new TextDecoder().decode(Uint8Array.from(atob('"+payload+@"'),c=>c.charCodeAt(0))));
                const s=w.sections;
                s.planner.grids=[3,11];s.planner.zone=2;
                s.heights.fixtures=[{id:1,x:700,y:500,w:60,d:30,height:125}];s.heights.drop=30;
                s.model[0]=80;s.model[3]=245;s.model[4]=230;
                s.travel.margin=8;s.cfg[6]=-4800;
                const transfer=new DataTransfer();
                transfer.items.add(new File([JSON.stringify(w)],'ArmDesk-工作区-场地试调.json',{type:'application/json'}));
                $('wsFile').files=transfer.files;$('wsFile').dispatchEvent(new Event('change'));return true");
            await Task.Delay(300);
            await Check("Workspace diff",@"
                $('wsMoremodel').click();
                return !$('wsApply').hidden && !$('wsPickcfg').checked && $('wsPickmodel').checked &&
                    !$('wsDetailsmodel').hidden && $('wsDetailsmodel').textContent.includes('245') &&
                    localStorage.getItem('ArmDesk.3D.v1')===null && ArmStudio.wsRead()[0]===76");
            await Screenshot("workspace-compare");
            await Check("Workspace confirm",@"
                $('wsApply').click();if($('wsConfirm').hidden||ArmStudio.wsRead()[0]!==76)return false;
                $('wsConfirm').click();return !$('wsDialog').open && ArmStudio.wsRead()[0]===80 &&
                    JSON.parse(localStorage.getItem('ArmDesk.3D.v1'))[3]===245 && readCfg()[6]===-5000 &&
                    FieldPlan.wsRead().heights.fixtures[0].height===125 && TravelDesk.wsRead().margin===8");
            await Check("Workspace undo",@"
                $('wsOpen').click();$('wsUndo').click();$('wsApply').click();$('wsConfirm').click();
                return !$('wsDialog').open && ArmStudio.wsRead()[0]===76 && localStorage.getItem('ArmDesk.3D.v1')===null &&
                    FieldPlan.wsRead().heights.fixtures.length===0 && TravelDesk.wsRead().margin===5 &&
                    !port && !opening && !closing && !fake && !ready && locked");
            await Check("CAD panel", "$('alertrow').hidden=true;$('cadOpen').click();return !$('cadPanel').hidden&&!$('cadLive').hidden");
            await Check("CAD import",@"
                const dt=new DataTransfer();dt.items.add(new File(['solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 30 0 0\nvertex 0 20 0\nendloop\nendfacet\nendsolid t'],'fixture.stl'));
                $('cadFile').files=dt.files;$('cadFile').dispatchEvent(new Event('change'));return true");
            await Task.Delay(300);
            await Check("CAD size","if($('cadX').textContent!=='30'||$('cadY').textContent!=='0'||$('cadZ').textContent!=='20')return false;$('cadRemove').click();$('cadExit').click();return true");
            string stlPath=Path.Combine(Program.TestDir,"fixture.stl");
            if(File.Exists(stlPath)){
              await Check("CAD binary","$('cadOpen').click();const dt=new DataTransfer();dt.items.add(new File([Uint8Array.from(atob('"+Convert.ToBase64String(File.ReadAllBytes(stlPath))+"'),x=>x.charCodeAt(0))],'示例-法兰.stl'));$('cadFile').files=dt.files;$('cadFile').dispatchEvent(new Event('change'));return true");
              await Task.Delay(350);
              await Check("CAD binary size","if($('cadX').textContent!=='56'||$('cadY').textContent!=='56'||$('cadZ').textContent!=='17')return false;$('zoomIn').click();return true");
              await Screenshot("model");
              await Check("CAD retained","$('cadExit').click();$('cadOpen').click();const ok=!$('cadOptions').hidden;$('cadRemove').click();$('cadExit').click();return ok");
            }
            await Check("Camera", "$('nav10').click();$('camDemo').click();return $('camRes').textContent==='640×480'&&!$('camPhoto').disabled");
            await Screenshot("camera");
            await Check("Mini", "$('camPin').click();return !$('camFloat').hidden&&!$('tab5').hidden");
            await Screenshot("floating");
            await Check("Camera stop", "$('camClose').click();return $('camFloat').hidden&&$('feedStatus').textContent==='未连接'");
            await Check("HEX panel","$('nav11').click();return $('fwProbe').value==='dap'&&$('fwBurn').disabled&&!$('fwRun').checked");
            Program.Log("Tool "+await core.ExecuteScriptAsync("$('fwTool').textContent"));
            string hexPath=Path.Combine(Program.TestDir,"check.hex");
            if(File.Exists(hexPath)){
              byte[] raw=File.ReadAllBytes(hexPath);
              string hash;
              using(var sha=System.Security.Cryptography.SHA256.Create())hash=BitConverter.ToString(sha.ComputeHash(raw)).Replace("-","").ToLowerInvariant();
              ValidateImage(raw,hash);
              await Check("HEX input","const dt=new DataTransfer();dt.items.add(new File([atob('"+Convert.ToBase64String(raw)+"')],'ArmDesk-PC12-PD2-115200.hex'));$('fwInput').files=dt.files;$('fwInput').dispatchEvent(new Event('change'));return true");
              await Task.Delay(450);
              await Check("HEX verified","return $('fwSHA').textContent==='"+hash+"'&&!$('fwMap').hidden&&$('fwBurn').disabled&&!$('fwSafe').checked");
              await Screenshot("firmware");
            await Check("ISP selection",@"$('nav11').click();$('fwProbe').value='uart';$('fwProbe').dispatchEvent(new Event('change'));return !$('fwUart').hidden&&$('fwClock').hidden&&$('fwBurn').disabled");
            await Task.Delay(250);
            await Screenshot("dual");
            await Check("No implicit download",@"return !$('fwCom').value&&!$('fwSafe').checked&&!$('fwRun').checked&&$('fwBurn').disabled&&!FwDesk.busy()");
            await Check("Restore DAP",@"$('fwProbe').value='dap';$('fwProbe').dispatchEvent(new Event('change'));return $('fwUart').hidden&&!$('fwClock').hidden");
            }
            string urlPath=Path.Combine(Program.TestDir,"stream.txt");
            if(File.Exists(urlPath)){
              int testPort=int.Parse(File.ReadAllText(urlPath));
              await Check("MJPEG connect","$('nav10').click();$('camAddress').value='127.0.0.1:"+testPort+"';$('camConnect').click();return true");
              await Task.Delay(1500);
              await Check("MJPEG receive","return $('feedStatus').textContent==='正在接收'&&$('camRes').textContent==='640×480'&&parseFloat($('camFPS').textContent)>0");
              await Check("Freeze","$('camPause').click();return $('feedStatus').textContent==='已定格'");
              await Check("MJPEG disconnect","$('camConnect').click();return $('feedStatus').textContent==='未连接'");
              await Check("MJPEG reconnect","$('camConnect').click();return true");
              await Task.Delay(650);
              await Check("MJPEG resumed","return $('feedStatus').textContent==='正在接收'");
              await Task.Delay(1250);
              await Check("MJPEG link lost","return $('feedStatus').textContent==='未连接'&&$('camDisplay').hidden&&!$('camAddress').disabled");
            }
            if(!LocalStream("http://192.168.0.5:8000/stream")||LocalStream("http://8.8.8.8/stream")||LocalStream("http://localhost/stream"))throw new Exception("camera host filter");
            File.WriteAllText(Path.Combine(Program.TestDir,"dap-check.txt"),ProbeScript(true,"500",true));
            File.WriteAllText(Path.Combine(Program.TestDir,"st-check.txt"),ProbeScript(false,"500",false));
            if(File.Exists(hexPath)){
              await Check("Self-test deny flash","$('nav11').click();$('fwSafe').click();if(!$('fwBurn').disabled)$('fwBurn').click();return true");
              await Task.Delay(300);
              await Check("Flash guard","return !FwDesk.busy()&&!$('connect').disabled&&!$('demo').disabled&&locked");
            }
            if(ProbeScript(true,"500",false).Contains("reset run"))throw new Exception("unexpected reset");
            await Check("Raw port chooser",@"$('nav12').click();$('utOpen').click();return $('nativeDialog').open&&$('nativeTitle').textContent==='打开原始串口'&&$('nativeOpen').disabled");
            await Task.Delay(320);
            await Check("Raw cancel","$('nativeCancel').click();return true");
            await Task.Delay(320);
            await Check("Raw local roundtrip",@"
              $('utLoop').click();$('utDraft').value='ArmDesk 2.20';$('utEnd').value='crlf';$('utDraft').dispatchEvent(new Event('input'));$('utSend').click();
              $('utInputHex').click();$('utDraft').value='AA 55 01 03 00 FE';$('utEnd').value='';$('utDraft').dispatchEvent(new Event('input'));$('utSend').click();
              $('utHex').click();return $('connect').disabled&&$('demo').disabled&&$('utTx').textContent==='20'&&$('utRx').textContent==='20'&&$('utRows').children.length===4");
            await Screenshot("terminal");
            await Check("Raw close","$('utLoop').click();return !TerminalDesk.busy()&&!$('connect').disabled");
            await Check("SW travel",@"
              tab(8);const c=$('pfWorld').querySelector('canvas');
              return !!c&&!!c.offsetWidth&&c.dataset.vehicle==='real'&&c.dataset.parts==='149'&&!port&&!fake&&locked");
            await Screenshot("travel");
            await Check("SW replay",@"
              tab(7);$('rtArm').click();const c=$('rpWorld').querySelector('canvas');
              return !!c&&!!c.offsetWidth&&c.dataset.vehicle==='real'&&c.dataset.parts==='149'&&!port&&!fake&&locked");
            await Screenshot("replay");
            await Check("SW compare",@"
              tab(9);$('calView3d').click();const c=$('calWorld').querySelector('canvas');
              return !!c&&!!c.offsetWidth&&c.dataset.vehicle==='real'&&c.dataset.parts==='149'&&!port&&!fake&&locked");
            await Screenshot("compare");
            await Check("SW planner",@"
              tab(6);$('fpAuto').click();$('fpThree').click();const c=$('fpStage').querySelector('canvas');
              return !!c&&!!c.offsetWidth&&c.dataset.vehicle==='real'&&c.dataset.parts==='149'&&!port&&!fake&&locked");
            await Screenshot("planner");
            await Check("SW dock",@"
              $('fpDock').click();$('dkView0').click();const c=$('dkStage').querySelector('canvas');
              return !!c&&!!c.offsetWidth&&c.dataset.vehicle==='real'&&c.dataset.parts==='149'&&!port&&!fake&&locked");
            await Screenshot("dock");
            await Check("SW height",@"
              $('fpHeight').click();$('dkView0').click();const c=$('dkStage').querySelector('canvas');
              return !!c&&!!c.offsetWidth&&c.dataset.vehicle==='real'&&c.dataset.parts==='149'&&!port&&!fake&&locked");
            await Screenshot("height");
            await Check("No device", "return !port&&!fake&&!ready&&locked&&!working&&!pending");

            if(serial.IsOpen)throw new Exception("Unexpected port");
            Program.Log("PASS desktop self-test");
            Environment.ExitCode=0;
            Close();
        }
    }
}
