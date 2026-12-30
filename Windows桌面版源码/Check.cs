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
            await Screenshot("studio");
            await Check("About", "document.querySelector('#brand small').click();if(!$('appAbout').open)return false;$('appAbout').close();return true");
            await Check("WebGL", "return $('viewWarning').hidden && !!document.querySelector('.viewport canvas')");
            await Check("Choose", "$('connect').click();return $('nativeDialog').open && !$('nativePort').value && $('nativeOpen').disabled");
            await Task.Delay(550);
            await Check("List only","return !$('nativeRefresh').disabled && !$('nativePort').value && $('nativeOpen').disabled && !port && tx===0");
            await Screenshot("ports");
            await Check("Cancel","$('nativeCancel').click();return true");
            await Task.Delay(300);
            await Check("Demo","if(port||opening||tx)return false;$('demo').click();return fake");
            await Task.Delay(1000);
            await Check("Simulated link","return fake&&ready&&locked&&current.length===57&&!port");
            await Check("Exit demo","$('demo').click();return true");
            await Task.Delay(300);
            await Check("Route","$('nav6').click();$('fpChassis').click();$('bcDemo').click();$('avOpen').click();$('fpThree').click();return !fake && !port && $('avAltDist').textContent==='18,295' && !!$('fpStage').querySelector('canvas') && !$('fpStage').hidden");
            await Screenshot("route");
            await Check("Export","$('avCsv').click();return true");
            if(await Task.WhenAny(saved.Task,Task.Delay(5000))!=saved.Task)throw new Exception("CSV export timed out");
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
                if(await Task.WhenAny(jsonSaved.Task,Task.Delay(5000))!=jsonSaved.Task)throw new Exception("Workspace export timed out");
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
              await Check("HEX input","const dt=new DataTransfer();dt.items.add(new File([atob('"+Convert.ToBase64String(raw)+"')],'ArmDesk-PC67-115200.hex'));$('fwInput').files=dt.files;$('fwInput').dispatchEvent(new Event('change'));return true");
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
              $('utLoop').click();$('utDraft').value='ArmDesk 2.13';$('utEnd').value='crlf';$('utDraft').dispatchEvent(new Event('input'));$('utSend').click();
              $('utInputHex').click();$('utDraft').value='AA 55 01 03 00 FE';$('utEnd').value='';$('utDraft').dispatchEvent(new Event('input'));$('utSend').click();
              $('utHex').click();return $('connect').disabled&&$('demo').disabled&&$('utTx').textContent==='20'&&$('utRx').textContent==='20'&&$('utRows').children.length===4");
            await Screenshot("terminal");
            await Check("Raw close","$('utLoop').click();return !TerminalDesk.busy()&&!$('connect').disabled");
            await Check("No device", "return !port&&!fake&&!ready&&locked&&!working&&!pending");

            if(serial.IsOpen)throw new Exception("Unexpected port");
            Program.Log("PASS desktop self-test");
            Environment.ExitCode=0;
            Close();
        }
    }
}
