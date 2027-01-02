using System;
using System.Drawing;
using System.IO;
using System.Text;
using System.Threading.Tasks;
using System.Windows.Forms;
using Microsoft.Web.WebView2.Core;
using Microsoft.Web.WebView2.WinForms;

namespace ArmDesk
{
    internal sealed partial class MainWindow : Form
    {
        const string Page="https://armdesk.invalid/index.html";
        readonly WebView2 view=new WebView2();
        readonly byte[] document=Program.Read("ArmDesk.html");
        readonly Label splash=new Label();
        readonly TaskCompletionSource<bool> stopped=new TaskCompletionSource<bool>();
        readonly TaskCompletionSource<string> saved=new TaskCompletionSource<string>();
        SerialBridge serial;
        CoreWebView2 core;
        bool loaded,closing,done,started;
        protected override bool ShowWithoutActivation { get { return Program.Test; } }
        public MainWindow()
        {
            Text=Build.Caption;
            Icon=Icon.ExtractAssociatedIcon(Application.ExecutablePath);
            BackColor=Color.FromArgb(245,246,248);
            StartPosition=FormStartPosition.CenterScreen;
            MinimumSize=new Size(640,480);
            var area=Screen.PrimaryScreen.WorkingArea;
            Size=new Size(Math.Min(1520,area.Width),Math.Min(960,area.Height));
            if(Program.Test)
            {
                ShowInTaskbar=false;
                Opacity=0;
                ClientSize=new Size(1440,900);
            }
            else if(area.Width<1650||area.Height<980)WindowState=FormWindowState.Maximized;
            splash.Text="ArmDesk    ·    正在打开调试台";
            splash.Font=new Font("Microsoft YaHei UI",14);
            splash.TextAlign=ContentAlignment.MiddleCenter;
            splash.ForeColor=Color.FromArgb(36,66,110);
            splash.Dock=DockStyle.Fill;
            view.Dock=DockStyle.Fill;
            view.DefaultBackgroundColor=BackColor;
            Controls.Add(view);Controls.Add(splash);
            Shown+=Start;
            FormClosing+=Exit;
            Deactivate+=delegate{
                if(!closing&&loaded&&serial!=null&&serial.IsOpen) SignalLeave();
            };
        }
        async void SignalLeave()
        {
            try{await core.ExecuteScriptAsync("if(typeof leave==='function')leave()");}catch(Exception){}
        }
        async void Start(object sender,EventArgs args)
        {
            try
            {
                if(Program.Test)Watchdog();
                var environment=await CoreWebView2Environment.CreateAsync(null,Path.Combine(Program.Home,"UserData"),null);
                if(IsDisposed||closing)return;
                await view.EnsureCoreWebView2Async(environment);
                if(IsDisposed||closing)return;
                core=view.CoreWebView2;
                Program.Log("WebView2 "+environment.BrowserVersionString);
                var s=core.Settings;
                s.AreHostObjectsAllowed=false;s.AreDevToolsEnabled=false;
                s.AreDefaultContextMenusEnabled=false;s.AreBrowserAcceleratorKeysEnabled=false;
                s.IsStatusBarEnabled=false;s.IsSwipeNavigationEnabled=false;
                s.IsGeneralAutofillEnabled=false;s.IsPasswordAutosaveEnabled=false;
                s.IsWebMessageEnabled=true;s.IsZoomControlEnabled=false;
                view.AllowExternalDrop=false;
                serial=new SerialBridge(Post);
                core.NewWindowRequested+=(o,e)=>e.Handled=true;
                core.PermissionRequested+=(o,e)=>e.State=CoreWebView2PermissionState.Deny;
                core.NavigationStarting+=(o,e)=>{
                    if(started||e.Uri!=Page)e.Cancel=true;
                    else started=true;
                };
                core.AddWebResourceRequestedFilter("*",CoreWebView2WebResourceContext.All,CoreWebView2WebResourceRequestSourceKinds.All);
                core.WebResourceRequested+=(o,e)=>{
                    if(e.Request.Uri==Page&&e.ResourceContext==CoreWebView2WebResourceContext.Document)
                        e.Response=environment.CreateWebResourceResponse(new MemoryStream(document,false),200,"OK",
                            "Content-Type: text/html; charset=utf-8\r\nCache-Control: no-store\r\nContent-Security-Policy: default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data: blob:; connect-src 'none'; object-src 'none'; frame-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'");
                    else if(!e.Request.Uri.StartsWith("blob:",StringComparison.Ordinal)&&!e.Request.Uri.StartsWith("data:",StringComparison.Ordinal))
                        e.Response=environment.CreateWebResourceResponse(null,403,"Forbidden","");
                };
                core.WebMessageReceived+=OnMessage;
                core.DownloadStarting+=Download;
                core.NavigationCompleted+=Ready;
                core.ProcessFailed+=(o,e)=>{
                    if(e.ProcessFailedKind==CoreWebView2ProcessFailedKind.BrowserProcessExited||
                       e.ProcessFailedKind==CoreWebView2ProcessFailedKind.RenderProcessExited)
                        Fatal(new Exception("显示组件已退出。若已连接设备，请立即确认实车已停稳。"));
                };
                core.Navigate(Page);
            }
            catch(Exception ex){Fatal(ex);}
        }
        void Fatal(Exception ex)
        {
            if(done||IsDisposed)return;
            done=true;
            if(serial!=null)serial.Dispose();
            Program.Fail(ex);Close();
        }
        void OnMessage(object sender,CoreWebView2WebMessageReceivedEventArgs e)
        {
            if(e.Source!=Page||done)return;
            string message;
            try{message=e.TryGetWebMessageAsString();}catch(Exception){return;}
            if(message=="shutdown-done"){stopped.TrySetResult(true);return;}
            if(String.IsNullOrEmpty(message))return;
            if((Program.Test||closing||flashing)&&message.Contains("|open|")){Post(message.Split('|')[0]+"|err|当前无法连接");return;}
            if(message.StartsWith("tools|",StringComparison.Ordinal)){
                if(message.Length<=3500000)ToolMessage(message);
                return;
            }
            serial.Handle(message);
        }
        void Post(string message)
        {
            if(!IsHandleCreated||IsDisposed)return;
            BeginInvoke((Action)delegate{
                if(!done&&!IsDisposed&&core!=null)
                    try{core.PostWebMessageAsString(message);}catch(Exception ex){Fatal(ex);}
            });
        }
        async void Ready(object sender,CoreWebView2NavigationCompletedEventArgs e)
        {
            if(loaded||done)return;
            try
            {
                if(!e.IsSuccess)throw new IOException("本地页面加载失败 "+e.WebErrorStatus);
                loaded=true;
                splash.Visible=false;if(!Program.Test)view.Focus();
                if(Program.Test)await SelfTest();
                else await core.ExecuteScriptAsync("tab(13)");
            }
            catch(Exception ex){Fatal(ex);}
        }
        void Download(object sender,CoreWebView2DownloadStartingEventArgs e)
        {
            var name=Path.GetFileName(e.ResultFilePath); if(Program.Test)Program.Log("Download "+name);
            string ext=Path.GetExtension(name).ToLowerInvariant();
            if(!name.StartsWith("ArmDesk-",StringComparison.OrdinalIgnoreCase)||
                !(ext==".log"||ext==".csv"||ext==".json"||ext==".png")){e.Cancel=true;return;}
            var def=e.GetDeferral();
            BeginInvoke((Action)delegate{
                try
                {
                    string dest=null;
                    if(Program.Test)
                        dest=Path.Combine(Program.TestDir,"export-"+Guid.NewGuid().ToString("N")+ext);
                    else using(var dlg=new SaveFileDialog())
                    {
                        dlg.FileName=name;dlg.DefaultExt=ext.TrimStart('.');
                        dlg.Filter=ext.TrimStart('.').ToUpperInvariant()+" 文件|*"+ext;
                        dlg.OverwritePrompt=true;dlg.RestoreDirectory=true;
                        if(dlg.ShowDialog(this)==DialogResult.OK&&Path.GetExtension(dlg.FileName).Equals(ext,StringComparison.OrdinalIgnoreCase))
                            dest=dlg.FileName;
                    }
                    if(dest==null){e.Cancel=true;return;}
                    e.ResultFilePath=dest;e.Handled=true;
                    var op=e.DownloadOperation;
                    op.StateChanged+=delegate{
                        if(op.State==CoreWebView2DownloadState.Completed)saved.TrySetResult(dest);
                        if(op.State==CoreWebView2DownloadState.Interrupted)
                        {
                            if(Program.Test)saved.TrySetException(new IOException(op.InterruptReason.ToString()));
                            else if(!closing)MessageBox.Show(this,"导出未完成，请检查目标文件是否被占用。","ArmDesk");
                        }
                    };
                }
                catch(Exception ex){e.Cancel=true;if(Program.Test)saved.TrySetException(ex);}
                finally{def.Complete();}
            });
        }
        async void Exit(object sender,FormClosingEventArgs e)
        {
            if(done)return;
            if(flashing){e.Cancel=true;return;}
            CloseCamera();
            if(closing){e.Cancel=true;return;}
            closing=true;
            if(!loaded||core==null){done=true;return;}
            e.Cancel=true;
            try
            {
                core.PostWebMessageAsString("shutdown");
                await Task.WhenAny(stopped.Task,Task.Delay(1800));
                if(Program.Test)Program.Log(stopped.Task.IsCompleted?"SHUTDOWN OK":"SHUTDOWN TIMEOUT");
            }
            catch(Exception){}
            done=true;
            if(!IsDisposed)BeginInvoke((Action)Close);
        }
        protected override void Dispose(bool disposing)
        {
            if(disposing)CloseCamera();
            if(disposing&&serial!=null){serial.Dispose();serial=null;}
            base.Dispose(disposing);
        }
        async void Watchdog()
        {
            await Task.Delay(69000);
            if(!done&&!IsDisposed)Fatal(new TimeoutException("Self-test timed out"));
        }
    }
}

