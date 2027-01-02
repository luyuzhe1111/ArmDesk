using System;
using System.IO;
using System.Net;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Runtime.InteropServices;
using System.Collections.Generic;
using System.Windows.Forms;

namespace ArmDesk {
 internal sealed partial class MainWindow {
    static string B64(string s){return Convert.ToBase64String(Encoding.UTF8.GetBytes(s));}
    volatile Feed camera;
    bool cadReading;
    sealed class Feed {
        public int Token,Pending;
        public HttpWebRequest Request;
    }
    void CloseCamera(){
        Feed f=camera;camera=null;
        if(f!=null)try{f.Request.Abort();}catch{}
    }
    void ToolMessage(string message){
        if(closing||done)return;
        string[] a=message.Split('|');
        int id;
        if(a[1]=="sw"){GetSW();return;}
        if(a[1]=="tools"){FindTools(false);return;}
        if(a[1]=="ports"){
            try{Fw("ports",String.Join(",",SerialBridge.Ports()));}catch{Fw("ports","");}
            return;
        }
        if(a[1]=="picker"){if(!Program.Test&&!flashing&&(!serial.IsOpen||serial.MonitorName!=null))FindTools(true);return;}
        if(a[1]=="flash"){Flash(a);return;}
        if(a.Length<3||!int.TryParse(a[2],out id)||id<1)return;
        if(a[1]=="camera"&&a.Length==4){OpenCamera(id,a[3]);return;}
        Feed f=camera;
        if(f==null||f.Token!=id)return;
        if(a[1]=="cameraNext")Interlocked.Exchange(ref f.Pending,0);
        if(a[1]=="cameraStop")CloseCamera();
    }
    static bool LocalStream(string path){
        Uri u;IPAddress ip;
        if(path.Length>100||!Uri.TryCreate(path,UriKind.Absolute,out u)||u.Scheme!="http"||
           u.AbsolutePath!="/stream"||u.Port<1||u.Query!=""||u.Fragment!=""||u.UserInfo!=""||
           !IPAddress.TryParse(u.Host,out ip)||ip.AddressFamily!=System.Net.Sockets.AddressFamily.InterNetwork)return false;
        byte[] b=ip.GetAddressBytes();
        return ip.Equals(IPAddress.Loopback)||b[0]==10||(b[0]==172&&b[1]>=16&&b[1]<=31)||(b[0]==192&&b[1]==168);
    }
    void OpenCamera(int id,string path){
        CloseCamera();
        if(!LocalStream(path)||(Program.Test&&!path.StartsWith("http://127.0.0.1:",StringComparison.Ordinal))){
           Post("camera|"+id+"|err|"+B64("请输入局域网相机地址。"));return;
        }
        var req=(HttpWebRequest)WebRequest.Create(path);
        req.Proxy=null;req.AllowAutoRedirect=false;req.KeepAlive=false;
        req.ReadWriteTimeout=4500;req.Timeout=4500;req.Accept="multipart/x-mixed-replace, image/jpeg";
        var f=new Feed{Token=id,Request=req};camera=f;
        Task.Run(()=>ReadFrames(f));
    }
    void ReadFrames(Feed f){
        string prefix="camera|"+f.Token+"|";
        try{
          using(var resp=(HttpWebResponse)f.Request.GetResponse()){
            if(resp.StatusCode!=HttpStatusCode.OK||(!resp.ContentType.StartsWith("multipart/",StringComparison.OrdinalIgnoreCase)&&
               !resp.ContentType.StartsWith("image/jpeg",StringComparison.OrdinalIgnoreCase)))throw new InvalidDataException();
            using(var input=resp.GetResponseStream()){
              // Delimiter scan also works with firmware versions omitting Content-Length.
              byte[] jpeg=new byte[2097152],buf=new byte[32768];
              int n=0,prev=0,k;
              while(camera==f&&(k=input.Read(buf,0,buf.Length))>0){
                for(int i=0;i<k;i++){
                  byte v=buf[i];
                  if(n==0){
                    if(prev==255&&v==216){jpeg[0]=255;jpeg[1]=216;n=2;}
                  }else{
                    if(n==jpeg.Length)throw new InvalidDataException();
                    jpeg[n++]=v;
                    if(prev==255&&v==217){
                      if(camera==f&&Interlocked.Exchange(ref f.Pending,1)==0)
                        Post(prefix+"jpg|"+Convert.ToBase64String(jpeg,0,n));
                      n=0;
                    }
                  }
                  prev=v;
                }
              }
            }
          }
        }catch(Exception){}
        if(camera==f)Post(prefix+"err|"+B64("图传已中断。请核对同一 Wi-Fi、相机 IP、端口和 /stream 推流。"));
    }

    // Read-only bridge. Never start, save, switch, rebuild or close a CAD document.
    static void Tessellate(dynamic doc,double[] m,List<float> xyz){
       float[] a=doc.GetTessTriangles(true) as float[];
       if(a==null||a.Length==0||a.Length%9!=0||a.Length+xyz.Count>7200000)
          throw new InvalidDataException("网格缺失或超过 80 万面。请在 SW 中降低精度并导出 STL。");
       for(int i=0;i<a.Length;i+=3){
          for(int j=0;j<3;j++){
            double v=m==null?a[i+j]:m[12]*(a[i]*m[j]+a[i+1]*m[3+j]+a[i+2]*m[6+j])+m[9+j];
            xyz.Add((float)(1000*v));
          }
       }
    }
    static string SnapshotSW(){
       dynamic app;
       try{app=Marshal.GetActiveObject("SldWorks.Application");}
       catch{throw new InvalidDataException("请先启动 SOLIDWORKS 并打开已保存的零件或装配体，也可直接导入 STL。");}
       dynamic doc=app.ActiveDoc;
       if(doc==null)throw new InvalidDataException("请先打开需要读取的模型。");
       string name=Path.GetFileName((string)doc.GetPathName());
       string ext=Path.GetExtension(name).ToLowerInvariant();
       List<float> xyz=new List<float>();
       if(ext==".sldprt")Tessellate(doc,null,xyz);
       else if(ext==".sldasm"){
         object[] comps=doc.GetComponents(false) as object[];
         if(comps==null)throw new InvalidDataException("装配体没有已解析的组件。");
         foreach(dynamic comp in comps){
           if(comp.IsSuppressed()||comp.IsHidden(true))continue;
           dynamic part=comp.GetModelDoc2();
           if(part==null)throw new InvalidDataException("有未解析的组件，请先在 SOLIDWORKS 中完全解析或导出 STL。");
           string file=part.GetPathName();
           if(file.EndsWith(".sldasm",StringComparison.OrdinalIgnoreCase))continue;
           if(!file.EndsWith(".sldprt",StringComparison.OrdinalIgnoreCase)||
              (string)part.ConfigurationManager.ActiveConfiguration.Name!=(string)comp.ReferencedConfiguration)
              throw new InvalidDataException("存在虚拟组件或非活动配置，请从 SOLIDWORKS 导出整个装配体的 STL。");
           double[] matrix=comp.Transform2.ArrayData as double[];
           if(matrix==null||matrix.Length<13)throw new InvalidDataException("组件变换不可用，请导出 STL。");
           Tessellate(part,matrix,xyz);
         }
       }else throw new InvalidDataException("请在 SOLIDWORKS 中打开已保存的 SLDPRT 或 SLDASM。");
       if(xyz.Count==0)throw new InvalidDataException("没有可见零件，请检查装配体。");
       byte[] data=new byte[xyz.Count*4];Buffer.BlockCopy(xyz.ToArray(),0,data,0,data.Length);
       return "sw|ok|"+B64(name)+"|"+Convert.ToBase64String(data);
    }
    async void GetSW(){
       if(cadReading)return;
       cadReading=true;
       try{
          if(Program.Test)throw new InvalidDataException("自测模式不读取用户模型。");
          var task=Task.Run(()=>SnapshotSW());
          if(await Task.WhenAny(task,Task.Delay(30000))!=task)
             throw new InvalidDataException("SOLIDWORKS 响应超时，请检查弹窗或导入 STL。");
          Post(await task);
       }catch(Exception e){
          Post("sw|err|"+B64(e is InvalidDataException?e.Message:"读取失败，请检查 SOLIDWORKS 状态，或另存为 STL 后导入。"));
       }finally{cadReading=false;}
    }
 }
}
