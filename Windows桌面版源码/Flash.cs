using System;
using System.Diagnostics;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading.Tasks;
using System.Windows.Forms;
using System.Security.Cryptography;
using System.Collections.Generic;

namespace ArmDesk {
 internal sealed partial class MainWindow {
   bool flashing;
   string ocd,scripts;
   void Fw(string kind,string msg){Post("fw|"+kind+"|"+B64(msg));}
   static bool HasScripts(string p){
      return File.Exists(Path.Combine(p,@"interface\cmsis-dap.cfg"))&&
             File.Exists(Path.Combine(p,@"target\stm32f4x.cfg"));
   }
   bool UseTool(string exe){
      if(!File.Exists(exe)||!Path.GetFileName(exe).Equals("openocd.exe",StringComparison.OrdinalIgnoreCase))return false;
      string bin=Path.GetDirectoryName(exe);
      var dirs=new List<string>{Path.Combine(bin,@"..\share\openocd\scripts"),Path.Combine(bin,@"..\scripts"),Path.Combine(bin,"scripts")};
      for(var d=new DirectoryInfo(bin);d!=null;d=d.Parent){
        if(!d.Name.Equals("plugins",StringComparison.OrdinalIgnoreCase))continue;
        foreach(var folder in d.GetDirectories("com.st.stm32cube.ide.mcu.debug.openocd_*"))
          dirs.Add(Path.Combine(folder.FullName,@"resources\openocd\st_scripts"));
        break;
      }
      foreach(var p in dirs)if(HasScripts(p)){ocd=Path.GetFullPath(exe);scripts=Path.GetFullPath(p);return true;}
      return false;
   }
   void FindTools(bool choose){
     try{
       if(choose){
         using(var dlg=new OpenFileDialog{Title="选择可信安装中的 openocd.exe",Filter="OpenOCD|openocd.exe",RestoreDirectory=true}){
           if(dlg.ShowDialog(this)!=DialogResult.OK)return;
           if(!UseTool(dlg.FileName)){
             using(var f=new FolderBrowserDialog{Description="选择包含 interface 和 target 的 OpenOCD scripts 文件夹"}){
               if(f.ShowDialog(this)!=DialogResult.OK)return;
               if(!HasScripts(f.SelectedPath)||!Path.GetFileName(dlg.FileName).Equals("openocd.exe",StringComparison.OrdinalIgnoreCase))
                 throw new InvalidDataException("缺少 openocd.exe、CMSIS-DAP 或 F4 脚本。");
               ocd=dlg.FileName;scripts=f.SelectedPath;
             }
           }
         }
       }else{
         foreach(string root in new[]{@"D:\cube_hal",@"C:\ST",@"D:\ST",Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles),"STMicroelectronics")}){
           if(!Directory.Exists(root))continue;
           foreach(string ide in Directory.GetDirectories(root,"STM32CubeIDE*")){
             foreach(string sub in new[]{@"STM32CubeIDE\plugins","plugins"}){
               string folder=Path.Combine(ide,sub);
               if(!Directory.Exists(folder))continue;
               foreach(string tool in Directory.GetDirectories(folder,"com.st.stm32cube.ide.mcu.externaltools.openocd.*")){
                 if(UseTool(Path.Combine(tool,@"tools\bin\openocd.exe")))break;
               }
               if(ocd!=null)break;
             }
             if(ocd!=null)break;
           }
           if(ocd!=null)break;
         }
       }
       Fw(ocd==null?"missing":"tool",ocd??"请点「选择工具」指定 openocd.exe。");
     }catch(Exception ex){ocd=scripts=null;Fw("missing",ex.Message);}
   }
   static SerialIsp.Image ValidateImage(byte[] data,string digest){
      if(data.Length>2500000)throw new InvalidDataException("文件太大。");
      using(var hash=SHA256.Create()){
         string d=BitConverter.ToString(hash.ComputeHash(data)).Replace("-","").ToLowerInvariant();
         if(d!=digest)throw new InvalidDataException("固件摘要不一致。");
      }
      var payload=new byte[524288];var hit=new bool[payload.Length];
      long high=0;bool eof=false,entry=false;
      foreach(string line in Encoding.ASCII.GetString(data).Split(new[]{'\r','\n'},StringSplitOptions.RemoveEmptyEntries)){
        if(eof||line.Length>521||!Regex.IsMatch(line,@"\A:(?:[a-fA-F0-9]{2}){5,260}\z"))throw new InvalidDataException("HEX 记录无效。");
        var a=new byte[line.Length/2];int sum=0;
        for(int i=0;i<a.Length;i++){a[i]=Convert.ToByte(line.Substring(1+i*2,2),16);sum+=a[i];}
        int n=a[0],addr=a[1]*256+a[2],kind=a[3];
        if(n!=a.Length-5||sum%256!=0)throw new InvalidDataException("HEX 数据校验出错。");
        if(kind==0){
           long at=high+addr-0x08000000;
           if(n<1||at<0||at+n>hit.Length||addr+n>65536)throw new InvalidDataException("HEX 写入地址超出主程序区。");
           for(int i=0;i<n;i++){
             if(hit[at+i])throw new InvalidDataException("数据地址重复。");
             payload[at+i]=a[4+i];hit[at+i]=true;
           }
        }else if(kind==1&&addr==0&&n==0)eof=true;
        else if((kind==2||kind==4)&&addr==0&&n==2)high=(a[4]*256L+a[5])*(kind==2?16:65536);
        else if((kind==3||kind==5)&&n==4&&addr==0&&!entry)entry=true;
        else throw new InvalidDataException("不支持的 HEX 记录。");
      }
      if(!eof||Array.IndexOf(hit,false,0,8)>=0)throw new InvalidDataException("缺少结束记录或中断向量表。");
      uint sp=BitConverter.ToUInt32(payload,0),reset=BitConverter.ToUInt32(payload,4);
      long pc=reset-0x08000001L;
      if(sp%4!=0||!(sp>0x20000000&&sp<=0x20020000||sp>0x10000000&&sp<=0x10010000)||
         reset%2!=1||pc<8||pc+1>=hit.Length||!hit[pc]||!hit[pc+1])
         throw new InvalidDataException("无法确认 F407 程序入口。");
      return new SerialIsp.Image{Bytes=payload,Used=hit};
   }
   // No user-supplied filenames in Tcl. The same debug session checks the device,
   // writes the file and verifies it before any optional reset-run.
   static string ProbeScript(bool dap,string clock,bool run){
      if(!Regex.IsMatch(clock,@"\A(100|500|1000|2000)\z"))throw new InvalidDataException("无效的 SWD 频率。");
      return "gdb_port disabled\ntcl_port disabled\ntelnet_port disabled\n"+
         (dap?"source [find interface/cmsis-dap.cfg]\ntransport select swd\n":
              "source [find interface/stlink-dap.cfg]\ntransport select dapdirect_swd\n")+
         "source [find target/stm32f4x.cfg]\nadapter speed "+clock+@"
proc armdesk_program {} {
  init
  halt 3000
  set chip [lindex [stm32f4x.cpu read_memory 0xE0042000 32 1] 0]
  set size [lindex [stm32f4x.cpu read_memory 0x1FFF7A22 16 1] 0]
  if {($chip & 0xfff) != 0x413 || $size != 512} {error {Target mismatch: expected 0x413, 512 KiB}}
  echo ARMDESK_TARGET_OK
  reset init
  flash write_image erase image.hex 0 ihex
  echo ARMDESK_WRITTEN
  verify_image image.hex 0 ihex
  echo ARMDESK_VERIFIED
"+(run?"  reset run\n  echo ARMDESK_STARTED\n":"  halt 3000\n  echo ARMDESK_HALTED\n")+@"}
if {[catch {armdesk_program} why]} {
  echo $why
  echo ARMDESK_FAILED
  shutdown error
} else {
  echo ARMDESK_COMPLETE
  shutdown
}
";
   }
   bool ExecuteFlash(byte[] data,string script,bool run){
      string temp=Path.Combine(Path.GetTempPath(),"ArmDesk-"+Guid.NewGuid().ToString("N"));
      Directory.CreateDirectory(temp);
      string file=Path.Combine(temp,"image.hex"),cfg=Path.Combine(temp,"write.cfg");
      try{
        File.WriteAllBytes(file,data);File.WriteAllText(cfg,script,Encoding.ASCII);
        var opts=new ProcessStartInfo(ocd,"-s \""+scripts+"\" -f write.cfg"){
          CreateNoWindow=true,UseShellExecute=false,WorkingDirectory=temp,
          RedirectStandardOutput=true,RedirectStandardError=true,RedirectStandardInput=true
        };
        using(var fwLock=File.Open(file,FileMode.Open,FileAccess.Read,FileShare.Read))
        using(var cfgLock=File.Open(cfg,FileMode.Open,FileAccess.Read,FileShare.Read))
        using(var proc=new Process{StartInfo=opts}){
          var markers=new HashSet<string>();int lines=0;
          DataReceivedEventHandler read=(s,e)=>{
            if(String.IsNullOrWhiteSpace(e.Data))return;
            string line=e.Data.Trim();
            lock(markers){
              if(line.StartsWith("ARMDESK_",StringComparison.Ordinal))markers.Add(line);
              if(++lines<350||line.Contains("ARMDESK_"))Fw("log",line.Length<750?line:line.Substring(0,750));
            }
          };
          proc.OutputDataReceived+=read;proc.ErrorDataReceived+=read;
          proc.Start();proc.StandardInput.Close();proc.BeginOutputReadLine();proc.BeginErrorReadLine();
          if(!proc.WaitForExit(180000)){
            try{proc.Kill();proc.WaitForExit();}catch{}
            throw new TimeoutException("下载超时，主板程序状态未知。保持机构断电，检查连接后重新烧录。");
          }
          proc.WaitForExit();
          return proc.ExitCode==0&&!markers.Contains("ARMDESK_FAILED")&&markers.Contains("ARMDESK_TARGET_OK")&&
              markers.Contains("ARMDESK_WRITTEN")&&markers.Contains("ARMDESK_VERIFIED")&&markers.Contains("ARMDESK_COMPLETE")&&
              markers.Contains(run?"ARMDESK_STARTED":"ARMDESK_HALTED");
        }
      }finally{
        try{File.Delete(file);File.Delete(cfg);Directory.Delete(temp,false);}catch{}
      }
   }
async void Flash(string[] a){
     if(flashing)return;
     if(Program.Test||closing||done||a.Length!=8||(serial.IsOpen&&serial.MonitorName==null)){
       Fw("err","当前无法下载。请断开主板协议连接，退出演示。串口助手可以保持监听。");return;
     }
     flashing=true;serial.ReceiveOnly=true;
     try{
       bool uart=a[2]=="uart",dap=a[2]=="dap",run=a[4]=="1";
       if((!uart&&!dap&&a[2]!="st")||(a[4]!="0"&&a[4]!="1")||a[7].Length>3400000)throw new InvalidDataException("下载参数不完整。");
       string script=null,route;
       if(uart){
         if(!SerialIsp.ValidRoute(a[3],serial.MonitorName)||!SerialBridge.Ports().Contains(a[3].Split(',')[0]))
             throw new InvalidDataException("请刷新后选择与调试口不同的有效下载串口。");
         route="串口 ISP · "+a[3].Replace(","," · ")+" bps · 8E1\n确认主板已进入系统引导，使用专用下载口。";
       }else{
         if(!File.Exists(ocd))throw new InvalidDataException("请选择 OpenOCD。");
         script=ProbeScript(dap,a[3],run);
         if(!dap&&!File.Exists(Path.Combine(scripts,@"interface\stlink-dap.cfg")))throw new InvalidDataException("缺少 ST-LINK DAP 配置。");
         route=(dap?"CMSIS-DAP":"ST-LINK")+" · "+a[3]+" kHz\n"+ocd+"\n"+scripts;
       }
       string name=Path.GetFileName(Encoding.UTF8.GetString(Convert.FromBase64String(a[6])));
       byte[] data=Convert.FromBase64String(a[7]);
       var image=await Task.Run(()=>ValidateImage(data,a[5]));
       if((serial.IsOpen&&serial.MonitorName==null)||closing||done||
           await core.ExecuteScriptAsync("!!window.FwDesk?.permitted() && FwDesk.busy()")!="true")
         throw new InvalidOperationException("请断开主板协议连接，确认下载口和调试口独立。");
       string monitor=serial.MonitorName;
       var answer=MessageBox.Show(this,"将擦除所涉及的 Flash 扇区并写入新程序。\n\n"+name+"\nSHA-256  "+a[5]+
          "\nSTM32F407VET6 · "+route+"\n调试串口 · "+(monitor==null?"未连接":monitor+"（仅接收）")+
          "\n\n"+(run?"校验成功后将"+(uart?"跳转":"复位")+"运行，车辆可能立即动作！":"校验后不请求运行。下次复位或上电仍可能启动程序。")+
          "\n请确认只连接了一台目标车、驱动断电、机构已支撑，并已备份原固件。是否继续？",
          "ArmDesk · 确认刷写",MessageBoxButtons.YesNo,MessageBoxIcon.Warning,MessageBoxDefaultButton.Button2);
       if(answer!=DialogResult.Yes){Fw("cancel","已取消，未打开下载器。");return;}
       if(closing||done||serial.MonitorName!=monitor||(serial.IsOpen&&monitor==null))throw new InvalidOperationException("连接状态已改变，下载取消。");
       Fw("log","正在连接下载器并核对芯片系列、Flash 容量…");
       if(uart){
          await Task.Run(()=>SerialIsp.Download(a[3],monitor,image,run,t=>Fw("log",t)));
          Fw("done",run?"校验通过，主板已确认跳转指令。请核对调试口输出并恢复正常启动配置。":"校验通过，未跳转。请恢复正常启动配置，在安全条件下复位。");
       }else{
          bool ok=await Task.Run(()=>ExecuteFlash(data,script,run));
          if(!ok)throw new IOException("未确认完整写入与校验。请保持驱动断电，检查日志、下载器配对与 SWD 接线。");
          Fw("done",run?"校验通过，已发送复位运行指令。请独立确认程序状态。":"校验通过，主控已暂停。下次复位或上电可运行。");
       }
     }catch(Exception ex){Fw("err",ex.Message+" 请保持驱动断电，独立核对主板状态。");}
     finally{serial.ReceiveOnly=false;flashing=false;}
   }
 }
}
