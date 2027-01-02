using System;
using System.Drawing;
using System.IO;
using System.Reflection;
using System.Text;
using System.Windows.Forms;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Diagnostics;

[assembly: AssemblyTitle("ArmDesk · 工训调试台")]
[assembly: AssemblyDescription("ArmDesk Windows 桌面版")]
[assembly: AssemblyProduct("ArmDesk")]
[assembly: AssemblyCompany("ArmDesk")]
[assembly: ComVisible(false)]
namespace ArmDesk
{
    internal static class Program
    {
        internal static bool Test;
        internal static string Home, TestDir;
        internal static byte[] Read(string name)
        {
            using (Stream s = Assembly.GetExecutingAssembly().GetManifestResourceStream(name))
            using (MemoryStream bytes = new MemoryStream())
            {
                if (s == null) throw new FileNotFoundException("缺少程序组件", name);
                s.CopyTo(bytes);
                return bytes.ToArray();
            }
        }
        internal static void Log(string text)
        {
            if (Test) File.AppendAllText(Path.Combine(TestDir,"result.txt"),text+Environment.NewLine,Encoding.UTF8);
        }
        private static Assembly Resolve(object sender, ResolveEventArgs e)
        {
            string k = new AssemblyName(e.Name).Name;
            if (k != "Microsoft.Web.WebView2.Core" && k != "Microsoft.Web.WebView2.WinForms") return null;
            return Assembly.Load(Read(k+".dll"));
        }
        private static string Digest(byte[] bytes)
        {
            using (var hash = SHA256.Create()) return BitConverter.ToString(hash.ComputeHash(bytes)).Replace("-","");
        }
        private static string InstallLoader()
        {
            var data=Read("WebView2Loader.dll");
            var expected=Digest(data);
            string folder=Path.Combine(Home,"Runtime",expected.Substring(0,20));
            Directory.CreateDirectory(folder);
            string dest=Path.Combine(folder,"WebView2Loader.dll");
            if(!File.Exists(dest)||Digest(File.ReadAllBytes(dest))!=expected)
            {
                string temp=Path.Combine(folder,Guid.NewGuid().ToString("N")+".tmp");
                try
                {
                    File.WriteAllBytes(temp,data);
                    if(File.Exists(dest)) File.Replace(temp,dest,null); else File.Move(temp,dest);
                }
                finally {if(File.Exists(temp)) File.Delete(temp);}
            }
            if(Digest(File.ReadAllBytes(dest))!=expected)throw new IOException("WebView2 组件校验失败。");
            return folder;
        }
        [STAThread]
        private static int Main(string[] args)
        {
            Test=args.Length==1&&args[0]=="--self-test";
            TestDir=Environment.CurrentDirectory;
            Home=Test?Path.Combine(TestDir,"test-profile"):Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),"ArmDesk-PC12");
            try
            {
                Application.EnableVisualStyles();
                Application.SetCompatibleTextRenderingDefault(false);
                if (Test) Log("START "+Application.ProductVersion);
                bool first;
                using(var instance=new System.Threading.Mutex(true,Test?null:@"Local\ArmDesk.Windows.PC12PD2.218.77CBB39D",out first))
                {
                    if(!first)
                    {
                        MessageBox.Show("ArmDesk 已在运行，请切换到现有窗口。","ArmDesk",MessageBoxButtons.OK,MessageBoxIcon.Information);
                        return 0;
                    }
                    AppDomain.CurrentDomain.AssemblyResolve+=Resolve;
                    Environment.ExitCode=Test?2:0;
                    Run(InstallLoader());
                    GC.KeepAlive(instance);
                }
                return Environment.ExitCode;
            }
            catch(Exception ex){Fail(ex);return 1;}
        }
        internal static void Fail(Exception ex)
        {
            Environment.ExitCode=1;
            if(Test)Log("ERROR "+ex);
            else MessageBox.Show("ArmDesk 无法继续运行。请确认已安装 Microsoft Edge WebView2 运行时，并检查用户目录的写入权限。\n\n"+ex.GetBaseException().Message,
                "ArmDesk",MessageBoxButtons.OK,MessageBoxIcon.Error);
        }
        [MethodImpl(MethodImplOptions.NoInlining)]
        private static void Run(string loader)
        {
            Microsoft.Web.WebView2.Core.CoreWebView2Environment.SetLoaderDllFolderPath(loader);
            using(var window=new MainWindow())Application.Run(window);
        }
    }
}