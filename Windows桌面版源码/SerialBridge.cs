using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Text.RegularExpressions;
using System.Threading;

namespace ArmDesk
{
    // One owner for all device access, including reads and disposal. No asynchronous
    // DataReceived callbacks can post bytes after the close or lost notification.
    internal sealed class SerialBridge : IDisposable
    {
        private static readonly Regex ComName = new Regex(@"\ACOM[1-9][0-9]{0,3}\z", RegexOptions.CultureInvariant);
        private readonly Action<string> post;
        private readonly object gate = new object();
        private readonly Queue<string[]> commands = new Queue<string[]>();
        private readonly byte[] input = new byte[8192];
        private readonly Thread worker;
        private volatile bool stopping;
        private volatile bool opened;
        public volatile bool ReceiveOnly;
        public volatile string MonitorName;
        private SerialPort port;

        public SerialBridge(Action<string> post)
        {
            if (post == null) throw new ArgumentNullException("post");
            this.post = post;
            worker = new Thread(Run) { Name = "ArmDesk Serial", IsBackground = true };
            worker.Start();
        }

        public bool IsOpen { get { return opened; } }

        public void Handle(string message)
        {
            if (stopping || String.IsNullOrEmpty(message)) return;
            int end = message.IndexOf('|');
            long id;
            if (end < 1 || end > 19 ||
                !Int64.TryParse(message.Substring(0, end), NumberStyles.None, CultureInfo.InvariantCulture, out id) ||
                id < 1) return;
            string prefix = message.Substring(0, end);
            if (message.Length > 12000)
            {
                Send(prefix + "|err|串口请求过长");
                return;
            }
            string[] args = message.Split(new[] { '|' }, 5);
            lock (gate)
            {
                if (stopping) return;
                if (commands.Count < 64 || (commands.Count == 64 && args.Length == 2 && args[1] == "close"))
                {
                    commands.Enqueue(args);
                    Monitor.Pulse(gate);
                    return;
                }
            }
            Send(prefix + "|err|串口请求过多");
        }

        private void Send(string message)
        {
            if (stopping) return;
            try { post(message); }
            catch (InvalidOperationException) { stopping = true; } // The window has closed.
        }

        internal static List<string> Ports()
        {
            List<string> names = new List<string>();
            foreach (string raw in SerialPort.GetPortNames())
            {
                string name = raw.ToUpperInvariant();
                if (ComName.IsMatch(name) && !names.Contains(name)) names.Add(name);
            }
            names.Sort(delegate(string a, string b) {
                return a.Length == b.Length ? String.CompareOrdinal(a, b) : a.Length.CompareTo(b.Length);
            });
            return names;
        }

        private void Run()
        {
            try
            {
                while (!stopping)
                {
                    string[] args = null;
                    lock (gate)
                    {
                        if (commands.Count == 0 && !stopping)
                            Monitor.Wait(gate, port == null ? Timeout.Infinite : 5);
                        if (stopping) break;
                        if (commands.Count > 0) args = commands.Dequeue();
                    }
                    if (args != null) Execute(args);
                    if (port == null || stopping) continue;
                    try
                    {
                        if (!port.IsOpen) throw new IOException();
                        int n = Math.Min(input.Length, port.BytesToRead);
                        if (n > 0)
                        {
                            int read = port.Read(input, 0, n);
                            if (read > 0) Send("0|rx|" + Convert.ToBase64String(input, 0, read));
                        }
                    }
                    catch (TimeoutException) { } // No data before the finite read deadline.
                    catch (Exception)
                    {
                        ClosePort();
                        Send("0|lost|串口已断开，请检查接线和设备状态");
                    }
                }
            }
            finally { ClosePort(); }
        }

        private void Execute(string[] args)
        {
            string id = args[0], op = args[1], result = "";
            try
            {
                if (op == "list" && args.Length == 2)
                    result = String.Join(",", Ports());
                else if (op == "close" && args.Length == 2)
                    ClosePort();
                else if (op == "open" && (args.Length == 4 || (args.Length == 5 && args[4] == "monitor")))
                {
                    int baud;
                    if (ReceiveOnly) { Send(id + "|err|下载中，禁止打开新端口"); return; }
                    if (port != null) { Send(id + "|err|已有打开的串口"); return; }
                    if (!ComName.IsMatch(args[2]) ||
                        !Int32.TryParse(args[3], NumberStyles.None, CultureInfo.InvariantCulture, out baud) ||
                        baud < 1 || baud > 4000000)
                    {
                        Send(id + "|err|串口名称或波特率无效");
                        return;
                    }
                    if (!Ports().Contains(args[2])) { Send(id + "|err|串口已移除，请刷新列表"); return; }
                    port = new SerialPort(args[2], baud, Parity.None, 8, StopBits.One)
                    {
                        Handshake = Handshake.None, DtrEnable = false, RtsEnable = false,
                        ReadBufferSize = 8192, WriteBufferSize = 8192,
                        ReadTimeout = 100, WriteTimeout = 300
                    };
                    port.Open();
                    if (stopping) { ClosePort(); return; }
                    MonitorName = args.Length == 5 ? args[2] : null;
                    opened = true;
                }
                else if (op == "write" && args.Length == 3)
                {
                    if (ReceiveOnly) { Send(id + "|err|下载中，调试口仅接收"); return; }
                    if (port == null) { Send(id + "|err|串口未打开"); return; }
                    byte[] bytes;
                    try { bytes = Convert.FromBase64String(args[2]); }
                    catch (FormatException) { Send(id + "|err|发送数据格式无效"); return; }
                    if (bytes.Length == 0 || bytes.Length > 8192)
                    {
                        Send(id + "|err|发送数据长度无效");
                        return;
                    }
                    port.Write(bytes, 0, bytes.Length);
                }
                else { Send(id + "|err|无效的串口请求"); return; }
                Send(id + "|ok|" + result);
            }
            catch (Exception ex)
            {
                bool lost = op == "write" && opened;
                if (op == "open" || lost) ClosePort();
                string reason = ex is UnauthorizedAccessException ? "串口被占用或没有访问权限" :
                                ex is TimeoutException ? "串口操作超时" :
                                op == "list" ? "无法获取串口列表" :
                                op == "open" ? "无法打开串口，请检查设备和波特率" : "串口写入失败";
                Send(id + "|err|" + reason);
                if (lost) Send("0|lost|" + reason);
            }
        }

        private void ClosePort()
        {
            SerialPort current = port;
            port = null;
            opened = false;
            MonitorName = null;
            if (current != null)
            {
                try { current.Dispose(); }
                catch (Exception) { } // Unplugged drivers may fail when flushing on close.
            }
        }

        public void Dispose()
        {
            lock (gate)
            {
                stopping = true;
                commands.Clear();
                Monitor.Pulse(gate);
            }
            if (Thread.CurrentThread != worker) worker.Join(600);
        }
    }
}
