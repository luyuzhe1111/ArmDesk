using System;
using System.IO;
using System.IO.Ports;
using System.Text.RegularExpressions;
using System.Collections.Generic;

namespace ArmDesk {
 // STM32F407 system-memory USART bootloader, ST AN3155. A dedicated port
 // remains open from identification through readback. No mass erase or unlock.
 internal sealed class SerialIsp {
    internal sealed class Image {
        public byte[] Bytes;
        public bool[] Used;
    }
    readonly Action<byte[]> write;
    readonly Func<int,int> read;
    readonly Action<string> log;
    const uint Base=0x08000000;
    static readonly int[] Sectors={0,16384,32768,49152,65536,131072,262144,393216,524288};
    public SerialIsp(Action<byte[]> write, Func<int,int> read, Action<string> log) {
        this.write=write;this.read=read;this.log=log;
    }
    public static bool ValidRoute(string route,string monitor) {
        return Regex.IsMatch(route,@"\ACOM[1-9][0-9]{0,3},(9600|19200|38400|57600|115200)\z") &&
            !String.Equals(route.Split(',')[0],monitor,StringComparison.OrdinalIgnoreCase);
    }
    public static void Download(string route,string monitor,Image image,bool run,Action<string> log) {
        if(!ValidRoute(route,monitor))throw new InvalidDataException("下载串口无效或与调试口重复。");
        var select=route.Split(',');
        using(var port=new SerialPort(select[0],Int32.Parse(select[1]),Parity.Even,8,StopBits.One)){
            port.ReadTimeout=2500;port.WriteTimeout=2500;port.DtrEnable=false;port.RtsEnable=false;
            port.Handshake=Handshake.None;
            port.Open();
            port.DiscardInBuffer();
            var client=new SerialIsp(bytes=>port.Write(bytes,0,bytes.Length),ms=>{
                if(port.ReadTimeout!=ms)port.ReadTimeout=ms;
                return port.ReadByte();
            },log);
            try{client.Program(image,run);}
            catch(TimeoutException){throw new IOException("串口下载超时。请检查目标是否进入系统引导、接线和波特率。保持机构断电，重新确认主板状态。");}
        }
    }
    void Ack(int timeout=2500) {
        int code=read(timeout);
        if(code!=0x79)throw new IOException(code==0x1f?"引导程序拒绝命令，已停止。":"未收到有效 ACK，已停止。");
    }
    void Command(byte cmd){
        write(new byte[]{cmd,(byte)(cmd^255)});Ack();
    }
    // Last byte is the XOR of all preceding bytes.
    void Packet(byte[] a,int timeout=2500){
        byte sum=0;
        for(int i=0;i<a.Length-1;i++)sum^=a[i];
        a[a.Length-1]=sum;write(a);Ack(timeout);
    }
    void Address(uint addr){
        Packet(new byte[]{(byte)(addr>>24),(byte)(addr>>16),(byte)(addr>>8),(byte)addr,0});
    }
    byte[] ReadBytes(int count){
        if(count<1||count>256)throw new InvalidDataException("引导程序返回长度无效。");
        var a=new byte[count];
        for(int i=0;i<count;i++){
            int b=read(2500);
            if(b<0||b>255)throw new EndOfStreamException("串口已断开。");
            a[i]=(byte)b;
        }
        return a;
    }
    byte[] Query(byte cmd){
        Command(cmd);var a=ReadBytes(read(2500)+1);Ack();return a;
    }
    byte[] ReadMemory(uint addr,int n){
        Command(0x11);Address(addr);Command((byte)(n-1));return ReadBytes(n);
    }
    public void Program(Image image,bool start){
        if(image==null||image.Bytes.Length!=524288||image.Used.Length!=524288||!image.Used[0])throw new InvalidDataException("固件未通过校验。");
        log("等待 STM32 系统引导程序，8E1…");
        write(new byte[]{0x7f});Ack();
        var supported=Query(0x00);
        foreach(byte required in new byte[]{0x02,0x11,0x31,0x44,0x21}){
            if(required==0x21&&!start)continue;
            if(supported.Length<2||Array.IndexOf(supported,required,1)<0)throw new IOException("引导程序不支持所需指令，未擦除。");
        }
        var id=Query(2);
        if(id.Length!=2||id[0]!=4||id[1]!=0x13)throw new IOException("芯片 ID 不匹配，未擦除。");
        // Read an aligned word including the Flash size halfword at 0x1FFF7A22.
        var size=ReadMemory(0x1fff7a20,4);
        if(size[2]!=0||size[3]!=2)throw new IOException("无法确认 512 KiB Flash，未擦除。请改用 SWD 下载器。");
        var sectors=new List<int>();var blocks=new List<int>();
        for(int sector=0;sector<8;sector++){
            int before=blocks.Count;
            for(int at=Sectors[sector];at<Sectors[sector+1];at+=256)
                if(Array.IndexOf(image.Used,true,at,256)>=0)blocks.Add(at);
            if(blocks.Count>before)sectors.Add(sector);
        }
        if(sectors.Count==0)throw new InvalidDataException("固件为空。");
        log("芯片系列 0x413 · 512 KiB。将擦除扇区 "+String.Join(", ",sectors));
        var erase=new byte[3+2*sectors.Count];erase[1]=(byte)(sectors.Count-1);
        for(int i=0;i<sectors.Count;i++)erase[3+2*i]=(byte)sectors[i];
        Command(0x44);Packet(erase,45000);
        log("已擦除，开始写入。");
        // Keep the reset vector invalid until all other blocks are written.
        blocks.Reverse();
        for(int i=0;i<blocks.Count;i++){
            int at=blocks[i];var page=new byte[258];page[0]=255;
            for(int j=0;j<256;j++)page[j+1]=image.Used[at+j]?image.Bytes[at+j]:(byte)255;
            Command(0x31);Address(Base+(uint)at);Packet(page,5000);
            if((i+1)%64==0||i+1==blocks.Count)log("写入块 "+(i+1)+" / "+blocks.Count);
        }
        log("逐块回读校验…");
        foreach(int at in blocks){
            var real=ReadMemory(Base+(uint)at,256);
            for(int j=0;j<256;j++)if(real[j]!=(image.Used[at+j]?image.Bytes[at+j]:255))
                throw new IOException("回读不一致，地址 0x"+(Base+at+j).ToString("X8")+"。未请求运行。");
        }
        log("校验通过。");
        if(start){Command(0x21);Address(Base);}
    }
 }
}
