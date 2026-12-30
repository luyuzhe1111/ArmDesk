using System;
using System.IO;
using System.Collections.Generic;
using ArmDesk;

// A protocol peer in memory. This test does not enumerate or open physical ports.
class IspLoopback {
    readonly Queue<int> answers=new Queue<int>();
    readonly byte[] flash=new byte[524288];
    string mode,stage="sync";
    int cmd,address,eraseCount,writeCount,verifyCount,goCount;
    static void Assert(bool ok) { if(!ok)throw new Exception("ISP assertion failed"); }
    void Answer(params int[] bytes){foreach(int b in bytes)answers.Enqueue(b);}
    int Read(int ms){if(mode=="timeout")throw new TimeoutException();return answers.Dequeue();}
    void Write(byte[] a) {
        Assert(answers.Count==0);
        if(stage=="sync"){
            Assert(a.Length==1&&a[0]==127);Answer(121);stage="cmd";return;
        }
        if(stage=="cmd"){
            Assert(a.Length==2&&(a[0]^a[1])==255);cmd=a[0];Answer(121);
            if(cmd==0)Answer(5,49,2,17,49,mode=="unsupported"?67:68,33,121);
            else if(cmd==2)Answer(1,4,mode=="wrongID"?18:19,121);
            else if(cmd==68)stage="erase";
            else if(cmd==17||cmd==49||cmd==33)stage="address";
            else throw new Exception("Unknown command");
            return;
        }
        if(stage=="count"){
            Assert(a.Length==2&&(a[0]^a[1])==255);Answer(121);
            if(address==0x1fff7a20){
                Assert(a[0]==3);Answer(0,0,0,mode=="wrongSize"?4:2);
            }else{
                Assert(a[0]==255&&writeCount==3);verifyCount++;
                int offset=address-0x08000000;
                for(int i=0;i<256;i++)Answer(flash[offset+i]^(mode=="badVerify"&&i==4?1:0));
            }
            stage="cmd";return;
        }
        int sum=0;foreach(byte b in a)sum^=b;Assert(sum==0);
        if(stage=="erase"){
            Assert(BitConverter.ToString(a)=="00-01-00-00-00-02-03");
            eraseCount++;Answer(mode=="badErase"?31:121);stage="cmd";return;
        }
        if(stage=="address"){
            Assert(a.Length==5);
            address=a[0]<<24|a[1]<<16|a[2]<<8|a[3];
            if(cmd==33){
                Assert(verifyCount==3&&address==0x08000000);
                goCount++;Answer(mode=="badGo"?31:121);stage="cmd";
            }else {Answer(121);stage=cmd==17?"count":"data";}
            return;
        }
        Assert(stage=="data"&&a.Length==258&&a[0]==255&&eraseCount==1);
        Assert(address==0x08000000+new int[]{32768,256,0}[writeCount]);
        Array.Copy(a,1,flash,address-0x08000000,256);
        writeCount++;Answer(mode=="badWrite"?31:121);stage="cmd";
    }
    void Run(string test){
        mode=test;
        var image=new SerialIsp.Image{Bytes=new byte[524288],Used=new bool[524288]};
        foreach(int n in new int[]{0,1,256,257,32773}){image.Used[n]=true;image.Bytes[n]=(byte)(n+11);}
        bool ok=false;
        try{new SerialIsp(Write,Read,s=>{}).Program(image,test!="stay");ok=true;}
        catch(IOException){}catch(TimeoutException){}
        Assert(ok==(mode=="pass"||mode=="stay"));
        Assert(goCount==(mode=="pass"||mode=="badGo"?1:0));
        if(mode=="wrongID"||mode=="wrongSize"||mode=="unsupported"||mode=="timeout")Assert(eraseCount==0&&writeCount==0);
        if(ok)Assert(verifyCount==3&&flash[0]==11&&flash[32773]==16&&flash[2]==255);
        Console.WriteLine("PASS "+mode);
    }
    public static void Main(){
        Assert(SerialIsp.ValidRoute("COM3,115200","COM5")&&!SerialIsp.ValidRoute("COM3,115200","COM3"));
        Assert(!SerialIsp.ValidRoute("COM3,115200","com3")&&!SerialIsp.ValidRoute("COM3,0","COM5"));
        foreach(string scenario in new[]{"pass","stay","timeout","wrongID","wrongSize","unsupported","badErase","badWrite","badVerify","badGo"})
            new IspLoopback().Run(scenario);
    }
}
