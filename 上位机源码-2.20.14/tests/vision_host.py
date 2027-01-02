"""Compile the actual ArmDesk C receiver, visual controller, VJOG parser/dispatcher and M2 guard against a simulated plant. No hardware access."""
from pathlib import Path
import tempfile, subprocess, shutil, sys, struct, binascii, re, math, csv
here=Path(__file__).resolve().parent
base=Path.cwd() if (Path.cwd()/'STM32').exists() else here.parents[1]
stm=base/'STM32'
def read(p):return (stm/p).read_text('utf-8-sig')
def section(p,a,b):
    t=read(p);i=t.index(a);return t[i:t.index(b,i)]
def obj(p,name):
    t=read(p);i=t.index('} '+name+';');return t[t.rindex('typedef ',0,i):i+len('} '+name+';')]+'\n'
class UART:
    def __init__(self):self.frames=[];self.inbox=b''
    def write(self,f):self.frames.append(f)
    def read(self):b=self.inbox;self.inbox=b'';return b
uart=UART();ns=dict(struct=struct,ser=uart,RING_W=320,RING_H=240,MAT_W=160,MAT_H=160)
exec(section('MaixCAM/main.py','DEBUG_UART_HEX =','def handle_cmd('),ns)
assert ns['_crc16'](b'123456789')==0x29B1
for n in range(260):ns['send_material'](82,81,9,4)
ns['send_material'](-1,-1,0,0);ns['send_ring'](170,90,2);ns['send_ring'](-1,-1,0)
for n,f in enumerate(uart.frames):
    assert len(f)==17 and f[9]==n%256 and f[16]==91 and int.from_bytes(f[14:16],'big')==binascii.crc_hqx(f[:14],0xffff)
assert uart.frames[-3][3:9]==b'\xff\xff\xff\xff\x00\x00' and uart.frames[-1][3:9]==uart.frames[-3][3:9]
uart.inbox=b'bad\xff';assert ns['read_cmd']() is None
uart.inbox=b'\x01\xfe\xff\x08\xfe';assert ns['read_cmd']()==1 and ns['read_cmd']()==8
cfg='\n'.join(t for t in read('Core/Inc/app_config.h').splitlines() if t.startswith('#define ARM_CAMERA_'))
pre=r'''
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <stdarg.h>
#include <string.h>
#define ARM_USE_DCAR_VISION 1
#define DFCOM_UNIT_M 1
#define DFCOM_DEG2RAD(v) ((v)*0.01745329252f)
#define ODOM_MODE_CONTINUOUS 1
#define ODOM_FREQ_50HZ 50
#define MAIX_CAMERA_FRAME_BYTES 17
#define HAL_OK 0
#define ARM_OK 0
#define ARM_BOOT_TEST_PULSES_PER_REV 3200
#define ARM_START_RX 1
#define ARM_MOTOR_TX 2
#define ARM_VISION_FAILED 9
#define TUNER_BAUD 115200U
#define TUNER_DEAD_MS 600U
#define __get_PRIMASK() 0
#define __disable_irq()
#define __set_PRIMASK(x) ((void)x)
#define __HAL_UART_CLEAR_OREFLAG(x) ((void)x)
#define __HAL_DMA_GET_COUNTER(x) (*(x))
#define __HAL_DMA_DISABLE_IT(x,y) ((void)x)
typedef struct { int *hdmarx; } UART_HandleTypeDef;
static int ndtr=128,radio_ndtr=1024,rx_fail;
UART_HandleTypeDef huart1={&ndtr},huart5={&radio_ndtr};
static uint8_t RXbuf1,g_dfcom_unit_mode=2;
static uint32_t ms;
static uint32_t HAL_GetTick(void){return ms;}
static uint32_t DCarTimer_NowMs(void){return ms;}
static void osDelay(uint32_t);
static void HAL_Delay(uint32_t n){osDelay(n);}
static int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h,uint8_t *d,int n){ndtr=n;return rx_fail;}
static int HAL_UART_AbortReceive(UART_HandleTypeDef *h){return 0;}
static void UART_SendbyteOne(UART_HandleTypeDef *h,uint8_t *d,int n){assert(d[0]==255&&d[2]==254&&n==3);}
static int HAL_UART_Receive_DMA(UART_HandleTypeDef *h,uint8_t *b,int n){return 0;}
static int HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,uint8_t *b,int n);
static void HAL_UART_Abort(UART_HandleTypeDef *h){}
static void DFCom_Poll(void){}
static bool DFCom_Init(void){return true;}
static bool Cmd_Move_Vel(float x,float y,float z);
static void Cmd_Subscribe_Odom(int m,int f){}
static void Tune_CancelPWM(void){}
static bool Tune_Servo(uint8_t id,int32_t a,uint16_t t){abort();}
static void ArmBootGrab_Run(void){abort();}
static int Emm_V5_Stop_Now(int i,bool f){return HAL_OK;}
static bool ReadOrigin(uint8_t i,int64_t *pos,uint32_t w);
static bool FailStep(int i,int s,int f);
static int Emm_V5_En_Control(int id,bool e,bool s){return HAL_OK;}
static void BeginStep(int step);
static int Emm_V5_Pos_Control(int id,int dir,int rpm,int acc,int pulses,bool a,bool b);
static bool WaitMotor(int i,int64_t t,int m);
static bool Tune_Axis(uint8_t,char,int32_t,uint16_t,uint8_t);
static bool Tune_Service(void);
static bool Tune_Wait(uint32_t);
static void Tune_Task(bool,bool);
static struct {float b_vel_x_mps,b_vel_y_mps,gyro_z_rps,yaw_rad,n_pos_x_m,n_pos_y_m;uint32_t frame_count,local_tick_ms;} g_odom;
static struct {int64_t last_count,target_count;unsigned step,placed_count,returning,fault_reason,fault_axis,servo1_target_pos,servo4_target_pos,pwm_target_us,camera_locked,vision_result,vision_ms,camera_frame_count,camera_x_px,camera_y_px,camera_color;int camera_error_x_px,camera_error_y_px;} g_arm_boot_test;
'''
maix='bsp/scr/maixcam.c';action='bsp/scr/action.c';init='bsp/scr/actionInit.c';tuner='bsp/scr/tuner.c'
pre+='\n'+cfg+'\n'
for p,name in [('maixcam','MaixFrame'),('maixcam','MaixRxStats'),('action','VisualPosition_Result_t'),('action','VisualDebug'),('arm_motion','ArmVisionSetup'),('arm_motion','ArmServo'),('arm_motion','ArmMotor'),('tuner','TuneVision')]:
    pre+=obj('bsp/inc/'+p+'.h',name)
pre+='#define VISUAL_HOLD_HEADING 360.0f\nextern TuneVision tune_v;\n'
pre+='ArmVisionSetup g_arm_vision={1,80,80,20,20,0,0,-20};\n'
pre+='ArmMotor grab_rotate,grab_reach,grab_lower,place_raise,place_retract,place_rotate,place_lower;\nArmServo grab_initial,grab_open,grab_close,grab_servo4_initial,grab_servo4_on_close,pwm_home,pwm_target,place_open,next_slot[2];uint32_t regrab_wait_ms;\n'
pre+='static const uint8_t actual_frames[][17]={'+','.join('{'+','.join(map(str,f))+'}' for f in uart.frames[253:])+'};\n'
pre+='#define used camera_used\n'+read(maix).split('#include <string.h>')[1]+'\n#undef used\n'
pre+=section(action,'uint8_t ColorToCameraMode','StorageStack_State_t g_storage_stack;')
pre+=section(action,'volatile VisualDebug g_visual;', 'VisualPosition_Result_t VisualPosition_RunRawMaterial')
pre+=read(tuner).split('#include <stdarg.h>')[1]
pre+=section(init,"bool Tune_Axis(uint8_t id, char op,", "bool Tune_Servo(uint8_t id,")
harness=r'''
static int elapsed,period,mode,seqno,descents,failwrites,firstV,lastV,cmds,latebad;
static float ox,oy,px,py,velx,vely,sx,sy,peakv,peaka;
static char response[512];
enum {NORMAL,EMPTY,LOST,BADCRC,JUMP,ODOM,DRIFT,STOPREQ,TXFAIL,HEARTLOSS,WAITMOVING,BADCHECK,SHORTHOLE,REPLAY,SLOWAXIS,REVERSED,DIAGONAL,INVALIDPOSE,FRAMEOUT,REPEATGAP};
static int HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,uint8_t *b,int n){
    if(!strstr((char*)b,",0,T,"))snprintf(response,sizeof(response),"%s",b);
    Tune_RadioSent();return 0;
}
static void ingest(const uint8_t *f,int n){
    for(int j=0;j<n;j++){
        dma_bytes[128-ndtr]=f[j];
        --ndtr;if(!ndtr)ndtr=128;
        if(ndtr==64||ndtr==128)HAL_UARTEx_RxEventCallback(&huart1,128-ndtr);
    }
    HAL_UARTEx_RxEventCallback(&huart1,128-ndtr);
    HAL_UARTEx_RxEventCallback(&huart1,0);
}
static void camera(int x,int y,int color,int seqnum,int badcrc){
    uint8_t f[17]={179,179,193,x>>8,x,y>>8,y,color?10:0,color,seqnum,0,160,0,160,0,0,91};
    uint16_t crc=CameraCrc(f);f[14]=crc>>8;f[15]=crc^(badcrc?0x80:0);ingest(f,17);
}
static void rxreset(void){
    rx_fail=0;Maixcam_StartDma();maixcam_frame_count=seq_valid=last_seq=0;last_byte_ms=last_checked_ms=0;
    memset((void*)&latest,0,sizeof(latest));memset((void*)&g_maix_rx,0,sizeof(g_maix_rx));
}
static void receiver_test(void){
    ms=10;rxreset();
    for(int i=0;i<7;i++){ms+=25;ingest(actual_frames[i],4);ingest(actual_frames[i]+4,13);}
    assert(latest.seq==3&&latest.count==7&&latest.detected&&latest.x==82&&latest.y==81&&latest.color==4);
    uint32_t saved=latest.received_ms;ms+=15;ingest(actual_frames[6],17);ingest(actual_frames[2],17);
    assert(g_maix_rx.duplicate==1&&g_maix_rx.reordered==1&&latest.received_ms==saved);
    ms+=28;ingest(actual_frames[7],17);assert(!latest.detected&&latest.seq==4&&latest.checked);
    ms+=28;ingest(actual_frames[8],17);assert(latest.command==194&&latest.width==320&&latest.height==240);
    ingest(actual_frames[9],17);assert(!latest.detected);camera(81,81,1,7,1);assert(g_maix_rx.bad_frame);
    ms+=18;camera(80,80,1,9,0);assert(g_maix_rx.missing==2&&latest.seq==9);
    uint8_t old[10]={179,179,177,0,80,0,80,10,3,91};ingest(old,10);assert(!latest.checked&&g_maix_rx.legacy==1);
    Maixcam_OnError();assert(!Maixcam_Ready()&&!latest.detected);rx_fail=1;Maixcam_Service();assert(!Maixcam_Ready());
    rx_fail=0;Maixcam_Service();assert(Maixcam_Ready());
    ingest(actual_frames[0],5);ms+=510;ingest(actual_frames[1],17);assert(latest.seq==254&&latest.detected);
    puts("PASS Python->C, partial/DMA wrap, seq wrap, duplicate, reorder, stale, loss, CRC, legacy, UART restart");
}
static bool Cmd_Move_Vel(float x,float y,float z){
    assert(z==0&&g_dfcom_unit_mode==DFCOM_UNIT_M&&isfinite(x)&&isfinite(y));
    float v=hypotf(x,y);peakv=fmaxf(peakv,v);
    if(v>.00001f){
        if(!firstV)firstV=elapsed;
        if(elapsed>lastV)peaka=fmaxf(peaka,1000.0f*hypotf(x-sx,y-sy)/(elapsed-lastV));
        if(mode==TXFAIL){failwrites++;return false;}
        assert(elapsed<3000);cmds++;
    }
    sx=x;sy=y;lastV=elapsed;osDelay(1);return true;
}
static void osDelay(uint32_t n){
    while(n--){
       ms++;elapsed++;
       if(mode!=HEARTLOSS&&elapsed%120==0)last_hb=ms;
       if(mode==STOPREQ&&elapsed==390){cancel=1;armed=0;}
       velx+=(sx-velx)/45.0f;vely+=(sy-vely)/45.0f;px+=velx;py+=vely;
       if(elapsed%20==0&&!(mode==ODOM&&elapsed>340)){
         ++g_odom.frame_count;g_odom.local_tick_ms=ms;
         g_odom.n_pos_x_m=px*.001f;g_odom.n_pos_y_m=py*.001f;
         g_odom.b_vel_x_mps=mode==WAITMOVING&&elapsed>2200?.018f:velx;
         g_odom.b_vel_y_mps=vely;g_odom.gyro_z_rps=0;g_odom.yaw_rad=(mode==DRIFT&&elapsed>=380)?.15f:0;
       }
       if(elapsed%period==0){
          int x=lroundf(80+ox+py),y=lroundf(80+oy+px),color=2;
          if(mode==REVERSED){x=lroundf(80+ox-py);y=lroundf(80+oy-px);}
          if(mode==DIAGONAL){x=85;y=85;}
          if(mode==LOST&&elapsed>480)continue;
          if(mode==SHORTHOLE&&elapsed>440&&elapsed<550)continue;
          if(mode==EMPTY||mode==WAITMOVING||(mode==REPEATGAP&&elapsed%100<40)){x=y=65535;color=0;}
          if(mode==JUMP&&elapsed>410){x=26;y=27;}
          if(mode==FRAMEOUT&&elapsed>430){x=y=65535;color=0;}
          camera(x,y,color,mode==REPLAY?8:seqno++,mode==BADCRC);
       }
    }
}
static bool ReadOrigin(uint8_t i,int64_t *pos,uint32_t w){
    osDelay(mode==SLOWAXIS?160:6);*pos=mode==INVALIDPOSE?9000:0;return Tune_Service();
}
static bool FailStep(int i,int s,int f){g_arm_boot_test.fault_reason=f;g_arm_boot_test.fault_axis=i;return false;}
static int Emm_V5_EnDummy(void){return 0;}
static void BeginStep(int step){g_arm_boot_test.step=step;}
static int Emm_V5_Pos_Control(int id,int dir,int rpm,int acc,int pulses,bool a,bool b){
    assert(id==2&&dir==1&&pulses==2668&&rpm==30&&g_visual.result==0&&!lower_once);
    assert(g_visual.consecutive>=5&&g_visual.settled_ms>=150&&ChassisStopped());
    assert(hypotf((int)latest.x-80,(int)latest.y-80)<=tune_v.tol);
    descents++;return HAL_OK;
}
static bool WaitMotor(int i,int64_t target,int m){g_arm_boot_test.last_count=target;return true;}
static void issue(int id,const char *cmd){
    char packet[420];sprintf(packet,"17,%d,%s",id,cmd);
    sprintf(packet+strlen(packet),"*%04X",crc16(packet));command(packet);
}
static int run_case(int which,float ex,float ey,int per,int latency,int wrap){
    ms=wrap?UINT32_MAX-450:200;elapsed=0;mode=which;rxreset();
    ox=ex;oy=ey;px=py=sx=sy=velx=vely=peakv=peaka=0.f;firstV=lastV=cmds=descents=failwrites=latebad=0;
    memset((void*)&g_visual,0,sizeof(g_visual));memset(&g_arm_boot_test,0,sizeof(g_arm_boot_test));memset(&g_odom,0,sizeof(g_odom));
    seqno=244;period=per;
    rd=wr=out=used=ver=seq=0;bad=sending=busy=cancel=repeat_stop=job=lower_once=0;response[0]=0;
    active=cam_ready=car_ready=beat=armed=pose_timed=1;session=17;last_hb=last_report=pose_at=ms;
    osDelay(latency);last_hb=ms;
    issue(5,"VJOG,2,-2668,30,200,0,0");assert(job=='V');execute();
    for(int i=0;i<8;i++)pump_tx();
    printf("mode=%d start=(%.0f,%.0f) fps=%u latency=%d align=%u end=%d err=%.2f V=%.1f A=%.2f result=%d drop=%d %s",which,ex,ey,1000/per,latency,(unsigned)g_visual.elapsed_ms,elapsed,hypotf(ox+py,oy+px),peakv*1000,peaka,(int)g_visual.result,descents,response);
    if(!strchr(response,'\n'))puts("");
    assert(!lower_once&&descents<=1&&peakv<=tune_v.speed+.00001f&&sx==0&&sy==0&&g_dfcom_unit_mode==2);
    if(descents){assert(g_visual.elapsed_ms<3000&&strstr(response,"DONE,V,")&&g_visual.result==0);}
    if(strstr(response,",SKIP,V,")){assert(descents==0&&armed&&ChassisStopped()&&elapsed<3730);return 2;}
    if(!descents)assert(!armed&&!pose_timed);
    return descents;
}
int main(void){
    setbuf(stdout,NULL);receiver_test();
    assert(InCircle(6,0,6)&&!InCircle(5,5,6));
    assert(run_case(NORMAL,0,0,33,130,0)==1&&cmds==0);
    int cases[][4]={{10,-12,33,115},{25,-25,33,130},{40,30,33,125},{55,0,33,135},{55,-40,33,120},{22,-18,50,150},{25,20,67,180},{15,-10,100,100},{45,0,50,160},{-26,-33,40,140}};
    for(int n=0;n<(int)(sizeof(cases)/sizeof(*cases));n++)run_case(NORMAL,cases[n][0],cases[n][1],cases[n][2],cases[n][3],n==1);
    assert(run_case(EMPTY,0,0,33,130,0)==2&&cmds==0);
    assert(run_case(LOST,25,-10,33,100,0)==2);
    assert(run_case(BADCRC,0,0,33,120,0)==2);
    assert(run_case(JUMP,25,25,33,100,0)==2);
    assert(run_case(ODOM,30,30,33,115,0)==0);
    assert(run_case(DRIFT,20,20,33,115,0)==0);
    assert(run_case(STOPREQ,25,20,33,115,0)==0);
    assert(run_case(HEARTLOSS,30,-20,33,120,0)==0);
    assert(run_case(TXFAIL,20,30,33,120,0)==0);
    assert(run_case(WAITMOVING,10,10,33,100,0)==0);
    assert(run_case(SHORTHOLE,20,-14,33,120,0)==1);
    assert(run_case(REPLAY,0,0,33,140,0)==2);
    assert(run_case(SLOWAXIS,0,0,33,140,0)==2);
    assert(run_case(REVERSED,24,0,33,120,0)==0);
    assert(run_case(DIAGONAL,5,5,33,130,0)!=1);
    assert(run_case(INVALIDPOSE,0,0,33,125,0)==0);
    assert(run_case(FRAMEOUT,22,-8,33,125,0)==2);
    assert(run_case(REPEATGAP,0,0,33,125,0)!=1);
    assert(run_case(NORMAL,0,0,33,3100,0)==2&&cmds==0);
    assert(run_case(NORMAL,0,0,33,2780,0)==2&&cmds==0);
    puts("PASS actual C: frames, controller, VJOG, M2 checks, stopped SKIP, timeout and fault stops");
    return 0;
}
'''
if __name__=='__main__':
    gcc=shutil.which('gcc') or 'D:/mingw64/bin/gcc.exe'
    with tempfile.TemporaryDirectory() as td:
        src=Path(td)/'check.c';exe=src.with_suffix('.exe')
        src.write_text(pre+harness,encoding='utf-8')
        subprocess.run([gcc,'-std=c11','-O2','-Wall','-Wno-unused-function','-Wno-misleading-indentation','-finput-charset=utf-8',str(src),'-o',str(exe),'-lm'],check=True)
        subprocess.run([str(exe)],check=True,timeout=12)
