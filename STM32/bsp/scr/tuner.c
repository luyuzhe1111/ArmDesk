/* ArmDesk v1. UART5 DMA belongs to the radio. Only this task sends motion. */
#include "tuner.h"
#include "arm_motion.h"
#include "actionInit.h"
#include "action.h"
#include "Emm_V5.h"
#include "DFCom.h"
#include "maixcam.h"
#include "usart.h"
#include "tim.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

extern ArmMotor grab_rotate, grab_reach, grab_lower, place_raise, place_retract, place_rotate, place_lower;
extern ArmServo grab_initial, grab_open, grab_close, grab_servo4_initial, grab_servo4_on_close;
extern ArmServo pwm_home, pwm_target, place_open, next_slot[];
extern uint32_t regrab_wait_ms;
static ArmMotor *const motors[] = {&grab_rotate,&grab_reach,&grab_lower,&place_raise,&place_retract,&place_rotate,&place_lower};
static ArmServo *const servos[] = {&grab_initial,&grab_open,&grab_close,&grab_servo4_initial,&grab_servo4_on_close,
                                  &pwm_home,&pwm_target,&place_open,&next_slot[0],&next_slot[1]};
TuneVision tune_v = {ARM_CAMERA_KP,ARM_CAMERA_KD,ARM_CAMERA_MAX_SPEED_MPS,ARM_CAMERA_ACCEL_MPS2,
                     ARM_CAMERA_SMOOTH_S,ARM_CAMERA_TARGET_COLOR,ARM_CAMERA_TOLERANCE_PX,ARM_CAMERA_STABLE_FRAMES};
uint8_t tune_axis, tune_blocks;
#define NCFG 57
#define WIDTH 424
#define QUEUE 6
#define RX_BYTES 1024
#define BETWEEN(n,lo,hi) ((n)>=(lo)&&(n)<=(hi))
#define EQ(x) (strcmp(op,(x))==0)
static int32_t cfg[NCFG];
static volatile uint8_t wire[RX_BYTES], bad, sending;
static char tx[QUEUE][WIDTH], line[WIDTH];
static unsigned rd,wr,out,used,ver,session,seq,last_hb,last_report,tx_start,rx_time;
static uint8_t armed,busy,cancel,beat,active,cam_ready,car_ready,repeat_stop;
static uint32_t jobseq;
static char job;
static int32_t args[6]; /* VJOG: M2, negative pulse, rpm, acc, version, M2 start (0.1 deg) */
static uint8_t lower_once, pose_timed;
static uint32_t pose_at; /* STM32 tick when the last approach JOG physically settled */

static int rounded(float a) { return (int)(a+(a<0?-0.5f:0.5f)); }
static int deg10(int64_t a) {return (int)(a*3600/65536);}

/* One-shot permission owned by execute(), never kept between radio commands. */
bool Tune_VerifyLower(uint8_t id,int64_t count)
{
    int32_t diff=deg10(count)-args[5];
    if(!lower_once || id!=2U || !busy || !armed || !active || cancel || bad ||
       (unsigned)args[4]!=ver || !g_arm_boot_test.camera_locked ||
       !BETWEEN(diff,-5,5) || !Tune_Service()){
        lower_once=0;
        g_visual.result=VISUAL_POSITION_NOT_READY;
        return false;
    }
    lower_once=0;
    return VisualPosition_Recheck();
}

/* GET/SET field order is shared with the single-file host. Angles use tenths. */
static void capture(void)
{
    int i;
    for(i=0;i<7;++i){
        cfg[3*i]=rounded(motors[i]->degrees*10); cfg[3*i+1]=motors[i]->rpm; cfg[3*i+2]=motors[i]->acc;
    }
    for(i=0;i<10;++i){
        cfg[21+i*2]=rounded(servos[i]->degrees*10); cfg[22+i*2]=servos[i]->time_ms;
    }
    cfg[41]=regrab_wait_ms;
    cfg[42]=g_arm_vision.target_x; cfg[43]=g_arm_vision.target_y; cfg[44]=rounded(g_arm_vision.distance_mm*10);
    cfg[45]=rounded(g_arm_vision.right_dx); cfg[46]=rounded(g_arm_vision.right_dy);
    cfg[47]=rounded(g_arm_vision.front_dx); cfg[48]=rounded(g_arm_vision.front_dy);
    cfg[49]=tune_v.color; cfg[50]=tune_v.tol; cfg[51]=tune_v.frames;
    cfg[52]=rounded(tune_v.kp*100); cfg[53]=rounded(tune_v.kd*100);
    cfg[54]=rounded(tune_v.speed*1000); cfg[55]=rounded(tune_v.accel*1000); cfg[56]=rounded(tune_v.smooth*1000);
}
static bool apply(const int32_t *v)
{
    int i;
    /* Validate the whole configuration before publishing any field. */
    for(i=0;i<21;i+=3)
        if(!v[i] || !BETWEEN(v[i],-7200,7200) || !BETWEEN(v[i+1],1,300) || !BETWEEN(v[i+2],0,255))return false;
    for(i=21;i<41;i+=2)
        if(!BETWEEN(v[i],0,(i==31||i==33)?2700:2400) || !BETWEEN(v[i+1],100,10000))return false;
    if(!BETWEEN(v[41],0,10000)||!BETWEEN(v[42],0,159)||!BETWEEN(v[43],0,159)||!BETWEEN(v[44],50,1000))return false;
    for(i=45;i<=48;++i)if(!BETWEEN(v[i],-159,159))return false;
    if(!BETWEEN(v[49],0,6)||!BETWEEN(v[50],1,12)||!BETWEEN(v[51],3,20)||
       !BETWEEN(v[52],5,300)||!BETWEEN(v[53],0,80)||!BETWEEN(v[54],5,40)||
       !BETWEEN(v[55],10,250)||!BETWEEN(v[56],20,500))return false;
    for(i=0;i<7;++i){
        motors[i]->degrees=v[i*3]*0.1f; motors[i]->rpm=(uint16_t)v[i*3+1]; motors[i]->acc=(uint8_t)v[i*3+2];
    }
    for(i=0;i<10;++i){
        servos[i]->degrees=v[21+i*2]*0.1f; servos[i]->time_ms=(uint16_t)v[22+i*2];
    }
    regrab_wait_ms=(uint32_t)v[41];
    g_arm_vision.target_x=(uint16_t)v[42]; g_arm_vision.target_y=(uint16_t)v[43]; g_arm_vision.distance_mm=v[44]*0.1f;
    g_arm_vision.right_dx=v[45]; g_arm_vision.right_dy=v[46]; g_arm_vision.front_dx=v[47]; g_arm_vision.front_dy=v[48];
    tune_v.color=(uint8_t)v[49]; tune_v.tol=(uint8_t)v[50]; tune_v.frames=(uint8_t)v[51];
    tune_v.kp=v[52]*0.01f; tune_v.kd=v[53]*0.01f; tune_v.speed=v[54]*0.001f;
    tune_v.accel=v[55]*0.001f; tune_v.smooth=v[56]*0.001f;
    ++ver;
    Maixcam_setmode(tune_v.color ? ColorToCameraMode(tune_v.color) : 1U);
    return true;
}
static unsigned crc16(const char *p)
{
    uint16_t c=65535; int i;
    while(*p) {
        c^=(uint16_t)((unsigned char)*p++ << 8);
        for(i=0;i<8;++i)c=(uint16_t)((c<<1)^((c&0x8000)?0x1021:0));
    }
    return c;
}
void Tune_RadioError(void){ bad=1; }
void Tune_RadioSent(void){ sending=0; }
static void pump_tx(void)
{
    if(sending){
        if(HAL_GetTick()-tx_start>650U)bad=1;
        return;
    }
    if(out==wr)return;
    sending=1; tx_start=HAL_GetTick();
    if(HAL_UART_Transmit_DMA(&huart5,(uint8_t*)tx[out],(uint16_t)strlen(tx[out]))!=HAL_OK){
        sending=0; bad=1; return;
    }
    out=(out+1U)%QUEUE;
}
static void send(unsigned id,const char *format,...)
{
    char *s=tx[wr]; va_list ap;
    int n,k;
    /* Keep one slot for the active DMA and one to distinguish full from empty. */
    if((wr+1U)%QUEUE==out||(wr+2U)%QUEUE==out){bad=1;return;}
    n=snprintf(s,WIDTH,"$%u,%u,",session,id);
    va_start(ap,format);
    k=vsnprintf(s+n,WIDTH-n,format,ap);
    va_end(ap);
    if(k<0||n+k>WIDTH-8){bad=1;return;}
    snprintf(s+n+k,8,"*%04X\n",crc16(s+1));
    wr=(wr+1U)%QUEUE;
    pump_tx();
}
static void get_cfg(unsigned id)
{
    char buf[WIDTH]; int i,n=0;
    capture();
    for(i=0;i<NCFG;++i)n+=snprintf(buf+n,sizeof(buf)-n,",%d",(int)cfg[i]);
    send(id,"CFG,%u%s",ver,buf);
}
void Tune_Position(uint8_t id,int64_t count)
{
    send(jobseq,"POS,%u,%d",id,deg10(count));
}
static void report(void)
{
    MaixFrame f; int x=-1,y=-1; unsigned now=HAL_GetTick();
    Maixcam_GetFrame(&f);
    if(f.checked && f.detected && f.command==0xC1 && f.width==160 && f.height==160 && now-f.received_ms<300){
        x=f.x; y=f.y;
    }
    send(0,"T,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%d,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%u,%d,%u,%u,%u,%d,%d,%u",
       armed,busy,(unsigned)g_arm_boot_test.step,g_arm_boot_test.placed_count,g_arm_boot_test.returning,
       g_arm_boot_test.fault_reason,g_arm_boot_test.fault_axis,g_visual.result,g_visual.consecutive,
       x,y,f.color,(unsigned)(f.count&&f.checked&&f.command==0xC1&&
       f.width==160&&f.height==160?now-f.received_ms:99999),f.seq,(unsigned)g_maix_rx.missing,
       (unsigned)(g_maix_rx.bad_frame+g_maix_rx.uart_errors),
       (unsigned)(g_odom.frame_count&&DCarTimer_NowMs()-g_odom.local_tick_ms<150U),
       rounded(g_odom.b_vel_x_mps*1000),rounded(g_odom.b_vel_y_mps*1000),
       rounded(g_odom.n_pos_x_m*1000),rounded(g_odom.n_pos_y_m*1000),g_arm_boot_test.servo1_target_pos,
       (int)g_arm_boot_test.servo4_target_pos,(unsigned)g_arm_boot_test.pwm_target_us,ver,tune_axis,
       deg10(g_arm_boot_test.last_count),deg10(g_arm_boot_test.target_count),(unsigned)f.count);
    last_report=now;
}

static void stop(void)
{
    bool a,b;
    armed=0; cancel=1; job=0; lower_once=0; pose_timed=0;
    Tune_CancelPWM();
    a=Emm_V5_Stop_Now(0,false)==HAL_OK;
    b=Tune_ZeroSpeed();
    repeat_stop=(!a || !b);
}

static bool number(char *p,int32_t *v)
{
    int sign=1;
    int32_t n=0;
    if(*p=='-'){sign=-1; ++p;}
    if(!*p)return false;
    while(*p){
        if(*p<'0'||*p>'9'||n>99999999)return false;
        n=n*10+(*p++-'0');
    }
    *v=n*sign;
    return true;
}
static char *take(char **p)
{
    char *s=*p,*end;
    if(s){
        end=strchr(s,',');
        if(end){*end=0;*p=end+1;}else *p=NULL;
    }
    return s;
}
static void command(char *s)
{
    char *tail=strchr(s,'*'),*op,*v;
    char check[5];
    int32_t nonce,id,a[NCFG];
    int n=0;
    if(!tail||strlen(tail)!=5)return;
    *tail=0;
    snprintf(check,sizeof(check),"%04X",crc16(s));
    if(strcmp(tail+1,check))return;
    if(!number(take(&s),&nonce)||!s||!number(take(&s),&id)||!s||nonce<=0||id<=0)return;
    op=take(&s);
    while((v=take(&s))!=NULL){
        if(n==NCFG||!number(v,&a[n++]))return;
    }
    if(EQ("STOP")&&!n){
        stop();
        if((unsigned)nonce==session){
            if((unsigned)id>seq)seq=id;
            send(id,repeat_stop?"ERR,STOP_TX":"OK,STOP");
        }
        return;
    }
    if(EQ("HELLO")&&n==1&&a[0]==1){
        if(busy||job||armed)stop();
        if(busy||repeat_stop)return;
        active=1; beat=0; armed=0; pose_timed=0; session=nonce; seq=id; last_hb=HAL_GetTick();
        send(id,"HELLO,1,%u,VC1", (unsigned)TUNER_BAUD);
        return;
    }
    if(!active||(unsigned)nonce!=session)return;
    if((unsigned)id<=seq){send(id,"ERR,STALE");return;}
    seq=id;
    if(EQ("HB")&&!n){last_hb=HAL_GetTick();beat=1;return;}
    if(EQ("LOCK")&&!n){if(armed||busy||job)stop();send(id,"OK,LOCK");return;}
    if(busy||job||repeat_stop){send(id,"ERR,BUSY");return;}
    if(EQ("GET")&&!n){get_cfg(id);return;}
    if(EQ("SET")&&n==NCFG){
        if(!apply(a)){send(id,"ERR,RANGE");return;}
        get_cfg(id);return;
    }
    if(!beat||HAL_GetTick()-last_hb>400U){send(id,"ERR,HEART");return;}
    if(EQ("ARM")&&!n){cancel=0;armed=1;send(id,"OK,ARM");return;}
    if((EQ("POS")||EQ("ZERO"))&&n==1&&BETWEEN(a[0],1,3)){
        job=*op;
    }else{
        if(!armed){send(id,"ERR,LOCKED");return;}
        if((EQ("JOG")||EQ("HOME"))&&n==4&&BETWEEN(a[0],1,3)&&BETWEEN(a[1],-6400,6400)&&
           (EQ("HOME")?a[1]==0:a[1]!=0)&&BETWEEN(a[2],1,300)&&BETWEEN(a[3],0,255))job=*op;
        else if(EQ("SERVO")&&n==3&&(a[0]==1||a[0]==4||a[0]==9)&&
                BETWEEN(a[1],0,a[0]==9?2700:2400)&&BETWEEN(a[2],100,10000))job='S';
        else if(EQ("DRIVE")&&n==3&&BETWEEN(a[0],1,4)&&BETWEEN(a[1],5,40)&&BETWEEN(a[2],50,750)){
            if(!car_ready){send(id,"ERR,DCAR");return;}
            job='D';
        }
        else if(EQ("VJOG")&&n==6&&a[0]==2&&BETWEEN(a[1],-3840,-1)&&
                BETWEEN(a[2],1,40)&&BETWEEN(a[3],0,255)&&BETWEEN(a[5],-236000000,236000000)){
            if((unsigned)a[4]!=ver){send(id,"ERR,VERSION");return;}
            if(!pose_timed){send(id,"ERR,POSE");return;}
            g_arm_vision.mode=1U;
            if(!Tune_Calibrated() || g_arm_vision.target_x!=80U || g_arm_vision.target_y!=80U){
                send(id,"ERR,CAL");return;
            }
            if(!cam_ready||!Maixcam_Ready()||!car_ready){send(id,"ERR,DCAR");return;}
            job='V';
        }
        else if(EQ("RUN")&&n==2&&(a[0]==0||a[0]==1||a[0]==3)){
            if((unsigned)a[1]!=ver){send(id,"ERR,VERSION");return;}
            g_arm_vision.mode=a[0]?2:1;
            if(!Tune_Calibrated()){send(id,"ERR,CAL");return;}
            if(!cam_ready||!car_ready){send(id,"ERR,DCAR");return;}
            job='R';
        }else {send(id,"ERR,RANGE");return;}
    }
    cancel=0; jobseq=id; memset(args,0,sizeof(args)); memcpy(args,a,n*sizeof(a[0]));
    if(job=='V')send(id,"START,VJOG,%u",(unsigned)(HAL_GetTick()-pose_at));
    else send(id,"START,%s",op);
}

static void receive(void)
{
    rd=0;used=0;bad=0;
    __HAL_UART_CLEAR_OREFLAG(&huart5);
    if(HAL_UART_Receive_DMA(&huart5,(uint8_t*)wire,RX_BYTES)!=HAL_OK)bad=1;
    else __HAL_DMA_DISABLE_IT(huart5.hdmarx,DMA_IT_HT);
}
bool Tune_Service(void)
{
    unsigned end,now=HAL_GetTick();
    if(bad || (active && now-last_hb>TUNER_DEAD_MS)){
        if(busy||armed||job)stop();
        active=0;beat=0;
        if(bad){
            HAL_UART_Abort(&huart5);
            sending=0;out=wr=0;receive();
        }
        return false;
    }
    pump_tx();
    end=(RX_BYTES-__HAL_DMA_GET_COUNTER(huart5.hdmarx))%RX_BYTES;
    if(used&&now-rx_time>150U)used=0;
    while(rd!=end){
        uint8_t b=wire[rd];rd=(rd+1U)%RX_BYTES;
        rx_time=now;
        if(b=='@'){line[0]='@';used=1;continue;}
        if(!used)continue;
        if(b=='\n'){
            line[used]=0;used=0;
            if(line[1])command(line+1);
        }else if(b<' '||b>126||used>=WIDTH-1)used=0;
        else line[used++]=(char)b;
    }
    if(active&&!sending&&wr==out&&HAL_GetTick()-last_report >= (TUNER_BAUD<38400?350U:150U))report();
    return active&&!bad&&!cancel;
}
bool Tune_Wait(uint32_t ms)
{
    uint32_t start=HAL_GetTick(),elapsed;
    while((elapsed=HAL_GetTick()-start)<ms){
        if(!Tune_Service())return false;
        Maixcam_Service();
        DFCom_Poll();
        osDelay((ms-elapsed)>5?5:ms-elapsed);
    }
    return Tune_Service();
}

static void execute(void)
{
    bool ok=false,skip=false;
    uint32_t still_ms=0U, samples=0U;
    char k=job;
    job=0; busy=1; tune_axis=0;
    g_arm_boot_test.fault_reason=ARM_OK;
    g_arm_boot_test.fault_axis=0;
    g_arm_boot_test.step=0;
    if(k=='P'||k=='Z'||k=='H'||k=='J'){
        ok=Tune_Axis((uint8_t)args[0],k,args[1],(uint16_t)args[2],(uint8_t)args[3]);
    }else if(k=='S'){
        ok=Tune_Servo((uint8_t)args[0],args[1],(uint16_t)args[2]);
    }else if(k=='D'){
        g_arm_boot_test.step=16;
        ok=Tune_Drive(args[0],args[1],args[2]);
    }else if(k=='V'){
        /* POS polling and radio round trips after arrival count towards the same 3 s. */
        uint32_t elapsed=HAL_GetTick()-pose_at;
        pose_timed=0;
        g_arm_boot_test.camera_locked=0U;
        g_arm_boot_test.step=13U;
        lower_once=0;
        if(elapsed>=ARM_CAMERA_LOCK_TIMEOUT_MS){
            memset((void*)&g_visual,0,sizeof(g_visual));
            g_visual.result=VISUAL_POSITION_TIMEOUT;
        }else{
            (void)VisualPosition_Run(80U,80U,VISUAL_HOLD_HEADING,tune_v.tol,
                                     ARM_CAMERA_LOCK_TIMEOUT_MS-elapsed);
            if(g_visual.result==VISUAL_POSITION_OK && HAL_GetTick()-pose_at>=ARM_CAMERA_LOCK_TIMEOUT_MS)
                g_visual.result=VISUAL_POSITION_TIMEOUT;
        }
        g_visual.elapsed_ms=HAL_GetTick()-pose_at;
        if(g_visual.result==VISUAL_POSITION_OK && Tune_Service()){
            g_arm_boot_test.camera_locked=1U;
            lower_once=1;
            ok=Tune_Axis(2U,'V',args[1],(uint16_t)args[2],(uint8_t)args[3]);
        }
        lower_once=0;
        if(!ok && !cancel && active && !bad && !g_arm_boot_test.fault_reason &&
           (g_visual.result==VISUAL_POSITION_TIMEOUT || g_visual.result==VISUAL_CAMERA_LOST ||
            g_visual.result==VISUAL_WRONG_TARGET)){
            /* No M2 pulse was issued. Never continue after an odometry or actuator fault. */
            skip=VisualPosition_ConfirmStop(&still_ms,&samples);
            ok=skip;
        }
        g_arm_boot_test.vision_result=(uint8_t)g_visual.result;
        g_arm_boot_test.vision_ms=g_visual.elapsed_ms;
        g_arm_boot_test.camera_locked=0U;
    }else if(k=='R'){
        MaixFrame f;
        Maixcam_GetFrame(&f);
        if(!f.checked||f.command!=0xc1||f.width!=160||f.height!=160||HAL_GetTick()-f.received_ms>250U){
            g_visual.result=VISUAL_CAMERA_LOST;
        }else if(!args[0]){
            g_arm_boot_test.step=13;
            ok=VisualPosition_Run(g_arm_vision.target_x,g_arm_vision.target_y,VISUAL_HOLD_HEADING,
                                  tune_v.tol,ARM_CAMERA_LOCK_TIMEOUT_MS)==VISUAL_POSITION_OK;
        }else if(!Tune_CheckBase()){
            g_visual.result=VISUAL_ODOM_LOST;
        }else{
            memset((void*)&g_arm_boot_test,0,sizeof(g_arm_boot_test));
            tune_blocks=(uint8_t)args[0];
            ArmBootGrab_Run();
            ok=g_arm_boot_test.step==12U&&g_arm_boot_test.placed_count==tune_blocks;
        }
    }
    if(cancel||!active)ok=false;
    if(k!='P'){
        pose_timed=(uint8_t)(ok && (k=='J'||skip));
        if(pose_timed)pose_at=HAL_GetTick();
    }
    if(!ok && k!='P'&&k!='Z')stop();
    if(active){
        if(ok && k=='V' && skip)
            send(jobseq,"SKIP,V,%u,%u,%u,%u",(unsigned)g_visual.result,(unsigned)still_ms,(unsigned)samples,(unsigned)g_visual.elapsed_ms);
        else if(ok && k=='V')
            send(jobseq,"DONE,V,%u,%u,%u,%u,%u,%u",(unsigned)g_visual.x,(unsigned)g_visual.y,
                (unsigned)g_visual.color,(unsigned)g_visual.consecutive,(unsigned)g_visual.settled_ms,(unsigned)g_visual.elapsed_ms);
        else if(ok)send(jobseq,"DONE,%c",k);
        else send(jobseq,"ERR,FAILED,%u,%u,%u",g_arm_boot_test.fault_reason,g_arm_boot_test.fault_axis,g_visual.result);
    }
    busy=0;tune_axis=0;
    if(ok&&k!='R')g_arm_boot_test.step=0;
    last_report=HAL_GetTick()-500;
}

void Tune_Task(bool cam_ok,bool car_ok)
{
    uint32_t last_sub=HAL_GetTick()-500U;
    cam_ready=cam_ok; car_ready=car_ok;
    receive();
    for(;;){
        Maixcam_Service();DFCom_Poll();
        cam_ready=Maixcam_Ready();
        /* Permit a read-only preflight even if DCar starts after the controller. */
        if(active && car_ready && !repeat_stop && !job && !busy &&
           HAL_GetTick()-last_sub>=500U && (!g_odom.frame_count ||
           DCarTimer_NowMs()-g_odom.local_tick_ms>400U)){
            Cmd_Subscribe_Odom(ODOM_MODE_CONTINUOUS,ODOM_FREQ_50HZ);
            last_sub=HAL_GetTick();
        }
        if(repeat_stop)stop();
        if(Tune_Service() && job)execute();
        osDelay(repeat_stop ? 25U : 5U);
    }
}

