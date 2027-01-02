"""Run ArmDesk's actual UART5 parser, dispatcher, VJOG, Kalman + PD and motor waits against a simulated bus. STDIO only."""
from vision_host import pre,harness,section,read,here,init,subprocess,shutil,Path,sys
t=pre+harness[:harness.index('int main(void)')]
t=t.replace('static bool WaitMotor(int i,int64_t t,int m);','static bool WaitMotor(uint8_t i,int64_t t,uint16_t m);')
extra='\n'.join(s for s in read('Core/Inc/app_config.h').splitlines() if s.startswith(('#define ARM_POLL_MS','#define ARM_SAMPLE_GAP_MS','#define ARM_RETRY_GAP_MS','#define ARM_TOLERANCE_COUNTS','#define ARM_SETTLED_SAMPLES','#define ARM_AXIS_TIMEOUT_MS')))
t=t.replace('static bool Tune_Servo(uint8_t id,int32_t a,uint16_t t){abort();}', '''static bool Tune_Servo(uint8_t id,int32_t a,uint16_t t);''')
t=t.replace('static struct {int64_t last_count,target_count;','static struct {uint32_t valid_reads;int64_t last_count,target_count;')
t=t.replace('static char response[512];', '''static char response[512];
static int64_t enc[3],dest[3];static int simulated_failure;static int servo_angle[10],active_id;
static int64_t move_start;static uint32_t move_at,duration;''')
t=t.replace('if(!strstr((char*)b,",0,T,"))snprintf(response,sizeof(response),"%s",b);','''if(!strstr((char*)b,",0,T,")) fputs((char*)b,stdout);''')
i=t.index('static bool ReadOrigin(uint8_t i,int64_t *pos,uint32_t w){')
j=t.index('static bool FailStep(',i)
t=t[:i]+'''static bool ReadOrigin(uint8_t i,int64_t *pos,uint32_t w){
 osDelay(5);*pos=enc[i-1];return Tune_Service();
}
'''+t[j:]
t=t.replace('assert(id==2&&dir==1&&pulses==2668&&rpm==30&&g_visual.result==0&&!lower_once);', '''assert(id>=1&&id<=3&&rpm>0);
    active_id=id;move_start=enc[id-1];move_at=ms;
    duration=(uint32_t)(60000.0f*pulses/(3200.0f*rpm)+35.0f);
    dest[id-1]=move_start+(dir?-1:1)*(((int64_t)pulses*65536+1600)/3200);
    if(g_arm_boot_test.camera_locked){
    assert(id==2&&dir==1&&g_visual.result==0&&!lower_once);''').replace('descents++;return HAL_OK;', '''descents++;}
    fprintf(stderr,"motor M%d from %.1f to %.1f at %d RPM, closed loop %u\\n",id,move_start*360.0/65536,dest[id-1]*360.0/65536,rpm,g_arm_boot_test.camera_locked);return HAL_OK;''')
t=t[:t.index('static bool WaitMotor(int i,int64_t target,int m){')]
t+='\n'+extra+r'''
#define ARM_MOVE_RX 3
#define ARM_NOT_SETTLED 4
static void MissedRead(void){}
static bool EndStep(void){return true;}
static bool ArmBootTest_ReadPos(int id,int64_t *p){
    osDelay(5);assert(id==active_id);
    if(!simulated_failure||!g_arm_boot_test.camera_locked){
      if(ms-move_at>=duration)enc[id-1]=dest[id-1];
      else enc[id-1]=move_start+(dest[id-1]-move_start)*(ms-move_at)/duration;
    }
    *p=enc[id-1];return true;
}
static bool Tune_Servo(uint8_t id,int32_t a,uint16_t t){
    fprintf(stderr,"servo %d angle %.1f at M2 %.1f M3 %.1f\n",id,a*0.1,enc[1]*360.0/65536,enc[2]*360.0/65536);
    servo_angle[id]=a;return Tune_Wait(t);
}
'''
t+=section(init,'static bool WaitMotor(uint8_t id, int64_t target, uint16_t servo_ms)\n{','bool Arm_Move(uint8_t step')
t+=r'''
int main(int argc,char **argv){
  char buf[450];int round=0,which=argc>=2?atoi(argv[1]):0;
  setbuf(stdout,NULL);
  ms=100;rxreset();period=33;mode=NORMAL;ox=25;oy=-25;
  cam_ready=car_ready=1;g_arm_vision.mode=1;osDelay(120);last_report=ms;
  /* No serial interfaces are opened. User commands and the actual board protocol travel over standard streams. */
  while(fgets(buf,sizeof(buf),stdin)){
    char *end=strpbrk(buf,"\r\n");if(end)*end=0;
    if(buf[0]!='@')return 2;
    if(strstr(buf,",VJOG,")){
      ++round;mode=(which==round||which==4)?EMPTY:NORMAL;
      if(which==5)simulated_failure=1;
      ox=round==1?25:round==2?-35:15;oy=round==1?-25:round==2?17:-12;
      elapsed=0;lastV=0;firstV=0;px=py=0;
      fprintf(stderr,"round %d arrival %.1f %.1f %.1f\n",round,enc[0]*360.0/65536,enc[1]*360.0/65536,enc[2]*360.0/65536);
    }
    osDelay(8);last_report=ms;
    command(buf+1);
    if(job)execute();
    for(int i=0;i<8;i++)pump_tx();
    if(active){
      MaixFrame f;Maixcam_GetFrame(&f);
      /* Emit the unmodified firmware telemetry after every exchange. */
      printf("!");
      report();
      for(int i=0;i<8;i++)pump_tx();
      fputs(tx[(wr+QUEUE-1)%QUEUE],stdout);
    }
    puts("END");
  }
  return 0;
}
'''
d=Path(sys.argv[1]) if len(sys.argv)>1 else here
(d/'serial_sim.c').write_text(t,encoding='utf8')
subprocess.run([shutil.which('gcc') or 'D:/mingw64/bin/gcc.exe','-std=c11','-O2',str(d/'serial_sim.c'),'-o',str(d/'serial_sim.exe'),'-lm'],check=True)