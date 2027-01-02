from pathlib import Path
from vision_host import pre,harness,here,subprocess,tempfile,shutil
tests=harness[:harness.index("int main(void)")].replace('printf("mode=','if(0)printf("mode=').replace("if(!strchr(response,'\\n'))puts(\"\");","").replace("    osDelay(mode==","    osDelay(mode==")
tests+=r'''
int main(void){
  setbuf(stdout,NULL);
  float gains[][3]={{1.3,.12,.060},{1.75,.12,.050},{2.0,.12,.050},{2.3,.15,.050},{2.5,.18,.045},{2.7,.20,.045},{3,.20,.045}};
  int rate[]={33,43,50,67,83,100},xy[][2]={{0,0},{10,0},{10,-12},{-20,-5},{25,25},{40,-10},{-30,40},{55,0},{55,-40},{40,50}};
  int lag[]={90,175,280};int n=0;
  for(int k=0;k<7;k++){
    tune_v.kp=gains[k][0];tune_v.kd=gains[k][1];tune_v.smooth=gains[k][2];
    int success=0,perfps[6]={0},sum=0,failed=0,out=0;float a=0;
    for(int j=0;j<6;j++)for(int q=0;q<10;q++)for(int r=0;r<3;r++){
      int result=run_case(NORMAL,xy[q][0],xy[q][1],rate[j],lag[r],0);
      if(result==1){success++;perfps[j]++;sum+=g_visual.elapsed_ms; if(hypotf(ox+py,oy+px)>6.75f)out++;}
      if(result==0)failed++;
      a=fmaxf(a,peaka);
    }
    printf("kp=%.2f kd=%.2f smooth=%.3f successes=%d/180 mean=%.2f 30/23/20/15/12/10 fps %d %d %d %d %d %d fault=%d outside=%d accel=%.3f\n", tune_v.kp,tune_v.kd,tune_v.smooth,success,(float)sum/success,perfps[0],perfps[1],perfps[2],perfps[3],perfps[4],perfps[5],failed,out,a);
  }
}
'''
with tempfile.TemporaryDirectory() as td:
 src=Path(td)/'sweep.c';exe=src.with_suffix('.exe')
 src.write_text(pre+tests,encoding='utf8')
 subprocess.run([shutil.which('gcc') or 'D:/mingw64/bin/gcc.exe','-std=c11','-O2',str(src),'-o',str(exe),'-lm'],check=True)
 subprocess.run([str(exe)],check=True,timeout=30)
