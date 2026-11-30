/* MRAS L031: PA0, TIM2 TRGO, nominal 800 kS/s, external 100 kHz. */
#include "main.h"
#include "mras.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <stdarg.h>

extern ADC_HandleTypeDef hadc;
extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart2;
#define N 256U
#define ADC_MAX 4095U
#define VDDA_MV 3300U /* Nominal: change if measured VDDA differs. */
static uint16_t samples[N] __attribute__((aligned(4)));
static volatile uint8_t done, adc_error;
static uint8_t ready, live, menu, debug, auto_bias, method;
static unsigned avg, tolerance, cal_ms, rate_ms, bias_mv;
static unsigned hold_n, air_pct, amp_cv, dc_limit;
static uint8_t binary_mode, csv, air_auto, air_gate;
static int held=-1, candidate=-1;
static unsigned streak, air_streak;
static float air_shift;
static uint32_t air_since;
static uint32_t last;
static char line[64];
static unsigned pos;
static uint8_t overflow;
static const char *const names[]={"AIR","ALUMINUM","COPPER"};
static const int16_t c[8]={32767,23170,0,-23170,-32767,-23170,0,23170};
static const int16_t s[8]={0,23170,32767,23170,0,-23170,-32767,-23170};
typedef struct {float mean,m2,min,max; unsigned n;} Stats;
typedef struct {Stats a; float dc, rms, vpp; Stats bias; unsigned rejected; } Reading;
static Stats refs[3];
static void out(const char *p){HAL_UART_Transmit(&huart2,(uint8_t*)p,(uint16_t)strlen(p),200);}
static void msg(const char *fmt,...){char b[224];va_list ap;va_start(ap,fmt);vsnprintf(b,sizeof b,fmt,ap);va_end(ap);out(b);}
static void add(Stats *p,float x){
 if(!p->n){p->min=p->max=x;}else{p->min=fminf(p->min,x);p->max=fmaxf(p->max,x);}
 float d=x-p->mean;p->n++;p->mean+=d/p->n;p->m2+=d*(x-p->mean);
}
static void merge(Stats *p,Stats q){
 if(!q.n)return;
 if(!p->n){*p=q;return;}
 float d=q.mean-p->mean;unsigned n=p->n+q.n;
 p->m2+=q.m2+d*d*((float)p->n*q.n/n);p->mean+=d*((float)q.n/n);
 p->min=fminf(p->min,q.min);p->max=fmaxf(p->max,q.max);p->n=n;
}
static void clear_tracking(void){held=candidate=-1;streak=air_streak=0;air_since=0;}
static float sd(Stats p){return p.n>1?sqrtf(fmaxf(0,p.m2/(p.n-1))):0;}
static long mv(float x){return (long)(x*VDDA_MV/ADC_MAX+0.5f);}
static long rnd(float x){return (long)(x+0.5f);}
static void defaults(void){avg=32;tolerance=10;cal_ms=2000;rate_ms=250;bias_mv=1650;auto_bias=1;debug=1;method=2;hold_n=3;air_pct=2;amp_cv=5;dc_limit=150;air_gate=1;air_auto=0;air_shift=0;csv=0;clear_tracking();}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h){if(h==&hadc)done=1;}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h){if(h==&hadc)adc_error=1;}

/* DMA NORMAL, halfword/halfword, memory increment, timer triggered. */
static int capture(void){
 done=0;adc_error=0;
 __HAL_TIM_SET_COUNTER(&htim2,0);
 if(HAL_ADC_Start_DMA(&hadc,(uint32_t*)samples,N)!=HAL_OK)return 0;
 if(HAL_TIM_Base_Start(&htim2)!=HAL_OK){HAL_ADC_Stop_DMA(&hadc);return 0;}
 uint32_t t=HAL_GetTick();
 while(!done&&!adc_error&&(uint32_t)(HAL_GetTick()-t)<20U){}
 HAL_TIM_Base_Stop(&htim2);
 HAL_ADC_Stop_DMA(&hadc);
 return done&&!adc_error;
}
/* 32 carrier periods per block. Each block has its own measured DC mean.
   I/Q magnitude is independent of carrier phase at nominal frequency. */
static int analyze(const uint16_t *x,float *amp,float *dc,float *rms,float *vpp){
 uint32_t sum=0;uint16_t lo=ADC_MAX,hi=0;
 for(unsigned k=0;k<N;k++){
  if(x[k]<=5||x[k]>=4090)return 0;
  sum+=x[k];if(x[k]<lo)lo=x[k];if(x[k]>hi)hi=x[k];
 }
 *dc=(float)sum/N;
 float bias=auto_bias?*dc:(float)bias_mv*ADC_MAX/VDDA_MV;
 /* Integer correlations avoid software float multiplication per sample. */
 int32_t base=(int32_t)(bias+0.5f);
 int64_t i=0,q=0;
 int64_t energy=0;
 for(unsigned k=0;k<N;k++){
  int32_t y=(int32_t)x[k]-base;
  /* Scale coefficients by 4; accumulate in 64 bits to prevent overflow. */
  i+=y*(c[k&7]/4);q+=y*(s[k&7]/4);energy+=(int64_t)y*y;
 }
 *amp=2.0f*sqrtf((float)i*i+(float)q*q)/(N*(32767.0f/4.0f));
 *rms=sqrtf((float)energy/N);*vpp=hi-lo;
 return 1;
}
static int measure(unsigned windows,Reading *r){
 memset(r,0,sizeof *r);
 for(unsigned k=0;k<windows;k++){
  float a,b,e,p;
  if(!capture()||!analyze(samples,&a,&b,&e,&p)){r->rejected++;continue;}
  add(&r->a,a);add(&r->bias,b);r->dc+=b;r->rms+=e;r->vpp+=p;
 }
 if(!r->a.n)return 0;
 r->dc/=r->a.n;r->rms/=r->a.n;r->vpp/=r->a.n;
 return r->a.n==windows;
}
static float center(unsigned j){return refs[j].mean+(j==0?air_shift:0);}
static float band(unsigned j){return fmaxf(3.0f,fmaxf(center(j)*tolerance/100.0f,3.0f*sd(refs[j])));}
static float low(unsigned j){return fminf(center(j)-band(j),refs[j].min+(j==0?air_shift:0));}
static float high(unsigned j){return fmaxf(center(j)+band(j),refs[j].max+(j==0?air_shift:0));}
static float air_radius(void){return fmaxf(3.0f,fmaxf(fabsf(center(0))*air_pct/100.0f,3.0f*sd(refs[0])));}
static void warnings(void){
 for(unsigned j=0;j<3;j++)for(unsigned k=j+1;k<3;k++)
  if(refs[j].n&&refs[k].n&&low(j)<=high(k)&&low(k)<=high(j))
   msg("WARNING: %s and %s tolerance ranges overlap.\r\n",names[j],names[k]);
 if(air_gate&&refs[0].n)for(unsigned j=1;j<3;j++)if(refs[j].n&&
  refs[j].min<=center(0)+air_radius()&&refs[j].max>=center(0)-air_radius())
   msg("WARNING: %s calibration intersects AIR gate; tune AIR threshold or disable GATE.\r\n",names[j]);
}
static int stable(const Reading *r){
 return r->a.n&&100.0f*sd(r->a)<=amp_cv*fmaxf(3.0f,r->a.mean)&&
  (r->bias.max-r->bias.min)*VDDA_MV/ADC_MAX<=dc_limit;
}
/* Nearest reference, or an optional AIR presence gate followed by metal selection.
   Binary diagnostic always uses nearest of its two actual references. */
static int classify(float x,uint8_t binary,unsigned *confidence,uint8_t *within){
 int best=-1;float d=1e9f,second=1e9f;
 *confidence=0;*within=0;
 if(!refs[0].n||!refs[2].n||(!binary&&!refs[1].n))return -2;
 int gate_air=!binary&&air_gate&&fabsf(x-center(0))<=air_radius();
 for(unsigned j=0;j<3;j++){
  if(binary&&j==1)continue;
  if(!binary&&air_gate&&((gate_air&&j!=0)||(!gate_air&&j==0)))continue;
  float e=fabsf(x-center(j));
  if(e<d){second=d;d=e;best=(int)j;}else if(e<second)second=e;
 }
 if(best<0)return -1;
 unsigned j=(unsigned)best;
 /* Compare against every other eligible physical reference, including AIR. */
 for(unsigned k=0;k<3;k++)if(k!=j&&(!binary||k!=1))second=fminf(second,fabsf(x-center(k)));
 float width=gate_air?air_radius():fmaxf(center(j)-low(j),high(j)-center(j));
 float fit=fmaxf(0,1-d/fmaxf(width,3.0f));
 float margin=fmaxf(0,1-d/fmaxf(second,0.001f));
 if(fabsf(second-d)<0.001f)margin=0;
 *confidence=(unsigned)rnd(100.0f*fit*margin);
 *within=gate_air?1:(x>=low(j)&&x<=high(j));
 if(!binary&&method==1){
  if(!*within||second-d<3.0f)return -1;
  for(unsigned k=0;k<3;k++)if(k!=j){
   if(k==0&&air_gate){if(fabsf(x-center(0))<=air_radius())return -1;}
   else if(x>=low(k)&&x<=high(k))return -1;
  }
 }
 return best;
}
static void csv_header(void){out("time_ms,mode,status,material,raw_material,confidence_pct,dc_mV,dc_span_mV,peak_mV,vpp_mV,rms_mV,amp_sd_mV,windows,rejected,attempts,within_tolerance\r\n");}
static void invalid(const char *reason,const Reading *r,unsigned attempts,uint8_t binary){
 clear_tracking();
 if(csv)msg("%lu,%s,%s,UNKNOWN,UNKNOWN,,,,,,,,%u,%u,%u,0\r\n",(unsigned long)HAL_GetTick(),binary?"BINARY":"NORMAL",reason,r->a.n,r->rejected,attempts);
 else msg("%s%s | %u valid | %u rejected | %u attempt(s)\r\n",binary?"[BINARY DIAGNOSTIC] ":"",reason,r->a.n,r->rejected,attempts);
}
static int stabilize_label(int raw){
 if(raw<0){clear_tracking();return -1;}
 if(raw==held){candidate=-1;streak=0;return held;}
 if(raw!=candidate){candidate=raw;streak=1;}else streak++;
 if(streak>=hold_n){held=raw;candidate=-1;streak=0;}
 return held;
}
/* Optional bounded air tracking. Never change the original calibration or metals.
   Only trusted live AIR readings, at least 5 s, within half the original gate. */
static void track_air(int raw,int shown,unsigned conf,float x){
 float radius=fmaxf(3.0f,fmaxf(refs[0].mean*air_pct/100.0f,3.0f*sd(refs[0])));
 if(!air_auto||!air_gate||raw!=0||shown!=0||conf<80||fabsf(x-refs[0].mean)>radius*0.5f){air_streak=0;return;}
 if(!air_streak){air_since=HAL_GetTick();air_streak=1;return;}
 if((uint32_t)(HAL_GetTick()-air_since)>=5000U){
  float next=air_shift+0.02f*(x-center(0));
  air_shift=fmaxf(-radius*0.25f,fminf(radius*0.25f,next));
 }
}
static void read_once(uint8_t binary,uint8_t continuous){
 if(!ready){out("ADC not ready\r\n");live=0;return;}
 if(!refs[0].n||!refs[2].n||(!binary&&!refs[1].n)){
  out(binary?"Calibrate Air and Copper first\r\n":"Calibrate 0, 1 and 2 first\r\n");live=0;return;
 }
 Reading r;unsigned windows=binary?4U:avg,attempts=1;
 int ok=measure(windows,&r);
 if(!ok||!stable(&r)){attempts=2;ok=measure(windows*2U,&r);}
 if(!ok){invalid("INVALID_SIGNAL",&r,attempts,binary);return;}
 if(!stable(&r)){invalid("UNSTABLE_SIGNAL",&r,attempts,binary);return;}
 unsigned conf=0;uint8_t within=0;int raw=classify(r.a.mean,binary,&conf,&within);
 int shown=(continuous&&!binary)?stabilize_label(raw):raw;
 if(continuous&&!binary)track_air(raw,shown,conf,r.a.mean);
 const char *label=shown>=0?names[shown]:"UNKNOWN";
 const char *rawlabel=raw>=0?names[raw]:"UNKNOWN";
 const char *state=shown!=raw?"PENDING":(!within?"OUTSIDE_TOLERANCE":(raw<0?"AMBIGUOUS":"OK"));
 if(csv){
  msg("%lu,%s,%s,%s,%s,%u,%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u,%u\r\n",(unsigned long)HAL_GetTick(),binary?"BINARY":"NORMAL",state,label,rawlabel,conf,mv(r.dc),mv(r.bias.max-r.bias.min),mv(r.a.mean),mv(r.vpp),mv(r.rms),mv(sd(r.a)),r.a.n,r.rejected,attempts,within);return;
 }
 msg("%sMaterial: %s",binary?"[BINARY DIAGNOSTIC] ":"",label);
 if(method==2||binary)msg(" | Raw confidence: %u%%",conf);
 if(shown!=raw)msg(" | Candidate: %s (%u/%u)",rawlabel,streak,hold_n);
 if(!within)out(" | OUTSIDE TOLERANCE");
 if(r.rejected)msg(" | %u rejected",r.rejected);
 if(attempts>1)out(" | RETRIED");
 out("\r\n");
 if(debug){
  msg("DC: %ld mV | DC span: %ld mV | 100k peak: %ld mV | Vpp: %ld mV | RMS: %ld mV\r\n",mv(r.dc),mv(r.bias.max-r.bias.min),mv(r.a.mean),mv(r.vpp),mv(r.rms));
  msg("Amplitude SD: %ld mV | Windows: %u | Bias: %s\r\n",mv(sd(r.a)),r.a.n,auto_bias?"AUTO":"MANUAL");
 }
}
static void calibrate(unsigned j,int append){
 if(!ready){out("ADC not ready\r\n");return;}
 live=0;clear_tracking();msg("Calibrating %s (%s). Hold material and coils still...\r\n",names[j],append?"append":"replace");
 Stats a={0};unsigned failed=0;uint32_t start=HAL_GetTick();
 do{
  Reading r;
  if(measure(avg,&r)&&stable(&r))add(&a,r.a.mean);else failed++;
  HAL_Delay(20);
 }while((uint32_t)(HAL_GetTick()-start)<cal_ms);
 if(a.n<3||failed>a.n/3||100.0f*sd(a)>amp_cv*fmaxf(3.0f,a.mean)){out("Calibration failed: unstable/invalid acquisition. Previous reference retained.\r\n");return;}
 if(append)merge(&refs[j],a);else refs[j]=a;
 if(j==0)air_shift=0;
 Stats p=refs[j];msg("%s: %ld mV peak | SD %ld mV | observed %ld-%ld mV | %u collections | %u invalid this session\r\n",names[j],mv(p.mean),mv(sd(p)),mv(p.min),mv(p.max),p.n,failed);
 warnings();
}
static void help(void){menu=0;out("\r\n=== MRAS MATERIAL DETECTOR ===\r\n0 Air | 1 Aluminum | 2 Copper (replace calibration)\r\nADD 0/1/2 Append | CLEAR 0/1/2 Clear one\r\nR Read | L/LIVE Continuous | X/STOP Stop\r\nS Settings | M Classification | D Debug toggle\r\nI/STATUS Status | CSV ON/OFF Log | H/? Help\r\nRESET Clear calibration | Enter to submit\r\n");}
static void methods(void){menu=2;msg("\r\n=== CLASSIFICATION METHOD ===\r\nA Closest: nearest eligible calibrated reference\r\nB Strict: UNKNOWN outside tolerance or ambiguous\r\nC Closest + confidence: nearest with heuristic score\r\nGATE ON applies AIR presence test first; GATE OFF uses nearest of all 3.\r\nQ Main menu\r\nCurrent: %c\r\n",'A'+method);}
static void settings(void){menu=1;out("\r\n=== SETTINGS ===\r\nTOL 10 (1-100 percent)\r\nAVG 32 (4-64 windows)\r\nCAL 2000 (500-10000 ms)\r\nRATE 250 (50-5000 ms, minimum interval)\r\nHOLD 3 (1-10 matching live readings)\r\nAIR 2 (1-30 percent AIR gate; minimum 3 counts / 3 SD)\r\nGATE ON/OFF (AIR presence threshold)\r\nSTAB 5 (1-50 percent amplitude SD/mean limit)\r\nDRIFT 150 (10-1500 mV DC span limit)\r\nAUTOAIR ON/OFF (bounded air tracking)\r\nBIAS AUTO or BIAS 1.65 (volts)\r\nDEBUG ON/OFF | CSV ON/OFF\r\nDEFAULTS Restore defaults | Q Main menu\r\n");}
static void status(void){
 msg("Method %c | TOL %u%% | AVG %u | CAL %u ms | RATE %u ms | HOLD %u\r\n",'A'+method,tolerance,avg,cal_ms,rate_ms,hold_n);
 msg("AIR %u%% | GATE %s | STAB %u%% | DRIFT %u mV | AUTOAIR %s | shift %ld counts\r\n",air_pct,air_gate?"ON":"OFF",amp_cv,dc_limit,air_auto?"ON":"OFF",(long)air_shift);
 msg("Bias %s (%u mV manual) | Debug %s | Live %s | CSV %s%s\r\n",auto_bias?"AUTO":"MANUAL",bias_mv,debug?"ON":"OFF",live?"ON":"OFF",csv?"ON":"OFF",binary_mode?" | BINARY DIAGNOSTIC ACTIVE":"");
 for(unsigned j=0;j<3;j++){if(refs[j].n)msg("%s: %ld mV peak | SD %ld mV | observed %ld-%ld mV | %u collections\r\n",names[j],mv(center(j)),mv(sd(refs[j])),mv(refs[j].min),mv(refs[j].max),refs[j].n);else msg("%s: not calibrated\r\n",names[j]);}
 warnings();
}
static int number(const char *s,unsigned lo,unsigned hi,unsigned *outv){char *end;unsigned long v=strtoul(s,&end,10);if(!isdigit((unsigned char)*s)||*end||v<lo||v>hi)return 0;*outv=(unsigned)v;return 1;}
/* Decimal volts, no floating-point printf/scanf requirement. */
static int volts(const char *p,unsigned *v){unsigned whole=0,frac=0,digits=0;if(!isdigit((unsigned char)*p))return 0;while(isdigit((unsigned char)*p)){whole=whole*10+(*p++-'0');if(whole>3)return 0;}if(*p=='.'){p++;while(isdigit((unsigned char)*p)&&digits<3){frac=frac*10+(*p++-'0');digits++;}if(!digits)return 0;}if(*p)return 0;while(digits++<3)frac*=10;unsigned m=whole*1000+frac;if(m>VDDA_MV)return 0;*v=m;return 1;}
static void command(char *p){
 while(*p==' ')p++;
 size_t n=strlen(p);while(n&&p[n-1]==' ')p[--n]=0;
 for(size_t k=0;k<n;k++)p[k]=(char)tolower((unsigned char)p[k]);
 if(!*p)return;
 if(!strcmp(p,"panic")){
  if(binary_mode){binary_mode=0;live=0;clear_tracking();out("Binary diagnostic OFF; normal mode restored\r\n");return;}
  if(!ready||!refs[0].n||!refs[2].n){out("Calibrate Air and Copper first\r\n");return;}
  binary_mode=1;live=1;clear_tracking();out("[BINARY DIAGNOSTIC] AIR/COPPER only; aluminum excluded\r\n");
  read_once(1,1);last=HAL_GetTick();return;
 }
 if(!strcmp(p,"q")||!strcmp(p,"h")||!strcmp(p,"help")||!strcmp(p,"?")){help();return;}
 if(!strcmp(p,"s")||!strcmp(p,"settings")){live=0;settings();return;}
 if(!strcmp(p,"m")||!strcmp(p,"method")){live=0;methods();return;}
 if(menu==2&&n==1&&p[0]>='a'&&p[0]<='c'){method=p[0]-'a';clear_tracking();msg("Method %c selected\r\n",'A'+method);help();return;}
 if(!strcmp(p,"i")||!strcmp(p,"status")){status();return;}
 if(!strcmp(p,"d")||!strcmp(p,"debug")){debug=!debug;msg("Debug %s\r\n",debug?"ON":"OFF");return;}
 if(!strcmp(p,"debug on")){debug=1;out("Debug ON\r\n");return;}
 if(!strcmp(p,"debug off")){debug=0;out("Debug OFF\r\n");return;}
 if(!strcmp(p,"defaults")){live=0;binary_mode=0;defaults();out("Defaults restored; calibration retained\r\n");return;}
 if(!strcmp(p,"reset")){live=0;memset(refs,0,sizeof refs);air_shift=0;binary_mode=0;clear_tracking();out("Calibration cleared\r\n");return;}
 if(!strcmp(p,"bias auto")){auto_bias=1;clear_tracking();out("Auto DC removal ON\r\n");return;}
 if(!strncmp(p,"bias ",5)){if(volts(p+5,&bias_mv)){auto_bias=0;clear_tracking();msg("Manual bias %u mV\r\n",bias_mv);}else out("Use BIAS AUTO or BIAS 0.000 to 3.300\r\n");return;}
 if(!strcmp(p,"csv")||!strcmp(p,"csv on")){csv=1;csv_header();return;}
 if(!strcmp(p,"csv off")){csv=0;out("CSV OFF\r\n");return;}
 if(!strcmp(p,"gate on")||!strcmp(p,"gate off")){air_gate=!strcmp(p,"gate on");clear_tracking();msg("GATE %s\r\n",air_gate?"ON":"OFF");warnings();return;}
 if(!strcmp(p,"autoair on")||!strcmp(p,"autoair off")){air_auto=!strcmp(p,"autoair on");air_shift=0;clear_tracking();msg("AUTOAIR %s\r\n",air_auto?"ON":"OFF");return;}
 if(!strncmp(p,"add ",4)||!strncmp(p,"clear ",6)){
  int append=p[0]=='a';unsigned j;
  if(!number(p+(append?4:6),0,2,&j)){out("Use ADD or CLEAR followed by 0, 1 or 2\r\n");return;}
  if(append)calibrate(j,1);else{live=0;memset(&refs[j],0,sizeof refs[j]);if(j==0)air_shift=0;clear_tracking();msg("%s cleared\r\n",names[j]);}return;
 }
 struct {const char *key;unsigned lo,hi,*target;} opts[]={{"tol ",1,100,&tolerance},{"avg ",4,64,&avg},{"cal ",500,10000,&cal_ms},{"rate ",50,5000,&rate_ms},{"hold ",1,10,&hold_n},{"air ",1,30,&air_pct},{"stab ",1,50,&amp_cv},{"drift ",10,1500,&dc_limit}};
 for(unsigned k=0;k<sizeof opts/sizeof opts[0];k++){size_t l=strlen(opts[k].key);if(!strncmp(p,opts[k].key,l)){if(number(p+l,opts[k].lo,opts[k].hi,opts[k].target)){clear_tracking();msg("%s%u set\r\n",opts[k].key,*opts[k].target);if(k==0||k==5)warnings();}else msg("Range: %u-%u\r\n",opts[k].lo,opts[k].hi);return;}}
 if(n==1&&p[0]>='0'&&p[0]<='2'){calibrate(p[0]-'0',0);return;}
 if(!strcmp(p,"r")){read_once(binary_mode,0);return;}
 if(!strcmp(p,"x")||!strcmp(p,"stop")){live=0;clear_tracking();out("Live OFF\r\n");return;}
 if(!strcmp(p,"l")||!strcmp(p,"live")){if(!ready||!refs[0].n||(!binary_mode&&!refs[1].n)||!refs[2].n){out("ADC ready and required calibrations needed\r\n");return;}live=1;clear_tracking();last=HAL_GetTick()-rate_ms;out("Live ON; X or STOP to stop\r\n");return;}
 out("Unknown command; H for help\r\n");
}
void MRAS_Init(void){defaults();ready=HAL_ADCEx_Calibration_Start(&hadc,ADC_SINGLE_ENDED)==HAL_OK;out(ready?"\r\nMRAS L031 v3 ready\r\n":"ADC calibration failed\r\n");help();}
void MRAS_Task(void){
 uint8_t ch;
 /* Poll until RX FIFO/DR empty. Terminal must send CR or LF. */
 while(HAL_UART_Receive(&huart2,&ch,1,1)==HAL_OK){
  if(ch=='\r'||ch=='\n'){if(overflow){out("Command too long\r\n");}else if(pos){line[pos]=0;command(line);}pos=0;overflow=0;}
  else if(ch==8||ch==127){if(pos)pos--;}
  else if(ch>=32&&ch<127){if(pos<sizeof line-1)line[pos++]=(char)ch;else overflow=1;}
 }
 if(live&&!pos&&(uint32_t)(HAL_GetTick()-last)>=(binary_mode&&rate_ms>100U?100U:rate_ms)){last=HAL_GetTick();read_once(binary_mode,1);}
}
