/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <string.h>
#include <stdarg.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc;
DMA_HandleTypeDef hdma_adc;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize ("Os")
#endif
/* MRAS L031: PA0, TIM2 TRGO, nominal 800 kS/s, external 100 kHz. */

#define N 64U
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
static int32_t air_shift;
static uint32_t air_since;
static uint32_t last;
static char line[64];
static unsigned pos;
static uint8_t overflow;
static const char *const names[]={"AIR","ALUMINUM","COPPER"};
/* Fixed point: 16 units per ADC count. No floating point or printf. */
#define SCALE 16
#define STAT_MAX 32768U
static const int16_t c[8]={256,181,0,-181,-256,-181,0,181};
static const int16_t s[8]={0,181,256,181,0,-181,-256,-181};
typedef struct {uint32_t sum; uint64_t squares; int32_t mean,min,max; unsigned n;} Stats;
typedef struct {Stats a; int32_t dc,rms,vpp; Stats bias; unsigned rejected;} Reading;
static Stats refs[3];
static int32_t min32(int32_t a,int32_t b){return a<b?a:b;}
static int32_t max32(int32_t a,int32_t b){return a>b?a:b;}
static int32_t abs32(int32_t a){return a<0?-a:a;}
static uint32_t root64(uint64_t x){uint64_t r=0,b=UINT64_C(1)<<62;while(b>x)b>>=2;while(b){if(x>=r+b){x-=r+b;r=(r>>1)+b;}else r>>=1;b>>=2;}return (uint32_t)r;}
static void out(const char *p){HAL_UART_Transmit(&huart2,(uint8_t*)p,(uint16_t)strlen(p),200);}
/* Bounded formatter supports only the integer formats used below. */
static void put(char **p,char *end,char c){if(*p<end)*(*p)++=c;}
static void digits(char **p,char *end,unsigned long v){char b[24];unsigned n=0;do{b[n++]=(char)('0'+v%10);v/=10;}while(v);while(n)put(p,end,b[--n]);}
static void msg(const char *fmt,...){char b[224],*p=b,*end=b+sizeof b-1;va_list ap;va_start(ap,fmt);while(*fmt){if(*fmt!='%'){put(&p,end,*fmt++);continue;}fmt++;int lng=0;if(*fmt=='l'){lng=1;fmt++;}switch(*fmt){case 's':{const char *v=va_arg(ap,const char*);while(*v)put(&p,end,*v++);break;}case 'c':put(&p,end,(char)va_arg(ap,int));break;case 'u':digits(&p,end,lng?va_arg(ap,unsigned long):va_arg(ap,unsigned));break;case 'd':{long v=lng?va_arg(ap,long):va_arg(ap,int);if(v<0)put(&p,end,'-');digits(&p,end,v<0?0UL-(unsigned long)v:(unsigned long)v);break;}case '%':put(&p,end,'%');break;default:break;}if(*fmt)fmt++;}va_end(ap);*p=0;out(b);}
static void add(Stats *p,int32_t x){if(p->n>=STAT_MAX)return;if(!p->n)p->min=p->max=x;else{p->min=min32(p->min,x);p->max=max32(p->max,x);}p->sum+=(uint32_t)x;p->squares+=(uint64_t)x*x;p->n++;p->mean=(int32_t)((p->sum+p->n/2)/p->n);}
static void merge(Stats *p,Stats q){if(!q.n||p->n+q.n>STAT_MAX)return;if(!p->n){*p=q;return;}p->sum+=q.sum;p->squares+=q.squares;p->n+=q.n;p->mean=(int32_t)((p->sum+p->n/2)/p->n);p->min=min32(p->min,q.min);p->max=max32(p->max,q.max);}
static void clear_tracking(void){held=candidate=-1;streak=air_streak=0;air_since=0;}
static int32_t sd(Stats p){if(p.n<2)return 0;uint64_t correction=(uint64_t)p.sum*p.sum/p.n;return (int32_t)root64((p.squares-correction)/(p.n-1));}
static long mv(int32_t x){int32_t d=(int32_t)(ADC_MAX*SCALE);return (long)((x*(int32_t)VDDA_MV+(x<0?-d/2:d/2))/d);}
static void defaults(void){avg=32;tolerance=10;cal_ms=2000;rate_ms=250;bias_mv=1650;auto_bias=1;debug=1;method=2;hold_n=3;air_pct=2;amp_cv=5;dc_limit=150;air_gate=1;air_auto=0;air_shift=0;csv=0;clear_tracking();}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h){if(h==&hadc){HAL_TIM_Base_Stop(&htim2);done=1;}}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h){if(h==&hadc){HAL_TIM_Base_Stop(&htim2);adc_error=1;}}

/* DMA NORMAL, halfword/halfword, memory increment, timer triggered. */
static int capture(void){
 done=0;adc_error=0;
 __HAL_TIM_SET_COUNTER(&htim2,0);
 if(HAL_ADC_Start_DMA(&hadc,(uint32_t*)samples,N)!=HAL_OK){HAL_ADC_Stop_DMA(&hadc);return 0;}
 if(HAL_TIM_Base_Start(&htim2)!=HAL_OK){HAL_ADC_Stop_DMA(&hadc);return 0;}
 uint32_t t=HAL_GetTick();
 while(!done&&!adc_error&&(uint32_t)(HAL_GetTick()-t)<20U){}
 HAL_TIM_Base_Stop(&htim2);
 return HAL_ADC_Stop_DMA(&hadc)==HAL_OK && done&&!adc_error;
}
/* 8 carrier periods per block. Each block has its own measured DC mean.
   I/Q magnitude is independent of carrier phase at nominal frequency. */
static int analyze(const uint16_t *x,int32_t *amp,int32_t *dc,int32_t *rms,int32_t *vpp){
 uint32_t sum=0;uint16_t lo=ADC_MAX,hi=0;
 for(unsigned k=0;k<N;k++){if(x[k]<=5||x[k]>=4090)return 0;sum+=x[k];if(x[k]<lo)lo=x[k];if(x[k]>hi)hi=x[k];}
 *dc=(int32_t)((sum*SCALE+N/2)/N);
 int32_t base=auto_bias?*dc:(int32_t)((bias_mv*ADC_MAX*SCALE+VDDA_MV/2)/VDDA_MV);
 int32_t i=0,q=0;uint64_t energy=0;
 for(unsigned k=0;k<N;k++){int32_t y=(int32_t)x[k]*SCALE-base;i+=y*c[k&7];q+=y*s[k&7];energy+=(uint64_t)((int64_t)y*y);}
 uint64_t power=(uint64_t)((int64_t)i*i)+(uint64_t)((int64_t)q*q);
 *amp=(int32_t)((2U*root64(power)+N*128U)/(N*256U));
 *rms=(int32_t)root64(energy/N);*vpp=(hi-lo)*SCALE;return 1;
}
static int measure(unsigned windows,Reading *r){
 memset(r,0,sizeof *r);
 for(unsigned k=0;k<windows;k++){int32_t a,b,e,p;if(!capture()||!analyze(samples,&a,&b,&e,&p)){r->rejected++;continue;}add(&r->a,a);add(&r->bias,b);r->dc+=b;r->rms+=e;r->vpp+=p;}
 if(!r->a.n)return 0;
 r->dc/= (int32_t)r->a.n;r->rms/=(int32_t)r->a.n;r->vpp/=(int32_t)r->a.n;return r->a.n==windows;
}
static int32_t center(unsigned j){return refs[j].mean+(j==0?air_shift:0);}
static int32_t band(unsigned j){return max32(3*SCALE,max32(center(j)*(int32_t)tolerance/100,3*sd(refs[j])));}
static int32_t low(unsigned j){return min32(center(j)-band(j),refs[j].min+(j==0?air_shift:0));}
static int32_t high(unsigned j){return max32(center(j)+band(j),refs[j].max+(j==0?air_shift:0));}
static int32_t air_radius(void){return max32(3*SCALE,max32(abs32(center(0))*(int32_t)air_pct/100,3*sd(refs[0])));}
static void warnings(void){
 for(unsigned j=0;j<3;j++)for(unsigned k=j+1;k<3;k++)
  if(refs[j].n&&refs[k].n&&low(j)<=high(k)&&low(k)<=high(j))
   msg("WARNING: %s/%s ranges overlap.\r\n",names[j],names[k]);
 if(air_gate&&refs[0].n)for(unsigned j=1;j<3;j++)if(refs[j].n&&
  refs[j].min<=center(0)+air_radius()&&refs[j].max>=center(0)-air_radius())
   msg("WARNING: %s overlaps AIR gate; adjust AIR/GATE.\r\n",names[j]);
}
static int stable(const Reading *r){return r->a.n&&100*sd(r->a)<=(int32_t)amp_cv*max32(3*SCALE,r->a.mean)&&(r->bias.max-r->bias.min)*(int32_t)VDDA_MV<=(int32_t)dc_limit*(int32_t)ADC_MAX*SCALE;}
static int classify(int32_t x,uint8_t binary,unsigned *confidence,uint8_t *within){
 int best=-1;int32_t d=INT32_MAX,second=INT32_MAX;*confidence=0;*within=0;
 if(!refs[0].n||!refs[2].n||(!binary&&!refs[1].n))return -2;
 int gate_air=!binary&&air_gate&&abs32(x-center(0))<=air_radius();
 for(unsigned j=0;j<3;j++){if(binary&&j==1)continue;if(!binary&&air_gate&&((gate_air&&j!=0)||(!gate_air&&j==0)))continue;int32_t e=abs32(x-center(j));if(e<d){second=d;d=e;best=(int)j;}else if(e<second)second=e;}
 if(best<0)return -1;
 unsigned j=(unsigned)best;
 for(unsigned k=0;k<3;k++)if(k!=j&&(!binary||k!=1))second=min32(second,abs32(x-center(k)));
 int32_t width=max32(3*SCALE,gate_air?air_radius():max32(center(j)-low(j),high(j)-center(j)));
 int32_t fit=max32(0,1000-(1000*d)/width),margin=max32(0,1000-(1000*d)/max32(second,1));
 if(second==d)margin=0;
 *confidence=(unsigned)((fit*margin+5000)/10000);
 *within=gate_air?1:(x>=low(j)&&x<=high(j));
 if(!binary&&method==1){if(!*within||second-d<3*SCALE)return -1;for(unsigned k=0;k<3;k++)if(k!=j){if(k==0&&air_gate){if(abs32(x-center(0))<=air_radius())return -1;}else if(x>=low(k)&&x<=high(k))return -1;}}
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
static void track_air(int raw,int shown,unsigned conf,int32_t x){
 int32_t radius=max32(3*SCALE,max32(refs[0].mean*(int32_t)air_pct/100,3*sd(refs[0])));
 if(!air_auto||!air_gate||raw!=0||shown!=0||conf<80||abs32(x-refs[0].mean)>radius/2){air_streak=0;return;}
 if(!air_streak){air_since=HAL_GetTick();air_streak=1;return;}
 if((uint32_t)(HAL_GetTick()-air_since)>=5000U){int32_t delta=x-center(0);int32_t step=delta/50;if(!step&&delta)step=delta>0?1:-1;air_shift=max32(-radius/4,min32(radius/4,air_shift+step));}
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
/* Raw diagnostic works even before material calibration. */
static void raw_measure(void){
 if(!ready){out("ADC not ready\r\n");return;}
 Reading r; unsigned attempts=1; int ok=measure(avg,&r);
 if(!ok||!stable(&r)){attempts=2;ok=measure(avg*2U,&r);}
 if(!r.a.n){out("INVALID_SIGNAL: no valid windows\r\n");return;}
 msg("RAW | %s | DC %ld mV | DC span %ld mV | 100k peak %ld mV | Vpp %ld mV | RMS %ld mV\r\n",!ok?"INVALID_SIGNAL":(!stable(&r)?"UNSTABLE_SIGNAL":"OK"),mv(r.dc),mv(r.bias.max-r.bias.min),mv(r.a.mean),mv(r.vpp),mv(r.rms));
 msg("Amplitude SD %ld mV | Windows %u | Rejected %u | Attempts %u\r\n",mv(sd(r.a)),r.a.n,r.rejected,attempts);
}
static void calibrate(unsigned j,int append){
 if(!ready){out("ADC not ready\r\n");return;}
 live=0;clear_tracking();msg("Calibrating %s (%s). Hold still...\r\n",names[j],append?"append":"replace");
 Stats a={0};unsigned failed=0;uint32_t start=HAL_GetTick();
 do{
  Reading r;
  if(measure(avg,&r)&&stable(&r))add(&a,r.a.mean);else failed++;
  HAL_Delay(20);
 }while((uint32_t)(HAL_GetTick()-start)<cal_ms);
 if(a.n<3||failed>a.n/3||100*sd(a)>(int32_t)amp_cv*max32(3*SCALE,a.mean)){out("Calibration failed; old reference retained.\r\n");return;}
 if(append&&refs[j].n+a.n>STAT_MAX){out("Calibration full; replace reference first\r\n");return;}
 if(append)merge(&refs[j],a);else refs[j]=a;
 if(j==0)air_shift=0;
 Stats p=refs[j];msg("%s: %ld mV peak | SD %ld mV | observed %ld-%ld mV | %u collections | %u invalid this session\r\n",names[j],mv(p.mean),mv(sd(p)),mv(p.min),mv(p.max),p.n,failed);
 warnings();
}
static void help(void){menu=0;out("\r\n=== MRAS MATERIAL DETECTOR ===\r\n0 Air | 1 Aluminum | 2 Copper (replace)\r\nADD 0/1/2 | CLEAR 0/1/2\r\nR Read | MEASURE Raw | L/LIVE | X/STOP\r\nS Settings | M Classification | D Debug toggle\r\nI/STATUS | CSV ON/OFF | H/? Help\r\nRESET Clear calibration | Enter to submit\r\n");}
static void methods(void){menu=2;msg("\r\n=== CLASSIFICATION METHOD ===\r\nA Closest: nearest reference\r\nB Strict: UNKNOWN if ambiguous/outside tolerance\r\nC Closest + heuristic confidence\r\nGATE ON: AIR first. OFF: all 3.\r\nQ Main menu\r\nCurrent: %c\r\n",'A'+method);}
static void settings(void){menu=1;out("\r\n=== SETTINGS ===\r\nTOL 10 (1-100 percent)\r\nAVG 32 (4-64 windows)\r\nCAL 2000 (500-10000 ms)\r\nRATE 250 (50-5000 ms)\r\nHOLD 3 (1-10 readings)\r\nAIR 2 (1-30%; min 3 counts/3 SD)\r\nGATE ON/OFF\r\nSTAB 5 (1-50% SD/mean)\r\nDRIFT 150 (10-1500 mV)\r\nAUTOAIR ON/OFF\r\nBIAS AUTO or BIAS 1.65 (volts)\r\nDEBUG ON/OFF | CSV ON/OFF\r\nDEFAULTS | Q Main menu\r\n");}
static void status(void){
 msg("Method %c | TOL %u%% | AVG %u | CAL %u ms | RATE %u ms | HOLD %u\r\n",'A'+method,tolerance,avg,cal_ms,rate_ms,hold_n);
 msg("AIR %u%% | GATE %s | STAB %u%% | DRIFT %u mV | AUTOAIR %s | shift %ld counts\r\n",air_pct,air_gate?"ON":"OFF",amp_cv,dc_limit,air_auto?"ON":"OFF",(long)(air_shift/SCALE));
 msg("Bias %s (%u mV manual) | Debug %s | Live %s | CSV %s%s\r\n",auto_bias?"AUTO":"MANUAL",bias_mv,debug?"ON":"OFF",live?"ON":"OFF",csv?"ON":"OFF",binary_mode?" | BINARY DIAGNOSTIC ACTIVE":"");
 for(unsigned j=0;j<3;j++){if(refs[j].n)msg("%s: %ld mV peak | SD %ld mV | observed %ld-%ld mV | %u collections\r\n",names[j],mv(center(j)),mv(sd(refs[j])),mv(refs[j].min),mv(refs[j].max),refs[j].n);else msg("%s: not calibrated\r\n",names[j]);}
 warnings();
}
static int isdigit_ascii(char c){return c>='0'&&c<='9';}
static int number(const char *s,unsigned lo,unsigned hi,unsigned *outv){unsigned v=0;if(!isdigit_ascii(*s))return 0;while(isdigit_ascii(*s)){unsigned d=(unsigned)(*s++-'0');if(v>hi/10||(v==hi/10&&d>hi%10))return 0;v=v*10+d;}if(*s||v<lo)return 0;*outv=v;return 1;}
/* Decimal volts, no floating-point printf/scanf requirement. */
static int volts(const char *p,unsigned *v){unsigned whole=0,frac=0,digits=0;if(!isdigit_ascii(*p))return 0;while(isdigit_ascii(*p)){whole=whole*10+(*p++-'0');if(whole>3)return 0;}if(*p=='.'){p++;while(isdigit_ascii(*p)&&digits<3){frac=frac*10+(*p++-'0');digits++;}if(!digits)return 0;}if(*p)return 0;while(digits++<3)frac*=10;unsigned m=whole*1000+frac;if(m>VDDA_MV)return 0;*v=m;return 1;}
static void command(char *p){
 while(*p==' ')p++;
 size_t n=strlen(p);while(n&&p[n-1]==' ')p[--n]=0;
 for(size_t k=0;k<n;k++)if(p[k]>='A'&&p[k]<='Z')p[k]+='a'-'A';
 if(!*p)return;
 if(!strcmp(p,"panic")){
  if(binary_mode){binary_mode=0;live=0;clear_tracking();out("Binary diagnostic OFF\r\n");return;}
  if(!ready||!refs[0].n||!refs[2].n){out("Calibrate Air and Copper first\r\n");return;}
  binary_mode=1;live=1;clear_tracking();out("[BINARY DIAGNOSTIC] AIR/COPPER only\r\n");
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
 if(!strcmp(p,"defaults")){live=0;binary_mode=0;defaults();out("Defaults restored; refs kept\r\n");return;}
 if(!strcmp(p,"reset")){live=0;memset(refs,0,sizeof refs);air_shift=0;binary_mode=0;clear_tracking();out("Calibration cleared\r\n");return;}
 if(!strcmp(p,"bias auto")){auto_bias=1;clear_tracking();out("Auto DC removal ON\r\n");return;}
 if(!strncmp(p,"bias ",5)){if(volts(p+5,&bias_mv)){auto_bias=0;clear_tracking();msg("Manual bias %u mV\r\n",bias_mv);}else out("BIAS AUTO or 0.000-3.300\r\n");return;}
 if(!strcmp(p,"csv")||!strcmp(p,"csv on")){csv=1;csv_header();return;}
 if(!strcmp(p,"csv off")){csv=0;out("CSV OFF\r\n");return;}
 if(!strcmp(p,"gate on")||!strcmp(p,"gate off")){air_gate=!strcmp(p,"gate on");clear_tracking();msg("GATE %s\r\n",air_gate?"ON":"OFF");warnings();return;}
 if(!strcmp(p,"autoair on")||!strcmp(p,"autoair off")){air_auto=!strcmp(p,"autoair on");air_shift=0;clear_tracking();msg("AUTOAIR %s\r\n",air_auto?"ON":"OFF");return;}
 if(!strncmp(p,"add ",4)||!strncmp(p,"clear ",6)){
  int append=p[0]=='a';unsigned j;
  if(!number(p+(append?4:6),0,2,&j)){out("Use ADD/CLEAR 0, 1 or 2\r\n");return;}
  if(append)calibrate(j,1);else{live=0;memset(&refs[j],0,sizeof refs[j]);if(j==0)air_shift=0;clear_tracking();msg("%s cleared\r\n",names[j]);}return;
 }
 struct {const char *key;unsigned lo,hi,*target;} opts[]={{"tol ",1,100,&tolerance},{"avg ",4,64,&avg},{"cal ",500,10000,&cal_ms},{"rate ",50,5000,&rate_ms},{"hold ",1,10,&hold_n},{"air ",1,30,&air_pct},{"stab ",1,50,&amp_cv},{"drift ",10,1500,&dc_limit}};
 for(unsigned k=0;k<sizeof opts/sizeof opts[0];k++){size_t l=strlen(opts[k].key);if(!strncmp(p,opts[k].key,l)){if(number(p+l,opts[k].lo,opts[k].hi,opts[k].target)){clear_tracking();msg("%s%u set\r\n",opts[k].key,*opts[k].target);if(k==0||k==5)warnings();}else msg("Range: %u-%u\r\n",opts[k].lo,opts[k].hi);return;}}
 if(n==1&&p[0]>='0'&&p[0]<='2'){calibrate(p[0]-'0',0);return;}
 if(!strcmp(p,"measure")||!strcmp(p,"raw")){raw_measure();return;}
 if(!strcmp(p,"r")){read_once(binary_mode,0);return;}
 if(!strcmp(p,"x")||!strcmp(p,"stop")){live=0;clear_tracking();out("Live OFF\r\n");return;}
 if(!strcmp(p,"l")||!strcmp(p,"live")){if(!ready||!refs[0].n||(!binary_mode&&!refs[1].n)||!refs[2].n){out("ADC/calibration not ready\r\n");return;}live=1;clear_tracking();last=HAL_GetTick()-rate_ms;out("Live ON; X or STOP to stop\r\n");return;}
 out("Unknown command; H for help\r\n");
}
void MRAS_Init(void){defaults();ready=HAL_ADCEx_Calibration_Start(&hadc,ADC_SINGLE_ENDED)==HAL_OK;out(ready?"\r\nMRAS L031 v4 optimized ready\r\n":"ADC calibration failed\r\n");help();}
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
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init();

/* USER CODE BEGIN 2 */
  MRAS_Init();
/* USER CODE END 2 */


  /* Infinite loop */

/* USER CODE BEGIN WHILE */
while (1)
{
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    MRAS_Task();
  }
/* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLLMUL_4;
  RCC_OscInitStruct.PLL.PLLDIV = RCC_PLLDIV_2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC_Init(void)
{

  /* USER CODE BEGIN ADC_Init 0 */

  /* USER CODE END ADC_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC_Init 1 */

  /* USER CODE END ADC_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc.Instance = ADC1;
  hadc.Init.OversamplingMode = DISABLE;
  hadc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc.Init.Resolution = ADC_RESOLUTION_12B;
  hadc.Init.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  hadc.Init.ScanConvMode = ADC_SCAN_DIRECTION_FORWARD;
  hadc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc.Init.ContinuousConvMode = DISABLE;
  hadc.Init.DiscontinuousConvMode = DISABLE;
  hadc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc.Init.DMAContinuousRequests = ENABLE;
  hadc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc.Init.LowPowerAutoWait = DISABLE;
  hadc.Init.LowPowerFrequencyMode = DISABLE;
  hadc.Init.LowPowerAutoPowerOff = DISABLE;
  if (HAL_ADC_Init(&hadc) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel to be converted.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;
  if (HAL_ADC_ConfigChannel(&hadc, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC_Init 2 */

  /* USER CODE END ADC_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 39;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
