#include "t_pager_wifi_fm.h"
#include <math.h>
#include <stdbool.h>
#define IQ_RATE 250000.0f
#define AUDIO_RATE 48000.0f
#define PI_F 3.14159265358979323846f
static int32_t a_i,a_q,b_i,b_q; static unsigned ca,cb;
static float pi,pq,lp,dc,de,phase; static bool have;
void t_pager_wifi_fm_reset(void){a_i=a_q=b_i=b_q=0;ca=cb=0;pi=pq=lp=dc=de=phase=0;have=false;}
static int16_t sat(float x){if(x>30000)x=30000;if(x< -30000)x=-30000;return (int16_t)x;}
size_t t_pager_wifi_fm_demodulate(const uint32_t *iq,size_t n,unsigned mode,int16_t *out,size_t cap){
 if(!iq||!out||!cap||mode>2)return 0;
 float dev=mode==0?75000.0f:5000.0f,cut=mode==0?15000.0f:mode==1?4500.0f:6000.0f;
 float scale=IQ_RATE/(2*PI_F*dev),alpha=1-expf(-2*PI_F*cut/IQ_RATE),da=1-expf(-1/(AUDIO_RATE*75e-6f));size_t made=0;
 for(size_t k=0;k<n;k++){int32_t i=(int32_t)(iq[k]<<22)>>22,q=(int32_t)(iq[k]<<12)>>22;a_i+=i;a_q+=q;if(++ca!=8)continue;int32_t x=a_i/8,y=a_q/8;a_i=a_q=0;ca=0;b_i+=x;b_q+=y;if(++cb!=8)continue;float ci=(float)b_i/64,cq=(float)b_q/64;b_i=b_q=0;cb=0;float d;
 if(mode==2){float env=sqrtf(ci*ci+cq*cq);dc+=(env-dc)*.002f;d=env-dc;}else{if(!have){pi=ci;pq=cq;have=true;continue;}float cross=pi*cq-pq*ci,dot=pi*ci+pq*cq;pi=ci;pq=cq;d=atan2f(cross,dot)*scale;dc+=(d-dc)*.001f;d-=dc;}
 lp+=alpha*(d-lp);phase+=AUDIO_RATE;if(phase>=IQ_RATE){phase-=IQ_RATE;float s=lp;if(mode==0){de+=da*(s-de);s=de;}if(made<cap)out[made++]=sat(s*(mode==2?18000:11500));}}
 return made;}
