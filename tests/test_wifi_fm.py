import unittest
from host_test import COMPILER, compile_run
@unittest.skipUnless(COMPILER,'Host C compiler unavailable')
class WifiRadioModes(unittest.TestCase):
 def test_wfm_nfm_and_am(self):
  compile_run(r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "t_pager_wifi_fm.h"
#include "t_pager_wifi_fm.c"
static void fm(unsigned mode,float dev){static uint32_t iq[16380];int16_t out[128];float ph=0;for(unsigned n=0;n<16380;n++){float t=(float)n/16000000,d=dev*sinf(2*3.14159265f*1000*t);ph+=2*3.14159265f*d/16000000;int i=lrintf(cosf(ph)*400),q=lrintf(sinf(ph)*400);iq[n]=((uint32_t)i&1023)|(((uint32_t)q&1023)<<10);}t_pager_wifi_fm_reset();size_t c=t_pager_wifi_fm_demodulate(iq,16380,mode,out,128);assert(c>=40&&c<=60);int64_t e=0;for(size_t i=0;i<c;i++)e+=(int32_t)out[i]*out[i];assert(e/(int64_t)c>100000);}
int main(){fm(0,75000);fm(1,5000);static uint32_t iq[16380];int16_t out[128];for(unsigned n=0;n<16380;n++){float t=(float)n/16000000,a=350+100*sinf(2*3.14159265f*1000*t);iq[n]=((uint32_t)lrintf(a)&1023);}t_pager_wifi_fm_reset();size_t c=t_pager_wifi_fm_demodulate(iq,16380,2,out,128);assert(c>=40&&c<=60);int64_t e=0;for(size_t i=0;i<c;i++)e+=(int32_t)out[i]*out[i];assert(e/(int64_t)c>100000);return 0;}
''')
