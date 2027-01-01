import unittest
from host_test import COMPILER, compile_run

@unittest.skipUnless(COMPILER, 'Host C compiler unavailable')
class WifiFmDemodulator(unittest.TestCase):
    def test_fm_tone_generates_audio(self):
        compile_run(r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "t_pager_wifi_fm.h"
#include "t_pager_wifi_fm.c"
int main(void) {
    static uint32_t iq[16380];
    int16_t audio[128];
    float phase = 0.0f;
    for (unsigned n = 0; n < 16380; ++n) {
        float t = (float)n / 16000000.0f;
        float deviation = 75000.0f * sinf(2.0f * 3.14159265358979323846f * 1000.0f * t);
        phase += 2.0f * 3.14159265358979323846f * deviation / 16000000.0f;
        int i = (int)lrintf(cosf(phase) * 400.0f);
        int q = (int)lrintf(sinf(phase) * 400.0f);
        iq[n] = ((uint32_t)i & 1023u) | (((uint32_t)q & 1023u) << 10);
    }
    t_pager_wifi_fm_reset();
    size_t count = t_pager_wifi_fm_demodulate(iq, 16380, 1, audio, 128);
    assert(count >= 40 && count <= 60);
    int64_t energy = 0;
    for (size_t n = 0; n < count; ++n) energy += (int32_t)audio[n] * audio[n];
    assert(energy / (int64_t)count > 1000000);
    return 0;
}
''')
