/* Experimental wideband FM demodulator for the ESP32-S3 raw Wi-Fi IQ10 path. */
#include "t_pager_wifi_fm.h"
#include <math.h>
#include <stdbool.h>

#define FM_IQ_RATE_HZ 250000.0f
#define AUDIO_RATE_HZ 48000.0f
#define PI_F 3.14159265358979323846f

static int32_t stage1_i, stage1_q, stage2_i, stage2_q;
static unsigned stage1_count, stage2_count;
static float previous_i, previous_q, audio_lp, dc, deemphasis, resample_phase;
static bool have_previous;

void t_pager_wifi_fm_reset(void)
{
    stage1_i = stage1_q = stage2_i = stage2_q = 0;
    stage1_count = stage2_count = 0;
    previous_i = previous_q = audio_lp = dc = deemphasis = resample_phase = 0.0f;
    have_previous = false;
}

static int16_t saturate_audio(float value)
{
    if (value > 30000.0f) value = 30000.0f;
    if (value < -30000.0f) value = -30000.0f;
    return (int16_t)value;
}

size_t t_pager_wifi_fm_demodulate(const uint32_t *iq10, size_t count, unsigned mode,
                                  int16_t *audio, size_t capacity)
{
    if (!iq10 || !audio || !capacity || mode != 1) return 0;
    const float deviation_hz = 75000.0f;
    const float phase_scale = FM_IQ_RATE_HZ / (2.0f * PI_F * deviation_hz);
    const float lp_alpha = 1.0f - expf(-2.0f * PI_F * 16000.0f / FM_IQ_RATE_HZ);
    const float deemph_alpha = 1.0f - expf(-1.0f / (AUDIO_RATE_HZ * 75.0e-6f));
    size_t produced = 0;
    for (size_t n = 0; n < count; ++n) {
        int32_t i = (int32_t)(iq10[n] << 22) >> 22;
        int32_t q = (int32_t)(iq10[n] << 12) >> 22;
        stage1_i += i;
        stage1_q += q;
        if (++stage1_count != 8) continue;
        int32_t first_i = stage1_i / 8;
        int32_t first_q = stage1_q / 8;
        stage1_i = stage1_q = 0;
        stage1_count = 0;
        stage2_i += first_i;
        stage2_q += first_q;
        if (++stage2_count != 8) continue;
        float current_i = (float)stage2_i / 64.0f;
        float current_q = (float)stage2_q / 64.0f;
        stage2_i = stage2_q = 0;
        stage2_count = 0;
        if (!have_previous) {
            previous_i = current_i;
            previous_q = current_q;
            have_previous = true;
            continue;
        }
        float cross = previous_i * current_q - previous_q * current_i;
        float dot = previous_i * current_i + previous_q * current_q;
        previous_i = current_i;
        previous_q = current_q;
        float demod = atan2f(cross, dot) * phase_scale;
        dc += (demod - dc) * 0.001f;
        demod -= dc;
        audio_lp += lp_alpha * (demod - audio_lp);
        resample_phase += AUDIO_RATE_HZ;
        if (resample_phase >= FM_IQ_RATE_HZ) {
            resample_phase -= FM_IQ_RATE_HZ;
            deemphasis += deemph_alpha * (audio_lp - deemphasis);
            if (produced < capacity) audio[produced++] = saturate_audio(deemphasis * 11500.0f);
        }
    }
    return produced;
}
