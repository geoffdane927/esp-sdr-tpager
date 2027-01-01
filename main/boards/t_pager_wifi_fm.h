#pragma once
#include <stddef.h>
#include <stdint.h>

/* Convert ESP32-S3 Wi-Fi PHY IQ10 snapshots (16 Msps) to mono 48 kHz WFM audio.
 * The RF must be centred on the FM carrier; this is an experimental 2.4 GHz IF receiver. */
void t_pager_wifi_fm_reset(void);
size_t t_pager_wifi_fm_demodulate(const uint32_t *iq10, size_t count, unsigned mode,
                                  int16_t *audio, size_t capacity);
