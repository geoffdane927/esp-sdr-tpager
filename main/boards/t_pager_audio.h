#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"

bool t_pager_audio_init(i2c_master_bus_handle_t bus,
                        i2c_master_dev_handle_t expander);
bool t_pager_audio_write(const int16_t *stereo, size_t frames,
                         size_t *frames_written, TickType_t timeout);
bool t_pager_audio_ready(void);
/* RSSI sonification is an audible signal-strength monitor, not AM/FM audio. */
void t_pager_audio_set_rf_sonification(bool enabled, uint32_t frequency_hz);
