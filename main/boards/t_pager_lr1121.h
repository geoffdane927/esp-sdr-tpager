#pragma once
#include "driver/spi_master.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define TPAGER_LR1121_CS 36
#define TPAGER_LR1121_IRQ 14
#define TPAGER_LR1121_RESET 47
#define TPAGER_LR1121_BUSY 48
#define TPAGER_LR1121_FREQ_MIN_SUBGHZ_HZ 150000000UL
#define TPAGER_LR1121_FREQ_MAX_SUBGHZ_HZ 960000000UL
#define TPAGER_LR1121_FREQ_MIN_HF_HZ 1900000000UL
#define TPAGER_LR1121_FREQ_MAX_HF_HZ 2500000000UL
#define TPAGER_LR1121_MAX_PACKET 255
typedef enum { TPAGER_LR1121_SUBGHZ=0, TPAGER_LR1121_2G4=1 } t_pager_lr1121_band_t;
typedef enum { TPAGER_RF_PRESET_OFF=0, TPAGER_RF_PRESET_433_ACTIVITY, TPAGER_RF_PRESET_WEATHER_ACTIVITY, TPAGER_RF_PRESET_FRS_ACTIVITY, TPAGER_RF_PRESET_915_ACTIVITY, TPAGER_RF_PRESET_LORAWAN_US915_CH38, TPAGER_RF_PRESET_LORA_PRIVATE_915, TPAGER_RF_PRESET_24G_ACTIVITY, TPAGER_RF_PRESET_BLE_ADVERTISING, TPAGER_RF_PRESET_METEOR_EXPERIMENT, TPAGER_RF_PRESET_COUNT } t_pager_rf_preset_t;
typedef struct { uint32_t frequency_hz; int8_t rssi_dbm; bool valid; } t_pager_lr1121_scan_result_t;
typedef struct { uint8_t length; uint8_t data[TPAGER_LR1121_MAX_PACKET]; int8_t rssi_dbm; int8_t snr_db; uint32_t frequency_hz; bool ble_advertisement; } t_pager_lr1121_packet_t;
esp_err_t t_pager_lr1121_init(spi_host_device_t host);
esp_err_t t_pager_lr1121_apply_preset(t_pager_rf_preset_t preset,uint32_t *frequency_hz);
bool t_pager_lr1121_ready(void);
esp_err_t t_pager_lr1121_set_band(t_pager_lr1121_band_t band);
esp_err_t t_pager_lr1121_scan_sample(uint32_t frequency_hz,t_pager_lr1121_scan_result_t *result);
esp_err_t t_pager_lr1121_receive_start(uint32_t frequency_hz,uint8_t spreading_factor,uint16_t bandwidth_khz);
esp_err_t t_pager_lr1121_receive_poll(t_pager_lr1121_packet_t *packet);
void t_pager_lr1121_stop(void);
