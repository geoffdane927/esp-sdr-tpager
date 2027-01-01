#pragma once
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "t_pager_lr1121.h"

#define TPAGER_CAPTURE_MAX_PAYLOAD TPAGER_LR1121_MAX_PACKET
#define TPAGER_CAPTURE_NAME_MAX 48

typedef struct {
    uint32_t frequency_hz;
    uint64_t monotonic_us;
    int8_t rssi_dbm;
    int8_t snr_db;
    uint16_t payload_length;
} t_pager_capture_info_t;

esp_err_t t_pager_storage_init(spi_host_device_t host, i2c_master_dev_handle_t expander);
bool t_pager_storage_ready(void);
bool t_pager_storage_card_present(void);
esp_err_t t_pager_storage_save_packet(const t_pager_lr1121_packet_t *packet, char *saved_name, size_t name_size);
esp_err_t t_pager_storage_list_capture(unsigned index, char *name, size_t name_size);
esp_err_t t_pager_storage_load_capture(const char *name, t_pager_capture_info_t *info,
                                       uint8_t *payload, size_t payload_capacity);
