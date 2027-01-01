#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TPAGER_CAPTURE_MAX_PAYLOAD 255
#define TPAGER_CAPTURE_NAME_MAX 48

typedef struct {
    uint32_t frequency_hz;
    uint64_t monotonic_us;
    int8_t rssi_dbm;
    int8_t snr_db;
    uint16_t payload_length;
} t_pager_capture_info_t;

int t_pager_storage_init(int host, void *expander);\nvoid t_pager_storage_poll(void);
bool t_pager_storage_ready(void);
bool t_pager_storage_card_present(void);
int t_pager_storage_save_packet(uint32_t frequency_hz, int8_t rssi_dbm, int8_t snr_db,
                                const uint8_t *payload, uint16_t payload_length,
                                char *saved_name, size_t name_size);
int t_pager_storage_record_meteor_probe(int8_t rssi_dbm, bool valid);
int t_pager_storage_list_capture(unsigned index, char *name, size_t name_size);
int t_pager_storage_load_capture(const char *name, t_pager_capture_info_t *info,
                                 uint8_t *payload, size_t payload_capacity);
