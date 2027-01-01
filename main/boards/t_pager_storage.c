/* Crash-safe SD capture storage for the LILYGO T-Pager.
 * Files use a versioned binary envelope and are committed by rename only
 * after the complete header and payload have reached the filesystem.
 */
#include "t_pager_storage.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "driver/sdspi_host.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <string.h>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#include <errno.h>

#define STORAGE_MOUNT "/sdcard"
#define CAPTURE_DIR STORAGE_MOUNT "/Radio/Captures"
#define WEATHER_DIR STORAGE_MOUNT "/Radio/Weather"
#define SD_CS_GPIO GPIO_NUM_21
#define XL9555_INPUT_PORT1 1
#define XL9555_OUTPUT_PORT1 3
#define XL9555_SD_POWER_BIT 0x10
#define XL9555_SD_DETECT_BIT 0x04
#define CAPTURE_VERSION 1
#define CAPTURE_KIND_PACKET 1

typedef struct __attribute__((packed)) {
    char magic[4];
    uint16_t version;
    uint16_t kind;
    uint32_t frequency_hz;
    uint64_t monotonic_us;
    int8_t rssi_dbm;
    int8_t snr_db;
    uint16_t payload_length;
    uint32_t payload_crc32;
} capture_header_t;

static sdmmc_card_t *s_card;
static i2c_master_dev_handle_t s_expander;
static SemaphoreHandle_t s_lock;
static bool s_ready;
static bool s_card_present;\nstatic int s_spi_host;

static uint32_t crc32_bytes(const uint8_t *data, size_t length) {
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xedb88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
    return ~crc;
}

static bool valid_name(const char *name) {
    if (!name || !*name || strlen(name) >= TPAGER_CAPTURE_NAME_MAX ||
        strstr(name, "..") || strchr(name, '/') || strchr(name, '\\')) return false;
    size_t n = strlen(name);
    if (n < 5 || strcmp(name + n - 4, ".rxc") != 0) return false;
    for (size_t i = 0; i < n; ++i) {
        char c = name[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.')) return false;
    }
    return true;
}

static bool read_card_detect(void) {
    if (!s_expander) return false;
    uint8_t reg = XL9555_INPUT_PORT1, value = 0xff;
    if (i2c_master_transmit_receive(s_expander, &reg, 1, &value, 1, 20) != ESP_OK)
        return false;
    return (value & XL9555_SD_DETECT_BIT) == 0; /* P12 is active-low. */
}

static esp_err_t mount_card_locked(void) {
    if (!s_expander || !read_card_detect()) return ESP_ERR_NOT_FOUND;
    const esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false, .max_files = 6,
        .allocation_unit_size = 16 * 1024,
    };
    sdmmc_host_t sd_host = SDSPI_HOST_DEFAULT();
    sd_host.slot = (spi_host_device_t)s_spi_host;
    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.host_id = (spi_host_device_t)s_spi_host;
    slot_config.gpio_cs = SD_CS_GPIO;
    slot_config.gpio_cd = GPIO_NUM_NC;
    slot_config.gpio_wp = GPIO_NUM_NC;
    esp_err_t err = esp_vfs_fat_sdspi_mount(STORAGE_MOUNT, &sd_host, &slot_config,
                                            &mount_config, &s_card);
    if (err != ESP_OK) {
        s_card = NULL;
        s_ready = false;
        printf("[storage] SD mount failed: %s (check FAT32 card and shared SPI bus)\n",
               esp_err_to_name(err));
        return err;
    }
    if ((mkdir(STORAGE_MOUNT "/Radio", 0775) != 0 && errno != EEXIST) ||
        (mkdir(WEATHER_DIR, 0775) != 0 && errno != EEXIST) ||
        (mkdir(CAPTURE_DIR, 0775) != 0 && errno != EEXIST)) {
        (void)esp_vfs_fat_sdcard_unmount(STORAGE_MOUNT, s_card);
        s_card = NULL;
        return ESP_FAIL;
    }
    s_ready = true;
    sdmmc_card_print_info(stdout, s_card);
    printf("[storage] capture library ready at %s\n", CAPTURE_DIR);
    return ESP_OK;
}

int t_pager_storage_init(int host, void *expander) {
    if (!expander) return ESP_ERR_INVALID_ARG;
    if (s_ready) return ESP_OK;
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) return ESP_ERR_NO_MEM;
    }
    s_expander = (i2c_master_dev_handle_t)expander;
    s_spi_host = host;
    uint8_t reg = XL9555_OUTPUT_PORT1, value = 0;
    if (i2c_master_transmit_receive(s_expander, &reg, 1, &value, 1, 20) != ESP_OK)
        return ESP_FAIL;
    uint8_t write_data[2] = {XL9555_OUTPUT_PORT1, (uint8_t)(value | XL9555_SD_POWER_BIT)};
    if (i2c_master_transmit(s_expander, write_data, sizeof(write_data), 20) != ESP_OK)
        return ESP_FAIL;
    vTaskDelay(pdMS_TO_TICKS(20));
    if (!read_card_detect()) return ESP_ERR_NOT_FOUND;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(1000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    esp_err_t err = mount_card_locked();
    xSemaphoreGive(s_lock);
    return err;
}

void t_pager_storage_poll(void) {
    if (!s_expander || !s_lock) return;
    bool present = read_card_detect();
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(100)) != pdTRUE) return;
    if (!present && s_ready && s_card) {
        /* Stop exposing the volume as soon as the socket reports removal. */
        esp_err_t err = esp_vfs_fat_sdcard_unmount(STORAGE_MOUNT, s_card);
        if (err == ESP_OK) {
            s_card = NULL;
            s_ready = false;
            printf("[storage] SD card removed; volume unmounted\n");
        } else {
            /* Keep mounted state; card-detect blocks I/O and the next poll retries unmount. */
            printf("[storage] SD unmount after removal failed: %s\n", esp_err_to_name(err));
        }
    } else if (present && !s_ready) {
        (void)mount_card_locked();
    }
    xSemaphoreGive(s_lock);
}

bool t_pager_storage_ready(void) { return s_ready; }
bool t_pager_storage_card_present(void) { return s_ready && read_card_detect(); }

int t_pager_storage_save_packet(uint32_t frequency_hz, int8_t rssi_dbm, int8_t snr_db,
                                const uint8_t *payload, uint16_t payload_length,
                                char *saved_name, size_t name_size) {
    if (!s_ready || payload_length > TPAGER_CAPTURE_MAX_PAYLOAD ||
        (payload_length && !payload)) return ESP_ERR_INVALID_STATE;
    if (!t_pager_storage_card_present()) return ESP_ERR_NOT_FOUND;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(1000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    if (!read_card_detect()) { xSemaphoreGive(s_lock); return ESP_ERR_NOT_FOUND; }
    if (saved_name && name_size < TPAGER_CAPTURE_NAME_MAX) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_SIZE;
    }

    capture_header_t header = {
        .magic = {'T','P','R','C'}, .version = CAPTURE_VERSION,
        .kind = CAPTURE_KIND_PACKET, .frequency_hz = frequency_hz,
        .monotonic_us = (uint64_t)esp_timer_get_time(), .rssi_dbm = rssi_dbm,
        .snr_db = snr_db, .payload_length = payload_length,
        .payload_crc32 = crc32_bytes(payload, payload_length),
    };
    char temporary[96], final[96], basename[TPAGER_CAPTURE_NAME_MAX];
    esp_err_t result = ESP_ERR_NO_MEM;
    for (unsigned attempt = 0; attempt < 1000; ++attempt) {
        unsigned long long stamp = (unsigned long long)header.monotonic_us;
        snprintf(basename, sizeof(basename), "pkt_%010llu_%03u.rxc", stamp % 10000000000ULL, attempt);
        snprintf(final, sizeof(final), "%s/%s", CAPTURE_DIR, basename);
        snprintf(temporary, sizeof(temporary), "%s/.%s.tmp", CAPTURE_DIR, basename);
        struct stat st;
        if (stat(final, &st) == 0) { result = ESP_ERR_INVALID_STATE; continue; }
        if (errno != ENOENT) { result = ESP_FAIL; break; }
        if (stat(temporary, &st) == 0) { result = ESP_ERR_INVALID_STATE; continue; }
        if (errno != ENOENT) { result = ESP_FAIL; break; }
        result = ESP_OK;
        break;
    }
    if (result == ESP_OK) {
        FILE *file = fopen(temporary, "wb");
        if (!file) result = ESP_FAIL;
        else {
            bool ok = fwrite(&header, sizeof(header), 1, file) == 1 &&
                      (payload_length == 0 || fwrite(payload, payload_length, 1, file) == 1) &&
                      fflush(file) == 0 && fsync(fileno(file)) == 0;
            if (fclose(file) != 0) ok = false;
            if (!ok || rename(temporary, final) != 0) {
                remove(temporary);
                result = ESP_FAIL;
            } else if (saved_name && name_size) {
                snprintf(saved_name, name_size, "%s", basename);
            }
        }
    }
    xSemaphoreGive(s_lock);
    return result;
}

int t_pager_storage_record_meteor_probe(int8_t rssi_dbm, bool valid) {
    if (!s_ready || !t_pager_storage_card_present()) return ESP_ERR_NOT_FOUND;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(1000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    if (!read_card_detect()) { xSemaphoreGive(s_lock); return ESP_ERR_NOT_FOUND; }
    char path[96];
    snprintf(path, sizeof(path), "%s/meteor_probe.csv", WEATHER_DIR);
    FILE *file = fopen(path, "a+");
    int result = ESP_FAIL;
    if (file) {
        bool ok = true;
        if (fseek(file, 0, SEEK_END) == 0 && ftell(file) == 0)
            ok = fprintf(file, "monotonic_us,frequency_hz,rssi_dbm,probe_status\n") > 0;
        if (ok)
            ok = fprintf(file, "%llu,137100000,%d,%s\n",
                         (unsigned long long)esp_timer_get_time(),
                         valid ? (int)rssi_dbm : -128, valid ? "rssi_sample" : "tune_failed") > 0;
        if (ok) ok = fflush(file) == 0 && fsync(fileno(file)) == 0;
        if (fclose(file) != 0) ok = false;
        result = ok ? ESP_OK : ESP_FAIL;
    }
    xSemaphoreGive(s_lock);
    return result;
}

int t_pager_storage_list_capture(unsigned index, char *name, size_t name_size) {
    if (!s_ready || !name || !name_size) return ESP_ERR_INVALID_STATE;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(1000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    if (!read_card_detect()) { xSemaphoreGive(s_lock); return ESP_ERR_NOT_FOUND; }
    DIR *dir = opendir(CAPTURE_DIR);
    if (!dir) { xSemaphoreGive(s_lock); return ESP_FAIL; }
    struct dirent *entry;
    unsigned found = 0;
    esp_err_t result = ESP_ERR_NOT_FOUND;
    while ((entry = readdir(dir)) != NULL) {
        if (!valid_name(entry->d_name)) continue;
        if (found++ == index) {
            if (strlen(entry->d_name) + 1 > name_size) { result = ESP_ERR_INVALID_SIZE; break; }
            snprintf(name, name_size, "%s", entry->d_name);
            result = ESP_OK;
            break;
        }
    }
    closedir(dir);
    xSemaphoreGive(s_lock);
    return result;
}

int t_pager_storage_load_capture(const char *name, t_pager_capture_info_t *info,
                                       uint8_t *payload, size_t capacity) {
    if (!s_ready || !valid_name(name) || !info || (!payload && capacity))
        return ESP_ERR_INVALID_ARG;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(1000)) != pdTRUE) return ESP_ERR_TIMEOUT;
    if (!read_card_detect()) { xSemaphoreGive(s_lock); return ESP_ERR_NOT_FOUND; }
    char path[96];
    snprintf(path, sizeof(path), "%s/%s", CAPTURE_DIR, name);
    FILE *file = fopen(path, "rb");
    if (!file) { xSemaphoreGive(s_lock); return ESP_ERR_NOT_FOUND; }
    capture_header_t header;
    bool ok = fread(&header, sizeof(header), 1, file) == 1 &&
              memcmp(header.magic, "TPRC", 4) == 0 &&
              header.version == CAPTURE_VERSION && header.kind == CAPTURE_KIND_PACKET &&
              header.payload_length <= TPAGER_CAPTURE_MAX_PAYLOAD &&
              header.payload_length <= capacity;
    if (ok && header.payload_length)
        ok = payload && fread(payload, header.payload_length, 1, file) == 1;
    int trailing = fgetc(file);
    fclose(file);
    if (!ok || trailing != EOF || crc32_bytes(payload, header.payload_length) != header.payload_crc32) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_CRC;
    }
    info->frequency_hz = header.frequency_hz;
    info->monotonic_us = header.monotonic_us;
    info->rssi_dbm = header.rssi_dbm;
    info->snr_db = header.snr_db;
    info->payload_length = header.payload_length;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}
