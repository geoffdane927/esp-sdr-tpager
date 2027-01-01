/* T-Pager ES8311 playback path.
 * 48 kHz, signed 16-bit stereo I2S. PCM is supplied by the caller; this
 * module deliberately does not touch the SDR capture/USB transport.
 */
#include "t_pager_audio.h"

#include <stddef.h>
#include "driver/i2s.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ES8311_ADDR 0x18
#define AUDIO_RATE 48000

static i2s_port_t audio_port = I2S_NUM_0;
static i2c_master_dev_handle_t codec;
static bool ready;

static esp_err_t codec_write(uint8_t reg, uint8_t value)
{
    const uint8_t data[2] = {reg, value};
    return i2c_master_transmit(codec, data, sizeof(data), 100);
}

static bool codec_configure(void)
{
    /* ES8311 clock coefficients for 12.288 MHz MCLK / 48 kHz / 16-bit I2S.
       Based on Espressif's public es8311 component clock table and init flow. */
    static const uint8_t init[][2] = {
        {0x00, 0x1f}, {0x00, 0x00}, {0x00, 0x80},
        {0x01, 0x3f}, {0x02, 0x00}, {0x03, 0x10}, {0x04, 0x10},
        {0x05, 0x00}, {0x06, 0x03}, {0x07, 0x00}, {0x08, 0xff},
        {0x09, 0x0c}, {0x0a, 0x0c},
        {0x0d, 0x01}, {0x0e, 0x02}, {0x12, 0x00},
        {0x13, 0x10}, {0x37, 0x08}, {0x32, 0xb0},
        {0x31, 0x00},
    };
    for (size_t i = 0; i < sizeof(init) / sizeof(init[0]); ++i) {
        if (codec_write(init[i][0], init[i][1]) != ESP_OK) return false;
        if (i == 0) vTaskDelay(pdMS_TO_TICKS(20));
    }
    return true;
}

bool t_pager_audio_init(i2c_master_bus_handle_t bus,
                        i2c_master_dev_handle_t expander)
{
    if (ready) return true;
    const i2c_device_config_t codec_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ES8311_ADDR,
        .scl_speed_hz = 400000,
    };
    if (i2c_master_bus_add_device(bus, &codec_cfg, &codec) != ESP_OK) return false;
    if (!codec_configure()) {
        (void)i2c_master_bus_rm_device(codec);
        codec = NULL;
        return false;
    }

    const i2s_config_t i2s_cfg = {
        .mode = I2S_MODE_MASTER | I2S_MODE_TX,
        .sample_rate = AUDIO_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 8,
        .dma_buf_len = 256,
        .use_apll = true,
        .tx_desc_auto_clear = true,
    };
    const i2s_pin_config_t pins = {
        .mck_io_num = 10,
        .bck_io_num = 11,
        .ws_io_num = 18,
        .data_out_num = 45,
        .data_in_num = 17,
    };
    if (i2s_driver_install(audio_port, &i2s_cfg, 0, NULL) != ESP_OK) return false;
    if (i2s_set_pin(audio_port, &pins) != ESP_OK ||
        i2s_set_clk(audio_port, AUDIO_RATE, I2S_BITS_PER_SAMPLE_16BIT,
                    I2S_CHANNEL_STEREO) != ESP_OK) {
        (void)i2s_driver_uninstall(audio_port);
        return false;
    }

    /* XL9555 output register 2: P01 is the NS4150B speaker amplifier enable.
       Existing board init leaves this bit low; preserve all other outputs. */
    const uint8_t amp_on[] = {2, 0x86};
    if (i2c_master_transmit(expander, amp_on, sizeof(amp_on), 100) != ESP_OK) {
        (void)i2s_driver_uninstall(audio_port);
        return false;
    }
    ready = true;
    return true;
}

bool t_pager_audio_write(const int16_t *stereo, size_t frames,
                         size_t *frames_written, TickType_t timeout)
{
    if (frames_written) *frames_written = 0;
    if (!ready || (!stereo && frames)) return false;
    size_t bytes_written = 0;
    esp_err_t err = i2s_write(audio_port, stereo,
                              frames * 2u * sizeof(int16_t),
                              &bytes_written, timeout);
    if (frames_written) *frames_written = bytes_written / (2u * sizeof(int16_t));
    return err == ESP_OK;
}

bool t_pager_audio_ready(void)
{
    return ready;
}
