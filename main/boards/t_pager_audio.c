/* T-Pager ES8311 playback path.
 * 48 kHz, signed 16-bit stereo I2S. PCM is supplied by the caller; this
 * module deliberately does not touch the SDR capture/USB transport.
 */
#include "t_pager_audio.h"
#include "t_pager_lr1121.h"
#include <math.h>
#include <string.h>

#include <stddef.h>
#include "driver/i2s_std.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#define ES8311_ADDR 0x18
#define AUDIO_RATE 48000

static i2s_chan_handle_t audio_tx;
static i2c_master_dev_handle_t codec;
static bool ready;
static volatile bool rf_sonification_enabled;
static volatile uint32_t rf_sonification_frequency_hz = 915000000UL;
static TaskHandle_t rf_sonification_worker;
static SemaphoreHandle_t audio_lock;
static volatile bool wifi_fm_active;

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

static void audio_channel_cleanup(void)
{
    if (audio_tx) {
        (void)i2s_channel_disable(audio_tx);
        (void)i2s_del_channel(audio_tx);
        audio_tx = NULL;
    }
}

bool t_pager_audio_init(i2c_master_bus_handle_t bus,
                        i2c_master_dev_handle_t expander)
{
    if (ready) return true;
    audio_lock = xSemaphoreCreateMutex();
    if (!audio_lock) return false;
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

    i2s_chan_config_t channel_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    channel_cfg.dma_desc_num = 8;
    channel_cfg.dma_frame_num = 256;
    channel_cfg.auto_clear_after_cb = true;

    if (i2s_new_channel(&channel_cfg, &audio_tx, NULL) != ESP_OK) {
        audio_tx = NULL;
        (void)i2c_master_bus_rm_device(codec);
        codec = NULL;
        return false;
    }

    const i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = 10,
            .bclk = 11,
            .ws = 18,
            .dout = 45,
            .din = 17,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    if (i2s_channel_init_std_mode(audio_tx, &std_cfg) != ESP_OK ||
        i2s_channel_enable(audio_tx) != ESP_OK) {
        audio_channel_cleanup();
        (void)i2c_master_bus_rm_device(codec);
        codec = NULL;
        return false;
    }

    /* XL9555 output register 2: P01 is the NS4150B speaker amplifier enable.
       Existing board init leaves this bit low; preserve all other outputs. */
    const uint8_t amp_on[] = {2, 0x86};
    if (i2c_master_transmit(expander, amp_on, sizeof(amp_on), 100) != ESP_OK) {
        audio_channel_cleanup();
        (void)i2c_master_bus_rm_device(codec);
        codec = NULL;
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
    uint32_t timeout_ms = timeout == portMAX_DELAY
        ? UINT32_MAX
        : (uint32_t)(((uint64_t)timeout * portTICK_PERIOD_MS));
    if (xSemaphoreTake(audio_lock, timeout) != pdTRUE) return false;
    esp_err_t err = i2s_channel_write(audio_tx, stereo,
                                      frames * 2u * sizeof(int16_t),
                                      &bytes_written, timeout_ms);
    xSemaphoreGive(audio_lock);
    if (frames_written) *frames_written = bytes_written / (2u * sizeof(int16_t));
    return err == ESP_OK;
}

bool t_pager_audio_ready(void)
{
    return ready;
}


/* LR1121 provides instantaneous RSSI, not audio-rate IQ. Convert measured
   channel energy into a continuous tone whose pitch and volume follow RSSI. */
static void rf_sonification_task(void *unused)
{
    int16_t stereo[256 * 2];
    float phase = 0.0f;
    int8_t held_rssi = -120;

    bool was_enabled = false;
    for (;;) {
        if (!rf_sonification_enabled || !ready || !t_pager_lr1121_ready()) {
            if (was_enabled && ready) {
                memset(stereo, 0, sizeof(stereo));
                size_t written = 0;
                (void)t_pager_audio_write(stereo, 256, &written, pdMS_TO_TICKS(20));
            }
            was_enabled = false;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        was_enabled = true;

        t_pager_lr1121_scan_result_t sample;
        uint32_t frequency = rf_sonification_frequency_hz;
        if (t_pager_lr1121_scan_sample(frequency, &sample) == ESP_OK && sample.valid)
            held_rssi = sample.rssi_dbm;

        float strength = ((float)held_rssi + 112.0f) / 48.0f;
        if (strength < 0.0f) strength = 0.0f;
        if (strength > 1.0f) strength = 1.0f;
        float amplitude = strength * 7000.0f;
        float tone_hz = 180.0f + strength * 1500.0f;
        const float phase_step = 6.28318530718f * tone_hz / (float)AUDIO_RATE;

        for (size_t frame = 0; frame < 256; ++frame) {
            int16_t value = (int16_t)(sinf(phase) * amplitude);
            stereo[frame * 2] = value;
            stereo[frame * 2 + 1] = value;
            phase += phase_step;
            if (phase >= 6.28318530718f) phase -= 6.28318530718f;
        }
        size_t written = 0;
        (void)t_pager_audio_write(stereo, 256, &written, pdMS_TO_TICKS(20));
    }
}

void t_pager_audio_set_wifi_fm_active(bool active)
{
    wifi_fm_active = active;
    if (active) rf_sonification_enabled = false;
}

void t_pager_audio_set_rf_sonification(bool enabled, uint32_t frequency_hz)
{
    if ((frequency_hz >= TPAGER_LR1121_FREQ_MIN_SUBGHZ_HZ &&
         frequency_hz <= TPAGER_LR1121_FREQ_MAX_SUBGHZ_HZ) ||
        (frequency_hz >= TPAGER_LR1121_FREQ_MIN_HF_HZ &&
         frequency_hz <= TPAGER_LR1121_FREQ_MAX_HF_HZ))
        rf_sonification_frequency_hz = frequency_hz;
    rf_sonification_enabled = enabled && !wifi_fm_active;
    if (rf_sonification_enabled && ready && !rf_sonification_worker) {
        if (xTaskCreate(rf_sonification_task, "rf_sonify", 4096, NULL, 4,
                        &rf_sonification_worker) != pdPASS)
            rf_sonification_worker = NULL;
    }
}
