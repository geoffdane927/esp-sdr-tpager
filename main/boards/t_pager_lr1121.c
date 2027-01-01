/* Receive-only LR1121 spectrum sampling and LoRa packet reception for T-Pager. */
#include "t_pager_lr1121.h"
#include "lr11xx_radio.h"
#include "lr11xx_system.h"
#include "lr11xx_regmem.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include <string.h>

extern esp_err_t t_pager_lr1121_hal_init(spi_host_device_t host);
extern esp_err_t t_pager_lr1121_hal_reset(void);
extern void *t_pager_lr1121_context(void);
static bool s_ready;
static t_pager_lr1121_band_t s_band=TPAGER_LR1121_SUBGHZ;
static uint32_t s_rx_freq;
typedef enum { RADIO_MODE_IDLE, RADIO_MODE_RSSI, RADIO_MODE_LORA, RADIO_MODE_BLE } radio_mode_t;
static radio_mode_t s_mode=RADIO_MODE_IDLE;
static uint8_t s_ble_channel=37;
static bool s_meteor_experiment;
static int64_t s_ble_hop_deadline;
static const void *ctx(void) { return t_pager_lr1121_context(); }

bool t_pager_lr1121_ready(void) { return s_ready; }
esp_err_t t_pager_lr1121_set_band(t_pager_lr1121_band_t band) {
    if(!s_ready || band>TPAGER_LR1121_2G4) return ESP_ERR_INVALID_STATE;
    t_pager_lr1121_stop(); s_band=band; return ESP_OK;
}
static bool valid_frequency(uint32_t f) {
    return s_band==TPAGER_LR1121_SUBGHZ ?
      (f>=TPAGER_LR1121_FREQ_MIN_SUBGHZ_HZ && f<=TPAGER_LR1121_FREQ_MAX_SUBGHZ_HZ) :
      (f>=TPAGER_LR1121_FREQ_MIN_HF_HZ && f<=TPAGER_LR1121_FREQ_MAX_HF_HZ);
}
static esp_err_t configure_lora(uint8_t sf,uint16_t bw_khz,bool public_network) {
    lr11xx_radio_mod_params_lora_t mod={.sf=(lr11xx_radio_lora_sf_t)sf,
      .bw=(lr11xx_radio_lora_bw_t)(bw_khz==125?LR11XX_RADIO_LORA_BW_125:
        bw_khz==250?LR11XX_RADIO_LORA_BW_250:
        bw_khz==500?LR11XX_RADIO_LORA_BW_500:
        bw_khz==203?LR11XX_RADIO_LORA_BW_200:
        bw_khz==406?LR11XX_RADIO_LORA_BW_400:LR11XX_RADIO_LORA_BW_800),
      .cr=LR11XX_RADIO_LORA_CR_4_5,.ldro=0};
    lr11xx_radio_pkt_params_lora_t pkt={.preamble_len_in_symb=8,
      .header_type=LR11XX_RADIO_LORA_PKT_EXPLICIT,.pld_len_in_bytes=255,
      .crc=LR11XX_RADIO_LORA_CRC_ON,.iq=LR11XX_RADIO_LORA_IQ_STANDARD};
    if(lr11xx_radio_set_pkt_type(ctx(),LR11XX_RADIO_PKT_TYPE_LORA)!=LR11XX_STATUS_OK) return ESP_FAIL;
    if(lr11xx_radio_set_lora_mod_params(ctx(),&mod)!=LR11XX_STATUS_OK) return ESP_FAIL;
    if(lr11xx_radio_set_lora_pkt_params(ctx(),&pkt)!=LR11XX_STATUS_OK) return ESP_FAIL;
    /* Use the legacy private-network command: it selects the same 0x12 sync word and also works with older LR1121 firmware. */
    if(lr11xx_radio_set_lora_public_network(ctx(),public_network?LR11XX_RADIO_LORA_NETWORK_PUBLIC:LR11XX_RADIO_LORA_NETWORK_PRIVATE)!=LR11XX_STATUS_OK) return ESP_FAIL;
    return ESP_OK;
}
esp_err_t t_pager_lr1121_init(spi_host_device_t host) {
    if(s_ready) return ESP_OK;
    if(t_pager_lr1121_hal_init(host)!=ESP_OK || t_pager_lr1121_hal_reset()!=ESP_OK) return ESP_FAIL;
    if(lr11xx_system_wakeup(ctx())!=LR11XX_STATUS_OK) return ESP_FAIL;
    if(lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC)!=LR11XX_STATUS_OK) return ESP_FAIL;
    /* The T-Pager LR1121 build profile specifies a 1.8 V DIO3 TCXO. */
    if(lr11xx_system_set_tcxo_mode(ctx(),LR11XX_SYSTEM_TCXO_CTRL_1_8V,164)!=LR11XX_STATUS_OK) return ESP_FAIL;
    if(lr11xx_system_calibrate(ctx(),LR11XX_SYSTEM_CALIB_LF_RC_MASK|LR11XX_SYSTEM_CALIB_HF_RC_MASK|
      LR11XX_SYSTEM_CALIB_PLL_MASK|LR11XX_SYSTEM_CALIB_ADC_MASK|LR11XX_SYSTEM_CALIB_IMG_MASK|
      LR11XX_SYSTEM_CALIB_PLL_TX_MASK)!=LR11XX_STATUS_OK) return ESP_FAIL;
    /* T-Pager module RF path table: DIO5/RFSW0 and DIO6/RFSW1.
       RX uses RFSW1; sub-GHz TX uses RFSW0. LR1121 selects LF/HF
       synthesizer/RFIO path from the tuned frequency. */
    const lr11xx_system_rfswitch_cfg_t sw={.enable=0x03,.standby=0x00,.rx=0x02,
      .tx=0x01,.tx_hp=0x01,.tx_hf=0x00,.gnss=0x00,.wifi=0x00};
    if(lr11xx_system_set_dio_as_rf_switch(ctx(),&sw)!=LR11XX_STATUS_OK) return ESP_FAIL;
    if(lr11xx_system_set_dio_irq_params(ctx(),LR11XX_SYSTEM_IRQ_RX_DONE|LR11XX_SYSTEM_IRQ_CRC_ERROR|
      LR11XX_SYSTEM_IRQ_TIMEOUT,0)!=LR11XX_STATUS_OK) return ESP_FAIL;
    if(configure_lora(7,125,false)!=ESP_OK) return ESP_FAIL;
    s_ready=true; return ESP_OK;
}
static esp_err_t meteor_probe_sample(t_pager_lr1121_scan_result_t *out) {
    if (!s_ready || !out || !s_meteor_experiment) return ESP_ERR_INVALID_STATE;
    memset(out, 0, sizeof(*out));
    out->frequency_hz = 137100000UL;
    /* Experimental only: 137.1 MHz is below the LR1121's specified
       150 MHz lower receive limit. This asks the synthesizer/modem to try;
       it does not provide IQ samples or decode Meteor LRPT. */
    if (lr11xx_system_set_standby(ctx(), LR11XX_SYSTEM_STANDBY_CFG_RC) != LR11XX_STATUS_OK ||
        lr11xx_radio_set_rf_freq(ctx(), 137100000UL) != LR11XX_STATUS_OK ||
        configure_lora(7, 250, false) != ESP_OK ||
        lr11xx_radio_set_rx(ctx(), 0) != LR11XX_STATUS_OK) return ESP_ERR_NOT_SUPPORTED;
    s_mode = RADIO_MODE_RSSI;
    esp_rom_delay_us(10000);
    if (lr11xx_radio_get_rssi_inst(ctx(), &out->rssi_dbm) != LR11XX_STATUS_OK) {
        (void)lr11xx_system_set_standby(ctx(), LR11XX_SYSTEM_STANDBY_CFG_RC);
        return ESP_FAIL;
    }
    (void)lr11xx_system_set_standby(ctx(), LR11XX_SYSTEM_STANDBY_CFG_RC);
    out->valid = true;
    return ESP_OK;
}
esp_err_t t_pager_lr1121_scan_sample(uint32_t f,t_pager_lr1121_scan_result_t *out) {
    if (s_meteor_experiment && f == 137100000UL) return meteor_probe_sample(out);
    if(!s_ready || !out || !valid_frequency(f)) return ESP_ERR_INVALID_ARG;
    memset(out,0,sizeof(*out)); out->frequency_hz=f;
    if(lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC)!=LR11XX_STATUS_OK ||
       lr11xx_radio_set_rf_freq(ctx(),f)!=LR11XX_STATUS_OK ||
       configure_lora(7,s_band==TPAGER_LR1121_SUBGHZ?(f<300000000UL?250:500):800,false)!=ESP_OK) return ESP_FAIL;
    /* Keep RX active through the RSSI measurement (timeout 0 = continuous).
       This is a channel-energy survey, not IQ capture or audio demodulation. */
    if(lr11xx_radio_set_rx(ctx(),0)!=LR11XX_STATUS_OK) return ESP_FAIL;
    s_mode=RADIO_MODE_RSSI;
    esp_rom_delay_us(3000);
    if(lr11xx_radio_get_rssi_inst(ctx(),&out->rssi_dbm)!=LR11XX_STATUS_OK) {
      (void)lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC); return ESP_FAIL;
    }
    (void)lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC);
    out->valid=true; return ESP_OK;
}
esp_err_t t_pager_lr1121_receive_start(uint32_t f,uint8_t sf,uint16_t bw) {
    if(!s_ready || !valid_frequency(f) || sf<5 || sf>12) return ESP_ERR_INVALID_ARG;
    if(s_band==TPAGER_LR1121_2G4 && bw!=203 && bw!=406 && bw!=800) return ESP_ERR_INVALID_ARG;
    if(s_band==TPAGER_LR1121_SUBGHZ && bw!=125 && bw!=250 && bw!=500) return ESP_ERR_INVALID_ARG;
    (void)lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC);
    if(lr11xx_radio_set_rf_freq(ctx(),f)!=LR11XX_STATUS_OK || configure_lora(sf,bw,false)!=ESP_OK) return ESP_FAIL;
    s_rx_freq=f; s_mode=RADIO_MODE_LORA;
    return lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF)==LR11XX_STATUS_OK?ESP_OK:ESP_FAIL;
}
esp_err_t t_pager_lr1121_receive_poll(t_pager_lr1121_packet_t *p) {
    if(!s_ready || !p || !s_rx_freq || (s_mode!=RADIO_MODE_LORA && s_mode!=RADIO_MODE_BLE)) return ESP_ERR_INVALID_STATE;
    lr11xx_system_irq_mask_t irq=0;
    if(lr11xx_system_get_and_clear_irq_status(ctx(),&irq)!=LR11XX_STATUS_OK) return ESP_FAIL;
    if(irq&LR11XX_SYSTEM_IRQ_CRC_ERROR) {
      (void)lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF); return ESP_FAIL;
    }
    if(!(irq&LR11XX_SYSTEM_IRQ_RX_DONE)) {
      if(s_mode==RADIO_MODE_BLE && esp_timer_get_time()>=s_ble_hop_deadline) {
        static const uint32_t bf[]={2402000000UL,2426000000UL,2480000000UL};
        s_ble_channel=(s_ble_channel==39)?37:(uint8_t)(s_ble_channel+1);
        (void)lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC);
        if(lr11xx_radio_set_rf_freq(ctx(),bf[s_ble_channel-37])==LR11XX_STATUS_OK &&
           lr11xx_radio_cfg_bluetooth_low_energy_beaconning_compatibility(ctx(),s_ble_channel,NULL,0)==LR11XX_STATUS_OK) {
          s_rx_freq=bf[s_ble_channel-37];
          (void)lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF);
        }
        s_ble_hop_deadline=esp_timer_get_time()+200000;
      }
      return ESP_ERR_NOT_FOUND;
    }
    lr11xx_radio_rx_buffer_status_t bs;
    lr11xx_radio_pkt_status_lora_t ps;
    lr11xx_radio_pkt_status_gfsk_t gs;
    if(lr11xx_radio_get_rx_buffer_status(ctx(),&bs)!=LR11XX_STATUS_OK ||
       lr11xx_regmem_read_buffer8(ctx(),p->data,bs.buffer_start_pointer,bs.pld_len_in_bytes)!=LR11XX_STATUS_OK ||
       (s_mode==RADIO_MODE_LORA && lr11xx_radio_get_lora_pkt_status(ctx(),&ps)!=LR11XX_STATUS_OK) ||
       (s_mode==RADIO_MODE_BLE && lr11xx_radio_get_gfsk_pkt_status(ctx(),&gs)!=LR11XX_STATUS_OK)) {
      (void)lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF); return ESP_FAIL;
    }
    p->length=bs.pld_len_in_bytes; p->frequency_hz=s_rx_freq; p->ble_advertisement=(s_mode==RADIO_MODE_BLE);
    p->rssi_dbm=p->ble_advertisement?gs.rssi_avg_in_dbm:ps.rssi_pkt_in_dbm;
    p->snr_db=p->ble_advertisement?0:ps.snr_pkt_in_db;
    (void)lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF);
    return ESP_OK;
}
static esp_err_t start_ble_channel(uint8_t channel) {
    static const uint32_t bf[]={2402000000UL,2426000000UL,2480000000UL};
    if(channel<37 || channel>39) return ESP_ERR_INVALID_ARG;
    s_ble_channel=channel;
    if(lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC)!=LR11XX_STATUS_OK ||
       lr11xx_radio_set_rf_freq(ctx(),bf[channel-37])!=LR11XX_STATUS_OK ||
       lr11xx_radio_cfg_bluetooth_low_energy_beaconning_compatibility(ctx(),channel,NULL,0)!=LR11XX_STATUS_OK ||
       lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF)!=LR11XX_STATUS_OK) return ESP_FAIL;
    s_rx_freq=bf[channel-37]; s_ble_hop_deadline=esp_timer_get_time()+200000;
    s_mode=RADIO_MODE_BLE; return ESP_OK;
}
esp_err_t t_pager_lr1121_apply_preset(t_pager_rf_preset_t preset,uint32_t *frequency_hz) {
    static const uint32_t freq[TPAGER_RF_PRESET_COUNT]={0,433920000UL,162450000UL,462562500UL,915000000UL,909900000UL,915000000UL,2412000000UL,2402000000UL,137100000UL};
    if(!s_ready || preset>=TPAGER_RF_PRESET_COUNT) return ESP_ERR_INVALID_ARG;
    t_pager_lr1121_stop();
    s_meteor_experiment = false;
    if(preset==TPAGER_RF_PRESET_OFF) { if(frequency_hz)*frequency_hz=0; return ESP_OK; }
    uint32_t f=freq[preset];
    if(t_pager_lr1121_set_band(f>=1900000000UL?TPAGER_LR1121_2G4:TPAGER_LR1121_SUBGHZ)!=ESP_OK) return ESP_FAIL;
    if(frequency_hz)*frequency_hz=f;
    if(preset==TPAGER_RF_PRESET_METEOR_EXPERIMENT) { s_meteor_experiment=true; s_mode=RADIO_MODE_RSSI; return ESP_OK; }
    if(preset==TPAGER_RF_PRESET_LORAWAN_US915_CH38 || preset==TPAGER_RF_PRESET_LORA_PRIVATE_915) {
        bool pub=preset==TPAGER_RF_PRESET_LORAWAN_US915_CH38;
        if(lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC)!=LR11XX_STATUS_OK ||
           lr11xx_radio_set_rf_freq(ctx(),f)!=LR11XX_STATUS_OK ||
           configure_lora(7,125,pub)!=ESP_OK ||
           lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF)!=LR11XX_STATUS_OK) return ESP_FAIL;
        s_rx_freq=f; s_mode=RADIO_MODE_LORA; return ESP_OK;
    }
    if(preset==TPAGER_RF_PRESET_BLE_ADVERTISING) return start_ble_channel(37);
    s_mode=RADIO_MODE_RSSI; return ESP_OK;
}
void t_pager_lr1121_stop(void) {
    s_rx_freq=0; s_mode=RADIO_MODE_IDLE;
    if(s_ready) (void)lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC);
}
