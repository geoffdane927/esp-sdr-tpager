/* Receive-only LR1121 spectrum sampling and LoRa packet reception for T-Pager. */
#include "t_pager_lr1121.h"
#include "lr11xx_radio.h"
#include "lr11xx_system.h"
#include "lr11xx_regmem.h"
#include "esp_rom_sys.h"
#include <string.h>

extern esp_err_t t_pager_lr1121_hal_init(spi_host_device_t host);
extern esp_err_t t_pager_lr1121_hal_reset(void);
extern void *t_pager_lr1121_context(void);
static bool s_ready;
static t_pager_lr1121_band_t s_band=TPAGER_LR1121_SUBGHZ;
static uint32_t s_rx_freq;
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
static esp_err_t configure_lora(uint8_t sf,uint16_t bw_khz) {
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
    if(lr11xx_radio_set_lora_public_network(ctx(),LR11XX_RADIO_LORA_NETWORK_PRIVATE)!=LR11XX_STATUS_OK) return ESP_FAIL;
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
    if(configure_lora(7,125)!=ESP_OK) return ESP_FAIL;
    s_ready=true; return ESP_OK;
}
esp_err_t t_pager_lr1121_scan_sample(uint32_t f,t_pager_lr1121_scan_result_t *out) {
    if(!s_ready || !out || !valid_frequency(f)) return ESP_ERR_INVALID_ARG;
    memset(out,0,sizeof(*out)); out->frequency_hz=f;
    if(lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC)!=LR11XX_STATUS_OK ||
       lr11xx_radio_set_rf_freq(ctx(),f)!=LR11XX_STATUS_OK ||
       configure_lora(7,s_band==TPAGER_LR1121_SUBGHZ?500:800)!=ESP_OK) return ESP_FAIL;
    /* Keep RX active through the RSSI measurement (timeout 0 = continuous).
       This is a channel-energy survey, not IQ capture or audio demodulation. */
    if(lr11xx_radio_set_rx(ctx(),0)!=LR11XX_STATUS_OK) return ESP_FAIL;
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
    if(lr11xx_radio_set_rf_freq(ctx(),f)!=LR11XX_STATUS_OK || configure_lora(sf,bw)!=ESP_OK) return ESP_FAIL;
    s_rx_freq=f;
    return lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF)==LR11XX_STATUS_OK?ESP_OK:ESP_FAIL;
}
esp_err_t t_pager_lr1121_receive_poll(t_pager_lr1121_packet_t *p) {
    if(!s_ready || !p || !s_rx_freq) return ESP_ERR_INVALID_STATE;
    lr11xx_system_irq_mask_t irq=0;
    if(lr11xx_system_get_and_clear_irq_status(ctx(),&irq)!=LR11XX_STATUS_OK) return ESP_FAIL;
    if(irq&LR11XX_SYSTEM_IRQ_CRC_ERROR) {
      (void)lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF); return ESP_FAIL;
    }
    if(!(irq&LR11XX_SYSTEM_IRQ_RX_DONE)) return ESP_ERR_NOT_FOUND;
    lr11xx_radio_rx_buffer_status_t bs;
    lr11xx_radio_pkt_status_lora_t ps;
    if(lr11xx_radio_get_rx_buffer_status(ctx(),&bs)!=LR11XX_STATUS_OK ||
       lr11xx_regmem_read_buffer8(ctx(),p->data,bs.buffer_start_pointer,bs.pld_len_in_bytes)!=LR11XX_STATUS_OK ||
       lr11xx_radio_get_lora_pkt_status(ctx(),&ps)!=LR11XX_STATUS_OK) {
      (void)lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF); return ESP_FAIL;
    }
    p->length=bs.pld_len_in_bytes; p->rssi_dbm=ps.rssi_pkt_in_dbm;
    p->snr_db=ps.snr_pkt_in_db; p->frequency_hz=s_rx_freq;
    (void)lr11xx_radio_set_rx_with_timeout_in_rtc_step(ctx(),0xFFFFFF);
    return ESP_OK;
}
void t_pager_lr1121_stop(void) {
    s_rx_freq=0;
    if(s_ready) (void)lr11xx_system_set_standby(ctx(),LR11XX_SYSTEM_STANDBY_CFG_RC);
}
