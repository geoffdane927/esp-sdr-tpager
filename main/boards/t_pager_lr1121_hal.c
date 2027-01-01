/* ESP-IDF SPI/GPIO HAL for Semtech's LR11xx driver. */
#include "t_pager_lr1121.h"
#include "lr11xx_hal.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include <string.h>
typedef struct { spi_device_handle_t spi; } lr11xx_bus_t;
static lr11xx_bus_t s_bus;
static bool wait_ready(uint32_t timeout_ms) {
    int64_t until=esp_timer_get_time()+(int64_t)timeout_ms*1000;
    while(gpio_get_level(TPAGER_LR1121_BUSY)) {
        if(esp_timer_get_time()>=until) return false;
        esp_rom_delay_us(50);
    }
    return true;
}
static lr11xx_hal_status_t transfer(const void *ctx,const uint8_t *tx,uint8_t *rx,size_t n) {
    const lr11xx_bus_t *bus=ctx;
    if(!bus||!bus->spi||!tx||!n||n>260) return LR11XX_HAL_STATUS_ERROR;
    spi_transaction_t t={.length=n*8,.tx_buffer=tx,.rx_buffer=rx};
    return spi_device_polling_transmit(bus->spi,&t)==ESP_OK?LR11XX_HAL_STATUS_OK:LR11XX_HAL_STATUS_ERROR;
}
lr11xx_hal_status_t lr11xx_hal_write(const void *ctx,const uint8_t *cmd,uint16_t cn,const uint8_t *data,uint16_t dn) {
    uint8_t tx[260]; size_t n=(size_t)cn+dn;
    if(!cmd||n>sizeof(tx)||(dn&&!data)||!wait_ready(100)) return LR11XX_HAL_STATUS_ERROR;
    memcpy(tx,cmd,cn); if(dn) memcpy(tx+cn,data,dn);
    return transfer(ctx,tx,NULL,n);
}
lr11xx_hal_status_t lr11xx_hal_read(const void *ctx,const uint8_t *cmd,uint16_t cn,uint8_t *data,uint16_t dn) {
    uint8_t zeros[260]={0},rx[260];
    if(!cmd||!data||dn>255||!wait_ready(100)) return LR11XX_HAL_STATUS_ERROR;
    if(transfer(ctx,cmd,NULL,cn)!=LR11XX_HAL_STATUS_OK||!wait_ready(100)) return LR11XX_HAL_STATUS_ERROR;
    if(transfer(ctx,zeros,rx,(size_t)dn+1)!=LR11XX_HAL_STATUS_OK) return LR11XX_HAL_STATUS_ERROR;
    memcpy(data,rx+1,dn); return LR11XX_HAL_STATUS_OK;
}
lr11xx_hal_status_t lr11xx_hal_direct_read(const void *ctx,uint8_t *data,uint16_t n) {
    uint8_t zeros[260]={0},rx[260];
    if(!data||n>255||!wait_ready(100)) return LR11XX_HAL_STATUS_ERROR;
    if(transfer(ctx,zeros,rx,(size_t)n+1)!=LR11XX_HAL_STATUS_OK) return LR11XX_HAL_STATUS_ERROR;
    memcpy(data,rx+1,n); return LR11XX_HAL_STATUS_OK;
}
lr11xx_hal_status_t lr11xx_hal_reset(const void *ctx) {
    (void)ctx; gpio_set_level(TPAGER_LR1121_RESET,0); esp_rom_delay_us(200);
    gpio_set_level(TPAGER_LR1121_RESET,1); return wait_ready(200)?LR11XX_HAL_STATUS_OK:LR11XX_HAL_STATUS_ERROR;
}
lr11xx_hal_status_t lr11xx_hal_wakeup(const void *ctx) {
    uint8_t nop=LR11XX_NOP;
    if(transfer(ctx,&nop,NULL,1)!=LR11XX_HAL_STATUS_OK) return LR11XX_HAL_STATUS_ERROR;
    return wait_ready(200)?LR11XX_HAL_STATUS_OK:LR11XX_HAL_STATUS_ERROR;
}
lr11xx_hal_status_t lr11xx_hal_abort_blocking_cmd(const void *ctx) { (void)ctx; return LR11XX_HAL_STATUS_OK; }
esp_err_t t_pager_lr1121_hal_init(spi_host_device_t host) {
    const gpio_config_t out={.pin_bit_mask=(1ULL<<TPAGER_LR1121_RESET),.mode=GPIO_MODE_OUTPUT};
    const gpio_config_t in={.pin_bit_mask=(1ULL<<TPAGER_LR1121_BUSY),.mode=GPIO_MODE_INPUT};
    if(gpio_config(&out)!=ESP_OK||gpio_config(&in)!=ESP_OK) return ESP_FAIL;
    gpio_set_level(TPAGER_LR1121_RESET,1);
    const spi_device_interface_config_t dev={.clock_speed_hz=8000000,.mode=0,
      .spics_io_num=TPAGER_LR1121_CS,.queue_size=1,.flags=SPI_DEVICE_NO_DUMMY};
    return spi_bus_add_device(host,&dev,&s_bus.spi);
}
esp_err_t t_pager_lr1121_hal_reset(void) { return lr11xx_hal_reset(&s_bus)==LR11XX_HAL_STATUS_OK?ESP_OK:ESP_FAIL; }
void *t_pager_lr1121_context(void) { return &s_bus; }
