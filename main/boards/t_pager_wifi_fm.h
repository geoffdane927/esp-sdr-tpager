#pragma once
#include <stddef.h>
#include <stdint.h>
void t_pager_wifi_fm_reset(void);
/* mode: 0 wideband FM, 1 narrowband FM, 2 AM envelope detector. */
size_t t_pager_wifi_fm_demodulate(const uint32_t *,size_t,unsigned,int16_t *,size_t);
