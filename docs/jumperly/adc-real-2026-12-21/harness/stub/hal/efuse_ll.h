/* Classic ESP32 eFuse values the emulated chip carries (esp32/src/periph.rs ClassicEfuse::new):
 * ADC_VREF (BLK0 RDATA4 [12:8]) = 0x10, sign-magnitude -0, i.e. 1100 mV burned; BLK3_PART_RESERVE = 0,
 * so no Two Point values. */
#pragma once
#include "stubs.h"
static inline bool efuse_ll_get_blk3_part_reserve(void) { return false; }
static inline uint32_t efuse_ll_get_adc_vref(void) { return 0x10; }
static inline uint32_t efuse_ll_get_adc1_tp_low(void) { return 0; }
static inline uint32_t efuse_ll_get_adc2_tp_low(void) { return 0; }
static inline uint32_t efuse_ll_get_adc1_tp_high(void) { return 0; }
static inline uint32_t efuse_ll_get_adc2_tp_high(void) { return 0; }
