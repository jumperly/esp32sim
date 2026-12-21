/* Minimal host stubs so that unchanged ESP-IDF v5.5.5 calibration sources compile on the host.
 * eFuse values: what the emulated chip carries (zero calibration differences). */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <inttypes.h>

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM 0x101
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_NOT_SUPPORTED 0x106
#define ESP_ERROR_CHECK(x) do { esp_err_t e_ = (x); assert(e_ == ESP_OK); (void)e_; } while (0)

#define ESP_LOGW(tag, ...) do {} while (0)
#define ESP_LOGV(tag, ...) do {} while (0)
#define ESP_LOGD(tag, ...) do {} while (0)
#define ESP_LOGE(tag, ...) do {} while (0)
#define ESP_EARLY_LOGD(tag, ...) do {} while (0)

#define ESP_RETURN_ON_FALSE(a, err_code, log_tag, ...) do { if (!(a)) { return err_code; } } while (0)
#define ESP_GOTO_ON_FALSE(a, err_code, goto_tag, log_tag, ...) do { if (!(a)) { ret = err_code; goto goto_tag; } } while (0)

#define MALLOC_CAP_INTERNAL 0
#define MALLOC_CAP_8BIT 0
static inline void *heap_caps_calloc(size_t n, size_t size, uint32_t caps) { (void)caps; return calloc(n, size); }

typedef struct { const char *name; uint16_t bit_count; uint32_t value; } esp_efuse_desc_t;
static inline esp_err_t esp_efuse_read_field_blob(const esp_efuse_desc_t *field[], void *dst, size_t bits) {
    (void)bits; *(uint32_t *)dst = field[0]->value; return ESP_OK;
}
static inline int esp_efuse_get_field_size(const esp_efuse_desc_t *field[]) { return field[0]->bit_count; }

int adc_get_hw_calibration_chan_compens(int unit, int chan, int atten);
#ifndef SOC_ADC_CHANNEL_NUM
#define SOC_ADC_CHANNEL_NUM(unit) 7   /* only an assert bound in esp_efuse_rtc_calib_get_chan_compens */
#endif
uint32_t efuse_hal_blk_version(void);
