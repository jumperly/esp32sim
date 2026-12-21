/* Host harness: unchanged ESP-IDF v5.5.5 calibration sources, compiled per chip, print the calibrated
 * millivolts for every 12-bit raw code (bitwidth 12; the classic also for 9..11 bits).
 * Output lines: "<chip> <unit 1|2> <atten 0..3> <bitwidth> v0 v1 ... v(2^bitwidth-1)". */
#include <stdio.h>
#include "stubs.h"
#include "esp_efuse_table.h"
#include "esp_adc/adc_cali_scheme.h"
#include "adc_cali_interface.h"

/* eFuse field bit counts from components/efuse/<chip>/esp_efuse_table.csv; values: what the emulated
 * chip reads (all calibration differences 0; S3 and C3 BLK_VERSION_MAJOR 1). */
#if defined(CHIP_S3)
#define BITS(n) (!strcmp(#n, "BLK_VERSION_MAJOR") ? 2 : !strcmp(#n, "TEMP_CALIB") ? 9 : \
    !strcmp(#n, "ADC1_INIT_CODE_ATTEN0") || !strcmp(#n, "ADC2_INIT_CODE_ATTEN0") ? 8 : \
    !strncmp(#n, "ADC1_CAL_VOL", 12) || !strcmp(#n, "ADC2_CAL_VOL_ATTEN0") ? 8 : \
    !strcmp(#n, "ADC2_CAL_VOL_ATTEN1") || !strcmp(#n, "ADC2_CAL_VOL_ATTEN2") ? 7 : 6)
#define VALUE(n) (!strcmp(#n, "BLK_VERSION_MAJOR") ? 1 : 0)
#elif defined(CHIP_C3)
#define BITS(n) (!strcmp(#n, "BLK_VERSION_MAJOR") ? 2 : !strcmp(#n, "TEMP_CALIB") ? 9 : 10)
#define VALUE(n) (!strcmp(#n, "BLK_VERSION_MAJOR") ? 1 : 0)
#elif defined(CHIP_C6)
#define BITS(n) (!strcmp(#n, "BLK_VERSION_MAJOR") ? 2 : !strcmp(#n, "TEMP_CALIB") ? 9 : !strncmp(#n + strlen(#n) - 4, "_CH", 3) ? 4 : 10)
#define VALUE(n) 0
#else
#define BITS(n) 1
#define VALUE(n) 0
#endif

#define DEFINE_DESC(n) static esp_efuse_desc_t desc_##n; const esp_efuse_desc_t *ESP_EFUSE_##n[] = {&desc_##n, NULL};
EFUSE_DESCS(DEFINE_DESC)
#define INIT_DESC(n) desc_##n.name = #n; desc_##n.bit_count = BITS(n); desc_##n.value = VALUE(n);

int adc_get_hw_calibration_chan_compens(int unit, int chan, int atten) { (void)unit; (void)chan; (void)atten; return 0; }
/* C6 block revision v0.3 (esp32c6/src/periph.rs efuse_c6(mac, 0, 1, 1, 0, 3)); efuse_hal.c:28-31. */
uint32_t efuse_hal_blk_version(void) { return 0 * 100 + 3; }

static void dump(const char *chip, int unit, int atten, int bitwidth, adc_cali_handle_t h) {
    printf("%s %d %d %d", chip, unit + 1, atten, bitwidth);
    for (int raw = 0; raw < (1 << bitwidth); raw++) {
        int mv = 0;
        if (h->raw_to_voltage(h->ctx, raw, &mv) != ESP_OK) { printf(" ERR"); continue; }
        printf(" %d", mv);
    }
    printf("\n");
}

int main(void) {
    EFUSE_DESCS(INIT_DESC)
#if defined(CHIP_ESP32)
    for (int unit = 0; unit < 2; unit++) for (int atten = 0; atten < 4; atten++) for (int bw = 9; bw <= 12; bw++) {
        adc_cali_line_fitting_config_t c = { .unit_id = unit, .atten = atten, .bitwidth = bw, .default_vref = 0 };
        adc_cali_handle_t h = NULL;
        if (adc_cali_create_scheme_line_fitting(&c, &h) != ESP_OK) { printf("esp32 %d %d %d CREATE_FAILED\n", unit + 1, atten, bw); continue; }
        adc_cali_line_fitting_efuse_val_t v; adc_cali_scheme_line_fitting_check_efuse(&v);
        if (unit == 0 && atten == 0 && bw == 12) fprintf(stderr, "esp32 efuse_val %d (0 = EFUSE_VREF, 1 = EFUSE_TP, 2 = DEFAULT_VREF)\n", (int)v);
        dump("esp32", unit, atten, bw, h);
    }
#else
#if defined(CHIP_S3)
    const char *chip = "s3"; int units = 2;
#elif defined(CHIP_C3)
    const char *chip = "c3"; int units = 2;
#else
    const char *chip = "c6"; int units = 1;
#endif
    for (int unit = 0; unit < units; unit++) for (int atten = 0; atten < 4; atten++) {
        adc_cali_curve_fitting_config_t c = { .unit_id = unit, .chan = 0, .atten = atten, .bitwidth = ADC_BITWIDTH_DEFAULT };
        adc_cali_handle_t h = NULL;
        esp_err_t err = adc_cali_create_scheme_curve_fitting(&c, &h);
        if (err != ESP_OK) { printf("%s %d %d 12 CREATE_FAILED %d\n", chip, unit + 1, atten, err); continue; }
        dump(chip, unit, atten, 12, h);
    }
#endif
    return 0;
}
