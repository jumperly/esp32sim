#!/bin/bash
# Runs inside espressif/idf:v5.5.5 with this directory mounted at /h. Compiles the unchanged ESP-IDF
# calibration sources of each chip with the host stubs and writes /h/out/<chip>.txt.
set -e
IDF=/opt/esp/idf/components
mkdir -p /h/out
common() {
  local chip=$1
  echo "-I/h/stub -I$IDF/esp_adc/include -I$IDF/esp_adc/interface -I$IDF/esp_adc/$chip/include -I$IDF/esp_adc \
    -I$IDF/hal/include -I$IDF/soc/$chip/include -I$IDF/efuse/$chip/include -I$IDF/esp_common/include"
}
for chip in esp32s3 esp32c3 esp32c6; do
  def=$(echo ${chip#esp32} | tr a-z A-Z)
  gcc -O1 -w -DCHIP_$def $(common $chip) -o /h/out/$chip /h/harness.c \
    $IDF/esp_adc/adc_cali_curve_fitting.c $IDF/esp_adc/$chip/curve_fitting_coefficients.c $IDF/efuse/$chip/esp_efuse_rtc_calib.c
  /h/out/$chip > /h/out/$chip.txt
done
gcc -O1 -w -DCHIP_ESP32 $(common esp32) -o /h/out/esp32 /h/harness.c $IDF/esp_adc/esp32/adc_cali_line_fitting.c
/h/out/esp32 > /h/out/esp32.txt
wc -l /h/out/*.txt
sha256sum $IDF/esp_adc/adc_cali_curve_fitting.c $IDF/esp_adc/esp32/adc_cali_line_fitting.c $IDF/esp_adc/esp32s3/curve_fitting_coefficients.c \
  $IDF/esp_adc/esp32c3/curve_fitting_coefficients.c $IDF/esp_adc/esp32c6/curve_fitting_coefficients.c \
  $IDF/efuse/esp32s3/esp_efuse_rtc_calib.c $IDF/efuse/esp32c3/esp_efuse_rtc_calib.c $IDF/efuse/esp32c6/esp_efuse_rtc_calib.c
cd /opt/esp/idf && git describe --tags 2>/dev/null || true
