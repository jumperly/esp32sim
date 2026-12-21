# The ADC of a typical chip (J48)

Jumperly patch J48 (`esp-periph/src/sar_adc.rs`, `esp-periph/src/rtc_cntl.rs`, `esp32/src/adc.rs`,
the reset carries in `esp32s3/src/soc.rs`, `esp32c3/src/soc.rs`, `esp32c6/src/soc.rs`, the Jumperly
mode switches in `wasm/src/chips/`). Source: ESP-IDF v5.5.5 (the `espressif/idf:v5.5.5` image,
`git describe` v5.5.5), the base of Arduino-ESP32 3.3.x; Rust 1.100, Windows 11. Owner decision
2026-12-21: the ADC of every ESP32 board reads like a real chip.

## Why

Since J5 (S3, C3), J28 (classic) and J37 (C6) Jumperly mode made the ADC a straight line, 0..3.1 V
to 0..4095 at 11 / 12 dB, so that a potentiometer swept 0..3.3 V read 0..4095. No chip reads like
that, and the firmware's own calibration, which `analogReadMilliVolts()` applies to the code,
then reported a wrong voltage: 1.00 V read code 1320 everywhere, which the firmware turned into
1205 mV (classic ADC1), 1229 mV (S3 ADC1), 907 mV (C3) and 1298 mV (C6); 1.65 V read 2179, a
typical chip reads 1872, 1779, 2421 and 1678. Outside Jumperly mode the codes were upstream's:
the S3, C3 and C6 already the inverse of ESP-IDF's curve fitting (the S3's ADC1 on ESP-IDF 4.4's
arithmetic, upstream PR #165), the classic the inverse of the line fitting without its 12 dB lookup
table.

Now a pad voltage converts to the code whose calibrated reading, by ESP-IDF v5.5.5's own
calibration and the eFuse values the emulated chip carries, is that voltage, in and out of
Jumperly mode. A sketch's `analogReadMilliVolts()` reports the pad voltage and its `analogRead()`
reads what a production chip with those eFuse values reads.

## The eFuse values: already a production chip's

ESP-IDF picks the calibration scheme and its reference points from the eFuse. The brief behind this
patch assumed the emulated chips lacked that data; they do not, and the patch changes no eFuse:

| Chip | What the emulator's eFuse holds | What ESP-IDF v5.5.5 does with it |
| --- | --- | --- |
| ESP32 | EFUSE_BLK0_RDATA4 [12:8] ADC_VREF = 0x10 (`esp32::periph::ClassicEfuse::new`), RDATA3 bit 14 BLK3_PART_RESERVE = 0 | `read_efuse_vref` decodes 0x10 as sign-magnitude -0 steps of 7 mV around 1100: Vref 1100 mV burned (`esp_adc/esp32/adc_cali_line_fitting.c:272-316`); no two-point values (they need BLK3_PART_RESERVE), so the scheme is EFUSE_VREF (the harness prints `efuse_val 0`) |
| ESP32-S3 | BLK2 DATA4 (0x6000_706C) [1:0] BLK_VERSION_MAJOR = 1, every other BLK2 field 0 (`esp_periph::efuse::Efuse::new`) | calibration version 1 (`efuse/esp32s3/esp_efuse_rtc_calib.c:15-26`), every calibration difference 0: ADC1 3200 / 2400 / 1700 / 900 codes, ADC2 3240 / 2410 / 1720 / 915 codes at 850 mV (:64-99) |
| ESP32-C3 | the same word (0x6000_886C) = 1, the rest 0 | version 1 (`efuse/esp32c3/esp_efuse_rtc_calib.c:12-23`): 2000 codes at 400 / 550 / 750 / 1370 mV (:50-84); ADC2 uses ADC1's data (:52) |
| ESP32-C6 | block revision v0.3 (`esp32c6::periph::efuse_c6(mac, 0, 1, 1, 0, 3)`), calibration fields 0 | version 2 (`efuse/esp32c6/esp_efuse_rtc_calib.c:20-33`, block revision v0.2 and later): 2850 codes, 2900 at 6 dB, at 750 / 1000 / 1500 / 2800 mV (:98-131); channel compensation 0 (:60-96) |

Tests pin these fields: `esp-periph` `efuse::tests::blk2_is_adc_calibration_v1_with_zero_differences`,
`esp32` `periph::tests::classic_efuse_burns_a_1100_mv_adc_vref_and_no_two_point_values`,
`esp32c3` `periph::tests::blk2_is_adc_calibration_v1_with_zero_differences`, `esp32c6`
`periph::adc_calibration_efuse_tests::block_version_0_3_selects_calibration_v2_with_zero_differences`.

Firmware agrees. Upstream's EX207 (`docs/evidence/adc-host-2026-10-02/`, Arduino-ESP32 3.3.8 on
ESP-IDF 5.5.4, run on this emulator) printed `analogReadMilliVolts()` for raw codes the host set:
S3 ADC1 1024 -> 960 mV and 3072 -> 2765 mV, S3 ADC2 944 / 2718, C3 706 / 2081, C6 1008 / 3016, at
the core's 12 dB. The harness below, from ESP-IDF v5.5.5's sources and these eFuse values, gives
the same eight numbers, and its codes for 0.5 V and 1.0 V (S3 521 / 1068 and 528 / 1087, C3 722 /
1459, C6 508 / 1016) are EX207's.

## Method

`harness/` holds the program. `build.sh` runs in the `espressif/idf:v5.5.5` image (the directory
mounted at `/h`; `docker run --rm -v <harness>:/h espressif/idf:v5.5.5 bash /h/build.sh`) and
compiles, unchanged, ESP-IDF's

| File | sha256 |
| --- | --- |
| `components/esp_adc/adc_cali_curve_fitting.c` | c5298fde12b7d019148c9d26be894b4837bf99248a1ca5ebb9cfe5de2d8f47b9 |
| `components/esp_adc/esp32/adc_cali_line_fitting.c` | 47d24937c929fcd0efc375f5b8cc1e7560ce6fb3e0d05590d4fa671c4d29429c |
| `components/esp_adc/esp32s3/curve_fitting_coefficients.c` | 9995bb0e8b76caf0c41268391fcad62f94b6adf7dcdd76bbfb1e7dbb770a7191 |
| `components/esp_adc/esp32c3/curve_fitting_coefficients.c` | b772c6a4f35c3e52107add1d54a2aa5810f739e208ad6549b7c97ebc49722a90 |
| `components/esp_adc/esp32c6/curve_fitting_coefficients.c` | 0930c0fbed40a78e4e34f5316e95534ab87f7afda5c77040beb10c31eab77640 |
| `components/efuse/esp32s3/esp_efuse_rtc_calib.c` | 449b9c4559a08cae21aacd5230390abb2966e25df9333b80fbcd2faa688128f1 |
| `components/efuse/esp32c3/esp_efuse_rtc_calib.c` | 8b722e148da51ad7055085730b95c2fafda25d844d835b6234363d70a1f588fe |
| `components/efuse/esp32c6/esp_efuse_rtc_calib.c` | ccaffa3cdc7267e0804d4ad401a70bb96d9c8c91e8c5d777b6c19b0a388c4629 |

with the image's host gcc 13.3 and the stubs in `harness/stub/` (logging, heap, `esp_efuse_read_field_*`
answering the eFuse values above, the classic's `efuse_ll` ADC_VREF 0x10, the C6's block version 3,
channel compensation 0; `sdkconfig.h` turns on the classic's `CONFIG_ADC_CALI_EFUSE_TP_ENABLE`,
`CONFIG_ADC_CALI_EFUSE_VREF_ENABLE` and `CONFIG_ADC_CALI_LUT_ENABLE`, as Arduino-ESP32 3.3.12's
esp32 sdkconfig does). `harness.c` creates each scheme through ESP-IDF's public calls and prints
`raw_to_voltage` of every code at every attenuation (the classic also at 9..11 bits):
`out/esp32.txt` 0a1b890f20c71962a0b86956a9c42a3ad1ea0a3a8e0cdb17256a8a1bcb6d0ce1,
`out/esp32s3.txt` 0b0689abe0bdbf63e096f5d27b1f256bfcf6765ef4ff51c7f14f00edc94daaf4,
`out/esp32c3.txt` 6c30f577fdf8febe74d26b05d8501bddd0a8eaeb137d32c3b51cc0eafa2a1a69,
`out/esp32c6.txt` 6337450f88696a8ef834f21d91c3c30a40443d50e457525b54bc536c267d5d5c (not committed;
`build.sh` makes them again). `invert.py out --envelope` takes the inverse codes from those prints
(`exact.py` is the S3's 12 dB curve without the overflow below); the tests' expected numbers come
from these prints and from `invert.py`, not from the Rust model.

The model (`esp_periph::sar_adc::millivolts`) is the same arithmetic in Rust: FNV-1a hashes of its
readings for every code of the 24 curves equal those of the prints
(`sar_adc::calibration_tests::forward_matches_esp_idf_5_5_5_for_every_code`), but for the S3's
12 dB tail.

## Decisions

- **The inverse.** Of the codes 0..4095 the one whose reading is nearest the voltage rounded to whole
  millivolts, the lower code on a tie; 0 at or below 0 V (and for NaN); 4095 above the top of the
  curve (its largest reading); at the top the first code that reads it. A conversion looks the code
  up in a table built once per curve and attenuation (24 tables of at most 4016 entries; upstream
  searched all 4096 codes on every conversion).
- **The dips.** The integer arithmetic makes a curve's reading fall by 1-2 mV from one code to the
  next here and there (the S3's 12 dB curve 77 times on ADC1 and 88 on ADC2, the C3's 26, the
  classic's ADC2 twice). The inverse uses the running maximum of the readings, so a rising voltage
  never reads a lower code. The reading of the chosen code is then the voltage exactly on the
  classic, within 1 mV on the S3, C3 and C6, within 2 mV on the S3's ADC2 at 12 dB.
- **The S3's overflow at 12 dB.** `get_reading_error` (`adc_cali_curve_fitting.c:181-216`) computes
  each error term as `v^i * K_i` in `uint64_t` before dividing, `v` being the first step's
  `raw * coeff_a / 65536`. The S3's 12 dB K2 (ADC1 1297891447611, ADC2 1478791187119, over 10^16)
  makes `v^2 * K2` pass 2^64 from v = 3770 (ADC1) and 3532 (ADC2), that is from code 3992 on ADC1
  and 3803 on ADC2: there the firmware's reading jumps from 3230 to 5074 mV (ADC1) and from 3123 to 4967 mV
  (ADC2). ESP-IDF v5.5.5 really computes that on a board (the harness prints it). The model's curve
  is the same formula with 128-bit products and goes on to 3246 mV (ADC1) and 3188 mV (ADC2) at the
  last codes; the codes come from that curve. So a voltage up to the top reads a code that a chip
  with this calibration reads, and the sketch's `analogReadMilliVolts()` then reports what
  ESP-IDF computes for that code: about 5 V from about 3.23 V (ADC1) / 3.12 V (ADC2) up. Taking the
  codes from the wrapped curve instead would have made the inverse non-monotonic and sent 3.25 V
  to some code near 3992.
- **Narrower widths** (classic, 9..11 bits): the 12-bit code's top bits, as before. ESP-IDF shifts
  the code back up (`adc_cali_line_fitting.c:248-252`), so 3.0 V at 12 dB reads back 2997 / 2999 /
  2999 mV at 9 / 10 / 11 bits.
- **The classic's ADC1 and ADC2** keep their own constants (`adc1_*` / `adc2_*`); the S3's units
  their own reference codes and coefficients; the C3's ADC2 converts with ADC1's data, as ESP-IDF
  does.

## Codes at 12 dB, 12 bits

Each cell: the code the emulator gives / the mV ESP-IDF v5.5.5 reports for it.

| Chip, unit | 0.1 V | 0.5 V | 1.0 V | 1.5 V | 1.65 V | 2.0 V | 2.5 V | 2.8 V | 3.0 V | 3.1 V | 3.3 V | 4095 from |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ESP32 ADC1 | 0 / 142 | 444 / 500 | 1065 / 1000 | 1686 / 1500 | 1872 / 1650 | 2306 / 2000 | 2940 / 2500 | 3399 / 2800 | 3789 / 3000 | 4015 / 3100 | 4095 / 3134 | 3135 mV |
| ESP32 ADC2 | 0 / 128 | 460 / 500 | 1079 / 1000 | 1698 / 1500 | 1884 / 1650 | 2317 / 2000 | 2950 / 2500 | 3407 / 2800 | 3807 / 3000 | 4042 / 3100 | 4095 / 3122 | 3123 mV |
| S3 ADC1 | 101 / 100 | 521 / 500 | 1068 / 1000 | 1616 / 1500 | 1779 / 1650 | 2163 / 2000 | 2732 / 2500 | 3119 / 2800 | 3422 / 3000 | 3611 / 3099 | 4095 / 5090 | 3247 mV |
| S3 ADC2 | 103 / 100 | 528 / 500 | 1087 / 1000 | 1645 / 1500 | 1812 / 1650 | 2204 / 2000 | 2786 / 2499 | 3188 / 2800 | 3515 / 2999 | 3737 / 3100 | 4095 / 5032 | 3189 mV |
| C3 ADC1 / ADC2 | 142 / 100 | 722 / 500 | 1459 / 1000 | 2198 / 1500 | 2421 / 1650 | 2948 / 2000 | 3726 / 2500 | 4095 / 2727 | 4095 / 2727 | 4095 / 2727 | 4095 / 2727 | 2728 mV |
| C6 ADC1 | 102 / 100 | 508 / 500 | 1016 / 1000 | 1525 / 1500 | 1678 / 1650 | 2034 / 2000 | 2545 / 2500 | 2852 / 2800 | 3056 / 3000 | 3159 / 3100 | 3362 / 3300 | 4016 mV |

The classic reads 0 below its line's offset (142 mV at 12 dB on ADC1, 128 mV on ADC2), which its
calibration reports for code 0. The S3's 3.3 V cells: code 4095, which ESP-IDF reports as 5090 /
5032 mV (the overflow above). The C3's curve ends at 2727 mV; the C6's 12 dB curve reaches 4015
mV, past the 3.3 V supply.

The top of each curve (its largest reading, mV), from which 1 mV more reads 4095:

| Chip, unit | 0 dB | 2.5 dB | 6 dB | 12 dB |
|---|---|---|---|---|
| ESP32 ADC1 | 1039 | 1357 | 1877 | 3134 |
| ESP32 ADC2 | 1023 | 1344 | 1862 | 3122 |
| S3 ADC1 | 1083 | 1438 | 1992 | 3246 |
| S3 ADC2 | 1072 | 1431 | 1957 | 3188 |
| C3 ADC1 / ADC2 | 811 | 1115 | 1515 | 2727 |
| C6 ADC1 | 1077 | 1436 | 2117 | 4015 |

## Not modelled

Chip-to-chip spread (a real chip has its own eFuse differences, and the classic its own Vref within
1000..1200 mV), noise, any nonlinearity beyond Espressif's fitted curves, temperature and supply
drift, the classic's two-point eFuse values (BLK3) and the ESP-IDF versions before 5.5. The
Arduino core's own rule that the classic's ADC2 returns 0 while Wi-Fi runs is the core's and
stays.

## Tests

`esp-periph`: `sar_adc::calibration_tests` (the forward hashes, the S3 overflow, the code table, the
tops, monotonic codes with read-back from 0 to 3.4 V, the bounds), `sar_adc::one_shot_tests` (the
C3 and C6 APB SAR), `rtc_cntl::sens_adc_tests` (the S3 SENS one-shot, ADC1 and ADC2), the eFuse
tests above; `esp32` `adc::tests` (the classic's registers, widths and the 12 dB table);
`esp32s3` `bus::gp_spi_board_tests::reboot_keeps_the_pad_voltages_and_the_bus_bridges`; `cli/tests/adc.rs`;
`wasm/tests/jumperly.rs` `analog_read_follows_the_pad_voltage` (S3 GPIO1 1.55 V reads 1670, GPIO11
3.3 V 4095), `esp32_analog_read_follows_the_pad_voltage` (GPIO34 1.55 V 1748, GPIO4 3.1 V 4042),
`c6_adc_reads_like_a_typical_chip` (0, 3.3, 1.55, 1.0, 2.0, 3.1, 0.5 V read 0, 3362, 1576, 1016,
2034, 3159, 508), `c6_reset_keeps_host_state`. Before the change the last four read the straight
line (`a1=2047`, `a34=2047 a4=4095`, `a=0,4095,2047,1320,2641,4095,660`). The CLI goldens of the S3,
C3, C6 and classic are unchanged (no golden converts a pad voltage).
