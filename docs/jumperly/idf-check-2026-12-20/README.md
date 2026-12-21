# Plain ESP-IDF on the S3 and the classic ESP32 (J46)

Jumperly patch J46 (`esp-periph/src/efuse.rs`, `esp32/src/timers.rs`, the S3 and classic goldens).
Source: the `idf-check` application of the Jumperly monorepo (`emulator/fixtures/src/idf-check`,
ESP-IDF v5.5.5, `idf.py build` with each target's default sdkconfig; the binaries in
`emulator/fixtures/bin/idf-check-<target>.{app.bin,merged.bin,elf}`), Rust 1.99.0, Windows 11.

## Why

The monorepo checks that firmware built with ESP-IDF itself, not with the Arduino core, runs on the
four chips of its boards: the same application prints one line per check (NVS boot counter, a
FreeRTOS queue, a periodic esp_timer, the BMP280's id over I2C, a raw ADC reading, LEDC), blinks an
LED, counts a button and echoes a line typed into UART0. Two lines of its console came from the
emulator, not from the program.

### S3: `W i2c.common: GPIO 8 is not usable, maybe conflict with others`

`idf-check` puts SDA on GPIO8 on the S3. `i2c_new_master_bus` warned that the pin is reserved.
ESP-IDF reserves the flash and PSRAM pins at start-up (`esp_mspi_pin_reserve`), taking them from the
eFuse SPI pad configuration when it is set. The model's `Efuse::new` wrote BLK1 word 1 (0x48) as

    (mac[0] << 8 | mac[1]) | (2 << 18)   // wafer_version_minor_lo = 2 (rev v0.2)

On the S3 0x48 is EFUSE_RD_MAC_SPI_SYS_1_REG: MAC_1 [15:0], SPI_PAD_CONFIG_CLK [21:16],
SPI_PAD_CONFIG_Q [27:22], SPI_PAD_CONFIG_D [31:28]; WAFER_VERSION_MINOR_LO is in
EFUSE_RD_MAC_SPI_SYS_3_REG (0x50) [20:18] (ESP-IDF v5.5.5
`components/soc/esp32s3/register/soc/efuse_reg.h:690-718, 776-804`). `2 << 18` is CLK = 8: the
chip read GPIO8 as its flash clock pad. The mask ROM showed it on every boot:

    configspi:0x00000008
    SPIWP:0x00

where an S3 prints `SPIWP:0xee` and no `configspi` line. The intended v0.2 never reached the wafer
version field: the chip has read rev v0.0 all along (`I (7) boot: chip revision: v0.0`), and that
stays. Now `Efuse::new` writes the MAC's first two bytes alone at 0x48. The C3, C6 and P4 write
0x48 themselves after `Efuse::new` and are unchanged.

### Classic ESP32: `W rtc_clk_init: Bogus XTAL freq: 8MHz`

The merged image of `idf-check` boots ESP-IDF's own 2nd stage bootloader (the Arduino core's is built
without logs). Before the app it logged

    W (70) rtc_clk_init: Bogus XTAL freq: 8MHz
    W (71) rtc_clk_init: Possibly invalid CONFIG_XTAL_FREQ setting (40MHz). Detected 0MHz.

`rtc_clk_xtal_freq_estimate` (ESP-IDF v5.4.1 `components/esp_hw_support/port/esp32/rtc_clk_init.c:24,
145-182`; v5.5.5 logs the same lines) calibrates the 8 MHz RC oscillator divided by 256 against
the crystal: TIMG_RTC_CALI_CLK_SEL = 1 (RTC_CAL_8MD256, `esp_hw_support/port/esp32/include/soc/
rtc.h:96-98`), 10 periods, then `ratio * 8.5 MHz / 1 MHz / 256 >> 19` MHz, 36..45 being a 40 MHz
crystal. The shared `TimerGroup` answers RTCCALICFG1 (0x6c) for the 150 kHz slow clock whatever the
selector, so the estimate came out at 8 MHz. `ClassicTimer` now answers selector 1 with the XTAL
cycles of RTC_CALI_MAX periods of SOC_CLK_RC_FAST_D256_FREQ_APPROX (8.5 MHz / 256,
`soc/esp32/include/soc/clk_tree_defs.h:40-43`); the estimate gives 39 MHz, a 40 MHz crystal, and the
bootloader logs nothing. Selector 0 (the slow clock, ESP-IDF's default RTC_CLK_SRC_INT_RC) and
selector 2 (the 32 kHz crystal) are unchanged. The S3, C3 and C6 bootloaders do not estimate the
crystal and are unchanged.

## Measured

The monorepo's `packages/sim-runtime/src/esp-idf.test.ts` runs the twelve files (four chips, three
kinds) in its session with the wasm of this branch: every check line, the LED, LEDC, the button, the
echo and the NVS counter of a second run pass on all twelve, and UART0 has no warning or error line
from the ROM to the program's last line but the `spi_flash` flash size note a board with more flash
than the image header (2 MB, ESP-IDF's default) logs too. Before J46 the three S3 files failed on the
I2C warning.

Goldens: `cargo test --release -p esp32sim --test goldens -- --include-ignored` with the ROMs of the
monorepo's `emulator/rom` failed on `hello-s3`, `hello-s3-reboot`, `atech-script1`, `atech-sid`,
`panel-sid`, `wifi-{station,softap,apsta}-s3`, `hello-classic` and `wifi-{softap,apsta}-classic`.
With the log timestamps masked, each console differs from its golden only in the lines above: the
S3 ROM's `configspi` / `SPIWP` pair (twice where the run reboots), the two classic warnings, and in
`panel-sid` the RGB panel's `W lcd_panel.rgb: GPIO 8 is not usable, maybe is reserved by others`.
Regenerated with `UPDATE_GOLDENS=1`: those consoles, their `.insns`, the `report.txt` interrupt and
exception tallies, and `panel-sid.wav.sha256` (the panel now drives GPIO8, so the run's timing and
audio change). The C3 and C6 goldens pass unchanged. `cargo test --release --workspace` passes but
`esp-soc` `nat::tests::udp_datagrams_over_the_mtu_are_dropped_both_ways`, a host socket test this
patch does not touch, which fails on this Windows host.

The S3 boot without the `configspi` path ends 9.6 us sooner: the monorepo's `udelay` fixture
(Arduino-ESP32 3.3.12, 240 MHz) raises its first pulse at 13599.5 us of device time instead of
13609.1 us. What a sketch does after the boot keeps its timing (the `sevseg2` fixture's digit pins
are low for 2474-2475 and 2483-2485 us of each 5 ms before, 2475 and 2485 us after), but its events fall elsewhere against the
host's 1 ms runs and the views' windows. Three monorepo tests had bounds that held only for the old
phase and were widened there: a `udelay` pulse cut by a run boundary is a whole number of cycles
rather than of half rounds, a `sevseg` level holds to within the display's view step, and an
`lcd1602p` view may show row 1 halfway through its rewrite.

## Проверка загрузчика ESP-IDF 4.4.7 с PSRAM на классическом ESP32

В `cli/tests/classic_psram_idf.rs` оставались числа инструкций до J46.
ROM ECO3 и три образа из `web/wasm/fw/public/classic-psram-idf-*.bin`
одинаковы во всех четырёх прогонах. Для переключения калибровки в копии
Jumperly убрана только ветка чтения `0x6c` для `RTC_CAL_8MD256`, а в
копию исходного эмулятора добавлена только эта ветка с расчётом J46.

| Код | Без PSRAM | С PSRAM 4 МиБ | Предупреждения XTAL |
| --- | --- | --- | --- |
| Исходный эмулятор `bffd7848` | 2 431 535 | 26 944 072 | 2 |
| Исходный эмулятор с калибровкой J46 | 2 422 589 | 26 935 126 | 0 |
| Jumperly `46049de3` | 2 422 589 | 26 935 126 | 0 |
| Jumperly без калибровки J46 | 2 431 535 | 26 944 072 | 2 |

После определения кварца 40 МГц исчезают два сообщения `rtc_clk_init`.
В обоих сценариях загрузка стала короче на 8 946 инструкций. Тест
проверяет точные значения и отсутствие ложных предупреждений. Требования
к исключениям, прерываниям, таблицам страниц, выделению и чтению памяти
сохранены. При заданном `ESP32SIM_ROM_DIR` запустить
`cargo test --release -p esp32sim --test classic_psram_idf -- --include-ignored --nocapture --test-threads=1`.

## Not upstream yet

Both changes are in upstream's code (`esp-periph`, `esp32`), so each is a candidate for an
upstream-shaped `patch/*` branch off `upstream/main` (no fork marker, a receipt under
`docs/evidence/`), which the owner opens.
