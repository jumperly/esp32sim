# ESP-01S board (J41): 1 MB of flash in the browser

Jumperly patch J41 (`wasm/src/lib.rs`, `wasm/tests/jumperly.rs`, `docs/wasm.md`), on the board of
`patch/esp8266-esp01s` (`esp8266/src/board/esp01s.rs`, `make_board("esp01s")`, the CLI's
`--board esp01s` with 1 MB of flash by default; upstream-shaped, no markers). Source: esp32sim
`ali-esp01s` (2026-12-09), Arduino ESP8266 3.1.2 fixtures of the Jumperly monorepo
(`emulator/fixtures/bin/esp8266-esp01s-*.bin`, built by `jumperly/build-worker:3.3.12-13`), Rust
1.100.0, Windows 11.

## Why

The Ai-Thinker ESP-01S carries 8 Mbit (1 MB) of SPI flash. Arduino ESP8266 3.1.2 has no ESP-01
board; its `generic` board defaults to the 1 MB layout (`eesz=1M64`: a sketch of up to 958448
bytes, LittleFS 0xEB000-0xFB000, EEPROM 0xFB000, the RF calibration sector 252) and writes the size
into byte 3 of the image header (`e9 02 03 20`: DOUT, 40 MHz, 1 MB). Before J41 `esp32sim_new`
built the ESP-12F's machine with 4 MB of flash for every ESP8266 board string and refused
`esp01s` (null), so the host could only run such an image on a 4 MB chip: the sketch read the
JEDEC capacity byte 0x16, `ESP.checkFlashConfig()` was false, and a read past the end of the
module's 1 MB succeeded.

## Measured

`esp8266-esp01s-info` prints what the core reads of the flash chip and of its layout, then keeps a
boot counter in EEPROM, LittleFS and a free sector across two `ESP.restart()` calls.

Before (the ESP-12F machine, which every ESP8266 board string got; it is still what `esp8266`
gives, test `esp8266_board_keeps_4_mb_for_the_same_image`):

```
id=1640ef real=4194304 ide=1048576
mode=3 speed=40000000 ok=0
past=ok
```

After (`esp32sim_new("esp01s", .., 1, 0)`, test `esp01s_board_has_1_mb_of_flash`):

```
id=1440ef real=1048576 ide=1048576
mode=3 speed=40000000 ok=1
fs=eb000-fb000 eeprom=fb000
adc=0
past=fail
boot=1 eeprom=4294967295 littlefs=0 flash=4294967295
boot=2 eeprom=1 littlefs=1 flash=1
boot=3 eeprom=2 littlefs=2 flash=2
done
```

`id` is `Flash::jedec_id()` of 1 MB (0x40ef | 20 << 16), `real` its 1 << 0x14, `ide`, `mode` and
`speed` come from the image header, `ok` is `real == ide`; `past=fail` is the ROM's `SPIRead` past
the end of the flash (`esp8266/src/rom/spi.rs`). The SDK reads its RF calibration sector at 252
(`rf cal sector: 252` on UART0), the last 16 KB of 1 MB. An image larger than 1 MB does not load:
`esp32sim_load` kind 5 returns 1 for (1 << 20) + 4096 bytes and 0 for 1 << 20 bytes (test
`esp01s_refuses_an_image_larger_than_its_flash`).

The CLI gives the same lines on the native machine (`adc=1024` there: without the Jumperly host
the TOUT words are not written):

```sh
cargo build -p esp32sim
./target/debug/esp32sim --chip esp8266 --board esp01s --flash-image ../fixtures/bin/esp8266-esp01s-info.bin --max-seconds 6
```

## Tests

```sh
cargo test -p esp8266 board
cargo test -p esp8266
cargo test -p esp32sim-wasm --test jumperly esp01s
cargo test -p esp32sim-wasm --test jumperly esp8266_
```

The browser build: `cargo build --release --target wasm32-unknown-unknown -p esp32sim-wasm` (the
monorepo's `pnpm --filter ./packages/mcu-esp32 build`).
