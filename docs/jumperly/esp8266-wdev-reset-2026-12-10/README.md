# ESP8266 microsecond counter from the reboot (J43)

Jumperly patch J43 (`esp8266/src/{periph,soc}.rs`, `wasm/tests/jumperly.rs`, `docs/wasm.md`).
Source: esp32sim `ali-esp01s-rgb` (2026-12-10), the Arduino ESP8266 3.1.2 fixture
`esp8266-esp01s-blink` of the Jumperly monorepo (`emulator/fixtures/bin/esp8266-esp01s-blink.bin`),
Rust 1.100.0, Windows 11.

## Why

The NONOS SDK's `system_get_time` reads the WDEV microsecond counter (0x3FF20C00); Arduino
ESP8266 builds `micros()` and `millis()` on it. The model read it, and the 64-bit TSF at
0x3FF21048/4C, as the device time since the machine was created, so a reset did not restart it:
the Jumperly monorepo's ESP-01S RGB LED board showed a sketch whose `millis()` kept counting
through the RST button.

Espressif's ESP8266 NONOS SDK API guide (v1.5.4, section `system_get_time`; the same text in
later versions) says: "System time will return to zero because of system_restart, but RTC still
goes on". Its reset table has the system time start from zero after the RST pad (EXT_RST) and
after power-on (or CHIP_EN) as well. The model re-creates the digital peripherals at every reboot
(`SocBus::reboot`) already, so the counter now starts there for every reset kind: a jump to the
reset vector (`ESP.restart()`, an exception, the soft watchdog), a watchdog reset, the RST pad,
power-on.

J43 keeps the reboot's device cycle in `Wdev::origin`; the counter and the TSF read
`now_us(now - origin)`. The MAC's timer 1 (0x10C8..0x10D0, the SDK's soft watchdog) takes its
target on the same counter, so its due cycle is `target * 80 + origin`.

## Measured

`esp8266_millis_starts_over_after_a_reset` boots `esp8266-esp01s-blink` on `esp01s` (it prints
`t=<millis()>` every 500 ms), runs 2 s, resets it with `esp32sim_reset_cause` 2 (the RST pad), runs
1 s, resets it with cause 1 (power-on):

| Run | First `t=` at boot | First `t=` after cause 2 | After cause 1 |
| --- | --- | --- | --- |
| Before J43 | 4 | 2003 | 3003 |
| J43 | 4 | 4 | 4 |

## Not changed

- The RTC counter (0x6000071C, `rtc_count`) still counts from the machine's creation. The SDK's
  reset table has it start from zero after the RST pad and power-on and keep counting through a
  watchdog reset and `system_restart`; nothing in the Jumperly fixtures reads it across a reset.
- The machine's cycle count (`esp32sim_cycles`, every event stamp) keeps going, as before.
- FRC1 and FRC2 count from their own loads and are re-created at the reboot, as before.

## Tests

- `esp8266` `periph::tests::wdev_counter_starts_from_zero_at_every_reboot_and_timer1_follows_it`:
  the counter and the TSF read 0 right after each of the four reset kinds and 7 after 7 us, and
  a timer 1 target of 100 us is due 100 us after the reboot.
- `wasm/tests/jumperly.rs` `esp8266_millis_starts_over_after_a_reset`: the first `t=` after the
  RST pad and after the power-on is within 5 ms of the first boot's.
