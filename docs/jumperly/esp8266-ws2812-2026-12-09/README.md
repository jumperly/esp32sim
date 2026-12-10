# ESP8266 software WS2812 (J42): pin events at the cycle of their instruction

Jumperly patch J42 (`esp8266/src/{bus,jumperly}.rs`, `wasm/tests/jumperly.rs`, `docs/wasm.md`), on
the J29 host layer and J35's round cut. Source: esp32sim `ali-esp01s-rgb` (2026-12-10), the
Arduino ESP8266 3.1.2 fixture `esp8266-esp01s-rgb` of the Jumperly monorepo
(`emulator/fixtures/bin/esp8266-esp01s-rgb.bin`, built by `jumperly/build-worker:3.3.12-13` with
Adafruit NeoPixel 1.15.5), Rust 1.100.0, Windows 11.

## Why

The ESP8266 has no RMT. Adafruit NeoPixel 1.15.5 sends the WS2812 waveform in software
(`esp8266.c`, `espShow`, interrupts off): it waits on CCOUNT for the bit start, writes the pin
mask to `GPIO_OUT_W1TS`, waits the high time, writes `GPIO_OUT_W1TC`. At 80 MHz the high time of
a 0 bit is 31 cycles (`F_CPU / 2500001`), of a 1 bit 63 (`F_CPU / 1250001`), the bit period 99
(`F_CPU / 800001`). The monorepo's host decodes the frame from the pin edges, so the edges must
keep that timing.

Since J35 a change of a watched pin cuts the scheduling round right after the instruction that
made it, but `pins_changed` stamped the event with `self.cycles`, the cycle the round started at.
With two writes per bit, each edge carried the cycle of the edge before it: every measured high
part was the low part of the previous bit, and the bits did not decode.

J42 keeps the index of the first event the running round recorded (`HostState::round_events`) and,
when the round was cut, `SocBus::tick` moves the round's events to the cycle the round reached,
which is the cycle right after the instruction. The index, not an equal cycle, picks the events:
an event of the previous cut round now stands exactly on this round's start. A round that is not
cut (only the quiet soft I2C pins changed) keeps its stamps; the PWM detector's stamps are not
touched; a chip reset forgets the index.

## Measured

`esp01s_neopixel_bits_meet_the_ws2812b_windows` boots `esp8266-esp01s-rgb` on the `esp01s` board
with `esp32sim_set_approximate_jit_timing(e, cpi, 256 / cpi)` (CPI 1 is 80 MHz, CPI 2 the
monorepo's default 40 MHz), watches every pin and runs until the sketch prints `frame=1`. The two
bursts of 384 pulses (16 pixels, 24 bits) are `setup()`'s `show()` and frame 0. High parts and
periods in CPU cycles (80 MHz), min and max:

| Run | High of a 0 bit | High of a 1 bit | Period |
| --- | --- | --- | --- |
| CPI 1, before | 34..169 | 35..67 | 66..201 |
| CPI 2, before | 10..70 | 40..68 | 44..132 |
| CPI 1, after | 32 | 65 | 99..100 |
| CPI 2, after | 34 | 64 | 102..104 |

The WS2812B datasheet windows at 80 MHz, as the test checks them: T0H 0.25..0.55 us (20..44
cycles), T1H 0.65..0.95 us (52..76), the bit 0.65..1.85 us (52..148). After J42 the two bursts
decode to the sketch's bytes (48 zeros, then 16 times `00 ff 00`: red in GRB order).

The crate test `a_change_that_cuts_its_round_is_stamped_at_the_round_end` gave `[0, 100, 131]`
before (the rise, made by a round that started at cycle 100 and ran 31 cycles, was stamped 100;
the fall, made by the next round of 68 cycles, 131) and `[0, 131, 199]` after.

## Speed

Every edge of the waveform reaches the host and its circuit (one round cut per edge, 768 edges per
16-pixel frame). The monorepo's session test `packages/sim-runtime/src/esp01s-ws2812.test.ts`
(an ESP-01S with a 16-pixel ring at 40 MHz, `h.advance(1000)` on a fake clock) measured one second
of device time: a frame every 250 ms - 0.66..0.69 s of wall time, 4 frames; a frame every 10 ms
(byte `f`) - 4.9..5.1 s, 100 frames; `esp8266-esp01s-blink` - 0.03 s. Animations with frequent
frames run slower than real time.

## Tests

```sh
cargo test -p esp8266
cargo test -p esp32sim-wasm --test jumperly esp01s
cargo test -p esp32sim-wasm --test jumperly esp8266_
```

The browser build: `cargo build --release --target wasm32-unknown-unknown -p esp32sim-wasm` (the
monorepo's `pnpm --filter ./packages/mcu-esp32 build`).
