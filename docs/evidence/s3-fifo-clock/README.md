# EX271. ESP32-S3 GP-SPI2, timing of CPU transfers

Base `423dc694`, candidate `f678c2cc` in the Jumperly fork. EX098 covered
DMA and fast boot, EX235 a separate SPI3, and EX255 the idle cost of polling
both controllers. The new contract concerns a CPU-written FIFO on SPI2,
including the interval before the host may answer a transfer.

## What changed

With experimental `--spi2-timing` or `esp32sim_set_spi2_timing(e, 1)`
before boot, CMD.USR now stays set until the existing register-derived
deadline. The payload is retained by GpSpi. The host can service it only
once due, and USR stays set until it supplies the reply. A board without
a host bridge sees its callback at completion. Pending DMA follows the
existing descriptor path, with no second deadline on delivery. A repeated
USR while busy cannot replace a deadline. SPI3 and the default mode keep
their existing immediate CPU transfers.

This models ordinary SDR at a fixed 80 MHz SPI source. The controller
uses the configured clock divider, command, address, dummy cycles and
data lanes. There is no model here for CS setup/hold, bus contention or
source changes. Progress is observed when the CPU services the device
clock. No independent delay is added to the guest's polling loop.

## Checks

Run `cargo test -p esp32s3 --lib timed_spi2_fifo` and
`cargo test -p esp32s3 --lib spi2`. Before the change the host observed
submission immediately, an 8-bit command reached the board before its
96-cycle deadline, and the full-frame test saw USR clear early. The
four FIFO tests now pass, including reset, IRQ/MISO visibility, a divider
change while busy, an independent SPI3 and 4800 successive 64-byte writes.
At 240 MHz CPU with 10, 20 and 40 MHz SPI the expected 512-bit durations
are 12288, 6144 and 3072 cycles. Frame payloads take 58982400, 29491200
and 14745600 cycles. The DMA recovery test now waits the expected 24
cycles for an 8-bit CPU transfer only in timed mode.

The S3 release suite passed (316 tests; ROMs from
`tools/fetch-demo-assets.sh --no-linux`, `ESP32SIM_ROM_DIR=web/wasm/fw`,
release LTO off, 16 codegen units, debug info off, ignored tests included,
`external_` skipped). The Windows workspace run also reproduced three
failures on the unmodified base: `udp_datagrams_over_the_mtu_are_dropped_both_ways`
and both `classic_psram_idf` tests. Workspace Clippy on Windows reported
unused helpers `cyc` and `uart1` in `socket_board.rs` on both revisions.
S3 Clippy and the wasm32 Clippy check with jit-tests passed.

## Default-mode comparison

Windows x86-64, rustc 1.100.0, `cargo build --release --bins`, no timing
flag, three pairs in order AB BA AB (A base, B candidate). Native timings
were taken before adding the reset test and editing comments. The
production logic is identical. Commands and input hashes are in
[results.json](results.json). Use the files relative to `web/wasm/fw` from
the named JSON manifests, the ROMs above and `tools/fetch-pocket-tank.sh`.
Use the native binary for each chip with ROM boot, the manifest's flash
size, bootloader, ptable and app. On S3 add its board, PSRAM size and
any flash_at entry. Stop at 30 guest seconds on hello and 3 guest seconds
on pocket-tank (boot interval only). Compare the per-core instruction
totals and process user time from GetProcessTimes.

| Demo | Instructions by core, every run | Median user seconds A | B |
| --- | --- | ---: | ---: |
| hello | 11924925 + 6774011 | 0.29688 | 0.32812 |
| c3-hello | 4800000000 | 2.82812 | 3.20312 |
| c6-hello | 4800000000 | 2.78125 | 2.56250 |
| pocket-tank | 397729088 + 597635771 | 11.71875 | 11.64062 |

The instruction totals matched across all pairs. Other builds and tests
were running concurrently. Time varied widely even on the untouched
C3 and C6, so these samples do not establish a speed change. No device
identifiers, serial logs or private firmware are included.
