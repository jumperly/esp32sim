# Running the emulator in the browser (WebAssembly)

The whole emulator — both Xtensa cores, the SoC, the boards, the virtual WiFi and subnet —
compiles to a single WebAssembly module and runs inside the page, in a Web Worker. Nothing is
uploaded anywhere: firmware is read from the visitor's disk (or fetched from files you host next
to the page) and executed in the tab.

## Build and try it

```sh
tools/wasm-build.sh                      # -> web/wasm/esp32sim.wasm (needs the wasm32-unknown-unknown target)
tools/fetch-demo-assets.sh               # mask ROM ELFs, xterm.js, the Linux image (--no-linux skips its 16 MB)
python3 -m http.server -d web 8790       # any static server; file:// will not do (workers, fetch)
open 'http://127.0.0.1:8790/run.html?wasm&fw=hello'
```

Every demo in `web/wasm/fw/demos.json` boots from the mask ROM, which is not committed: without the
fetch the page stops at `esp32s3_rev0_rom.elf: 404`. xterm.js is only for the Terminal tab.

`?wasm` switches `web/run.html` from its WebSocket transport to the worker; the page gains a
firmware panel: board, flash/PSRAM size, an optional WiFi spec, function stubs, and file inputs
for the mask-ROM ELF, `bootloader.bin`, `partition-table.bin`, the app image, its ELF (symbols
— needed for stubs) and a script. The ROM input may stay empty: the page then fetches
`wasm/fw/<chip>_rom.elf` for the chip the board implies, and refuses to boot without one (a ROM boot
from empty memory would run silently). Picking a board sets the flash and PSRAM sizes the demos use.
**Boot** starts it, and pressing it again replaces the machine without reloading the page, so the
chosen files stay; the rest of the page — console tabs,
display, touch, buttons, knob, audio, camera — is the same UI the native emulator serves.

For your own demos, `?wasm&fw=<name>` loads `web/wasm/fw/<name>.json` and boots it without
clicking (format in `web/wasm/fw/README.md`). Everything in that directory except the manifests
and `public/` (our own demo firmware) is git-ignored: the mask ROM is Espressif's and other firmware
is whoever built it; host them only where you may.

## On GitHub Pages

`.github/workflows/pages.yml` builds the module on every push to `main`, runs
`tools/fetch-demo-assets.sh` (the mask-ROM ELFs from the Apache-2.0 `espressif/esp-rom-elfs` release,
xterm.js, the Linux image), and publishes `web/` — so the page at
**https://mikroverk.github.io/esp32sim/** is the emulator, with the demos in
`web/wasm/fw/demos.json` — hello_world, the Touch-LCD-4B energy panel with its SID player, the Atech
Pocket Synth, and the C3 and C6 demos — one click away and the file inputs for anyone's own firmware. It
also runs `tools/fetch-pocket-tank.sh` for the **pocket-tank** demo ([mediacutlet/pocket-tank](https://github.com/mediacutlet/pocket-tank),
MIT): it checks the committed bootloader, partition table and app in `web/wasm/fw/public/` (the bytes of
the project's browser installer, whose host answers GitHub's runners with something else) and fetches the
7.56 MB model from the repository, all pinned by SHA-256. The workflow also fetches the **Linux-on-esp32-S3** flash image
(GPL-3.0, [svermigo/Linux-on-esp32-S3](https://github.com/svermigo/Linux-on-esp32-S3), release 0.7,
pinned by commit and SHA-256 in `pages.yml`) so the `linux` demos boot it — `linux-term` opens on the
xterm.js terminal tab (manifest `terminal: true`), where `vi`, `top` and colours render properly; the image is never
committed here — the source for everything in it is that repository. On a `github.io` host the page starts in wasm mode without
`?wasm`. Firmware committed under `web/wasm/fw/public/` is ours, except pocket-tank's three MIT parts next to its license; the panel is a
separate build with placeholder `secrets.h` values (checked with `strings` against the real ones).

**Demo data without a rebuild.** The panel firmware has a `demo` data partition (0x610000,
64 KB); when it holds a JSON document the firmware renders that — prices for today and
tomorrow, hourly kWh, tile states, header power, a fixed clock — and never starts WiFi. The
manifest writes `public/energydata.json` there (`flash_at`), so changing the demo is editing a
JSON file; real boards have the partition erased and behave as before. Natively:
`--flash-at 0x610000=web/wasm/fw/public/energydata.json`.

## What it is

`tools/wasm-test.mjs` runs the built module under Node through the same manifests the page
uses and fails on a panic or a missing console line; CI runs it after the goldens.

Every chip is in the one module: `esp32sim_new` takes a board name, and `esp32c3` or `esp32c6`
builds the RISC-V machine instead of the Xtensa one; `esp32` or a classic board name such as
`ttgo-tdisplay` builds the classic ESP32; `esp32s31` (a bare module) or `mosaico` builds the
ESP32-S31, the Mosaico with its flash, PSRAM and eFuse as the CLI's `--board mosaico` sets them.
`esp32sim_set_imu_motion(emu, mode)` before the first instruction selects a board's scripted IMU
motion (`waveshare-amoled18-v2`, `mosaico`), as `--imu-motion` does; a manifest asks for it with
`imu_motion`. The C3 has no `WebServer` of its own — it is
console-only — so the wasm layer turns its console into the same `{"t":"serial"}` messages the
S3 sends, and `esp32sim_cpu_hz` tells the worker which clock to pace against (240 MHz vs 160).

```
web/run.html     the UI, unchanged; `link` is either a WebSocket or the worker
web/emu.js       page side: firmware panel, manifest loading, window.EmuLink
web/wasm/worker.js   owns the wasm instance, paces it to wall time, relays the UI protocol
wasm/            the crate: a C ABI over the S3, C3 and C6 machines (esp32sim_new / load / wifi / stub /
                 boot / run / out_* / in_*); no bindgen, no dependencies
```

Inside the module the machine talks to the page through the same `WebServer` the native build
uses, in **queue mode**: every `send_text`/`send_binary` lands in an outbox the worker drains
after each run slice (`docs/web-ui.md` is the protocol on both sides). The worker keeps the
machine at wall time: it computes the cycle count the clock has earned, runs in ≤2 M-cycle
slices, yields every 25 ms so frames and audio flow, and resynchronises instead of bursting if
the tab falls half a second behind. `Date.now()` is passed in for the emulated SNTP server.

## What works, measured (M-series Mac, Chrome)

| firmware | in the tab | notes |
| --- | --- | --- |
| IDF hello_world | real time | ROM → bootloader → app, `esp_restart` reboots through the ROM |
| **Linux 6.11 on the ESP32-S3** (svermigo/Linux-on-esp32-S3) | real time, ~4× under Node | the esp-hosted network adapter on core 0, Linux XIP from flash on core 1, cramfs root, jffs2 overlays; login and a shell typed on the page console (UART0). Needs the `wifi` spec (PHY calibration) and a stub on `nimble_port_init` — no Bluetooth baseband is modelled, so BLE provisioning is skipped |
| Waveshare Touch-LCD-4B energy panel + SID player | **real time**, ~62 Minsn/s | LVGL at 60 fps, touch, the tune plays through WebAudio |
| Atech 14-port synth | real time | ST7735 and WS2812 decoded, buttons/knob, scripted scenario |
| ESP32-C3 hello_world | real time | one RV32IMC core, console only — pick board `esp32c3` |
| ESP32-C6 hello_world | real time | one RV32IMAC core, console only — pick board `esp32c6` |
| LilyGO TTGO T-Display spot prices (MicroPython) | real time, ~3× under Node | the classic ESP32: stock MicroPython v1.29.0 booted by the ROM from the combined image, the app from a LittleFS image in the vfs partition, the ST7789 135×240 over VSPI; demo data, no Wi-Fi — board `ttgo-tdisplay` |
| ESP32-C6 802.15.4 energy scanner | real time | the Waveshare ESP32-C6-LCD-1.47: LVGL spectrum on the ST7789 over SPI2+GDMA, WS2812, energy detect from the MAC model's moving 2.4 GHz picture; BOOT on the page — board `waveshare-c6-lcd147` |
| ESP32-P4 Scintilla synth (`p4-lcd35-synth`) | about a quarter of real time (one uncontrolled measurement: Chrome on an M-series Mac, 180–190 Minsn/s counted, 24–26 %) | the Waveshare ESP32-P4-WIFI6-Touch-LCD-3.5: LVGL on the ST7796 over SPI2 and the AXI-GDMA, FT5x06 touch, the ES8311's audio from I2S1; no C6, so BLE MIDI is off — board `waveshare-p4-lcd35` |
| ESP32-S31 ESP-Mosaico compass (`s31-mosaico`) | about four fifths of real time (one uncontrolled measurement, 2026-11-15: headless Chrome 157 on an M-series Mac, two runs: 460–540 Minsn/s counted, 71–91 % once the UI is up; under Node 0.88×) | Espressif's ESP-Mosaico: `examples/mosaico-demo` through esp-mosaico-bsp, LVGL 9 on the round CO5300 480×480 over GP-SPI2 in QSPI mode with the BSP's TE-synchronised full frames, CST9220 touch, the AI button and the Boot key, the motor through LEDC, the BMI270 and both BMM150 turned by the board's scripted handling (`imu_motion` in the manifest) — board `mosaico` |
| ESP32-C6 Contiki-NG | real time | Contiki-NG as an unmodified IDF app: its own scheduler and 802.15.4 stack over the emulated MAC |
| …two of them on one medium | real time | a manifest with a `nodes` array boots a network through `esp32sim_net_*` instead of `esp32sim_new`: several motes, one medium, no simulator behind them |
| …an RPL/IPv6 network | real time | rpl-udp server (the DAG root) and client: the client joins, then UDP request and reply every 10 s over 6LoWPAN, RPL Lite, CSMA and hardware ACKs |

The browser's Xtensa block scheduler can compile hot integer/branch/memory blocks into
additional WASM modules. After 32 executions, an eligible block is installed in the emulator's
exported function table. Subsequent calls stay inside WASM; JavaScript compiles and retires
modules but does not dispatch each block. Calls have generated WASM paths; window overflow
and illegal calls retain the existing exception handling. A supported prefix ending in a
return can also be compiled: the return uses the existing interpreter helper, preserving
its window and exception semantics. Other unsupported operations keep their block interpreted.
Unaligned, unmapped, read-only and peripheral accesses use the ordinary bus helper.

Compiled WASM blocks can survive decoded-arena turnover. Reuse requires matching every decoded
instruction, the block length and the fast-memory contract. At each arena flush, retention is
limited to the two most recent decoder generations, 16,384 blocks and 64 MiB of emitted WASM
per core. New code can grow beyond those retention limits between flushes; engine-generated
machine code and other browser allocations are additional. The host reports peak live emitted
bytes and module counts to make this tradeoff measurable.

Whole-block calls use a separate path when entry checks prove there can be no register-window
collision and no active loop end within the block. That path omits per-instruction entry,
budget, overflow and loop-end tests. Generated code loads only the block's operand registers
and computes register-window collision state once per entry. Budget cuts, resumptions and
states that fail either guard keep their checked path.

Once a block is hot, the emitter also tries to form a *region*: the block plus the blocks
reachable from it over statically known edges (fallthrough, conditional-branch target, `J`,
and the backedge of a hardware loop set up inside the region), compiled as one function.
Formation starts with at most 8 chunks, 64 instructions and 4 code pages; splitting at
hardware-loop ends can add chunk boundaries without adding instructions. Guest registers stay in WASM locals
across the internal edges; continuing inside the region checks the remaining instruction
allowance and whether a helper or code-page store requires an exit. Anything that
could make a block boundary observable leaves the region instead: interpreter helpers and
stores into one of the region's own code pages make the next chunk head exit, calls, returns
and computed jumps end a chunk, and entry checks cover page versions, probe boundaries, an active hardware loop,
and window and coprocessor state. A region's continuation
exits carry the next PC and are never mid-block cuts, so budget cuts inside a chunk still go
through the chunk's own block module. A dispatch at any chunk head of a live region enters the
region at that chunk, and a head already inside a live region does not get a region of its
own. `ENTRY` may head a region; the window proof is redone after the rotation. The profile
build (`jit-profile`) reports regions formed, entries, generated-entry rejects and instructions retired
per core.

The PIE (coprocessor 3) instructions the TinyDraw tile kernels use are emitted on WASM SIMD:
aligned 128-bit load and store with post-increment, lane compares, the bitwise q-register
operations, 32-bit lane insert and zeroing. So is the dot product of on-device inference
(pocket-tank's 4-bit matmul): signed 8- and 16-bit multiply-accumulate into ACCX, with and
without its load, the ACCX reset, and the RUR of ACCX_0/ACCX_1 that follows each dot product.
The products are widening vector multiplies with 64-bit lane sums, and ACCX is updated with
the interpreter's 40-bit saturation. Q registers stay in CPU memory as `v128` values; generated
functions have one `v128` and one `i64` scratch local. The CP3-disabled check is proved once per
body next to the FP one. Other PIE instructions keep the interpreter, and a block containing
any of them stays interpreted.

Compiled execution uses the same instruction-count timing as the default block interpreter.
Timer budgets, interrupts, loop ends, code-page versions and observer boundaries still bound
execution. This does **not** extend the receipt-based cycle model or establish cycle accuracy.
The earlier `esp32sim_jit_prepare/commit` experiment remains available for its synthetic test;
the page no longer uses it to run firmware.

Custom WASM hosts must provide `host_jit_compile` and `host_jit_release` from
`web/wasm/jit.mjs`, alongside `host_log`. The module exports `__indirect_function_table`.
Append `&jit=0` to the page URL, or configure `esp32sim_set_jit(emu, 0)` before
running, to compare with the interpreter;
`esp32sim_block_jit_insns(emu)` counts retired instructions through compiled blocks, including
memory helpers. `createJitHost` exposes compilation, failure, release and compile-time counters.
`ESP32SIM_NO_WASM_JIT=1 node tools/wasm-test.mjs ...` exercises the interpreter on the same build.

`tools/wasm-jit-test.sh` builds a separate test-enabled module and runs generated-code
comparisons with the interpreter under Node, including budget/resume, timers, register windows,
loops, memory faults and code invalidation. CI runs it alongside the firmware smoke tests.
It does not overwrite `web/wasm/esp32sim.wasm`.

An optional `jit-profile` feature adds statistical block profiling to the WASM build. Its
host must supply `env.host_profile_now`, a monotonic millisecond clock (for example,
`() => performance.now()`). Call `esp32sim_profile_report(emu)` to emit per-core TSV through
`host_log`: sampled PCs, compiled/interpreted status, instruction counts, elapsed samples,
unsupported operations and block operations. Blocks are sampled with probability 1/4096
using a pseudorandom sequence. PC rows describe the first sampled decoded shape; profiles
of self-modifying code may combine multiple shapes at the same PC. Counts include trap
iterations and compiled helper execution, so they are estimates rather than exact opcode
retirement counts. Elapsed samples include lookup and dispatch but exclude the outer SoC
scheduler. Clock-call overhead and quantization can dominate these short intervals; do not
convert their sum into a wall-time breakdown. Use uninstrumented runs to measure speed.
Normal builds contain neither the sampling code nor the clock import.

## Limits

- **No sockets.** The browser has none. With a `wifi=` spec the firmware still associates,
  gets a DHCP lease, resolves names and syncs time against the emulated subnet, but connections
  past the gateway are refused (the `--net none` behaviour) — unless the page carries them itself
  over the [host network](#host-network). The [host Ethernet relay](#host-ethernet-relay) below lets a page
  carry the guest's frames to a host helper instead.
- **No file outputs**: `--wav`, `--tft-png`, register traces — the page is the output.
- **Emulator log lines** (`[emu] …`) that the native build prints to stderr do not exist here,
  except the ones the wasm glue forwards (stubs, resets, load errors) to the console tab and the
  browser console.
- **Memory**: flash + PSRAM + SRAM + ROM plus the block caches; the panel configuration takes
  ~45 MB of wasm memory. The block tables are sized smaller than natively (`block.rs`).
- Audio needs one click on **enable audio** — browsers will not start WebAudio otherwise.

## A network of motes

A manifest with a `nodes` array boots a *network* rather than a single machine: the page calls
`esp32sim_net_new` and, per node, `esp32sim_net_add` (its MAC, board, position and power-on
offset) and `esp32sim_net_load`, then `esp32sim_net_run` advances the whole network to a point in
network time while `esp32sim_net_console_take` and `esp32sim_net_stat` report what each mote did.

```json
"nodes": [ { "mac": "02:00:00:00:00:01", "start_ms": 0,    "x": 0, "y": 0 },
           { "mac": "02:00:00:00:00:02", "start_ms": 1300, "x": 2, "y": 0 } ]
```

The medium and the lock-step are in the module (`esp32c6::net`), not in the worker, for the same
reason the Cooja front end keeps them in Rust: `Machine::run_until_cycle` stops at the instruction
that starts a transmission and `SocBus::radio_receive` puts a frame on the air at its first
preamble byte, so the exactness is already there and a native test can hold it to it
(`esp32c6/tests/net.rs`). The worker only paces network time to the wall clock and relays.

A node may carry its own `files` and `symbols`: an entry of a kind the node names replaces the
shared one, so a root and a client — two images — share one
bootloader and partition table and differ only in `app`.

`start_ms` is not cosmetic. Two identical images booted at the same instant are deterministic to
the cycle, so their application timers never drift apart: every broadcast is sent while the other
mote is transmitting, and nothing is ever heard. Real motes are staggered by their power-on; here
it has to be said out loud.

The browser build script defaults to LLVM inline threshold 4000, selected by
[EX154](experiments.md#ex154) on Rust 1.98.1. Set `RUSTFLAGS` explicitly to override
it; `RUSTFLAGS='' tools/wasm-build.sh` uses the compiler's default threshold.
The script leaves the Rust-produced WASM unchanged unless `WASM_OPT=1` is set,
which requests Binaryen `wasm-opt -O3` and requires that tool to be installed.
The measured configuration used no Binaryen postprocessing. `CARGO_ENCODED_RUSTFLAGS`,
when set, takes precedence over `RUSTFLAGS` under Cargo's usual rules.

## Access points and the Network panel

`esp32sim_wifi(e, ptr, len)` takes the CLI's `--wifi` spec (`ssid=`, `psk=`, `chan=`, `bssid=`,
`epoch=`); each further line is another joinable access point on the same network, as a
repeated `--wifi` (at most 8, the first line's `epoch` only; a later one without a `bssid` gets
one derived from its SSID). A list the CLI would refuse is refused whole, with the reason on
`host_log`. A manifest's `wifi` is one spec or a list of them; the Configure dialog's WiFi field
separates them with `;`.

`esp32sim_netmon(e)` gives the page the Network panel (`web/netmon.js`) that a `--web` run with
`--wifi` has: one `{"t":"netmon","linktype":1}` message, then every Ethernet frame the station
sends and receives as a binary message of type 5 (`[5][dir: 0 from the station, 1 to it][emulated
µs, u64 le][frame]`, the `--pcap` frames, live). On the P4 the station is its co-processor C6.
0, or 1 for a chip without WiFi; a second call changes nothing. The worker calls it whenever a
WiFi spec is set, as `--web` does. A manifest's `netmon_open: true` opens the panel at once and
`min_net_frames` makes `tools/wasm-test.mjs` require that many frames; `console` (`usb`, `uart0`,
`term`) names the tab the firmware prints on. `c6-wifi.json` shows all of it: the committed
station of `examples/c6-wifi-station` with two access points and three networks around them
(`wifi_nearby`, below).

## Networks around the station

`esp32sim_wifi_nearby(e, ptr, len)` sets the networks around the station, the CLI's
`--wifi-nearby`, replacing the ones there were: UTF-8 text with one of the option's specs per
line (`ssid=`, `chan=`, `rssi=`, `secure=`, `bssid=`; blank lines are skipped, no lines means
none), at most 32. A scan lists them with their channel, signal and security, and joining one
fails as out of reach ([EX237](evidence/wifi-nearby/README.md)). A manifest lists them as
`wifi_nearby`, one spec each. Call it after `esp32sim_wifi`,
before or after boot; a new `esp32sim_wifi` starts with none around. The P4 with its C6 gives
them to the C6's access point. A network with the access point's own SSID or BSSID is left out,
as the option leaves it out, and `host_log` says why. 0, or 1 without the access point or for
text the option would refuse (an unknown key, two networks on one BSSID, more than 32), with the
reason on `host_log` and the networks unchanged ([EX267](evidence/wifi-nearby-wasm/README.md)).

## Host Ethernet relay

S3, C3 and C6 provide an optional Ethernet transport behind their virtual AP.
Configure the AP with `esp32sim_wifi`, then call `esp32sim_ethernet_relay(e, 1)`
before boot. Association and WPA2 still run in the emulator; the host supplies
the network behind the AP, including DHCP. This mode bypasses the built-in
`VirtualNet`. With relay disabled, the existing virtual subnet remains the default.
Native Rust hosts use `SocBus::set_ethernet_relay`, `take_ethernet_frames` and
`receive_ethernet_frame` for the same operations.

| Export | Contract |
| --- | --- |
| `esp32sim_ethernet_relay(e, enabled)` | Nonzero selects relay, zero restores the built-in network; returns 0 on success, 1 on error. |
| `esp32sim_ethernet_take(e)` | Drain TX in FIFO order; returns the number of frames in the new batch. |
| `esp32sim_ethernet_ptr(e, index)` | Pointer to a drained frame; null for an invalid index. |
| `esp32sim_ethernet_len(e, index)` | Frame length; zero for an invalid index. |
| `esp32sim_ethernet_receive(e, ptr, len)` | Copy an inbound frame; returns 0 if queued, 1 if rejected. Requires an AP and relay mode. |

Frames contain Ethernet headers and payloads without FCS, from 14 through 1518
bytes. Each direction holds at most 64 queued frames in relay mode. Excess TX
frames are dropped and counted in the WiFi link's `tx_dropped` (`StationLink`); a full RX queue rejects injection. Delivery can drop frames
when the guest has no free receive descriptor. Drain after each run slice and
copy bytes before the next `ethernet_take`, which replaces the entire batch.
Recreate JavaScript memory views after calls that may grow WASM memory.

Changing modes clears pending Ethernet queues; selecting the same mode leaves
them intact. Configure transport before starting guest connections. Switching
modes does not migrate DHCP leases or TCP connections. Chip reset clears pending
frames but preserves the AP, network object and relay selection. A drained WASM
batch remains readable until the next `ethernet_take` or emulator deletion.

The [Arduino relay check](evidence/ethernet-c3-2026-10-02/relay.mjs) shows the ABI
with a host DHCP responder.

## NAT through the page

The other way to give the guest the real network keeps `VirtualNet` and its NAT in the emulator
and hands the page only socket operations, one level above the Ethernet relay: the page relays
connects, bytes and closes per flow (a WebSocket per flow, say), not frames, and DHCP, ARP and the
guest's TCP stay here. Configure the AP with `esp32sim_wifi`, then call `esp32sim_nat_relay(e,
flags)`, before or after boot (S3, C3, C6, the classic ESP32, and the P4's C6; the S31 takes the
call too, not tried through the page). The NAT runs over
`esp_soc::nat::QueueTransport`; after each run slice take the records and answer with events
before the next one.

| Export | Contract |
| --- | --- |
| `esp32sim_nat_relay(e, flags)` | bit 0: on (off: no NAT, as before); bit 1: the page resolves A / AAAA (`RESOLVE`), else DNS goes out as UDP to 10.0.2.3:53; bit 2: SNTP answered here from the network clock. 0, or 1 without an access point. |
| `esp32sim_nat_take(e)` | The records queued since the last take: their byte length, the bytes at `esp32sim_nat_ptr(e)`. |
| `esp32sim_nat_event(e, kind, id, arg, ptr, len)` | One event; 1 applied (or the bytes taken), 0 for a flow or lookup not waiting for it. |

Records are `u8 op, u8 flags, u16 port, u32 id, u32 len` and `len` bytes, little-endian, each
padded to a multiple of 4: 1 TCP_CONNECT (port, IPv4[4]), 2 TCP_DATA, 3 TCP_SHUTDOWN, 4 TCP_CLOSE
(flags bit 0 abort), 5 UDP_OPEN (port, IPv4[4]), 6 UDP_DATA, 7 UDP_CLOSE, 8 RESOLVE (id = query,
port = qtype, the name). Events are 1 CONNECTED (`arg` = bytes the page takes before its first
TX_CREDIT), 2 FAILED (`arg` 1 refused, 2 unreachable, 3 policy, 4 offline), 3 TCP_DATA (returns
the bytes taken; offer the rest again after the next run), 4 TCP_EOF, 5 TCP_RESET, 6 TX_CREDIT
(`arg` bytes written), 7 UDP_DATA, 8 RESOLVED (`id` = query, `arg` = TTL, n × IPv4[4]),
9 UNRESOLVED (`arg` = rcode 2 or 3). Bounds per emulator: 16 TCP flows (a 17th SYN waits for its
retransmission), 64 KiB waiting for the guest per flow, 256 KiB of untaken data, 16 datagrams per
UDP flow. A chip reset aborts the open flows (TCP_CLOSE with abort), and so does switching the
relay off or on again, or a new `esp32sim_wifi`, which also drops the relay: the next take hands
over the old queue's records, those closes last, before any new ones. Take between switches: from
the first of a replaced queue's records that would bring the waiting ones past 256 KiB, only its
closes (TCP_CLOSE, UDP_CLOSE) are kept, so a close can name a flow whose earlier records the page
never got. [EX268](evidence/nat-relay/README.md) runs an Arduino station through it with Node's
sockets in place of a page.

Camera frames use `esp32sim_in_bin` type 3: `[3, width u16le, height u16le, RGBA...]`.
The entire message must fit 8 MiB, with nonzero dimensions and exact pixel length.
The receiver copies the message before returning and applies it at the next run
boundary. Sensor SCCB settings select output format and geometry. A board without
a camera emits `{"t":"camera-error","message":"no camera on this board"}`.

### Virtual BLE controller: the fork's additions

The exports are upstream's ([below](#virtual-ble-controller-and-its-peer)). Jumperly patch J24
widens the peer's commands: `disconnect`, and `write HANDLE HEX` up to 512 bytes (long values as
prepared writes); the connection's MTU comes as an `mtu N` line.

`esp32sim_ble_nearby` (the devices around the user) is upstream's since #351 and takes the
`--ble-nearby` specs as text. The fork changes what a device is with the air on
(`esp32sim_ble_air`): the guest hears it as ADV_IND, since the host carries a connection to it;
without the air it is ADV_SCAN_IND, not connectable, as upstream's.

`esp32sim_ble_air(e, addr)` (Jumperly patch J26): Bluetooth LE between the boards of a project.
`addr` points to the board's public address (6 bytes, least significant first), which READ_BD_ADDR
answers; after `esp32sim_ble_virtual`, before boot; 0, or 1 without the virtual controller. Then
LE Create Connection to an address other than the peer's is the host's to answer: public (another
board) or, Jumperly patch J27, random (a device around the user that the host connects; LE
Connection Complete carries the address type asked for).
`esp32sim_ble_air_take(e)` puts the frames the board sent since the last call into the buffer and
returns their count, each as `[len u16][frame]`; `esp32sim_ble_air_put(e, ptr, len)` gives the board
one frame (0, or 1 for a bad frame, logged). Frames start with their kind:

| Kind | Frame | Meaning |
| --- | --- | --- |
| 1 | `[1][n][adv n][m][scan response m]` | the board advertises (connectable) |
| 2 | `[2]` | it stopped advertising (or got connected) |
| 3 | `[3][addr 6]` | its guest asks to connect to `addr` |
| 4 | `[4][addr 6][central u8]` | to the board: connected to `addr`; `central` 1 for the guest that asked |
| 5 | `[5][addr 6]` | to the board: the connection failed (LE Connection Complete, status 0x02, as after LE Create Connection Cancel) |
| 6 | `[6][cid u16][payload]` | L2CAP frame of the link, either way |
| 7 | `[7]` | the link ended (either way) |
| 8 | `[8][addr 6]` | its guest gave up the connection it asked for (Jumperly patch J32) |

The host routes them: advertising goes into the other boards' `esp32sim_ble_nearby` lists (their
scans hear it); a connect request to an advertising board answers both with kind 4. Jumperly patch
J32: a request to a board that does not advertise yet waits, as an initiator does until it hears
the device (Bluetooth Core v5.4 Vol 4 Part E 7.8.12): the host answers it with kind 4 once that
board advertises, or with kind 5 when it cannot be made at all. Meanwhile the controller answers
another LE Create Connection with Command Disallowed (0x0C); LE Create Connection Cancel (7.8.13)
or HCI Reset ends the request: LE Connection Complete with Unknown Connection Identifier (0x02)
after the Command Complete, and kind 8 tells the host to forget it. Data and the disconnection go to
the other board of the link. The log has
`remote connected guest=<central|peripheral> peer=<address>` and `remote connect failed addr=…`.

Jumperly patch J40: the air takes the ESP32-C6 too, on upstream's native NimBLE transport
(`esp32c6::ble::Ble`), as well as the VHCI controller of the S3, C3 and classic ESP32.
`JumperlyChip::ble` returns an `esp_soc::ble::peer::AirPort`, which both transports implement over
the same peer session and log, with J26's code for the three exports. The frames, J27's devices
around the user and J32's waiting request are the same on every chip, so boards of different chips
talk to each other (a C6 server with a C3 client, an S3 server with a C6 client). C6 specifics are
[below](#esp32-c6-in-the-jumperly-abi).

### C3 full BLE observation

Call `esp32sim_ble_full(emu)` before boot (0 = enabled, 1 = wrong chip or already
booted). This runs the guest link controller without HCI substitution. After each
run slice, call `esp32sim_ble_take(emu)` until it returns zero. Each nonzero return
is the UTF-8 byte length at `esp32sim_ble_ptr(emu)`, valid until the next take or
emulator deletion. `[ble-air]` contains modeled half-microsecond time, channel,
PDU type, AdvA, decoded name/service AD fields and the raw PDU. `[ble-config]`
contains configured scan-response data, not a transmitted packet. The bounded
1024-entry queue reports lost observations as `[ble-observer] dropped=N`.
Queued observations and the dropped count survive guest reboot. Invalid enable
calls log a reason through `host_log`. Use `esp32sim_ble_scan(emu, enabled)` for active scanning,
`esp32sim_ble_command(emu, ptr, len)` for UTF-8 `connect`, `disconnect`,
`central-stop` or `read-uuid SERVICE CHARACTERISTIC`. `central-stop` silences
a connected central. These exports return 0 on
success or 1 for invalid commands/state/chip. Reads use the guest ATT server.
The central models one unencrypted 1M CSA#1 connection with a 30 ms interval,
2 s supervision timeout and ATT MTU 23. See [EX213](evidence/ble-c3-connection/README.md)
for model limits and the production-module reconnect test.

## Host network

Jumperly patch J13. The station's NAT carried by the page is upstream's since #350: see "NAT
through the page" above (`esp32sim_nat_relay`, `esp32sim_nat_take` + `esp32sim_nat_ptr`,
`esp32sim_nat_event`, the records and the events). The fork's `esp32sim_net_host`,
`esp32sim_net_take` and `esp32sim_net_event` are gone. The fork's access point
(`esp32sim_wifi_ap`) ends the relay as `esp32sim_wifi` does: call `esp32sim_nat_relay` again
after every one. What the fork still adds:

| Export | Contract |
| --- | --- |
| `esp32sim_wifi_stat(e, which)` | 0 associated (keys installed), 1 DHCP lease given, 2 TCP flows open through the page, 3 bytes to the page, 4 bytes from the page, 5 TCP flows the page could not open, 6 DNS answers from the page, 7 / 8 LAN packets out / in. |
| `esp32sim_buf_len(e)` | Length of the buffer of the last `*_take` call of the fork's ABI (`esp32sim_buf_ptr`); the NAT's records are at `esp32sim_nat_ptr`. |

| op | Record | Fields |
| --- | --- | --- |
| 9 | INCOMING_RESULT | J15: `id` = the host's incoming flow, flags bit 0 = the guest accepted it |

| kind | Event | `arg` / data |
| --- | --- | --- |
| 10 | INCOMING | J15: the host opens flow `id` to the guest's port `arg`; data = the peer's IPv4[4] + port u16 LE |

`wasm/tests/jumperly.rs` (`wifi_net_reaches_a_scripted_internet_through_the_host`) runs the
`wifi-net` fixture against a scripted host: `dns: example.com -> 93.184.215.14`, SNTP time,
`http GET http://example.com/ -> 200`, then TCP_SHUTDOWN and TCP_CLOSE.

### Connections to the guest

Jumperly patch J15. The host can also open a TCP connection to a server on the board (a page
served by `WebServer`, a local helper polling the device): `INCOMING` with an id of the host's
own, the guest's port in `arg` and the real peer (IPv4[4] + port u16 little-endian) as data. The
id must be nonzero and not a live flow's; the guest's ids grow from 1, so the host takes high
ones (bit 31 set). The NAT sends the station a SYN from the gateway, `10.0.2.2:<port>` (49152 and
up, the peer's address appears only in the log), once it has heard the station; then exactly one
`INCOMING_RESULT` comes:

- accepted (flags bit 0, the guest's SYN-ACK): the flow runs like an outbound one — the host's
  `TCP_DATA` / `TCP_EOF` / `TCP_RESET`, the guest's `TCP_DATA` / `TCP_SHUTDOWN` / `TCP_CLOSE`. The
  guest's side sends up to 64 KiB before the host's first `TX_CREDIT` (there is no `CONNECTED`);
- refused (the guest's RST: nobody listens; no answer within 5 s of device time; the station not
  heard yet; no free flow): the flow is gone, no `TCP_CLOSE` follows.

The host may send `TCP_DATA`, `TCP_EOF` and `TX_CREDIT` right after `INCOMING`; the bytes wait for
the handshake. `TCP_RESET` or `FAILED` before the answer gives the flow up: the guest is reset and
no record follows. `INCOMING` returns 0 for a taken id, port 0, short data, or when 16 TCP flows
(both directions) are open. `wasm/tests/jumperly.rs`
(`the_host_connects_to_a_guest_server_and_a_closed_port_refuses`) connects to `lan-server`'s port
7000 (`ping` → `pong`, the guest prints `lan: client 10.0.2.2`), then TCP_EOF, the guest's
TCP_SHUTDOWN and TCP_CLOSE; port 81 is refused.

## LAN between boards

Jumperly patch J14. Boards of one Wi-Fi network (one emulator each) reach each other at the IP
level: a packet for a peer's address, and a UDP broadcast or multicast other than DHCP
(`10.0.2.255`, `255.255.255.255`, `224.0.0.0/4`), leaves the station's virtual network before the
gateway's services and the NAT see it. The page stamps it with the sender's device time and
hands it to each peer when that peer's clock reaches the stamp plus its latency (Jumperly: 500 µs,
longer than a multi-board slice, so delivery is exact however the run is sliced). Every address
of the subnet resolves to the gateway's MAC (proxy ARP), so the router needs no ARP of its own;
a delivered packet comes from the gateway's MAC to the station's MAC, also a broadcast or
multicast one. Both ends run real lwIP: `WiFiServer` on one board accepts `WiFiClient` of
another. mDNS works over it ([notes](jumperly/mdns-lan-2026-10-07/README.md)).

| Export | Contract |
| --- | --- |
| `esp32sim_set_mac(e, ptr6)` | The station's MAC (efuse BLK1 and the machine's; on the classic ESP32 BLK0 with its CRC8), S3, C3, the classic ESP32 and (J37) the C6, before boot; 1 otherwise. |
| `esp32sim_net_station(e, ptr4)` | The address DHCP gives the station (default 10.0.2.15). After `esp32sim_wifi_ap`, before boot; 1 otherwise. |
| `esp32sim_lan_peers(e, ptr, count)` | The other boards' addresses (`count` × IPv4[4]); 0 turns the LAN off. After `esp32sim_wifi_ap` (a new access point drops it); 1 without one. |
| `esp32sim_lan_take(e)` | The packets sent to peers since the last call: their count; per packet `f64` device µs (cycles over the CPU MHz), `u32` length, the IPv4 packet padded to 4 bytes. At most 256 wait; more are dropped. |
| `esp32sim_lan_receive(e, ptr, len)` | An IPv4 packet for the station, queued for its receive ring at once: 0 accepted; 1 without a LAN, before the station's first frame, or for a malformed packet, one over 1500 bytes or one for another address. |

A packet for a subnet address that is neither a peer nor a service goes on as before: refused
with RST without the host transport, to the host with it. `wasm/tests/jumperly.rs`
(`two_boards_talk_tcp_and_udp_over_the_lan`) runs `lan-server` (10.0.2.15) and `lan-client`
(10.0.2.16, its names through a scripted host, CPI 3) in lockstep: `lan: pong from 10.0.2.15` by
name and by address, `udp: hello from 10.0.2.16` on the server.

## Octal flash (ESP32-S3-WROOM-2)

Jumperly patch J16. A module with octal SPI flash (ESP32-S3-WROOM-2: N16R8V, N32R8V, N32R16V)
runs its firmware (core `FlashMode=opi`, `PSRAM=opi`) on the octal path of real silicon: efuse
FLASH_TYPE says octal, so the ROM resets the flash out of OPI mode at every boot ("Octal Flash
Mode Enabled"), the bootloader and the app find a Macronix octal chip (JEDEC C2 80, log2(size) +
0x20) and switch it to DTR OPI with WRCR2; from then on the flash takes the 16-bit commands
(8DTRD, PP4B, SE4B, BE4B, RDSR, RDCR2, ...). The octal PSRAM's MR2 reports the PSRAM size, so a
16 MB module maps 16 MB (ESP-IDF sizes it from MR2 alone).

| Export | Contract |
| --- | --- |
| `esp32sim_flash_octal(e, on)` | The flash is octal (`on` nonzero) or quad (0, the default). Before boot, ESP32-S3 only; 1 otherwise. It survives a chip reset. |

The same firmware on the quad model still runs: ESP-IDF's flash mode auto-detection falls back to
DIO when efuse FLASH_TYPE is quad. `wasm/tests/jumperly.rs` (`octal_flash_modules_run_opi_firmware`)
runs the `octal16` / `octal32` fixtures on 16 MB flash + 8 MB PSRAM and 32 MB + 16 MB.

## The bus of the PSRAM (ESP32-S3)

Jumperly patch J68. A module with 2 MB of PSRAM (R2) has a quad chip, one with 8 or 16 MB (R8, R16)
an octal one, and firmware is built for one of the two. A chip hears the driver of its own bus alone:
the other one writes a word, does not read it back, says "PSRAM chip is not connected, or wrong PSRAM
line mode" and goes on without the memory or stops, as the firmware was told. The emulator answers
both until the host says which chip is there.

| Export | Contract |
| --- | --- |
| `esp32sim_psram_octal(e, on)` | The PSRAM is octal (`on` nonzero) or quad (0). Before boot, ESP32-S3 only; 1 otherwise. It survives a chip reset. |

`wasm/tests/jumperly.rs` (`firmware_finds_the_psram_of_its_own_bus_alone`) runs the `module-n16r2` and
`module-n16r16va` fixtures on a chip of either kind.

## Flash read and changed sectors

Jumperly patch J44. The host keeps what a sketch wrote to the flash (NVS, EEPROM, LittleFS,
SPIFFS) across "Stop", a new emulator and a page reload: it takes the sectors the guest changed,
reads their bytes, and before the next boot puts them back with `esp32sim_load_at`. The classic
ESP32, the S3, the C3 and the C6; Jumperly patch J45 adds the ESP8266 (ESP-12F and ESP-01S).

| Export | Contract |
| --- | --- |
| `esp32sim_flash_size(e)` | The flash chip's size in bytes (`esp32sim_new`'s `flash_mb`; on the ESP8266 the module's, whatever `flash_mb` asks: 4 MB on the ESP-12F, 1 MB on the ESP-01S); 0 for a chip without the flash ABI. |
| `esp32sim_flash_read(e, offset, ptr, len)` | Copies `len` bytes of the physical flash at `offset` to `ptr`: 0, or 1 with nothing written for a chip without the flash ABI, an `offset + len` that overflows or passes the flash size, or a null `ptr` with nonzero `len`. Where a BLE controller hook is installed the bytes read as the original ones (the flash after a reset). The call allocates nothing, so a view of the WASM memory taken after it stays valid until the next call; take `ptr` from `esp32sim_alloc` and free it after copying. |
| `esp32sim_flash_sectors_take(e)` | The 4 KiB sectors the guest programmed or erased since the last call: their count; the buffer (`esp32sim_buf_ptr` / `esp32sim_buf_len`) holds the sector numbers (offset / 4096), u32 LE each, ascending, each once. A sector taken is gone from the set; one not taken yet survives a chip reset (the guest's or `esp32sim_reset`). |

What counts as a change: every program and erase SPI1 runs, as ESP-IDF's flash driver sends them
(quad user commands, the dedicated SPI_MEM_CMD bits, the octal flash's commands of J16), clamped to
the flash: a program across a sector boundary marks both sectors, an erase its whole sector or
block, a chip erase every sector; an erase marks its sectors even where the bytes were 0xFF
already. The image loads (`esp32sim_load`, `esp32sim_load_at`), the BLE controller hooks and PSRAM
writes mark nothing. On a blank otadata the 2nd-stage bootloader writes otadata[0] at the first
boot (ESP-IDF's `set_actual_ota_seq`), so its sector is among the first taken.

On the ESP8266 (J45) a change is every program and erase of the guest: the ROM's `SPIWrite`,
`SPIEraseSector` and `SPIEraseBlock` (the SDK's flash calls, so `EEPROM.commit()`, LittleFS,
`ESP.flashWrite()` and `ESP.flashEraseSector()`, end there) and SPI0's PP, SE and BE, and SPI0's
chip erase (CE), which marks every sector; a call refused past the end of the
flash marks nothing. The sectors not taken yet survive every reset: `ESP.restart()` (a jump to the
reset vector), a watchdog, the RST pad (`esp32sim_reset`) and power-on (`esp32sim_reset_cause` 1).
The image (`esp32sim_load` kind 5) and `esp32sim_load_at` mark nothing. The read has no BLE hook to
undo. On a blank SDK area the SDK's start-up writes it at the first boot (with `esp8266-storage`
on the ESP-12F: 0x3FC000..0x400000, the RF calibration sector 1020 and the three after it; the boot
prints `w_flash` then), so those sectors are among the first taken.

`wasm/tests/jumperly.rs` (module `flash`) runs the `esp32-storage`, `s3-storage`, `c3-storage` and
`c6-storage` fixtures to `done` (four boots with `ESP.restart()` between them), takes the sectors
(NVS, spiffs and otadata[0], none in the apps), reads them, loads them into a new emulator with the
same image before its boot, and the sketch's first line there is `boot=5 prefs=4 eeprom=4 spiffs=4`.

## Timing the RMT output

Jumperly patch J78 (`patch/rmt-timing`). With two different receivers on one pin,
a packed bit alone is insufficient. A six-lead WS2812 accepts a high of 0.55 us
as a one even when the following low is longer. Its high can encode a zero
on a WS2812B. The host chooses how to read the pulses.

- `esp32sim_rmt_timed_take(e)` drains the same queue as `esp32sim_rmt_take(e)`.
  Choose one per slice. Both return the count, with a little-endian f64 cycle,
  u32 GPIO, u32 symbol count and packed bits (MSB first, padded to four bytes)
  for each frame. In the timed variant each frame additionally ends with two
  bytes per symbol, high then low in 80 MHz ticks, followed by padding to four
  bytes. A zero pair means to use the packed bit. This covers non-high/low
  symbols, a phase longer than 255 ticks, an inverted classic ESP32 pad and
  output without timing. A mirrored output reuses the captured symbols.
- `esp32sim_rmt_active(e, gpio)` is one if a single-shot TX routed to that
  output is still sending. A host about to latch after the reset-low interval
  can defer until TX_END, even while the next packet is still being generated.
  No RMT, a stopped channel and an out-of-range pad all return zero.

The capture uses the transmitter model's clock and divider, including the
reference clock on the classic ESP32. It covers the S3, C3, C6 and ESP32.
It is limited to the transmitter's existing maximum frame size. Only a
machine in Jumperly mode enables the capture. The timing is inferred from
the model and test firmware, without physical scope measurements.

## Serial output on a data pad

Jumperly patch J77 (`patch/ws2812-serial`). A host following a one-wire LED chain needs the
bit stream, including idle bits and padding. Reading a console byte, an SPI transaction or
a mono PCM sample alone loses part of that information. The host can read the following
when an output pad drives such a receiver.

| Export | Result |
| --- | --- |
| `esp32sim_spi_hz(e, host)` | MOSI bit clock in Hz, zero for an unknown host or clock. GP-SPI2 and SPI3 on S3 and classic, SPI2 on C3/C6, HSPI (1) on ESP8266. The C6 uses the PCR clock selection. |
| `esp32sim_spi_reverse(e, host)` | One if the host must reverse the bits of each byte to put the first MOSI bit at the top. ESP8266 already hands over wire-order bytes. |
| `esp32sim_uart_format(e, port)` | UART CONF0 bits 0..5 (parity, data length and stop code), with TX inversion at bit 8. A port with no such format returns zero. Use with `esp32sim_uart_baud`. |
| `esp32sim_i2s_tx_take(e, port, on)` | Set the subscription and drain pending TX slots, returning their count. In the shared buffer each slot occupies three little-endian u32 values giving bit clock in Hz, width in bits, then the right-aligned word with its most significant bit transmitted first. Zero for unsupported ports. Passing zero for `on` discards the queue. |

The S3 and classic expose I2S0 and I2S1. C3, C6 and ESP8266 expose I2S0. Read slots in
pairs before the next export using the shared buffer. Each subscribed controller retains
at most 8192 slots. The stream covers standard master stereo, equal 16- or 32-bit slots
(16 on ESP8266). Other formats, external clocks and pin-level timing are outside this
interface. Slot words come from the DMA stream before any conversion to PCM.
On C3/C6 the output follows GDMA and on ESP8266 it follows the SLC RX link feeding
the transmitter. This adds no host microphone or analog audio channel to those chips.

The tests in `wasm/src/jumperly.rs` check register encodings, host numbering, word order,
draining and opt-out. Driver inputs use ESP-IDF 5.5.5 (Arduino-ESP32 3.3.12) and the Arduino
ESP8266 core 3.1.2. The per-chip code cites the corresponding register headers.

## I2S receive (microphones)

Jumperly patch J17, on upstream's receiver (`esp-periph/src/i2s/rx.rs`: PCM at the DMA boundary,
the RX clock tree for the frame rate, the RX registers for the data bits, received slots and byte
layout, the samples written into the GDMA IN ring at the frame rate with IN_SUC_EOF every
RX_EOF_NUM bytes, so each DMA buffer reaches `i2s_channel_read` through the driver's EOF
callback). Without a host a receiver reads what upstream gives it: silence, `--i2s-tone` or the
pin-routed PCM sources. With one, the host supplies the slot words of the frames before each run:
the emulator does not shift SD bit by bit.

| Export | Contract |
| --- | --- |
| `esp32sim_i2s_host(e, on)` | The host supplies what the receivers get (`on` nonzero); a frame falling due with no word queued is silence and ends the slice once, until the host pushes again. Survives a chip reset. ESP32-S3 and the classic ESP32 (Jumperly patch J28); 1 otherwise. |
| `esp32sim_i2s_rx_need(e, port, cycles)` | Frames controller `port` (0, 1) should get now so the next `cycles` find them queued (those falling due, less the queued); 0 while its receiver is stopped or in a mode the model does not receive. The buffer: eight u32 LE — frame rate Hz, BCK per slot, data bits, received slot mask, slots per frame, flags (bit 0 running, bit 1 Philips), queued frames, BCK Hz. |
| `esp32sim_i2s_rx_push(e, port, ptr, frames)` | Queue `frames` × 8 bytes: the left (WS low) and right (WS high) slot word, u32 LE, MSB-aligned (bit 31 = the first bit after the WS edge and the one-BCK delay). Returns how many it took (at most 65536 wait). |

The receiver takes RX_BITS_MOD + 1 (16, 24 or 32) bits from the top of each slot word into 2, 3
(4 with RX_24_FILL_EN) or 4 little-endian bytes, one or two slots per frame; the modes upstream
does not model (slave clocks, right alignment, big-endian, LSB first, more than two slots)
receive nothing. Turning the host off drops its queue. The web simulator's adapter routes the
request to the part on the pads of the RX BCK / WS outputs and the SD input.
`wasm/tests/jumperly.rs` (`i2s_mic_reports_the_level_of_the_host_sine_on_the_left_slot`) runs the
`i2s-mic` fixture (16 kHz, 32-bit mono left) on a −26 dBFS host sine: the sketch reports −26.0 dBFS
and the peak 420 426.

## Bus transactions waiting for the host

Jumperly patch J31. With the bridges on (`esp32sim_bus_host`), an I2C transaction (J6) or a SPI
transfer for the host (J7, J18, J28; the ESP8266's HSPI, J29) ends the slice and waits until
`esp32sim_bus_service` runs it. `esp32sim_bus_pending(e)` is 1 while one waits, else 0. A host
with several boards in one circuit uses it to let the other boards reach this chip's time
before serving the transaction, so a board answering as a SPI slave or I2C target does so from
its state at that time (an AVR slave has reloaded SPDR in its interrupt). Software I2C answers
inside the slice and never waits.

Jumperly patch J56: `host_spi_bus(host, tx, tx_len, rx, rx_len)` gets the whole wire of a transfer.
`tx` has one byte for each byte of time: the command and address phases, the whole bytes of the
dummy phase, the MOSI data, and in half duplex the MISO data after them, 0xFF wherever the
controller sends nothing. `rx_len` is `tx_len`, or 0 when the controller receives nothing; the chip
takes the bytes of its MISO phase. So a part that is clocked through every byte answers where it
does on a board, behind the register number the controller sent as a command. Dummy clocks beyond
whole bytes are left out: ESP-IDF's master adds one or two of its own in half duplex at high clock
rates, against the delay of the MISO path the simulator does not have.

`wasm/tests/jumperly.rs` (`bus_pending_shows_a_waiting_transfer_until_bus_service`) runs the
`spi` fixture with the SPI bridge on: every slice that ends at a transfer reports it, the service
runs exactly that one, and the flag clears.

## UART pads

Jumperly patch J19. The UARTs move bytes straight between the console and the FIFOs; which pads
carry them is the host's business (the web simulator routes the bytes along the wires of the pads).
A UART reaches its pads either through the GPIO matrix (any pad: TXD_OUT on the pad's output, RXD_IN
reading it) or on its own IO_MUX pads with the matrix bypassed (S3: UART0 on 43 / 44, UART1 on
17 / 18; C3: UART0 on 21 / 20; C6, Jumperly patch J37: UART0 on 16 / 17; ESP-IDF picks them when
the sketch asks for exactly those pins).

| Export | Contract |
| --- | --- |
| `esp32sim_uart_pins(e, port)` | The pads of UART `port` as `tx \| rx << 8`, 255 for none: TX is the pad routed to TXD_OUT through the matrix, else the IO_MUX TX pad in its UART function; RX the pad the matrix routes to RXD_IN, else (matrix bypassed) the IO_MUX RX pad in its UART function with input enabled. S3: ports 0..2; C3 and C6: 0, 1; the classic ESP32: 0..2 (UART0 on 1 / 3). |
| `esp32sim_uart_baud(e, port)` | Jumperly patch J21: the baud UART `port` is set to (its clock source and dividers, upstream's `uart_route`), 0 when not configured or no such port. |
| `esp32sim_gpio_in_pin(e, signal)` | The pad a matrix input signal reads, 255 if none. On the C3 it now decodes the C3 layout (SIG_IN_SEL at bit 6, pad in bits 0..4; the S3: bit 7, 0..5). The C6 (J37) has the S3's bit 7 and pad bits 0..5; its constant inputs (past GPIO30) read 255. On the classic ESP32 (J28) also a pad that carries the signal on its IO_MUX function with the matrix bypassed; the pad needs FUN_IE. |

`wasm/tests/jumperly.rs` (`serial1_and_serial2_on_matrix_pins`, `c3_serial1_on_matrix_pins`) runs
the `serial12` fixture (Serial1 RX 16 / TX 17, Serial2 RX 4 / TX 5) and `c3-serial1` (Serial1 RX 3 /
TX 4): the bytes come out of console ports 1 and 2, the pads are found, and lines fed to the ports
come back on UART0.

## A serial port on USB OTG (ESP32-S3)

Jumperly patch J66. The S3 has two USB devices and one internal PHY between them and the board's
socket: USB-Serial/JTAG has it at reset, and a program gives it to the USB OTG core when its serial
port is there (TinyUSB in MicroPython's images for the boards without a USB-UART bridge, in the
Arduino core with `USBMode=default`, in ESP-IDF's `esp_tinyusb`). Console port 3 is the socket, so it
belongs to the device that has the PHY. For the OTG core there is a computer at the other end of the
cable in Jumperly mode (`esp_soc::usb_host::cdc::CdcHost`), looked at after every slice. It reads the
descriptors, sets the address and the configuration with the waits of Linux (100 ms of debounce
after the pull-up, 10 ms after the reset), then opens the first CDC ACM port of the device as a
terminal does: 115200 8N1, DTR and RTS risen in one request.

- `esp32sim_uart_take(e, 3)` has what the device sent. A device whose port nobody has opened keeps
  its output, so nothing is lost before that.
- `esp32sim_uart_in(e, 3, ..)` takes everything. The bytes wait for the port to open and go out by
  one packet at a time; one the device has no room for is offered again a frame later, and what it
  sends goes on being read. A reset of the chip, or a program that gives the PHY back, throws away
  what was typed and not taken.
- The cable is plugged in once a program gives the PHY to the OTG core: other programs pay nothing
  for it.
- Not there: a port closed by the host, another baud and the modem lines moved by hand (esptool's
  1200-baud touch), and devices of the other classes. A keyboard or a disk is configured and left
  alone, so `tud_mounted()` is true and nobody reads its reports.

`wasm/tests/jumperly.rs` (`s3_serial_on_the_otg_core`) runs the `s3-otg-cdc` fixture: an Arduino
sketch with `USBMode=default` and `CDCOnBoot=cdc`, whose TinyUSB drives the core through its FIFOs
(Jumperly patch J67).

## Pin changes inside a round

Jumperly patch J58, on the S3, the C3, the C6 and the classic ESP32 (the ESP8266 has its own, J35 and
J42). A change of a watched pin (`esp32sim_pin_watch`) that an instruction makes ends the slice right
after that instruction, so the host answers with the circuit before the program's next one. A
program that moves pins itself reads what it caused: a jumper from an output to an input, a part
that puts a bit on MISO at each edge of a clock made with `digitalWrite()` or a register
(`SoftSPI`, `shiftIn()`), a keyboard matrix. Before, the slice ended with the scheduling round, up
to 256 instructions later, and such a read saw the circuit of before the change.

- The event carries the cycle right after the instruction that made the change, not the start of the
  round, so two edges are apart by exactly the cycles of the instructions between them. A change
  between two rounds (a peripheral's output, the chip select around a transfer) keeps its own cycle.
- On a chip with two cores the round ends for both at that instruction. The core that ran before in
  the round has then run past it; it is ahead of device time by less than a round and runs that much
  less in the next ones, so neither core gains or loses time. When both cores change watched pins in
  one round, the slice ends at the later core's change if that came first in time, and the edge of
  the core that ran first carries the same cycle: it is early by less than a round.
- Not seen: the S3's dedicated GPIO outputs (`ee.wr_mask_gpio_out` and the like), whose user register is
  not tied to pins.

A batch of rounds with both cores busy (EX177, `ESP32SIM_BB`) now also ends with the round in which a
device asks for the host, an I2C or SPI transfer that waits for its answer included; it used to run
on for up to 32768 instructions of one core, 136 us at 240 MHz.

Checked by `tests/pin_answer.rs`, which every chip's own `tests/pin_answer.rs` includes (each way the
machine runs its cores, both quanta, each core, a sleeping and a busy one next to it), by
`esp32s3/tests/virtual_stops.rs` (`a_request_to_the_host_ends_a_batch_with_its_round`) and, in the
monorepo, by `packages/sim-runtime/src/soft-spi.test.ts` (Arduino sketches on five chips).

## SPI pads and chip selects

Jumperly patch J56. The host plays the devices of a GP-SPI from whole transfers (`host_spi_bus`), so
it needs the pads of the bus and the chip select, and no clock or data edges.

| Export | Contract |
| --- | --- |
| `esp32sim_spi_pins(e, host)` | The pads of the controller `host_spi_bus` calls `host` (2 and 3 on the S3 and the classic ESP32, 2 on the C3 and the C6, 1 on the ESP8266) as `clk \| mosi << 8 \| miso << 16`, 255 for none and for a controller the chip does not have. A pad counts through the GPIO matrix (the lowest when an output fans out) and on the controller's own IO_MUX function with the matrix bypassed, which ESP-IDF picks when a program asks for exactly those pins. |

A chip select the controller drives itself (`spics_io_num` of ESP-IDF's `spi_master`, `with_cs` of
esp-hal, `SPI.setHwCs(true)` of Arduino) is a pin like any other: `esp32sim_pin_state` gives its pad
the level and the matrix signal of the chip select, on the IO_MUX function as well, with OUT the
level and ENABLE set. The signals: S3 110..115 (SPI2) and 71, 72, 127 (SPI3), C3 68..73, C6 68 and
101..105, classic ESP32 11, 61, 62 (HSPI) and 68, 69, 70 (VSPI). With the SPI bridge on, the pad goes
active when the transfer starts to wait for the host and idle when `esp32sim_bus_service` ended it,
and either edge ends the slice, so the part is selected before it is clocked. The polarity
(MASTER_CS_POL) and a disabled chip select are the registers'; a transfer that ends with
CS_KEEP_ACTIVE (`SPI_TRANS_CS_KEEP_ACTIVE`) leaves the pad active for the next one.

`wasm/src/jumperly.rs` (`bus_host_tests`) checks the pads, the frame around a transfer, the phases
and a receive by DMA on the S3, C3, C6 and the classic ESP32.

## Software I2C

Jumperly patch J57 (J29 on the ESP8266, which has no I2C controller). A program can be an I2C master
on any two pads by moving them itself: MicroPython's `SoftI2C`, the software buses of display
libraries, a sketch's own bit-banging. Its edges are 1 to 5 us apart and a target answers within half
a bit, while a slice of the host is up to 1000 us, so the emulator plays the targets itself.

| Export | Contract |
| --- | --- |
| `esp32sim_soft_i2c(e, sda, scl, on)` | Register (`on` nonzero) or drop a pair of pins whose nets carry I2C targets. The host may register every combination of the chip's pins on the two nets, and pairs may share a line; the clock the program pulls low after its START says whose transaction it is. 1 for a pin without an output driver, `sda == scl`, and a pin that is the other line of another pair. |

With the I2C bridge on (`esp32sim_bus_host(e, 1, ...)`), START, bytes and STOP on a pair call
`host_i2c(bus, op, arg)` during the run, as a controller's transaction does, with `bus` =
`sda | scl << 8 | 1 << 16` (without bit 16 on the ESP8266). The program's pads read the target's ACK
and data bits at once. A pad counts as low when the program drives it low, by the direction of the
pad (`pinMode`) or by the latch of an open-drain pad; otherwise it is as the circuit last left it, so
a bus without pull-ups, or a line somebody holds down, behaves as it does on a board.

Outside a transaction the two pads are plain pins, which may also carry an SPI clock, a button or
another board's line. Inside one the nets show them released, as with a controller:

- op 4 marks a START before the nets hear of it. The host answers 1 when nobody but I2C targets
  hears the two lines: nothing of the transaction is on the nets, up to STOP.
- Otherwise (another board, another pin of this chip, a part that is no I2C target) the nets see the
  START and the address, and the rest only if no target of this circuit acknowledges it.

The slice ends where the pads go off the nets and where they come back, so the circuit is up to date
before a transaction and the program right after it: the outputs of a port expander follow its STOP.
Not modelled: clock stretching by a target, a second master in the middle of a transaction.

`esp-soc/src/soft_i2c.rs` (the decoder and `SoftPads`), `wasm/src/chip.rs`
(`software_i2c_on_the_pads_reaches_the_host`, by the registers of the S3, C3, C6 and the classic
ESP32) and `esp8266/src/jumperly.rs` check it; in the monorepo MicroPython's `SoftI2C` does, on the
five chips (`apps/web/src/sim/microPython.test.ts`).

## Chip temperature sensor

Jumperly patch J30. The host sets the die temperature the internal temperature sensor reports.
Jumperly mode turns the sensor model on at 25.00 °C (so does `esp32sim_chip_temp_set` without it);
until then the registers stay upstream's, so the CLI and its goldens are unchanged (the S3's
TSENS_OUT is a fixed 0x80, 35 °C; the C3's and the classic's read 0, the C6's is RAM). Arduino-ESP32
3.3.12's `temperatureRead()` reads it back:

- ESP32-S3 and ESP32-C3: ESP-IDF v5.5.5's `temperature_sensor` driver (the core installs it for
  10..50 °C, which picks the -10..80 °C range) reads TSENS_OUT (S3: SENS_SAR_TSENS_CTRL, 0x60008850;
  C3: APB_SARADC_APB_TSENS_CTRL, 0x60040058) and converts it in whole degrees, truncated:
  `0.4386 * code - 27.88 * offset - 20.52`, `offset` being that of the measuring range it selected
  through the analog register I2C_SARADC_TSENS_DAC (block 0x69, register 6). The model answers the
  code whose conversion, in the range the guest selected last, is nearest the set temperature, so
  the sketch reads the nearest whole degree (36.6 reads 37, -10.5 reads -10); the eFuse calibration
  the driver subtracts is 0 in the emulator's eFuse. A temperature beyond the selected range stops
  the code at 0 or 255 and the driver moves to the next range by itself, a range or two per reading:
  a jump from -40 to 125 reads 91, then 119, then 125.
- ESP32-C6 (Jumperly patch J37): the same driver, factors and five ranges as the C3, TSENS_OUT of
  APB_SARADC_APB_TSENS_CTRL_REG (0x6000E058); the range comes from the same analog register through the
  C6's I2C_ANA_MST.
- Classic ESP32: the core's `temperatureRead()` is `(temprature_sens_read() - 32) / 1.8`, TSENS_OUT
  of SENS_SAR_SLAVE_ADDR3 (0x3ff48844) taken as degrees Fahrenheit, so the sketch reads the set
  temperature rounded to whole degrees Fahrenheit (60 reads 60.00, -10.5 reads -10.56) within the
  8-bit field, 0..255 °F: -17.78..123.89 °C. TSENS_RDY_OUT reads set; `temprature_sens_read`
  (`librtc.a` of ESP-IDF's PHY libraries) waits a fixed 102 us and polls nothing.

| Export | Contract |
| --- | --- |
| `esp32sim_chip_temp_set(e, centi_celsius)` | The die temperature in hundredths of a degree Celsius, -4000..=12500 (-40.00..125.00 °C). 0 ok; 1 outside that range or for a chip without the sensor (the ESP8266). The next sensor read takes it; it may be set before boot and survives a chip reset; Jumperly mode is not needed (the call turns the model on). |

`wasm/tests/jumperly.rs` (`s3_temperature_read_follows_the_host_temperature`,
`c3_temperature_read_follows_the_host_temperature`,
`esp32_temperature_read_follows_the_host_temperature_in_whole_fahrenheit`) runs the `chip-temp`,
`c3-chip-temp` and `esp32-chip-temp` fixtures (`temp=%.2f` every 200 ms): 25.00 without a call,
then 60.00, -10.00, -40.00, 125.00 (after 91.00 and 119.00) and 37.00 for 36.60, which a host
reset keeps; on the classic 25.00, 60.00, -10.56, -17.78, 123.89 and 36.67.

## Supply current, sleep and held pads

Jumperly patch J69, on the S3, the C3, the C6 and the classic ESP32, and J75 on the ESP8266. A host that
models what the board is supplied from needs what the current of the chip depends on most: the radio, deep
sleep, the work of the cores and their clock.

| Export | Contract |
| --- | --- |
| `esp32sim_power(e, which)` | Since the machine was made, `which` 0 and 1 on the clock of `esp32sim_cycles`: 0 the time the radio had its power, 1 the time in deep sleep. 2 and 3: the work of cores 0 and 1, in cycles of the CPU's clock. 4: that clock now, MHz. A chip reset keeps the counts. 0 for another `which` and a chip without the Jumperly ABI. Take the difference between two calls. |

- The radio's time goes by the power switches of its analog part, RTC_CNTL_RFRX_PBUS_PU and
  RTC_CNTL_TXRF_I2C_PU of RTC_CNTL_ANA_CONF_REG (0x6000_8034, the classic's 0x3ff4_8030), on the C6
  PMU_XPD_RFRX_PBUS and PMU_XPD_TXRF_I2C of PMU_RF_PWC_REG (0x600b_0154). ESP-IDF's PHY library sets them
  in `phy_wakeup_init` and clears them in `phy_close_rf`: for a scan, a join and the beacons a station
  listens to. A connected station with nothing to say (modem sleep, the Arduino core's default) has them
  on 5 to 5.5 % of the time for the first seconds and then not at all: the driver wakes for later beacons
  by a timer of the MAC that is not modelled. A host that wants the current of the beacons adds it itself
  for a joined station. The clocks of the PHY tell less: the start of every sketch leaves them on on
  the S3 and the C3. Transmitting is not told from receiving.
- On the ESP8266 the switches are bits 27 and 29 of RTC 0x6000_0710, which no document names
  ([esp8266.md](esp8266.md#model-choices)). The NONOS SDK turns them on at the start, until the sketch first
  waits in `delay()`, and from `WiFi.mode(WIFI_STA)`, `WiFi.begin()`, a scan or an access point to
  `WiFi.forceSleepBegin()`; no station connects there, so the radio of one that looks for its network
  stays on.
- The virtual Bluetooth controller stands in above the PHY, so a sketch that advertises or scans with it
  gets no radio time.
- A core works while it runs instructions, each at the price of `esp32sim_set_approximate_jit_timing`, and
  not in `waiti` / `wfi`, where FreeRTOS leaves it while its tasks wait, nor held in reset. What the
  memory adds with the S3's cache model does not count. `esp32sim_insns` does not tell this: on the
  RISC-V chips it counts the skipped idle time too. The share of a core's time is its work over the time by the
  clock of `which` 4. The clock is read from the registers. The ESP8266 runs at it (80 MHz, 160 with CPU2X).
  The classic ESP32 does too, but at 40 MHz where the guest sets less; the S3, the C3 and the C6 run their programs at the full 240 or 160 MHz whatever the
  guest sets. So the share a core would have on the chip can come out above 1: take it for 1. On the C3 and
  the C6 the rest of the quantum in which a core reaches `wfi` counts too, about 0.1 % of an idle core's time.
- A pad with its hold latch set (`gpio_hold_en`; on the S3 and the C3 RTC_CNTL_PAD_HOLD_REG and
  RTC_CNTL_DIG_PAD_HOLD_REG, on the C6 LP_AON_GPIO_HOLD0_REG, on the classic RTC_IO) shows
  the state it had when it was set, to `esp32sim_pin_state` and in the events of `esp32sim_pin_watch`, until
  `gpio_hold_dis`: through writes to its registers, a software reset and deep sleep. A digital pad of
  the S3, the C3 and the classic holds in deep sleep with `gpio_deep_sleep_hold_en` only. A pad held on a PWM
  output (LEDC, MCPWM) becomes a plain pad at one level, the one the wave has for longer, and hears no more of
  it. The switches that hold every pad at once (`gpio_force_hold_all`, `rtc_gpio_force_hold_en_all`) are not
  modelled.
- Every other pad lets go of its net when the chip falls asleep, and the PWM outputs end; on the ESP8266,
  which holds none, all but GPIO16. The classic's RTC
  pads keep the pulls in RTC_IO while the RTC peripherals have power, for an EXT0 wake by a button, and its DAC
  goes on then; it is off in a sleep without them (ESP-IDF's for a timer wake) and after it.
- Deep sleep wakes by its RTC timer (on the classic by EXT0 too). In Jumperly mode a sleep with another wake
  source enabled logs `[emu] deep sleep: only the RTC timer wakes the chip, other wake sources never fire`,
  and a light sleep, which no chip has here, `[emu] light sleep: not modelled, the sketch stops in
  esp_light_sleep_start()`: each once per emulator. The classic's line, with or without Jumperly mode and once
  a sleep, is `[emu] deep sleep: only an EXT0 pin or RTC timer wake is modelled, other wake sources never fire`.
- `esp32sim_reset` is the board's EN, a power-on reset: the RTC domain starts again too, with the cause
  POWERON (`rst:0x1`), its timer from 0 and no pad held. RTC memory keeps its bytes; ESP-IDF
  initialises RTC_DATA_ATTR variables on such a reset. A guest's `esp_restart` keeps the domain.

`tests/power_use.rs`, which the four chips' own `tests/power_use.rs` include, checks the counters, the
holds and the notes on the registers; `wasm/tests/jumperly.rs`
(`a_sleeping_chip_counts_its_sleep_and_lets_go_of_its_pads`,
`a_loop_without_a_pause_keeps_one_core_at_work`,
`the_radio_of_a_station_that_has_joined_is_off_but_for_the_beacons`,
`the_virtual_bluetooth_takes_no_radio_time`, `c6_sleep_note`) with Arduino sketches: `s3-sleeper`,
`c3-sleeper`, `c6-sleeper` and `esp32-sleeper` sleep for 2 s with one pad held. The ESP8266 has its own two:
`esp8266/tests/power_use.rs` and `an_esp8266_counts_its_radio_and_its_sleep_and_lets_go_of_its_pads` with the
sketch `esp8266-sleeper`.

## ADC pads

Jumperly patch J50. `esp32sim_adc_set` sets a pad's voltage (S3 GPIO1..20, C3 GPIO0..5, C6
GPIO0..6, classic ADC1 GPIO32..39 and ADC2 GPIO0, 2, 4, 12..15, 25..27), and a conversion gives
the code a typical production chip gives for it, with or without Jumperly mode: the code that
ESP-IDF v5.5.5's own calibration (what Arduino-ESP32 3.3.x uses for `analogReadMilliVolts()`)
turns back into that voltage, with the eFuse values the emulated chip carries, those of a
production chip with zero differences:

- Classic ESP32: line fitting from the burned 1100 mV Vref (EFUSE_RD_ADC_VREF 0x10, no two-point
  values) and, at 12 dB from code 2880 on, the lookup table (`esp_adc/esp32/adc_cali_line_fitting.c`);
  ADC1 and ADC2 with their own constants. A width of 9..11 bits keeps the 12-bit code's top bits.
- ESP32-S3: curve fitting, calibration version 1 (BLK_VERSION_MAJOR 1); ADC1 and ADC2 with their
  own reference codes and error terms.
- ESP32-C3: curve fitting, version 1; ADC2 reads with ADC1's calibration, as ESP-IDF converts it.
- ESP32-C6: curve fitting, version 2 (block version 0.3).

So `analogReadMilliVolts()` reports the pad voltage (within 2 mV; the classic's exactly at
12 bits), and `analogRead()` reads what such a chip reads: at 12 dB 1.65 V reads 1872 on the
classic's ADC1, 1779 on the S3's ADC1, 2421 on the C3 and 1678 on the C6. A voltage above the top
of the calibrated curve reads 4095: from 3135 mV on the classic's ADC1 (ADC2 3123 mV), 3247 / 3189
mV on the S3's ADC1 / ADC2, 2728 mV on the C3 and 4016 mV on the C6, whose 12 dB curve goes past
the 3.3 V supply (3.3 V reads 3362). On the S3 at 12 dB ESP-IDF's conversion overflows its 64-bit
arithmetic from code 3992 (ADC1) / 3803 (ADC2) up and reports about 5 V there; the emulator gives
the codes of the curve without the overflow, so the sketch's `analogReadMilliVolts()` reads about
5 V from about 3.23 / 3.12 V up, as ESP-IDF v5.5.5 computes it on a board. Chip-to-chip spread,
noise and nonlinearity beyond Espressif's fitted curves are not modelled.

Until J50 Jumperly mode turned a straight line on (J5 on the S3 and C3, J28 on the classic, J37 on
the C6: 0..3.1 V read 0..4095 at 11 dB); it is gone. Sources, method and a table of codes:
`docs/jumperly/adc-real-2026-12-21/README.md`. Tests: `esp-periph` `sar_adc::calibration_tests`
(every code of every calibration against ESP-IDF v5.5.5's own source, built), `sar_adc::one_shot_tests`,
`rtc_cntl::sens_adc_tests`, the eFuse tests of each chip, `esp32` `adc::tests`, and
`wasm/tests/jumperly.rs` `analog_read_follows_the_pad_voltage`,
`esp32_analog_read_follows_the_pad_voltage`, `c6_adc_reads_like_a_typical_chip`.

## Strapping pins and download mode

Jumperly patches J28 (the classic ESP32) and J76 (the S3, C3 and C6). The levels of a few pads at a
reset tell the mask ROM how to start, and in Jumperly mode the chip takes them from the host's
circuit. BOOT of a board is GPIO0 on the classic and the S3 and GPIO9 on the C3 and the C6. Held low
it gives download mode: the ROM prints `waiting for download` on UART0, on the S3, C3 and C6 on
USB-Serial/JTAG (port 3) too, and waits. The protocol of the ROM's serial loader (esptool's SYNC
and the commands after it) is not exercised.

The latches take the levels

- at the power-on reset: until the first instruction runs (after `esp32sim_boot`, before the first
  `esp32sim_run`) each `esp32sim_gpio_set_input` latches the strap again, so the host hands the chip
  its circuit before the first slice;
- at `esp32sim_reset`, the EN pin of the board. The host lets go of the chip's pads first (their
  nets float unless the circuit drives them) and hands the chip the circuit's levels, so the strap
  never sees the chip's own last outputs (an LED on GPIO2 that was lit).

They hold them at every other reset: `ESP.restart()`, a panic, a watchdog of the digital core or a
wake from deep sleep with BOOT held starts the program, as on silicon (a Chip Reset alone samples the
pins of the S3, C3 and C6, a system reset those of the classic: the Technical Reference Manuals).

A pad the host drives (level 0 or 1) gives its level. A free one, never set or floating (level 2),
gives the level it has alone, by its reset pull or as a real board reads it:

| Chip | GPIO_STRAP bits, from bit 0 | An empty circuit | BOOT low |
| --- | --- | --- | --- |
| ESP32 | GPIO5, 15, 4, 2, 0, 12 | `boot:0x13 (SPI_FAST_FLASH_BOOT)` | `boot:0x3 (DOWNLOAD_BOOT(UART0/UART1/SDIO_REI_REO_V2))` |
| ESP32-S3 | GPIO2, 1, 46, 0, 45, 3 | `boot:0x8 (SPI_FAST_FLASH_BOOT)` | `boot:0x0 (DOWNLOAD(USB/UART0))` |
| ESP32-C3 | GPIO2, 3, 8, 9 | `boot:0xd (SPI_FAST_FLASH_BOOT)` | `boot:0x5 (DOWNLOAD(USB/UART0/1))` |
| ESP32-C6 | -, - (reads 1), GPIO8, 9, 15, 4, 5 | `boot:0x6e (SPI_FAST_FLASH_BOOT)` | `boot:0x66 (DOWNLOAD(USB/UART0/SDIO_REI_FEO))` |

Download mode on the C3 and the C6 wants GPIO8 high. Both low is an invalid combination in the
manuals ("can trigger unexpected behavior"); the ROM then does what its code says, and not the program.

The pads with a pull at reset have it from the reset until the program sets them: GPIO0 up, GPIO45
and GPIO46 down on the S3, GPIO9 up on the C3 and the C6. `esp32sim_pin_state` shows it before the
first run and after a reset, so a host that solves its circuit can count it in: without it an LED
from GPIO9 to ground would hold the pad at 0 V. The classic's pulls are in its strap alone.

Not modelled: `RTC_CNTL_FORCE_DOWNLOAD_BOOT` of the S3 and C3 and `LP_AON_FORCE_DOWNLOAD_BOOT` of
the C6, by which a program restarts into download mode without BOOT. Outside Jumperly mode the strap
is the board's wiring as upstream has it (`--strap`).

Tests: `esp32{s3,c3,c6}/tests/strap_pins.rs` (one file for the three, `tests/strap_pins.rs`), the
strap tests in `esp32/src/bus.rs`, and `wasm/tests/jumperly.rs`
`boot_held_at_a_reset_puts_every_chip_into_download_mode`,
`boot_held_while_the_program_restarts_the_chip_changes_nothing` and `esp32_*strap*` on the real
mask ROMs.

## Classic ESP32 in the browser

Jumperly patch J28. `esp32sim_new("esp32", …)` builds the classic ESP32 (ESP32-D0WDQ6, two Xtensa
LX6 cores at 240 MHz) of a NodeMCU-32S: always 4 MB of flash, the module's (a larger `flash_mb` is
logged and ignored), no PSRAM. It boots through the mask ROM (`esp32_rev300_rom.elf`, the ECO3
ROM upstream fetches) from a whole-flash image whose second-stage bootloader sits at **0x1000**,
not 0x0 as on the S3 and the C3; the partition table stays at 0x8000 and the app at 0x10000.
`esp32sim_boot(e, 1)` (the app without the ROM) is upstream's error for this chip.

The Jumperly ABI behind the `JumperlyChip` trait (`wasm/src/chip.rs`, `wasm/src/chips/esp32.rs`)
works as on the S3: pins GPIO0..39 (34..39 input only: no drive, no pulls in the state word),
console ports 0..2 (no USB-Serial/JTAG: port 3 takes nothing and has nothing), RMT frames
(RMT_SIG_OUT0 = 87), PWM outputs from LEDC (signals 71..86; Arduino's channels 0..7 are the
high-speed group 71..78; ESP32Servo and `tone()` use LEDC on this chip), the ADC (the codes of a
typical chip, [ADC pads](#adc-pads)) on ADC1 (GPIO32..39) and ADC2 (GPIO0, 2, 4, 12..15,
25..27; the Arduino core itself returns 0 for ADC2 while Wi-Fi runs), the I2C bridge on both
controllers, the SPI bridge on HSPI (host 2) and VSPI (host 3, Arduino's default `SPI`), the I2S host on ports 0 and 1, BLE, Wi-Fi, the LAN and
`esp32sim_reset`. The strapping pins follow the circuit, IO0 held low at a reset gives download
mode ([Strapping pins and download mode](#strapping-pins-and-download-mode); there the SDIO slave
DMA block reads its links parked, the rest of the SDIO slave is not modelled). As a power-on reset
the host's reset starts the RTC domain again, the DACs' power (below) with it; a guest's software
reset (`esp_restart`) keeps the domain.

| Export | Contract |
| --- | --- |
| `esp32sim_gpio_set_input(e, pin, level)` | The level the circuit puts on `pin`: 0 low, 1 high, 2 floating (nothing drives the net). A floating pad reads low (on the classic its own IO_MUX pull) as level 0 did before, but it is no driven pad: the strap at a reset takes the level the pad has alone. It stays floating across a chip reset. 1 for another level, a pin past the chip's or a chip without the ABI. |
| `esp32sim_dac_take(e)` | The DAC output changes since the last call: their count; per change `u32` GPIO (25 = DAC1, 26 = DAC2) and `u32` millivolts LE, `(code * 3300 + 127) / 255` (code 128 → 1656, 255 → 3300); `u32::MAX` once when an output turns off (`dacDisable`, or `esp32sim_reset`: the host's reset is a power-on reset and powers both DACs down; a guest's `esp_restart` keeps them). A change written to PAD_DAC1/2 or SAR_DAC_CTRL2 ends the slice in Jumperly mode. 0 and an empty buffer for a chip without a DAC (S3, C3, C6). |
| `esp32sim_touch_set(e, gpio, touched)` | A finger on touch pad `gpio` (`touched` nonzero) or not: T0..T9 = GPIO 4, 0, 2, 15, 13, 12, 14, 27, 33, 32; `touchRead` counts drop while it is touched. 0 ok; 1 for another pin or another chip (S3, C3, C6). Survives a chip reset (RTC domain); Jumperly mode is not needed. |

Limits: the ROM is the ECO3 one (banner `ets Jul 29 2019 12:21:46`); a board with an older silicon
revision (v1.x prints `ets Jun  8 2016 00:22:57`) runs the same sketches, but its ROM banner and
`esp_chip_info` revision differ from the emulator's. Octal flash is refused (`esp32sim_flash_octal` → 1); MCPWM has no PWM tap on the classic.
Deep sleep wakes by the RTC timer and by EXT0; what the pads show meanwhile and what the host log says
of the rest is in [Supply current, sleep and held pads](#supply-current-sleep-and-held-pads).

`wasm/tests/jumperly.rs` (`esp32_*`) runs the `esp32-*` fixtures (`esp32:esp32:nodemcu-32s`, see
`emulator/fixtures/README.md` of the Jumperly monorepo): blink on GPIO2, Serial2 on RX 16 / TX 17
at 9600, `analogRead` on GPIO34 and GPIO4, LEDC and `tone()`, ESP32Servo at 50 Hz, a NeoPixel
frame on GPIO4, the I2C scan and the VSPI transfer through the host bridges, the INMP441 sketch
on a −26 dBFS host sine, the Wi-Fi scan and join, the BLE server through the virtual peer, the
DAC, touch, the host reset and download mode with IO0 held, floating strapping pins at a host
reset, IO0 low before the first run, the DAC off after a host reset and the wake from deep sleep.

### Virtual BLE controller and its peer

The CLI's `--ble` (the VHCI controller and its virtual central, [cli.md](cli.md)) on the S3, C3,
C6 and classic ESP32. Load the images, then call `esp32sim_ble_virtual(emu, elf_ptr, elf_len)`
with the application ELF before boot: its symbols locate the guest's controller functions. It
returns 0, or 1 after boot, for a bad ELF, a chip without the controller or an ELF it cannot use;
the reason goes to `host_log`. `esp32sim_ble_virtual_command(emu, ptr, len)` gives the peer one of
the CLI script's `ble` commands (`connect`, `discover`, `read HANDLE`, `write HANDLE HEX`,
`subscribe CCC_HANDLE`) at the current emulated time; 0, or 1 with the reason on `host_log`.
The controller's `[ble]` lines (`t=<s>s ...`: advertising, discovery, reads, writes,
notifications) are kept rather than printed: after each run slice call
`esp32sim_ble_virtual_take(emu)` until it returns zero. Each nonzero return is the UTF-8 byte
length at `esp32sim_ble_ptr(emu)`, valid until the next take or emulator deletion. At most 1024
lines wait; lines lost to the bound come first as `dropped=N`. A line's time is when the
controller hands it over, so it can differ by microseconds from the CLI's, which slices
differently; the lines and their order are the same ([EX264](evidence/ble-wasm-api/README.md)).

`esp32sim_ble_nearby(emu, ptr, len)` sets the devices around the station, the CLI's
`--ble-nearby`, replacing the ones there were: UTF-8 text with one of the option's specs per line
(`name=`, `adv=` / `rsp=` hex, `addr=`, `type=`, `rssi=`; blank lines are skipped, no lines means
none), at most 32. After `esp32sim_ble_virtual`, before or after boot: the guest's scans report
them from then on, a running scan at once, as the option's devices ([EX246](evidence/ble-nearby/README.md)).
0, or 1 without the virtual controller or for text the option would refuse (an unknown key, two
devices on one address, more than 32), with the reason on `host_log` and the devices unchanged
([EX266](evidence/ble-nearby-wasm/README.md)).

## ESP8266 in the browser

Jumperly patch J29. `esp32sim_new("esp8266", ...)` (also `esp12f`, `esp-12f`) builds the ESP8266
of an ESP-12F module: one LX106 core at 80 MHz (160 with CPU2X), always 4 MB of flash (a larger
`flash_mb` is logged and ignored), the default MAC 5c:cf:7f:00:11:22 (Espressif's OUI). The whole
image loads at 0x0 (`esp32sim_load` kind 5: eboot at 0, the app at 0x1000) and `esp32sim_boot(e, 0)`
boots it through the ROM, which is modelled in Rust: there is no ROM ELF to load and no "no mask
ROM loaded" warning. The ROM model is not strict in Jumperly mode: a ROM entry it lacks returns 0,
and the host log gets `[emu] rom: unimplemented <name> (<address>) from <call site>: returns 0`
once per entry. Every other `[emu] rom: ...` line of the model (the PHY note, a jump to the reset
vector, ...) reaches the host log too, after the slice that wrote it (at most the newest 64 per
slice). A stop the ROM makes (the image at flash 0 fails its checksum or does not load, its entry
returns, a pc in the ROM that is no entry, an exception without a handler) logs its reason once
(`[emu] rom: flash boot failed: image checksum 0x.., stored 0x..; stopping`, ...) and makes
`esp32sim_run` return **8** from that slice on: the chip stands still until `esp32sim_reset` or
`esp32sim_reset_cause` boots it again. A fault inside a modelled ROM function is the chip's own
(`strlen(NULL)`: the sketch's `Exception (28)` postmortem and a restart; a division by zero:
`Exception (6)`), so it is no stop. Cycles (`esp32sim_cycles`, every event stamp) are 80 MHz APB cycles also with
CPU2X, so `esp32sim_cpu_hz` stays 80 MHz.

Jumperly patch J41. `esp32sim_new("esp01s", ...)` (also `esp-01s`) builds the same ESP8266 on an
Ai-Thinker ESP-01S: the board `esp01s` of crate `esp8266` (the LED on GPIO2) and always 1 MB of
flash (`esp8266::board::esp01s::FLASH_BYTES`; another `flash_mb` is logged as `[emu] esp8266: the
ESP-01S has 1 MB of flash, not <n> MB` and ignored, also when the host sized it from a larger
image). The flash model answers the JEDEC ID of the module's EON EN25Q80B, 1C 30 14
(`esp8266::board::esp01s::FLASH_VENDOR` and capacity byte 0x14; `ESP.getFlashChipId()` = 0x14301c,
`ESP.getFlashChipVendorId()` = 0x1c), so a sketch built for 1 MB (`eesz=1M64`) reads `ESP.getFlashChipRealSize()` =
1048576 and `ESP.checkFlashConfig()` true, and the ROM's `SPIRead` past 0x100000 fails. An image
larger than 1 MB does not load (`esp32sim_load` kind 5 returns 1). Everything else is the
ESP-12F's ABI below; the strings `esp8266`, `esp12f` and `esp-12f` keep their 4 MB.

The Jumperly ABI (`wasm/src/chips/esp8266.rs`, `esp8266/src/jumperly.rs`):

- Pins 0..16 (GPIO16 through its RTC registers) and **pin 17 = the TOUT pad** for `esp32sim_adc_set`
  only: 0..1000 mV reads 0..1023 in `analogRead(A0)`, saturating above (the model writes the SAR
  result registers 0x60000D80..0x60000D9C that libphy's `read_sar_dout` reads, so `system_adc_read`
  computes it). `ESP.getVcc()` (`ADC_MODE(ADC_VCC)`) reads the same SAR result registers, so it
  follows this TOUT level, not the circuit's supply net: the host cannot set the VCC the chip
  measures. The state word has the S3 layout; INPUT_ENABLE is always set (the pads have no input
  enable), PULL_UP comes from IO_MUX bit 7, PULL_DOWN only on GPIO16 (GP16F bit 3), OPEN_DRAIN from
  GPIO_PINn bit 2. The signal field is 0x100 for a pad on its GPIO function, else the pad's function:
  1 U0TXD (GPIO1, GPIO2 function 4, GPIO15 after `Serial.swap()`), 2 U0RXD (GPIO3, GPIO13 after the
  swap), 3 U1TXD (GPIO2), 4..7 HSPI MISO / MOSI / CLK / CS (GPIO12..15), 8 U0RTS, 9 U0CTS, 0x80 | f
  for any other function f. `esp32sim_gpio_in_pin` is always 255 (no matrix).
- **The cycle of a pin event.** A change of a watched pin (not of a soft I2C pair, not of a pin in
  PWM mode) ends the slice, and inside a scheduling round it cuts the round right after the
  instruction that made it (J35), so the host answers with the circuit before the guest reads the
  net again. Jumperly patch J42: such an event carries the cycle right after that instruction (the
  cut round's end), not the round's start, so two edges are apart by exactly the cycles of the
  instructions between them. The host's WS2812 decoder stands on that: Adafruit NeoPixel bit-bangs
  the waveform by CCOUNT (1.15.5 `esp8266.c`: 31 or 63 cycles high, a 99-cycle bit at 80 MHz).
  A round that is not cut (only a soft I2C pair changed) keeps its start as the stamp; the PWM
  events keep the detector's own.
- **The microsecond counter.** Jumperly patch J43: WDEV 0x3FF20C00 (`system_get_time`, so
  `micros()` and `millis()`) and the 64-bit TSF count from the last reboot of any kind (a jump to
  the reset vector, a watchdog, the RST pad, power-on), and the MAC's timer 1 (the SDK's soft
  watchdog) takes its target on that counter: the NONOS SDK API guide has the system time return to
  zero at `system_restart` and start from zero after the RST pad and power-on. The machine's cycle
  count (`esp32sim_cycles`) and the RTC counter (0x6000071C) keep going.
- Console ports 0 (UART0) and 1 (UART1, transmit only: `esp32sim_uart_in` on port 1 takes nothing);
  `esp32sim_uart_pins` follows the IO_MUX functions (0: 1 / 3, or 15 / 13 swapped; 1: 2 / none);
  `esp32sim_uart_baud` is the APB clock over CLKDIV. Jumperly patch J59: that clock is 80 MHz once
  the program has started the PLL (registers 1 and 2 of the internal I2C bus's block 103, through the
  ROM's `rom_i2c_writeReg` or by the bus's own register 0x60000D10) and twice the 26 MHz crystal
  before, so the ROM's divider 694 is 74880 baud for its banner and 115200 for a program that starts
  the PLL and leaves the divider (`esp8266-hal`). UART0 is as the ROM's `Uart_Init` leaves it: the
  divider, 8 data bits, a receive threshold of 1 with its interrupt enabled, GPIO2 on U0TXD.
  Jumperly patch J60: UART1, which the ROM does not touch, has the registers' reset values, divider
  694 too, so its baud is never "not configured".
- **PWM from the software waveform.** The chip has no PWM block: `analogWrite`, `tone` and `Servo`
  toggle pins from the FRC1 NMI. An output whose edges follow the timer (within 20 us of FRC1 running
  out) and repeat for 4 periods within 1 % in length and duty, between 40 Hz and 100 kHz, becomes a
  PWM output: `esp32sim_pwm_take` reports it with the GPIO number as the signal, and the pin's edges
  stop going to the pin events. A new duty or frequency is reported after 2 periods at it; no edge
  for 2 periods, or an edge the sketch writes itself, turns it off (`enabled` 0, the level in the
  idle-high flag) and the pin's edges come back. Edges the sketch writes (`digitalWrite`, `shiftOut`,
  OneWire, NeoPixel bit-banging) are never PWM. A steady timer-driven square in the band that a
  circuit counts as edges (a 1 kHz clock for a counter) arrives as PWM. Jumperly patch J61: the same
  for the PWM generator of the NONOS SDK (`pwm.c`; MicroPython's `machine.PWM`), which runs on FRC1's
  interrupt 9 and sets its pins with the ROM's `gpio_output_set`: an edge written by that call from
  FRC1's handler counts. A program's own handler of that interrupt (`timer1_attachInterrupt()`,
  `esp8266-hal`) writes the GPIO registers, and its edges stay edges (J35).
- **Soft I2C.** `Wire` bit-bangs the pins, so there is no controller to bridge.
  `esp32sim_soft_i2c(e, sda, scl, on)` registers a pin pair (GPIO0..15) whose nets carry I2C
  targets; with the I2C bridge on (`esp32sim_bus_host(e, 1, ...)`), the emulator decodes the sketch's
  START, bytes and STOP on those pins during the run and calls `host_i2c(bus, op, arg)` as the
  hardware bridge does, with `bus = sda | scl << 8`; it drives SDA low in the chip's input for the
  targets' ACKs and read bits until the next SCL falling edge, combined with the level the circuit
  gives the pin. The pair's pin events do not end the slice, and the host keeps them off its nets;
  START and STOP do end it (Jumperly patch J57). Otherwise as on the other chips ("Software I2C"
  above). Returns 1 for a pin above 15, `sda == scl` or a pin that is the other line of another pair.
- **HSPI** is host **1** of `host_spi_bus`: with the SPI bridge on, a transaction (`SPI.transfer`
  on GPIO12..15, function 2) waits until `esp32sim_bus_service`; `shiftOut` on the same pins stays
  pin events. The data phases follow the byte order bits SPIUWRBYO and SPIURDBYO, which MicroPython
  sets (Jumperly patch J56).
- `esp32sim_reset` is the RST pad: ROM cause 2 (`rst cause:2`, the SDK's "External System"), RTC
  memory kept, the RTC registers cleared; during deep sleep it is the wake-up (cause 5). The
  strapping (GPIO15, GPIO0, GPIO2) is read from the circuit at every hardware reset: GPIO0 held low
  before boot gives `boot mode:(1,6)` and the ROM waits in UART download mode.
- `esp32sim_reset_cause(e, cause)` restarts the chip with the ROM's reset cause: 1 is the power-on
  (`rst cause:1`, the SDK's "Power On": RTC memory, RAM and the RTC registers cleared, the strapping
  latched again), 2 the RST pad, the same as `esp32sim_reset`. It returns 0, or 1 before boot and
  for another cause (logged); the cycle count keeps going. The other chips have one host reset,
  `esp32sim_reset`, and refuse every cause here (1, logged).
- No radio: the Wi-Fi and BLE exports answer as for a chip without them (no access point, no virtual
  controller). When the sketch starts Wi-Fi (its first transmit-queue write), the host log gets
  `[emu] wifi: ESP8266 Wi-Fi is not modelled: ...` once; the sketch keeps running and `WiFi.status()`
  never connects. Its frames go out and nobody hears them (Jumperly patch J62): a scan finds no
  network, ESP-NOW reports a message to everybody as sent and one to a module as not delivered.
  Entering deep sleep logs `[emu] deep sleep: ...` (wake it by wiring GPIO16 to RST).
- `esp32sim_set_mac` writes the OTP words with their CRC.
- **Flash.** Jumperly patch J45: `esp32sim_flash_size` (4 MB, or 1 MB on the ESP-01S),
  `esp32sim_flash_read` and `esp32sim_flash_sectors_take` as for the ESP32 chips, with the sectors
  the guest programmed or erased through the ROM's SPI flash calls and SPI0 ("Flash read and changed
  sectors" above).

`wasm/tests/jumperly.rs` (`esp8266_*`) runs the `esp8266-*` fixtures (`esp8266:esp8266:generic`, core
3.1.2): blink on GPIO2, the console ports and pin ranges, the ROM's 74880 baud, `analogWrite` at 25 %
then 75 % and `tone` as PWM events, the servo at 50 Hz, HSPI to the host beside `shiftOut` edges, the
BME280 chip id through soft I2C, `analogRead(A0)` at 500 mV, the host reset with RTC memory kept,
the host's power-on reset clearing it (and a C3 refusing the cause), `WiFi.begin` with its note,
deep sleep with its note and GPIO16, IO0 held low at boot, an image with a bad checksum (code 8 and
its line, once, until a reset) and an unmodelled ROM entry's line. J41's tests run the 1 MB
`esp8266-esp01s-*` fixtures (`eesz=1M64`): the flash and storage lines on `esp01s` and on
`esp8266`, and an image larger than 1 MB refused under both names, also with `flash_mb` 2. J42's
test runs `esp8266-esp01s-rgb` (Adafruit NeoPixel, 16 pixels on GPIO2) at CPI 1 and 2: every high
part and bit period of its bursts is inside the WS2812B datasheet's windows and the bits are the
sketch's bytes. J43's test resets `esp8266-esp01s-blink` with `esp32sim_reset_cause` 2 and 1: the
first `millis()` it prints after each is the one of its first boot. J45's tests read the flash size
of both boards and run `esp8266-storage` to its second boot: the EEPROM, LittleFS, free-sector and
SDK sectors of both boots survive `ESP.restart()` and the RST pad, none is in the sketch, and their
bytes loaded into a new emulator before boot make its first boot the third.

## ESP32-C6 in the Jumperly ABI

Jumperly patch J37, parts 1 and 2. `esp32sim_new("esp32c6", ...)` (the bare module, `NoBoard`) takes
`esp32sim_jumperly_mode` now; the P4 and its C6 co-processor (`esp32p4+c6`) still refuse it. The
ROM is `esp32c6_rev0_rom.elf` (release 20260528 of esp-rom-elfs), the image a whole flash with the
bootloader at 0x0, as on the C3. Behind `JumperlyChip` (`wasm/src/chips/c6.rs`):

- Pins GPIO0..30 (`SOC_GPIO_PIN_COUNT` 31) in the S3 state-word layout (`esp32c6/src/jumperly.rs`):
  the pulls and FUN_IE from IO_MUX (every pad, the LP pads GPIO0..7 included:
  `SOC_GPIO_SUPPORT_RTC_INDEPENDENT`), PAD_DRIVER for open drain, the matrix signal in bits 16..24
  with the C6's plain selector 128 reported as 0x100. Every write to IO_MUX (0x6009_0000) or GPIO
  (0x6009_1000) checks the watched pins and a change ends the slice. A pin past GPIO30 reads 0 and
  `esp32sim_gpio_set_input` refuses it (1).
- Console ports 0 and 1 (UART0, UART1) and 3 (USB-Serial/JTAG, `Serial` of a build with CDC on
  boot, the XIAO ESP32C6's default); port 2 has nothing. `esp32sim_uart_in` takes what fits in a
  UART's receive FIFO and everything on port 3. `esp32sim_uart_pins` / `esp32sim_uart_baud` read
  upstream's `uart_route` (`UartPins::C6`: U0TXD / U1TXD signal 6 / 9, UART0's own pads 16 / 17).
- `esp32sim_adc_set` on GPIO0..6 (ADC1 CH0..6) through upstream's `analog_set`; the codes are a
  typical C6's (J50, [ADC pads](#adc-pads)): at 12 dB 3.3 V reads 3362 and 4095 comes at 4016 mV.
- `esp32sim_pwm_take`: the LEDC's six channels on signals 0..5 (`esp32c6/src/pwm.rs`), clocked by
  PCR (PCR_LEDC_CONF / PCR_LEDC_SCLK_CONF). A channel or timer write with PARA_UP (CHn_CONF0 bit 4,
  TIMERn_CONF bit 26) or a write of those two PCR registers checks the channels; a hardware fade's
  steps reach the host after each peripheral tick. The MCPWM is not tapped.
- `esp32sim_reset` is the board's RESET button, EN (CHIP_PU) pulled low: a chip reset, which on
  the C6 has the power-on cause 0x01 (`include/soc/reset_reasons.h:17`, :29-49; the sources are at
  `JumperlyChip::reset` in `wasm/src/chips/c6.rs`). LP_CLKRST_RESET_CAUSE reads 0x01 whatever the
  guest's last reset was, so the ROM prints `rst:0x1 (POWERON)`, `esp_reset_reason()` returns
  ESP_RST_POWERON and the log line is `[emu] chip reset at t=...: cause 0x1 (POWERON)`. The LP
  domain starts as at power-on: LP_AON_STORE0..9 read 0 (among them the reset hint and the boot
  time `time()` counts from) and the RTC timer counts from 0. ASSIST_DEBUG's recorded PC reads its
  reset value 0, so the ROM prints no `Saved PC`. A guest's own reset (software, watchdog, deep
  sleep) still keeps all of that and its cause. The HP and LP SRAMs keep their bytes across either,
  which EN low does not promise on a board; the device time keeps going. The S3, C3 and classic
  ESP32 keep the guest's last cause on a host reset. The host's reset also keeps Jumperly mode, the
  pin watch and its mask, the circuit's input levels (upstream's `Gpio::restore_external`), the ADC
  voltages, and reports the pins the reset released and every running PWM channel as off at the
  reset's cycle. A transaction waiting for the host goes with the guest that started it:
  `esp32sim_bus_pending` reads 0 and a late `esp32sim_bus_service` runs nothing.
- The bus bridges, as on the C3 (part 2): one I2C controller (I2C0, `SOC_HP_I2C_NUM` 1; matrix
  signals I2CEXT0_SCL 45 / SDA 46) and SPI2 (FSPI: FSPICLK 63, FSPIQ 64, FSPID 65). With
  `esp32sim_bus_host(i2c, ...)` an I2C transaction stops at TRANS_START, with `(..., spi)` a SPI2
  transfer keeps USR busy; either ends the slice, `esp32sim_bus_pending` answers 1 and
  `esp32sim_bus_service` runs it through `host_i2c` (bus 0) / `host_spi_bus` (host 2). I2C0 is an
  optional device in the C6's peripheral table, so the bridge re-reads its interrupt source after
  a host change. The bridges survive a chip reset; turning one off finishes the waiting transfer
  without the host (unknown addresses NACK, SPI reads 0xFF). The bytes a transfer sends by DMA
  reach the host (the bus collects them from the GDMA OUT channel first), and with DMA_RX_ENA the
  host's MISO bytes go to the GDMA IN channel of the same trigger (Jumperly patch J56, on the S3 and
  the C3 as well), which is how ESP-IDF's `spi_master` receives on a bus with a DMA channel. A
  transfer that receives goes on without an OUT channel, sending zeros, when DMA_TX_ENA is left
  from the one before. Arduino's `SPI` uses the FIFO path in both directions (`esp32-hal-spi.c` of
  the 3.3.12 core clears DMA_CONF).
- `esp32sim_rmt_take`: every finished RMT transmission (`rgbLedWrite`, NeoPixel) as one frame per
  routed output pad (RMT_SIG_OUT0 71 onwards), which ends the slice. A channel routed nowhere gives
  no frame (upstream's `deliver_rmt_frames` walks the routed pads), as on the C3.
- The Wi-Fi station link (`net_host.rs`): access points, the station's DHCP address, the NAT relay,
  the LAN between boards of one network and the statistics, on upstream's `WifiMac`, whose link
  already survives a chip reset. `esp32sim_set_mac` (before boot) writes BLOCK1 the way the C3 has
  it (EFUSE_RD_MAC_SPI_SYS_0 / _1, 0x44 / 0x48, MAC_EXT kept) and the machine's MAC.
- `esp32sim_chip_temp_set` (J30): APB_SARADC_APB_TSENS_CTRL_REG (0x6000_E058) TSENS_OUT answers from
  the model once Jumperly mode or the call turns it on; before a sensor read the chip takes the
  driver's measuring range from the analog register I2C_SARADC_TSENS_DAC (block 0x69, register 6,
  through upstream's `AnaMst`). The C6 driver has the C3's factors and five ranges. Until then the
  register stays upstream's RAM, so plain runs still read their garbage temperatures.
- Three host log notes, only in Jumperly mode and each once per emulator (the bus keeps them across
  chip resets). `[emu] twai: the ESP32-C6 TWAI controller is not modelled: no frame is sent or
  received` only watches writes, the first one to TWAI0 (0x6000_B000) or TWAI1 (0x6000_D000), and what
  the guest reads and does stays upstream's. The LP UART's (J39) and the Bluetooth controller's (J40)
  come with their Jumperly devices, below. The notes about sleep are every chip's (J69,
  [Supply current, sleep and held pads](#supply-current-sleep-and-held-pads)).
- The RF PLL's calibrations end at once (J38): in Jumperly mode the analog master answers the RF
  PLL block's (0x62) done bits set, register 7 bit 1 and register 14 bit 7 (`AnaMst::rf_pll_done`,
  kept across a chip reset). Upstream's model reads those never-written registers as 0, so each
  radio start (`WiFi.mode()`, a scan) waits out the mask ROM's `wait_rfpll_cal_end` (100 polls 20 us
  apart, 0x40005984) three times and the PHY's `rfpll_chgp_cal` once, and the ROM prints
  `error: pll_cal exceeds 2ms!!!` three times on UART0 and USB-Serial/JTAG. Outside Jumperly mode
  the lines stay, as upstream's C6 goldens (`wifi-station-c6`, `crypto-tls-c6`, `hosted-p4`...)
  have them.
- The LP UART, Arduino's `Serial2` on the C6 (J39; DR_REG_LP_UART_BASE 0x600B_1400, the fixed
  pads GPIO4 RX / GPIO5 TX). Upstream has the block as register RAM, where `Serial2.begin()` never
  returns: the driver's `uart_ll_update` sets LP_UART_REG_UPDATE (+0x98 bit 0, which silicon clears
  once the registers are synchronised) and spins until it reads clear. In Jumperly mode the block is
  a port with nothing connected (`esp32c6::periph::LpUart::unconnected`, kept across a chip reset):
  REG_UPDATE reads clear, STATUS and FSM_STATUS show an idle transmitter and empty FIFOs, INT_RAW
  keeps TXFIFO_EMPTY and TX_DONE raised, the interrupt source (16) follows INT_ENA, and the FIFO
  reads 0. So `begin()`, `print()` / `write()`, `flush()`, `available()` (0), `read()` (-1),
  `setPins()` and `end()` return: the bytes go nowhere at once (without the line time, about 1 ms a
  byte at 9600 baud) and nothing comes in. A write past the 16 free FIFO bytes takes its next part
  at the TXFIFO_EMPTY interrupt, as the driver does with no TX buffer, which is what Arduino gives
  it. The fixture `c6-serial2-long` does that: a 100-character `Serial2.print()` and a `flush()`
  (its source expects about 87.5 and 16.7 ms on a board at 9600 baud). The product's session test
  runs it
  (`packages/sim-runtime/src/esp32c6-checks.test.ts`, which bounds both below one byte's line
  time, 1041.7 us): at the product's default 40 MHz simulated CPU the print returns in 147 us and
  the flush in 10 us. The port reaches no pad and no console port (on the XIAO ESP32C6 GPIO4 / 5
  are pads on the bottom of the board, which the product's part does not carry).
  The first write of REG_UPDATE with bit 0 (0x600B_1498) gives the host log note `[emu] lp-uart:
  the ESP32-C6 LP UART (Serial2) is not modelled: nothing is sent or received`, once per emulator
  as the TWAI note. Not the block's first write: every power-on boot clears
  LP_UART_CLK_CONF's clock enables (+0x88, `esp_perip_clk_init`), which would warn every sketch.
  Outside Jumperly mode
  the block stays register RAM and `begin()` waits forever, as before. `Wire1`, the LP I2C next to
  it (0x600B_1800), is still register RAM in either mode: a transaction there ends after the core's
  own 50 ms timeout with error 5 (a board with nothing on the bus answers 2, NACK).
- BLE (J40) on upstream's native NimBLE transport (`esp32c6::ble::Ble`, which takes the image's
  controller over once `esp32sim_ble_virtual` has found its symbols): the virtual peer and
  `esp32sim_ble_nearby` as upstream has them, and the air between boards (`esp32sim_ble_air`,
  `_air_take`, `_air_put`) as on the S3, C3 and classic ESP32 ([above](#virtual-ble-controller-the-forks-additions)).
  The XIAO ESP32C6's `Serial` is USB-Serial/JTAG (port 3). The ELF must keep its `.flash.appdesc`
  section besides the symbols: the transport reads `esp_app_desc.idf_ver` and takes v5.5.x only, so
  an ELF cut down to its symbol tables is refused (`C6 BLE requires esp_app_desc.idf_ver v5.5.x, got
  ""` on the host log). Arduino-ESP32 3.3.12 images (ESP-IDF v5.5.5) run since upstream's transport
  takes their controller pools from `os_mempool_init` and picks them by OS_MEMPOOL_F_LOW_PRIO.
  Without the ELF (no `esp32sim_ble_virtual`) the image's own controller runs. Its first encryption,
  for the NimBLE host's resolving-list entry, waits on the controller's AES block at 0x600A_9400,
  which upstream has as register RAM, so it asserts (`BLE assert: line 443 in function
  r_ble_hw_encrypt_block`) and the chip restarts every half second. In Jumperly mode that block ends
  each encryption at once (`esp32c6::periph::BleAes::done_at_once`, kept across a chip reset): the
  controller's start returns and the sketch runs on with no radio (a server prints its advertising
  line and nobody connects, a scan finds nothing, a client finds no server), and the first start of
  an encryption (0x600A_9404 bit 0) gives the host log note `[emu] bluetooth: the ESP32-C6 Bluetooth
  controller has no radio without the application ELF: nothing is sent or received`, once per
  emulator as the others. The note depends on that encryption: the 3.3.12 `BLE` library's host
  start makes one (`r_ble_ll_resolv_list_add`), a host that starts without one runs with no radio
  and no note. When the ELF was given and refused, the note still says "without the application
  ELF"; the reason is in the `[emu] ble:` line before it. The S3 and C3 do not restart without the
  ELF either, but their controller's start never returns, so their sketches stay at `Ready`.
  A chip reset ends the board's link. A link to another board ends in the air with frame 7, which
  the other board takes as a disconnection; the virtual central's session is made anew without a
  `disconnected` line in the peer's log (`Session::reset`, as on the S3, C3 and classic ESP32), so
  a host learns of it from its own reset call. The sketch boots and advertises again.
- Host I2S covers the standard serial TX stream (J77). Host RX, octal flash, DAC, touch and the MCPWM tap are still missing.
- Known limits, kept as they are:
  - After a host reset between two runs `slice_yield` stays set, so the next `esp32sim_run`
    returns at once with only the reset's release events, as on the C3.
  - The full pin watch (`C6_ALL_PINS`, GPIO0..30) also reports the flash pins GPIO24..30 and the
    USB pads GPIO12 / 13, which no board part carries. That is harmless: the host maps only its
    own pads.

A sketch's `loop()` on the C6 loses 5 ms about every 2 s, and so it does on silicon: on a
single-core chip (CONFIG_FREERTOS_UNICORE, the C6 and the C3, not the S3) the 3.3.12 core's
`loopTask` calls `yieldIfNecessary()` before each `loop()`, which runs `vTaskDelay(5)` once
`millis()` has moved more than 2000 past its last yield (`cores/esp32/main.cpp:27-34`, `:76-78`).
A blink with two `delay(500)` prints `t=` values 1000 and 1005 ms apart in turn
(`c6_blink_periods_include_the_cores_yield`); the C3's `c3-blink` does the same.

Outside Jumperly mode the C6 runs as before: the hooks test an `Option` that stays `None`.
`wasm/tests/jumperly.rs` (`c6_*`) runs the `c6-*` fixtures (`esp32:esp32:XIAO_ESP32C6`): the
user LED on GPIO15 a period apart with the slice ending at its edge, the state words after
`pinMode` (INPUT_PULLUP, INPUT_PULLDOWN, OUTPUT, OUTPUT_OPEN_DRAIN), RISING / FALLING / CHANGE
interrupts from host inputs, Serial0, Serial1 at 9600 on matrix pads and USB-Serial/JTAG in both
directions, `analogRead` on GPIO0..6, `analogWrite`, `ledcWrite` and `ledcWriteTone` as PWM events
with the exact frequencies and duties the core programs, a host reset that keeps the host's state
(among it a level the host holds high), and a floating input reading low. Part 2: `Wire` scanning
and reading a memory device through `host_i2c` (`c6_i2c_host_bridge`), `SPI.transfer` /
`transfer16` against an inverting host (`c6_spi_host_bridge`), a bridge turned off while a
transaction waits and the bridges across a host reset
(`c6_bridge_off_finishes_the_waiting_transaction`, `c6_bridges_survive_a_host_reset`),
`rgbLedWrite` frames on D0 (`c6_rmt_frames`), a scan, DHCP, DNS and HTTP through the NAT relay
with the MAC set before boot, then a TCP and UDP LAN between a C6 server and an S3 client (`c6_wifi_station`), `temperatureRead()` across the five ranges and before boot, with the
plain run's values unchanged (`c6_chip_temp`), and the sleep and TWAI notes once each with the
sketch's output the same as in a plain run (`c6_sleep_note`, `c6_twai_note`) and never in the other
tests' runs.
J38: `c6-wifi` scans and joins with no `pll_cal` line on USB-Serial/JTAG or UART0 in Jumperly mode,
where the plain run of the same sketch has the ROM's three on each; UART1 has none in either mode
(the ROM does not print there), so its check proves nothing alone (`c6_wifi_rf_pll_calibration_ends`).
J39: `c6-lp-checks` runs `Serial2.begin(9600)`, a 14-byte `print` and `flush()` to its `done` line
in Jumperly mode, again after a chip reset, with one `lp-uart` note in all; outside Jumperly mode it
still stops in `begin()` with no note, and `c6-blink` and `c6-serial1` get none
(`c6_lp_uart_serial2_runs_unconnected`; the other tests' runs count it among their false notes).
J40: `c6-ble-server` through the virtual central (`c6_ble_server_through_the_virtual_peer`) and
again after a host reset (`a_c6_server_is_connected_again_after_a_host_reset`: the central's
`disconnect` finds no link, the second boot advertises and a new connection reads, writes and
notifies), `c6-ble-scan` (`c6_ble_scan_hears_the_devices_around`), two C6 boards and a C6 with a
C3 or S3 (`two_c6_boards_talk_ble`, `a_c6_server_and_a_c3_client_talk_ble`,
`an_s3_server_and_a_c6_client_talk_ble`), a client whose server the host resets
(`a_c6_client_reconnects_after_the_c6_server_resets`: frame 7 in the air, `client: disconnected`,
the new request waits while the server reboots and is linked when it advertises again), a device
around the user (`a_c6_sketch_asks_the_host_for_a_device_around`), a request that waits for the
advertising (`a_c6_clients_connection_waits_for_the_server_to_advertise`), the air refused before
the virtual controller (`c6_ble_air_needs_the_virtual_controller`) and the three sketches without
the ELF (`a_c6_ble_sketch_without_the_elf_runs_on_without_a_radio`). The host's reset: `c6-storage`
after three `ESP.restart()` boots comes up with `rst:0x1 (POWERON)`, no `Saved PC` and the log's
cause 0x1 (`c6_host_reset_is_a_power_on_reset`; the LP registers in
`chips::c6::tests::a_host_reset_is_a_chip_reset_of_the_lp_domain`), and a host reset while an I2C
or SPI transaction waits drops it, a late `esp32sim_bus_service` runs nothing and the next boot's
transactions complete (`c6_a_host_reset_drops_the_waiting_transaction`).
