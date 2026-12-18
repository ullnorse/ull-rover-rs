# Architecture

A phone joins the rover's Wi-Fi network, opens a page from the rover, sees
its camera and drives the car. Joining a home network instead is an option for
development; page and protocol are the same.

The firmware has run on an ESP32-CAM with an iPhone 13 on its Wi-Fi network.
The video worked but stopped now and then for 1 to 3 s; see
[Gaps in the video](#gaps-in-the-video).

## Who owns what

| Repository | Owns |
|---|---|
| [`ull-drivers-rs`](https://github.com/ullnorse/ull-drivers-rs) | device drivers: `ull-ov2640` / `ull-ov3660` camera sensors, `ull-l298n` H-bridge motor driver, `ull-xbox-ble` Xbox BLE HOGP parser/mapper |
| [`ull-esp-rs`](https://github.com/ullnorse/ull-esp-rs) | `ull-esp-core` (host-testable HTTP/1.1 negotiation, RFC 6455 WebSocket codec, `SendWindow`, `AdaptiveQuality`, `GapWatch`, `Recovery`, `AcceptSlots`, DHCP/setup), `ull-esp-platform` (dual-core runtime, `SystemHealth`, `DualPwm` + `force_mcpwm0_outputs_low`, `RWDT` hardware watchdog, SoftAP/Station `WifiLink`, tiered `SocketPoolConfig`, `TcpAcceptPool`, `TurnScheduler`, `TrackedWriter`, `SeatPool`, `WsSession`), and `ull-esp-board-esp32-cam` (AI-Thinker ESP32-CAM pin map, `Evenodd` coherent PSRAM, managed cross-core `CameraHandle`) |
| this one | the rover application: viewer UI, rover wire messages, differential steering, and thin ESP32-CAM motor/server glue |

| Crate here | Job |
|---|---|
| `crates/rover-link` | rover HTML/JS viewer (`PAGE_GZIP`, plus opt-in `plain-page` `PAGE`), binary wire messages (`0x01..0x04`, `0x81..0x85`), and thin HTTP/WebSocket wrappers over `ull-esp-core`; no I/O, no allocation |
| `crates/rover-drive` | differential steering math (`Drive::mix`) |
| `firmware` | thin ESP32-CAM application: `ull-rover` (camera, Wi-Fi, HTTP/WebSocket handler, and driving) and `wheel-test` (standalone motor direction test) |
| `tools/rover-mock` | the same server on a PC |

## Data flow

```
camera -> newest frame -> send window -> WebSocket -> newest frame -> decode -> draw
                               ^                                        |
                               +------------- acknowledge --------------+
```

Both ends keep only the newest frame. The server sends a frame if it is newer
than the last one sent and fewer than two are unacknowledged. The page
acknowledges a frame when it starts to decode it. A slow link or a slow phone
therefore skips frames, and the latency stays within a few frame transfers.

## Why not MJPEG

An MJPEG response (`multipart/x-mixed-replace`) has no way back: the server
only sees its TCP buffer, so frames queue there and in the browser, and the
picture falls behind. Acknowledgements bound what is on the way. The socket
also carries settings, clock samples and the drive commands.

## Protocol

`GET /` returns the minified, gzip-compressed viewer page (`14,819 B` gzipped from
`53,767 B` minified / `59,674 B` source; firmware omits the uncompressed `PAGE`
unless `rover-link/plain-page` is enabled and answers `406 Not Acceptable` if
`Accept-Encoding` excludes `gzip`), and `GET /ws` upgrades to a WebSocket. An
`Origin` other than the rover itself is refused. Each message is one binary
WebSocket message: a kind byte, then little-endian fields. `-` is a zero byte.
Receivers skip kinds they do not know.

| Kind | Sent by | Bytes after the kind |
|---|---|---|
| `0x01` frame | rover | `- - -`, sequence `u32`, captured `u64` µs, JPEG |
| `0x02` status | rover | RSSI `i8` dBm, captured fps × 10 `u16`, size, quality, toggles, xbox `u8`, xbox flags `u8`, throttle `i8`, turn `i8` |
| `0x03` pong | rover | `- - -`, token `u32`, device clock `u64` µs |
| `0x04` stream frame | rover | `- - -`, sequence `u32`, captured `u64` µs, JPEG, 1-byte trailer (`0x00` valid, `0x01` aborted) |
| `0x81` acknowledge | page | `- - -`, sequence `u32` |
| `0x82` ping | page | `- - -`, token `u32` |
| `0x83` set | page | field, value, `-` |
| `0x84` drive | page | `- - -`, throttle `i16`, turn `i16` |
| `0x85` xbox pair | page | `- - -` |

- `0x04` is sent as an RFC 6455 fragmented binary WebSocket message (`FIN=0,
  opcode=Binary` carrying the 16-byte header and initial JPEG chunk, zero or
  more `FIN=0, opcode=Continue` middle chunks of `4..=16 KiB`, and `FIN=1,
  opcode=Continue` carrying any remaining JPEG tail plus the 1-byte validity
  trailer) so Wi-Fi transmission overlaps camera readout. The browser's
  WebSocket stack reassembles the fragments into one `ArrayBuffer`; the page
  silently discards any `0x04` message whose trailing byte is non-zero (`0x01`
  abort) without feeding the decoder or acknowledging it, and decodes `[16 ..
  byteLength - 1]` identically to `0x01` when the trailing byte is `0x00`.

- Sequence numbers count captured frames, so a gap is a skipped frame.
- `captured` is the device clock when the firmware found the frame's first
  bytes, see [Capture time](#capture-time).
- RSSI 0 means unknown. Fps 0 means unknown, or that the camera has stopped.
- The rover may send WebSocket pongs nobody asked for, to
  [probe the connection](#lost-packets). Browsers ignore them.
- Fields: 0 size (0 QVGA, 1 VGA, 2 SVGA, 3 XGA, 4 UXGA), 1 quality (4 to 40,
  lower is finer), 2 mirror, 3 flip, 4 flash (0 or 1). Toggle bits: 0 mirror,
  1 flip, 2 flash.
- `xbox` (byte 7 of `0x02`): `0` unsupported (Web Gamepad API only), `1` idle
  (`Pair Xbox`), `2` scanning, `3` connecting, `4` connected (`Xbox · BLE`).
  Tapping the controller badge sends `0x85` over `/ws` to start or refresh a
  30-second BLE scan. Bytes `8..=10` carry `XboxTelemetry`: byte 8 packs
  `speed_percent` (`0..=100` in bits `0..=6`) and `estop` (`0x80`), byte 9
  carries live `throttle` (`-100..=100`), and byte 10 carries live `turn`
  (`-100..=100`). Under `xbox-ble`, `LB`/`RB` step speed (`Rumble::tick()`),
  `X`/`Y` latch flash (`Rumble::tick()`), held `A` layers a momentary headlight
  boost, and `B` triggers E-stop (`Rumble::thump()`). The page mirrors live
  BLE telemetry on `#gp-badge`, the thumbstick puck, and the full-screen `FPV`
  cockpit HUD.
- `throttle` (forward) and `turn` (to the right) each run from `-1000` to
  `1000`; values outside that range are rejected. While a drive control is held
  the page sends `0x84` on change and every 120 ms, then `(0, 0)` at once when
  it is released, when the page loses focus or hides, when the console switches
  to the camera controls, or before closing the socket.

Order and timing:

1. The rover sends a status on connect, after each change and every second.
2. The page pings on connect and every second. Video starts after the first
   ping, so the first answer does not wait behind a frame.
3. An acknowledgement also covers the frames sent before it.
4. The rover drops a page that is silent for 5 s; the page reconnects after 5 s
   without a message. A hidden page closes its socket.

The page stamps each ping with a monotonic `u32` token, remembers the exact
`performance.now()` timestamp locally, and takes the device clock from the ping
with the shortest sub-millisecond round trip. The rover timestamps incoming
pings on arrival before queueing the pong. The latency figure runs from capture
to the end of drawing, and can be off by half of that round trip. It does not
include the exposure before the capture time, nor the time until the display
lights up.

## Firmware

Generic camera management, capability-aware heap tracking, ascending-slot TCP
listener coordination, fair TX turn scheduling, tail-loss probing, and RFC 6455
WebSocket session drivers live in `ull-esp-platform` and
`ull-esp-board-esp32-cam`. `firmware/src` contains only the rover-specific glue:

| File in `firmware/src` | Core | Job |
|---|---|---|
| `main.rs` | Core 0 + Core 1 | emergency `MCPWM0` shutdown hook, dual-core `Evenodd` PSRAM boot, SoftAP / `home-wifi` (`into_station_or_setup` portal fallback), `RWDT` hardware watchdog, and 5 s `SystemHealth` log |
| `motors.rs` | Core 1 (`AppCpu`) | two `ull-l298n` channels on `MCPWM0` via `ull_esp_platform::mcpwm::DualPwm` (`GPIO14`/`15` left, `GPIO13`/`12` right) |
| `drive.rs` | Core 1 (`AppCpu`) | single-driver arbitration, torque floor + slew limiter (`20 ms` reversal dead-time), latched `estop()`, `(0, 0)` stop override, `stop_wifi()` / `stop_all()`, 500 ms deadman timer, and `drive::PULSE` |
| `server.rs` | Core 0 (`ProCpu`) | thin rover HTTP/WebSocket handler over `TcpAcceptPool`, `TurnScheduler`, `SeatPool`, `WsSession`, and `CameraHandle<2>`, keeping `frame()` / `stream_frame()` futures alive across `Ack`/`Ping`/`Status`/`Drained` wakes |
| `xbox.rs` | Core 0 (`ProCpu`) | opt-in (`--features xbox-ble`) Xbox Series X\|S / BLE-updated One S HOGP central over `trouble-host` + `ull-xbox-ble` + `esp-radio` coex |
| `wheel_test.rs` | Core 0 (`ProCpu`) | standalone single-core wheel direction test binary |

### Dual-core split, coherent PSRAM, and `RWDT` watchdog

`ull-rover` splits work across both Xtensa LX6 cores of the classic ESP32:

- **Core 0 (`ProCpu`)** runs `esp-radio` Wi-Fi (driver tasks, timers and MAC
  interrupts are pinned to `ProCpu`), the `embassy-net` / `smoltcp` TCP/IP stack
  and DHCP server, the `RWDT` hardware watchdog task, `announce`, and all six
  HTTP/WebSocket worker tasks.
- **Core 1 (`AppCpu`)** runs `watchdog::spawn_core_heartbeat` (`CORE1_PULSE`),
  `drive::start` / `drive::task` (`MCPWM0` on GPIO14/15/13/12, driven low right
  at boot), `ull_esp_board_esp32_cam::controller::start` (`CameraHandle<2>`,
  two cancellation-safe frame-relay tasks, and the `I2S0` camera DMA interrupt
  handler bound to `AppCpu`), and the 5-second `report` serial telemetry log.

At boot `restart::set_emergency_shutdown(mcpwm::force_mcpwm0_outputs_low)` is
registered first so any panic or software/watchdog reboot immediately forces all
four `MCPWM0` generator outputs low in hardware before logging or resetting.
`ull_esp_platform::runtime::start_second_core_with_setup` starts `AppCpu` with
its cache enabled and holds it unstalled in internal IRAM while `ProCpu`
configures `SPI0`/`SPI1` and maps all 4 MiB of PSRAM in
`PsramVaddrMode::Evenodd`. `Evenodd` stripes even 32-byte cache lines through
`ProCpu`'s cache and odd lines through `AppCpu`'s cache across the entire 4 MiB
external window, giving hardware cache coherence between Core 1's `I2S0` ISR
writes and Core 0's `TcpSocket` reads with zero manual cache flushes — while
splitting PSRAM cache pressure evenly across both caches.

Because both cores and PSRAM are active, `esp-hal` reserves `TIMG1` MWDT Stage 0
(Level-4 ISR) for the ESP32 v3.0 / v3.1 WDT-3.15 cache-livelock workaround.
`board.watchdog.start(spawner, PULSES)` detects that `TIMG1` is already enabled,
leaves `TIMG1` untouched, and automatically arms the hardware RTC watchdog
(`RWDT`, 10 s `ResetSystem`). The watchdog feeds `RWDT` every second only while
all registered task pulses stay fresh (`&wifi::PULSE`, `&wifi::DHCP_PULSE` in
SoftAP mode, `&controller::PULSE`, `&drive::PULSE`, and `&CORE1_PULSE`).
`wheel-test` stays single-core without Wi-Fi or PSRAM.

The camera interrupt on Core 1 stages unpacked DMA bytes in a 512-byte internal
SRAM buffer and burst-copies them into one of three frame buffers in coherent
`Evenodd` PSRAM, publishing byte progress and completion/abort state with
`Release`/`Acquire` atomics while keeping the slot pinned whenever a reader
holds it:

- **Single caught-up viewer (`0x04` cut-through):** when `SEATS.active_count() == 1`
  and the viewer's link is healthy (`queued <= 6 KiB`, no send stall or
  congestion backoff), Core 0 acquires a pinned `StreamFrame<'static>` via
  `CameraHandle::stream_frame` as soon as `>= 4 KiB` of JPEG bytes have landed
  in PSRAM and streams `4..=16 KiB` RFC 6455 fragments onto TCP via
  `WsWriter::send_cut_through_stream` while Core 1's `I2S0` DMA is still
  clocking out the rest of the frame.
- **Automatic `0x01` fallback:** when a second viewer joins (`SEATS.active_count() >= 2`)
  or when the link is congested or stalled, viewers take completed
  `Frame<'static>` buffers via `CameraHandle::frame` and send unfragmented
  `0x01` frames via `WsWriter::send_unfragmented_frame`, dropping the `Frame`
  before the pipelined TCP drain wait so the PSRAM capture slot returns
  immediately.
- **Strict RFC 6455 non-interleaving & clean abort:** once `FIN=0,
  opcode=Binary` is written on a socket, `WsWriter` defers `Status`, `Pong`, and
  control replies until `FIN=1, opcode=Continue` has been written. If capture
  aborts mid-frame while the socket is still writable, `WsWriter` closes the
  open message with `[0x80, 0x01, 0x01]` (`FIN=1, Continue`, `0x01` abort
  trailer) and `server.rs` releases the `SendWindow` slot and reports heavy or
  congested aborts to `CameraHandle::observe_delivery`.

Once a connection upgrades to `/ws`, `WsSession::split` splits the `TcpSocket`
into concurrent `WsReader` and `WsWriter` futures driven by `drive_session`:

- **`rx_loop`** unmasks incoming WebSocket frames in place, immediately executes
  `drive::set`, `window.ack`, and `CameraHandle` setting updates, timestamps
  rover pings on arrival, and signals `WsWriter` without waiting behind an
  outbound JPEG drain.
- **`tx_loop`** is the sole writer on the socket so control replies never
  interleave inside a JPEG frame. Buffer drains wake reactively on `smoltcp`'s
  `tx_waker` (`TrackedWriter::wait_drained`) raced against the next 100 ms
  recovery probe and the 5 s stall deadline.
- **`drive_session`** races both loops against `WifiLink::wait_disconnect_to_zero()`
  so when the last SoftAP station leaves (or the station link drops), active
  sessions and half-open handshakes abort immediately (`abort_reset`) and
  `drive::stop_all()` halts the motors without waiting for silence timeouts.
  Unused browser preconnects that hit `RequestError::Timeout` on `REQUEST_WAIT`
  also go straight to `abort_reset`, skipping the 4 s `finish_close` linger.

`TurnScheduler` wakes waiting video tasks via an `embassy_sync::watch::Watch`
as soon as a peer's `Sending` or `Waiting` guard drops. `TcpAcceptPool` hands
incoming connections to the lowest-numbered idle worker first so active viewers
normally take the internal-SRAM primary sockets (`0..2`) before the PSRAM
overflow sockets (`2..6`); `/ws` also works seamlessly on `2..6` during
concurrent page loads or browser preconnects.

### Limits

| What | Limit |
|---|---|
| Viewers | 2; a third gets `503` and its page keeps trying |
| Connections | 6 default (`4` under `--features xbox-ble`), so pages load while two videos run |
| Getting one message out | 5 s, then the viewer is dropped |
| Viewer silence | 5 s |
| JPEG size | 629 KB; a larger frame is dropped and counted in the log |

Each viewer can hold a frame buffer, and the capture needs the third.

The network stack serves its sockets in a fixed order, so a video waits up to
300 ms before a frame while another connection is getting data out. It does not
wait for one that made no progress for a second.

### Lost packets

smoltcp 0.13 repeats lost data in two cases: when the phone reports a hole
three times, or after a timeout of at least 1 s that doubles with each repeat.
If the radio link fails for a moment, everything on the way is lost, nothing
follows it, and so nobody reports the hole. The video then stays away for the
timeout, not for the length of the failure.

After 100 ms in which the phone confirms nothing, and again every 100 ms,
`TrackedWriter` therefore sends three small segments of new data. The first ones
to arrive make the phone report the hole. Inside a frame they are its next three
bytes, between messages empty WebSocket pongs. 512 bytes of the send buffer are
kept free for them.

The phone's acknowledgements get lost in the same failure, and its own TCP may
wait as long to repeat them. Once TCP has delivered all frames after a failure,
the server waits 100 ms for the acknowledgement and then sends the next frames
without it, until it hears the viewer again. Without a failure before, it keeps
waiting: then the page is slow or suspended.

### Gaps in the video

A gap of 700 ms or more is logged when it ends, at most one per viewer in 2 s:

```
viewer 0: no new picture for 2092 ms: captured 58, sending stuck 2040 ms with 32256 bytes, unacknowledged 0 ms, viewer silent 2086 ms, lowest free heap 100 KiB
```

It ends when the page acknowledges a frame; with a long `unacknowledged` the
phone may have shown one sooner. The times are the longest within
the gap. The cause is the first row that fits:

| Log | Cause |
|---|---|
| `captured` near 0 | the camera stopped |
| `lowest free heap` of a few KiB | the radio driver had no memory to send |
| `sending stuck` long, `viewer silent` long | the link failed both ways |
| `sending stuck` long, `viewer silent` up to about 1 s | packets to the phone were lost or held back |
| `sending stuck` short, `unacknowledged` and `viewer silent` long | the phone has the frames, its answers do not arrive, or the page is suspended |
| `sending stuck` short, `unacknowledged` long, `viewer silent` up to about 1 s | the page is stuck on a frame |

A page pings every second, so `viewer silent` up to about 1 s means nothing.

The page names what it knows under "No picture": nothing received from the
rover, the camera sends no frames, frames arrive damaged, or the browser is
stuck on a frame.

### Camera

Viewers post settings to `CameraHandle<2>`; the managed camera driver task in
`ull-esp-board-esp32-cam::controller` applies them on Core 1, so a slow sensor
bus holds up nobody. All viewers share the settings. Unsupported sizes roll back
automatically, transient live `set_quality` SCCB errors are logged without
power-cycling `PWDN`, and the driver restarts the sensor after three consecutive
seconds without a frame while beating `controller::PULSE`.

While viewers are connected, `ull_esp_core::stream::AdaptiveQuality` adjusts an
internal `effective` JPEG quantization scale above the user's chosen `target`
(default `12`) up to `36` (`40` if `target > 36`) using AIMD feedback from
`server.rs` (`skipped > 0`, `drain_ms > 50`, or `stuck_ms >= 80` steps `+6` with
a `250 ms` cooldown; `1500 ms` of continuous clean delivery with `skipped == 0`,
`drain_ms < 25`, and `stuck_ms == 0` recovers `-2` back toward `target`). The
camera task writes `effective` live via SCCB without stopping capture, while
`Status.settings.quality` keeps reporting `target` so the browser's Compression
slider never jumps. Moving the slider resets both `target` and `effective`
immediately, and when the last viewer seat drops, `SeatPool::try_take_on_empty`
calls `CameraHandle::reset_adaptation` so the next viewer starts crisp.

With `ManagedCameraConfig { correct_ov3660_orientation: true, .. }`, vertical
flip is inverted automatically when an `OV3660` is probed so the page's Mirror
and Flip controls start from an upright image on both `OV2640` and `OV3660`
modules.

### Driving and deadman safety

`drive::start` configures `MCPWM0` at 2 kHz (`period = 999`, 1000 steps) via
`ull_esp_platform::mcpwm::DualPwm` on GPIO14/15 (left forward/reverse) and
GPIO13/12 (right forward/reverse) right after board start-up, with all four
outputs low (`Drive::STOP`) before the camera starts, so none of the shared SD
pins floats. The motor task keeps `Motors` (and with it the MCPWM timer clock)
alive for the lifetime of the program and beats `drive::PULSE` at least every
4 s.

`rover_drive::Drive::mix(throttle, turn)` turns forward throttle and right turn
into left and right wheel speeds, scaling both down together if a side would
exceed full scale (`1000`).

Safety layers:

- **Hardware emergency cutoff**: `force_mcpwm0_outputs_low` is registered with
  `restart::set_emergency_shutdown` at boot, forcing `PWM0_0A/B` and `PWM0_1A/B`
  continuously low in hardware at the start of any panic or watchdog/software
  reboot.
- **Deadman timeout (500 ms)**: the page repeats a held command every 120 ms. If
  no fresh `0x84` arrives within 500 ms while the wheels are turning, the motor
  task stops them and logs one warning.
- **Single active driver**: while one viewer is driving, non-zero commands from
  another viewer are ignored so two browsers cannot fight over the H-bridge. Any
  viewer sending `(0, 0)` stops the motors at once.
- **Disconnect and zero-client stop**: when a viewer's WebSocket closes or fails
  `server.rs` calls `drive::release(viewer)`, and when the SoftAP client count
  drops to zero `server.rs` calls `drive::stop_wifi()` immediately (stopping any
  Wi-Fi driver while leaving an active Xbox BLE controller driving).
- **Latched E-stop (`B` button)**: holding `B` on an Xbox BLE controller calls
  `drive::estop(XBOX_DRIVER_ID, true)`, stopping the wheels immediately and
  rejecting non-zero drive commands from any viewer until `B` is released or the
  controller disconnects.
- **Quiet log**: only transitions (start, stop, deadman timeout, driver
  disconnect) are logged, never the 120 ms heartbeats.

### Capture time

The ESP32's camera interface raises no interrupt at the start of a frame, only
for each 1023 bytes received. The capture time is taken in that interrupt when
the JPEG start marker is in the block. It is therefore late by the time the
sensor needs for up to 1023 bytes, plus the interrupt latency.

### Network

The rover is at 192.168.4.1. Its DHCP server names no router and no DNS server,
which RFC 2131 allows (section 4.3.1, table 3: those options are not required).
The aim is that the phone keeps mobile data for everything else and shows no
sign-in page. An iPhone 13 kept its 5G connection while it showed the video.

`ull-esp-platform` starts `esp-radio` directly in SoftAP mode via
`ControllerConfig::with_initial_config`, sets `dtim_period = 1`, locks 2.4 GHz
bandwidth to `20 MHz` (`HT20`), disables SoftAP PMF, sets SoftAP station
inactivity eviction to `10 s` (`AP_INACTIVE_TIME_SECS`), and caps transmit power
via compile-time `ROVER_WIFI_TX_POWER_QDBM` (`8..=80` in 0.25 dBm steps, default
`68` = 17.00 dBm, applied in both SoftAP and `home-wifi` station modes). Under
`--features home-wifi`, `Wifi::into_station_or_setup` loads saved or built-in
credentials and spawns the 5-minute Wi-Fi fallback monitor, or falls back to the
`ull-setup-xxxx` captive portal instead of panicking when no credentials exist.

In `.cargo/config.toml`, `ESP_RADIO_CONFIG_WIFI_MTU = "1514"` enables full
1500-byte IP packets (1460-byte TCP MSS), and
`ESP_RADIO_CONFIG_WIFI_TX_RETRY = "false"` disables `esp-radio 1.0.0-rc.0`'s
radio-layer TX retry queue (preventing its Core 0 `ESP_ERR_NO_MEM` livelock
while freeing ~1.5 KiB of internal SRAM; TCP retransmits dropped segments
cleanly). `WifiLink::rssi_dbm()` reports the weakest associated phone's RSSI in
SoftAP mode or the router's RSSI in `home-wifi` station mode.

### Memory

From the linked dual-core image (`opt-level = 2`, with `rover-link`, `smoltcp`,
and `ull-esp-platform` at `opt-level = 3`, `-Z stack-protector=strong`):

- **Default build**: workers `0` and `1` (matching the 2-viewer limit) sit in the
  primary internal SRAM tier of `SocketPoolConfig` (`24 KiB` TX + `2 KiB` RX
  each, allocated via `ull_esp_platform::heap::internal_buffer` from the
  `64 KiB` `.bss` + `96 KiB` reclaimed `dram2` internal heap) so JPEG copies and
  TCP checksums/retransmits avoid external SPI PSRAM wait states, while
  WebSocket session futures are boxed only for the `<= 2` active viewer seats.
  Four overflow sockets (`2..6`) use `32 KiB` TX + `2 KiB` RX buffers in PSRAM.
- **`--features xbox-ble` coex build**: reserves `64 KiB` DRAM for the ESP32 BT
  controller (`ESP_HAL_BT_RESERVED_DRAM`), uses `init_default_heap_sized!(8 * 1024)`
  plus the `96 KiB` reclaimed `dram2_seg` internal heap, trims `trouble-host` to
  `MAX_CONNS = 1, MAX_CHANNELS = 0, MAX_ADV_SETS = 0, MAX_BONDS = 2` with
  `AdvMatcherCache<BdAddr, 16>`, and configures `WORKERS = 4` with `1` primary
  internal-SRAM socket (`16 KiB` TX + `2 KiB` RX) and `3` PSRAM overflow sockets
  (`16 KiB` TX + `2 KiB` RX), leaving `25,296 B` Core 0 `.stack` headroom and
  a `1,314,768 B` flash app image.
- The rest of internal SRAM serves `esp-radio` Wi-Fi/BLE buffers, Core 0's `.stack`,
  and Core 1's `8 KiB` `AppCpu` stack. `SystemHealth::snapshot()` tracks
  internal/PSRAM free bytes, the lowest internal SRAM watermark, and both cores'
  painted stack high-water marks; `server.rs` samples `heap::free_internal()` at
  most once every 250 ms per viewer.
- All 4 MiB of coherent `Evenodd` PSRAM are available for the three camera frame
  buffers (~1.9 MB), the 2 KiB HTTP request scratch buffers, and the overflow
  sockets' buffers.

## Measurements

2026-12-15, ESP32-CAM with OV3660, desk scene in room light, compression 12.
The test PC's Wi-Fi did not receive the rover's network. Instead a test build
carried the same server's packets over the serial
cable at 921,600 baud, about 0.64 Mbit/s of video, to one script on a PC.

| Size | Captured fps | Delivered fps | JPEG | Latency median / p95 | Video rate for every frame |
|---|---|---|---|---|---|
| QVGA | 27 | 8.3 | 9.6 KB | 202 / 220 ms | 2.1 Mbit/s |
| VGA | 27 | 3.1 | 26.1 KB | 421 / 445 ms | 5.7 Mbit/s |
| SVGA | 27 | 2.3 | 35.6 KB | 530 / 548 ms | 7.8 Mbit/s |
| XGA | 28 | 1.5 | 52.3 KB | 740 / 771 ms | 11.5 Mbit/s |
| UXGA | 14 | 0.7 | 108 KB | 1445 / 1476 ms | 12.0 Mbit/s |

The cable limits the delivered rate and the latency here. The last column is
calculated: captured rate times JPEG size. A busier scene makes larger JPEGs.

VGA by compression: 49.8 KB at 4, 29.3 at 10, 19.9 at 20, 16.2 at 30, 14.1 at 40.

Also over the cable: WebKit showed SVGA for 12 minutes without a lost
connection, with no gap over 0.62 s between frames and the same free heap
throughout. After a board reset the page had a picture again in 5.7 s.

Over Wi-Fi, the firmware's log of one viewer for 2.8 minutes, SVGA at 12, the
board on USB power: 27.3 to 27.5 fps sent in most 5 s intervals, no more than 3
frames skipped in any of them until the viewer tried mirror, flip and the sizes,
except while joining. Place
and distance were not recorded. An earlier run had stalls, see above; its power
supply, place and distance are unknown.

### Recovery on a PC

The server on smoltcp, Linux as the phone, 35 KB frames at
27.7 fps, 3 ms delay each way. The link drops everything for a while. Longest
time without a frame, median / maximum of 7, before and after the two changes
in [Lost packets](#lost-packets):

| Link down | Before | After |
|---|---|---|
| 100 ms | 1722 / 5413 ms | 260 / 271 ms |
| 300 ms | 1525 / 5613 ms | 467 / 471 ms |
| 500 ms | 1974 / 1988 ms | 671 / 676 ms |
| 800 ms | 1991 / 5279 ms | 876 / 989 ms |
| 1200 ms | 3951 / 5480 ms | 1388 / 1391 ms |
| 2000 ms | 3045 / 5423 ms | 2126 / 2210 ms |
| 3000 ms | 3047 / 5278 ms | 3043 / 4351 ms |

The connection was lost 8 times in the 56 trials before and never after. The
4351 ms are one trial in which the repeat was lost too. Frame
rate and latency with random loss, short pauses or a slow link did not change
beyond the spread between runs. This says nothing about how often a real link
fails.

The same setup with other buffer sizes: a 64 KiB send buffer, filled again at
24 KiB instead of 6, sent 27.7 instead of 22.3 fps over 12 Mbit/s with 10 ms
delay. But 24 KiB alone cost 5 fps at 3 ms with 0.2 % loss, because smoltcp
repeats everything after a lost packet. The sizes were left alone.
