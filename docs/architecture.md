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
| [`ull-drivers-rs`](https://github.com/ullnorse/ull-drivers-rs) | device drivers: camera sensor, motor driver |
| [`ull-esp-rs`](https://github.com/ullnorse/ull-esp-rs) | ESP32 platform and board: capture, Wi-Fi, PSRAM, pins of the ESP32-CAM |
| this one | the application |

| Crate here | Job |
|---|---|
| `crates/rover-link` | page, messages, send window, AIMD adaptive JPEG quality, WebSocket and HTTP parsing; no I/O, no allocation |
| `crates/rover-drive` | steering math |
| `firmware` | the application on the ESP32: `ull-rover`, camera and driving, and `wheel-test`, the motors alone |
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

`GET /` returns the page (pre-compressed with gzip when `Accept-Encoding`
offers it: 9.3 KB instead of 29.4 KB), `GET /ws` becomes a WebSocket. An
`Origin` other than the rover itself is refused. Each message is one binary
WebSocket message: a kind byte, then little-endian fields. `-` is a zero byte.
Receivers skip kinds they do not know.

| Kind | Sent by | Bytes after the kind |
|---|---|---|
| `0x01` frame | rover | `- - -`, sequence `u32`, captured `u64` µs, JPEG |
| `0x02` status | rover | RSSI `i8` dBm, captured fps × 10 `u16`, size, quality, toggles, `-` |
| `0x03` pong | rover | `- - -`, token `u32`, device clock `u64` µs |
| `0x04` stream frame | rover | `- - -`, sequence `u32`, captured `u64` µs, JPEG, 1-byte trailer (`0x00` valid, `0x01` aborted) |
| `0x81` acknowledge | page | `- - -`, sequence `u32` |
| `0x82` ping | page | `- - -`, token `u32` |
| `0x83` set | page | field, value, `-` |
| `0x84` drive | page | `- - -`, throttle `i16`, turn `i16` |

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

| File in `firmware/src` | Core | Job |
|---|---|---|
| `main.rs` | Core 0 + Core 1 | dual-core start-up, coherent PSRAM bring-up and the 5 s log |
| `camera.rs` | Core 1 (`AppCpu`) | `I2S0` DMA capture, SCCB sensor control and zero-copy frame relay |
| `drive.rs` | Core 1 (`AppCpu`) | motor task and its 500 ms deadman timer |
| `motors.rs` | Core 1 (`AppCpu`) | two `ull-l298n` channels on `MCPWM0` |
| `network.rs` | Core 0 (`ProCpu`) | the rover's SoftAP network, or the home network (`esp-radio` + `smoltcp`) |
| `server.rs` | Core 0 (`ProCpu`) | page, video and drive commands, one task per connection |
| `listen.rs` | Core 0 (`ProCpu`) | several sockets on port 80 |
| `turns.rs` | Core 0 (`ProCpu`) | which connection may use the radio next |
| `heap.rs` | shared | free internal heap, now and at its lowest |

### Dual-core split and coherent PSRAM

`ull-rover` splits work across both Xtensa LX6 cores of the classic ESP32:

- **Core 0 (`ProCpu`)** runs `esp-radio` Wi-Fi (driver tasks, timers and MAC
  interrupts are pinned to `ProCpu`), the `embassy-net` / `smoltcp` TCP/IP stack
  and DHCP server, `announce`, and all six HTTP/WebSocket worker tasks.
- **Core 1 (`AppCpu`)** runs `drive::start` / `drive::task` (`MCPWM0` on
  GPIO14/15/13/12, driven low right at boot), `camera::start` / `camera::task`
  and its two zero-copy frame-relay tasks, the `I2S0` camera DMA interrupt
  handler (bound to `AppCpu` on initialization), and the 5-second `report`
  serial telemetry log.

At boot `ull_esp_platform::runtime::start_second_core_with_setup` starts
`AppCpu` with its cache enabled and holds it unstalled in internal IRAM while
`ProCpu` configures `SPI0`/`SPI1` and maps all 4 MiB of PSRAM in
`PsramVaddrMode::Evenodd`. `Evenodd` stripes even 32-byte cache lines through
`ProCpu`'s cache and odd lines through `AppCpu`'s cache across the entire 4 MiB
external window, giving hardware cache coherence between Core 1's `I2S0` ISR
writes and Core 0's `TcpSocket` reads with zero manual cache flushes — while
splitting PSRAM cache pressure evenly across both caches even though all 1.98 MB
of PSRAM buffers sit in the lower 2 MiB (where `LowHigh` would route every line
through `ProCpu`'s cache alone). Because both cores and PSRAM are active,
`esp-hal` arms its `TIMG1` stage-0 level-4 watchdog workaround for ESP32 v3.0 /
v3.1 errata WDT-3.15, so `TIMG1` (`board.watchdog`) is left untouched by the
application. `wheel-test` stays single-core without Wi-Fi or PSRAM.

The camera interrupt on Core 1 stages unpacked DMA bytes in a 512-byte internal
SRAM buffer and burst-copies them into one of three frame buffers in coherent
`Evenodd` PSRAM, publishing byte progress and completion/abort state with
`Release`/`Acquire` atomics while keeping the slot pinned whenever a reader
holds it:

- **Single caught-up viewer (`0x04` cut-through):** when `viewers == 1` and the
  viewer's link is healthy (`tx.send_queue() <= 6 KiB`, no send stall or
  congestion backoff), Core 0 acquires a pinned `StreamFrame<'static>` as soon
  as `>= 4 KiB` of JPEG bytes have landed in PSRAM (waking every `>= 4 KiB` and
  on `EOI` or abort) and streams `4..=16 KiB` RFC 6455 fragments onto TCP while
  Core 1's `I2S0` DMA is still clocking out the rest of the frame. If capture
  already completed before the first fragment is written, `server.rs` sends an
  unfragmented `0x01` frame directly.
- **Automatic `0x01` fallback:** when a second viewer joins (`viewers >= 2`) or
  when the link is congested or stalled, viewers take completed `Frame<'static>`
  buffers and send unfragmented `0x01` frames. If a second viewer joins while
  Viewer 0 is mid-`0x04` frame, Viewer 0 finishes its in-flight `0x04` message
  cleanly and both viewers switch to `0x01` on the next frame; when the second
  viewer leaves, Viewer 0 resumes `0x04` automatically.
- **Strict RFC 6455 non-interleaving & clean abort:** once `FIN=0,
  opcode=Binary` is written on a socket, `tx_loop` defers `Status`, `Pong`, and
  control replies until `FIN=1, opcode=Continue` has been written. If the camera
  aborts mid-frame (truncation, overflow, DMA overrun, or sensor stop/timeout)
  while the socket is still writable, `tx_loop` closes the open message with
  `[0x80, 0x01, 0x01]` (`FIN=1, Continue`, `0x01` abort trailer) and releases
  the `SendWindow` slot so the WebSocket stays healthy for the next frame.
  `AdaptiveQuality` measures actual socket write/drain time without counting
  time spent waiting on the camera sensor.

Once a connection upgrades to `/ws`, `server.rs` splits the `TcpSocket` into a
reader and a writer running concurrently inside the worker task:

- **`rx_loop`** unmasks incoming WebSocket frames in place and immediately runs
  `drive::set`, `window.ack`, and `camera.set`, timestamps pings on arrival, and
  hands control replies (`Pong`, WebSocket ping/close replies, and settings
  status triggers) to `tx_loop` through a task-local signal so drive and stop
  commands never wait behind an outbound JPEG drain.
- **`tx_loop`** is the sole writer on the socket so control replies never
  interleave inside a JPEG frame. Buffer drains wake directly on `smoltcp`'s
  `tx_waker` (`TcpWriter::flush`) raced against the next 100 ms recovery probe
  and the 5 s stall deadline, with no polling timers.

`turns.rs` likewise wakes waiting video tasks via an `embassy_sync::watch::Watch`
as soon as a peer's `Sending` or `Waiting` guard drops. `listen.rs` hands
incoming connections to the lowest-numbered idle worker first so active viewers
normally take the internal-SRAM sockets (`0..2`) before the PSRAM overflow
sockets (`2..6`); `/ws` also works seamlessly on `2..6` during concurrent page
loads or browser preconnects.

### Limits

| What | Limit |
|---|---|
| Viewers | 2; a third gets `503` and its page keeps trying |
| Connections | 6, so pages load while two videos run |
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

After 100 ms in which the phone confirms nothing, and again every 100 ms, the
server therefore sends three small segments of new data. The first ones to
arrive make the phone report the hole. Inside a frame they are its next three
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

Viewers post settings; the camera task applies them, so a slow sensor bus holds
up nobody. All viewers share the settings. If the sensor refuses one, the task
takes it back, and it restarts the sensor after three seconds without a frame.

While viewers are connected, `rover_link::AdaptiveQuality` adjusts an internal
`effective` JPEG quantization scale above the user's chosen `target` (default
`12`) up to `36` (`40` if `target > 36`) using AIMD feedback from `server.rs`
(`skipped > 0`, `drain_ms > 50`, or `stuck_ms >= 80` steps `+6` with a `250 ms`
cooldown; `1500 ms` of continuous clean delivery with `skipped == 0`,
`drain_ms < 25`, and `stuck_ms == 0` recovers `-2` back toward `target`). The
camera task writes `effective` live via a single SCCB register write
(`0x4407` on OV3660) without stopping capture or dropping frames, while
`Status.settings.quality` keeps reporting `target` so the browser's Compression
slider never jumps under the user's thumb. Moving the slider resets both
`target` and `effective` immediately, and when the last viewer disconnects
`effective` resets to `target` so the next viewer starts crisp.

The OV3660's picture arrives mirrored and upside down on this board, so the task
inverts both settings for that sensor. The page's Mirror and Flip start from an
upright picture.

### Driving and deadman safety

`drive::start` configures `MCPWM0` at 2 kHz on GPIO14/15 (left forward/reverse)
and GPIO13/12 (right forward/reverse) right after board start-up, with all four
outputs low (`Drive::STOP`) before the camera starts, so none of the shared SD
pins floats. The motor task keeps `Motors` (and with it the MCPWM timer clock)
alive for the lifetime of the program.

`rover_drive::Drive::mix(throttle, turn)` turns forward throttle and right turn
into left and right wheel speeds, scaling both down together if a side would
exceed full scale (`1000`).

Safety rules in `drive.rs`:

- **Deadman timeout (500 ms)**: the page repeats a held command every 120 ms. If
  no fresh `0x84` arrives within 500 ms while the wheels are turning, the motor
  task stops them and logs one warning.
- **Single active driver**: while one viewer is driving, non-zero commands from
  another viewer are ignored so two browsers cannot fight over the H-bridge. Any
  viewer sending `(0, 0)` stops the motors at once.
- **Disconnect stop**: when a viewer's WebSocket ends, `server.rs` releases that
  viewer; if it was driving, the motors stop at once.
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
`ControllerConfig::with_initial_config` (avoiding a station-first boot and mode
restart), sets `dtim_period = 1` (halving phone Wi-Fi power-save wakeup spikes
from 204.8 ms to 102.4 ms), locks 2.4 GHz bandwidth to `20 MHz` (`HT20` for
+3 dB SNR margin and fewer adjacent-channel collisions), and caps transmit power
via compile-time `ROVER_WIFI_TX_POWER_QDBM` (`8..=80` in 0.25 dBm steps, default
`68` = 17.00 dBm, applied in both SoftAP and `home-wifi` station modes).

In SoftAP mode `network::signal()` queries `esp_wifi_ap_get_sta_list`
(`ull_esp_platform::wifi::access_point_rssi_dbm`) and reports the weakest
associated phone's non-zero RSSI in dBm so the page lights up its live `signal`
readout whenever a client is joined. With `home-wifi` it reports the home
network's signal at the rover. `ESP_RADIO_CONFIG_WIFI_MTU` is set to `1514` so
the Ethernet-medium stack carries full 1500-byte IP packets (1460-byte TCP MSS).

### Memory

From the linked dual-core image (`opt-level = 2`, with `rover-link`, `smoltcp`,
and `ull-esp-platform` at `opt-level = 3`, `-Z stack-protector=strong`):

| Internal RAM | Bytes |
|---|---|
| Code that must run from RAM (`.rwtext*`, excluding 1,024 B `.vectors`) | 72,792 |
| Static data without the ring, primary TX buffer and heap | 54,508 |
| Camera DMA ring | 32,832 |
| Worker 0 primary TCP TX buffer (`.bss`) | 24,576 |
| Heap, two regions (64 KiB `.bss` + 96 KiB reclaimed `dram2`) | 163,840 |
| Core 0 main stack (`.stack`) | 19,152 |
| Core 1 (`AppCpu`) main stack (allocated once from internal heap) | 8,192 |

Workers `0` and `1` (matching the 2-viewer limit) keep `24 KiB` TX and `2 KiB`
RX buffers in internal SRAM so JPEG copies and TCP checksums/retransmits avoid
external SPI PSRAM wait states: worker `0`'s `24 KiB` TX buffer sits in `.bss`,
while worker `0`'s `2 KiB` RX buffer and worker `1`'s `24 KiB` TX + `2 KiB` RX
buffers (`28 KiB` total), together with Core 1's `8 KiB` stack, come from the
internal heap at start-up.

The rest of the internal heap is for Wi-Fi. By `esp-radio`'s defaults that is
10 fixed receive buffers and up to 32 receive and 32 send buffers of about
1.6 KB each, plus the driver's own state and task stacks. After the `8 KiB`
Core 1 stack and `28 KiB` primary socket allocations, about `74 KiB` of internal
heap remain free when idle on hardware (`121 KiB` in `jumperwire hil`). Core 0's
observed main-stack peak is `4,840 B` in `jumperwire hil` (~4.0× headroom
inside the `19,152 B` `.stack`), and Core 1's observed stack peak is `1,964 B`
(> 4.1× headroom inside its `8,192 B` stack). `observe()` samples
`heap::free_internal()` at most once every 250 ms per viewer so heap walks do
not contend with Core 1 or mask local interrupts on every TCP wakeup.

All 4 MiB of coherent `Evenodd` PSRAM are available (`2,104 KiB` free after
start-up): PSRAM holds the three camera frame buffers (1.9 MB), the 2 KB HTTP
request scratch buffers, and the four overflow sockets' buffers (`32 KiB` TX +
`2 KiB` RX each).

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

The firmware's `server.rs` on smoltcp, Linux as the phone, 35 KB frames at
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
