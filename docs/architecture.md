# Architecture

A phone joins the rover's Wi-Fi network, opens a page from the rover and sees
its camera. Joining a home network instead is an option for development; page
and protocol are the same.

The firmware has run on an ESP32-CAM, with a browser connected over a serial
cable. No phone or PC has joined its Wi-Fi network yet.

## Who owns what

| Repository | Owns |
|---|---|
| [`ull-drivers-rs`](https://github.com/ullnorse/ull-drivers-rs) | device drivers: camera sensor, motor driver |
| [`ull-esp-rs`](https://github.com/ullnorse/ull-esp-rs) | ESP32 platform and board: capture, Wi-Fi, PSRAM, pins of the ESP32-CAM |
| this one | the application |

| Crate here | Job |
|---|---|
| `crates/rover-link` | page, messages, send window, WebSocket and HTTP parsing; no I/O, no allocation |
| `crates/rover-drive` | steering math |
| `firmware` | the application on the ESP32: `ull-rover`, the camera, and `wheel-test`, the motors |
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
also carries settings, clock samples and later the drive commands.

## Protocol

`GET /` returns the page, `GET /ws` becomes a WebSocket. An `Origin` other than
the rover itself is refused. Each message is one binary WebSocket message:
a kind byte, then little-endian fields. `-` is a zero byte. Receivers skip
kinds they do not know.

| Kind | Sent by | Bytes after the kind |
|---|---|---|
| `0x01` frame | rover | `- - -`, sequence `u32`, captured `u64` µs, JPEG |
| `0x02` status | rover | RSSI `i8` dBm, captured fps × 10 `u16`, size, quality, toggles, `-` |
| `0x03` pong | rover | `- - -`, token `u32`, device clock `u64` µs |
| `0x81` acknowledge | page | `- - -`, sequence `u32` |
| `0x82` ping | page | `- - -`, token `u32` |
| `0x83` set | page | field, value, `-` |

- Sequence numbers count captured frames, so a gap is a skipped frame.
- `captured` is the device clock when the firmware found the frame's first
  bytes, see [Capture time](#capture-time).
- RSSI 0 and fps 0 mean unknown.
- Fields: 0 size (0 QVGA, 1 VGA, 2 SVGA, 3 XGA, 4 UXGA), 1 quality (4 to 40,
  lower is finer), 2 mirror, 3 flip, 4 flash (0 or 1). Toggle bits: 0 mirror,
  1 flip, 2 flash.

Order and timing:

1. The rover sends a status on connect, after each change and every second.
2. The page pings on connect and every second. Video starts after the first
   ping, so the first answer does not wait behind a frame.
3. An acknowledgement also covers the frames sent before it.
4. The rover drops a page that is silent for 5 s; the page reconnects after 5 s
   without a message. A hidden page closes its socket.

The page takes the device clock from the ping with the shortest round trip. Its
latency figure runs from capture to the end of drawing, and can be off by half
of that round trip. It does not include the exposure before the capture time,
nor the time until the display lights up.

## Firmware

| File in `firmware/src` | Job |
|---|---|
| `main.rs` | start-up and the log |
| `camera.rs` | one task that owns the sensor |
| `network.rs` | the rover's network, or the one at home |
| `server.rs` | page and video, one task per connection |
| `listen.rs` | several sockets on port 80 |
| `turns.rs` | which connection may use the radio next |

The camera interrupt fills one of three frame buffers in PSRAM. A video task
takes the newest finished frame and copies it into its socket, its only copy on
the way to the network stack, then gives the buffer back.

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

### Camera

Viewers post settings; the camera task applies them, so a slow sensor bus holds
up nobody. All viewers share the settings. If the sensor refuses one, the task
takes it back, and it restarts the sensor after three seconds without a frame.

The OV3660's picture arrives mirrored and upside down on this board, so the task
inverts both settings for that sensor. The page's Mirror and Flip start from an
upright picture.

### Capture time

The ESP32's camera interface raises no interrupt at the start of a frame, only
for each 1023 bytes received. The capture time is taken in that interrupt when
the JPEG start marker is in the block. It is therefore late by the time the
sensor needs for up to 1023 bytes, plus the interrupt latency.

### Network

The rover is at 192.168.4.1. Its DHCP server names no router and no DNS server,
which RFC 2131 allows (section 4.3.1, table 3: those options are not required).
The aim is that the phone keeps mobile data for everything else and shows no
sign-in page. This is untested on a phone.

In this mode the page shows no signal strength: `esp-radio` does not report it
for a phone that joined. With `home-wifi` it is the home network's signal at
the rover.

### Memory

From the linked image:

| Internal RAM | Bytes |
|---|---|
| Code that must run from RAM | 67,140 |
| Static data without the ring and heap | 45,760 |
| Camera DMA ring | 32,832 |
| Heap, two regions | 163,840 |
| Main stack | 52,472 |

The heap is for Wi-Fi. By `esp-radio`'s defaults that is 10 fixed receive
buffers and up to 32 receive and 32 send buffers of about 1.6 KB each, at most
about 118 KB, plus the driver's own state and task stacks. All of them in use
at once would not fit; the driver then drops packets, and TCP sends them again.
With the network up and nobody joined, 110 KiB of the heap are free; under load
it is not measured. The main stack reached 4,320 bytes with two viewers on the
serial cable and 3,552 with the Wi-Fi network up and nobody joined.

PSRAM holds the frame buffers (1.9 MB) and the sockets' buffers (35 KB for each
connection).

## Measurements

2026-12-15, ESP32-CAM with OV3660, desk scene in room light, compression 12.
The Wi-Fi speed is **not measured**: the test PC's Wi-Fi did not receive the
rover's network. Instead a test build carried the same server's packets over the serial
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
