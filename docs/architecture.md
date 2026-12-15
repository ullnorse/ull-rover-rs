# Architecture

A phone joins the rover's Wi-Fi network, opens a page from the rover and sees
its camera. Joining a home network instead is an option for development; page
and protocol are the same.

The page, the protocol and the mock run on a PC. The firmware side is not
written, and nothing here has run on the board.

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
| `firmware` | the application on the ESP32 |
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
- `captured` is the device clock when the sensor started the frame.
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
of that round trip. It does not include the time until the display lights up.
