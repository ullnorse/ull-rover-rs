# ull-rover-rs

Rust firmware for the LAFVIN ESP32-CAM 4WD robot car. `no_std` on `esp-hal` and
Embassy: no Arduino, no ESP-IDF, no C camera driver.

## Status

| Part | State |
|---|---|
| Motors and wheel test | builds, not yet run on the car |
| Camera driver | streams from this ESP32-CAM in the [`ull-esp-rs` example](https://github.com/ullnorse/ull-esp-rs/tree/camera/examples/esp32-cam-stream) |
| Camera firmware | captures 28 fps at SVGA on the ESP32-CAM; its Wi-Fi speed is not measured yet |
| Video page and protocol | run against the ESP32-CAM over a serial cable ([measurements](docs/architecture.md#measurements)) and against the mock rover |
| Driving over Wi-Fi | wired into `ull-rover`, page and mock; not yet run on the car |

## Layout

- `crates/rover-drive`: steering math, no hardware, tested on the host
- `crates/rover-link`: the video page, the wire protocol and the rule for which
  frames to send; shared by firmware and mock, tested on the host
- `tools/rover-mock`: the rover on a PC, with a drawn picture and live motor
  gauges
- `firmware`: the ESP32 firmware, two programs: `ull-rover` shows the camera and
  drives the car, `wheel-test` turns the wheels; `src/motors.rs` maps the motors
  to pins and PWM
- [`docs/architecture.md`](docs/architecture.md): how the parts and the protocol
  fit together
- [`docs/hardware.md`](docs/hardware.md): pin map, its sources and constraints

No drivers live here. Device drivers come from
[`ull-drivers-rs`](https://github.com/ullnorse/ull-drivers-rs) (the motors use
`ull-l298n`), the ESP32 runtime from
[`ull-esp-rs`](https://github.com/ullnorse/ull-esp-rs).

Both are path dependencies: check them out next to this repository, on their
`camera` branches.

```bash
git clone https://github.com/ullnorse/ull-rover-rs
git clone -b camera https://github.com/ullnorse/ull-drivers-rs
git clone -b camera https://github.com/ullnorse/ull-esp-rs
cd ull-rover-rs
```

## Run the camera

You need the Xtensa Rust toolchain
([`espup`](https://github.com/esp-rs/espup)) and
[`espflash`](https://github.com/esp-rs/espflash).

```bash
source ~/export-esp.sh
cargo run --release
```

1. Join the Wi-Fi network `ull-rover` with the password `rover-camera`.
2. Open <http://192.168.4.1/>, with `http://`.

The network has no internet. If the phone offers to leave it, stay. Two phones
can watch at once. The page opens on the **Drive** controls (D-pad or `WASD` /
arrow keys, `Space` to stop, speed slider from 30 % to 100 %, default 60 %);
**Camera** switches to resolution, compression, mirror, flip and flash. The
motors start off and stop at once on release, disconnect, or after 0.5 s without
a command.

The default password is public. Choose your own when building:

```bash
ROVER_AP_SSID=my-rover ROVER_AP_PASSWORD=at-least-8 cargo run --release
```

`ROVER_AP_CHANNEL` sets the Wi-Fi channel, 1 to 11; the default is 1. Try 6 or
11 if the video stalls where other networks use channel 1.

The log names the network, the address and the sensor, then every five seconds
prints a line like this, here without a viewer:

```
captured 28.0 fps, sent 0.0 fps, skipped 0, longest gap 0 ms, viewers 0, free 110 KiB, lowest 110 KiB, PSRAM 2042 KiB, stack 3456 of 52456
```

`sent` adds up all viewers, `skipped` counts captured frames that were not sent
to a viewer, `longest gap` is the longest time a viewer had no new picture,
`lowest` is the least free heap seen since boot, and `stack` is the most the
main stack has used, in bytes. A gap of 0.7 s or more gets its own line:
[how to read it](docs/architecture.md#gaps-in-the-video).

### On the home network

For development the rover can join your network instead. Put `WIFI_SSID` and
`WIFI_PASSWORD` in `~/.config/ull-esp/device.env`
([template](https://github.com/ullnorse/ull-esp-rs/blob/camera/device.env.example)):

```bash
cargo run --release --features home-wifi
```

The log shows the address. Wi-Fi settings already saved on the board win over
the file.

## Run the wheel test

Lift the wheels off the table: the motors start five seconds after boot.

```bash
source ~/export-esp.sh
cargo run --release --bin wheel-test
```

It runs the left side forward and backward, then the right side, then the whole
car forward, backward, spinning right and spinning left. The serial log names
each step. If a side turns the wrong way, swap its two motor
wires at the L298N.

## Run the mock rover

It needs no board, only stable Rust. It serves the video page at
<http://localhost:8850>.

```bash
cargo +stable run --release -p rover-mock --target x86_64-unknown-linux-gnu
```

Add `-- --kbps 3000 --delay 40` for a slow link: the page then skips frames.
`-- --signal -54` adds a signal strength, which the page otherwise leaves out.
`-- --help` lists the options.

## Test

```bash
cargo +stable test -p rover-drive -p rover-link -p rover-mock --target x86_64-unknown-linux-gnu
```

## License

MIT
