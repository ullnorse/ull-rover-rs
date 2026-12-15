# ull-rover-rs

Rust firmware for the LAFVIN ESP32-CAM 4WD robot car. `no_std` on `esp-hal` and
Embassy: no Arduino, no ESP-IDF, no C camera driver.

## Status

| Part | State |
|---|---|
| Motors and wheel test | builds, not yet run on the car |
| Camera | streams from this ESP32-CAM with the `camera` branches of [`ull-esp-rs`](https://github.com/ullnorse/ull-esp-rs/tree/camera) and [`ull-drivers-rs`](https://github.com/ullnorse/ull-drivers-rs/tree/camera), to be integrated here |
| Video page and protocol | run on a PC against the mock rover; the firmware side is next |
| Driving over Wi-Fi | planned |

## Layout

- `crates/rover-drive`: steering math, no hardware, tested on the host
- `crates/rover-link`: the video page, the wire protocol and the rule for which
  frames to send; shared by firmware and mock, tested on the host
- `tools/rover-mock`: the rover on a PC, with a drawn picture
- `firmware`: the ESP32 firmware; `src/motors.rs` maps the motors to pins and PWM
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

## Run the wheel test

You need the Xtensa Rust toolchain
([`espup`](https://github.com/esp-rs/espup)) and
[`espflash`](https://github.com/esp-rs/espflash).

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
`-- --help` lists the options.

## Test

```bash
cargo +stable test -p rover-drive -p rover-link --target x86_64-unknown-linux-gnu
```

## License

MIT
