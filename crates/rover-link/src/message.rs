//! The messages. Each is one binary WebSocket message: a kind byte, then
//! fixed fields, little endian. Server kinds are below `0x80`, client kinds
//! from `0x80`. A receiver skips kinds it does not know.

const FRAME: u8 = 0x01;
const STATUS: u8 = 0x02;
const PONG: u8 = 0x03;
const STREAM_FRAME: u8 = 0x04;
const ACK: u8 = 0x81;
const PING: u8 = 0x82;
const SET: u8 = 0x83;
const DRIVE: u8 = 0x84;
const XBOX_PAIR: u8 = 0x85;

/// Final trailer byte of a complete, valid `0x04` cut-through stream frame.
pub const STREAM_VALID: u8 = 0x00;
/// Final trailer byte of an aborted `0x04` cut-through stream frame; receivers
/// silently discard the message without feeding the image decoder.
pub const STREAM_ABORTED: u8 = 0x01;

/// Full scale of [`ClientMessage::Drive`]: 1000 is 100 %.
pub const DRIVE_MAX: i16 = 1000;

/// Why a message could not be decoded.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum DecodeError {
    /// Shorter than its kind needs, or empty.
    Short,
    /// A kind or a setting from a newer version.
    Unknown,
    /// A known field with a value outside its range.
    Invalid,
}

/// The 4:3 sizes offered by the page.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[repr(u8)]
pub enum FrameSize {
    Qvga = 0,
    Vga = 1,
    Svga = 2,
    Xga = 3,
    Uxga = 4,
}

impl FrameSize {
    /// Width and height in pixels.
    #[must_use]
    pub const fn dimensions(self) -> (u16, u16) {
        match self {
            Self::Qvga => (320, 240),
            Self::Vga => (640, 480),
            Self::Svga => (800, 600),
            Self::Xga => (1024, 768),
            Self::Uxga => (1600, 1200),
        }
    }

    const fn from_wire(value: u8) -> Option<Self> {
        Some(match value {
            0 => Self::Qvga,
            1 => Self::Vga,
            2 => Self::Svga,
            3 => Self::Xga,
            4 => Self::Uxga,
            _ => return None,
        })
    }
}

pub use ull_esp_core::stream::Quality;

/// Everything the page can change.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct Settings {
    pub size: FrameSize,
    pub quality: Quality,
    pub mirror: bool,
    pub flip: bool,
    pub flash: bool,
}

impl Default for Settings {
    /// SVGA, quality 12, the rest off.
    fn default() -> Self {
        Self {
            size: FrameSize::Svga,
            quality: Quality::DEFAULT,
            mirror: false,
            flip: false,
            flash: false,
        }
    }
}

impl Settings {
    pub const fn apply(&mut self, setting: Setting) {
        match setting {
            Setting::Size(size) => self.size = size,
            Setting::Quality(quality) => self.quality = quality,
            Setting::Mirror(on) => self.mirror = on,
            Setting::Flip(on) => self.flip = on,
            Setting::Flash(on) => self.flash = on,
        }
    }
}

/// One change to [`Settings`].
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum Setting {
    Size(FrameSize),
    Quality(Quality),
    Mirror(bool),
    Flip(bool),
    Flash(bool),
}

impl Setting {
    const fn to_wire(self) -> [u8; 2] {
        match self {
            Self::Size(size) => [0, size as u8],
            Self::Quality(quality) => [1, quality.get()],
            Self::Mirror(on) => [2, on as u8],
            Self::Flip(on) => [3, on as u8],
            Self::Flash(on) => [4, on as u8],
        }
    }

    fn from_wire(field: u8, value: u8) -> Result<Self, DecodeError> {
        let on = || match value {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(DecodeError::Invalid),
        };
        Ok(match field {
            0 => Self::Size(FrameSize::from_wire(value).ok_or(DecodeError::Invalid)?),
            1 => Self::Quality(Quality::new(value).ok_or(DecodeError::Invalid)?),
            2 => Self::Mirror(on()?),
            3 => Self::Flip(on()?),
            4 => Self::Flash(on()?),
            _ => return Err(DecodeError::Unknown),
        })
    }
}

/// The header in front of each JPEG: kind, 3 zero bytes, `seq`,
/// `captured_us`.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct FrameInfo {
    /// Counts captured frames, so the page sees a gap for each one skipped.
    pub seq: u32,
    /// Device clock when the server saw the start of this frame, in
    /// microseconds. Exposure and the sensor's own delay come before it.
    pub captured_us: u64,
}

impl FrameInfo {
    pub const LEN: usize = 16;

    #[must_use]
    pub fn encode(self) -> [u8; Self::LEN] {
        words(FRAME, self.seq, self.captured_us)
    }

    /// Encodes the 16-byte `0x04` header starting a fragmented cut-through
    /// JPEG message.
    #[must_use]
    pub fn encode_stream(self) -> [u8; Self::LEN] {
        words(STREAM_FRAME, self.seq, self.captured_us)
    }
}

/// Xbox BLE controller connection state carried in byte 7 of
/// [`ServerMessage::Status`] (`0x02`).
#[derive(Debug, Copy, Clone, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum XboxStatus {
    /// Firmware built without `xbox-ble` (Web Gamepad API only).
    #[default]
    Unsupported = 0,
    /// Idle, ready for on-demand pairing via [`ClientMessage::XboxPair`].
    Idle = 1,
    /// Actively scanning for an Xbox BLE controller.
    Scanning = 2,
    /// Connecting and pairing with a discovered Xbox controller.
    Connecting = 3,
    /// Xbox BLE controller connected and driving.
    Connected = 4,
}

impl XboxStatus {
    #[must_use]
    pub const fn from_u8(raw: u8) -> Self {
        match raw {
            1 => Self::Idle,
            2 => Self::Scanning,
            3 => Self::Connecting,
            4 => Self::Connected,
            _ => Self::Unsupported,
        }
    }

    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self as u8
    }
}

/// Live Xbox BLE drive telemetry carried in bytes `8..=10` of
/// [`ServerMessage::Status`] (`0x02`).
#[derive(Debug, Copy, Clone, Default, Eq, PartialEq)]
pub struct XboxTelemetry {
    /// Active speed limit percentage (`0..=100`).
    pub speed_percent: u8,
    /// `true` while emergency stop (`B`) is active.
    pub estop: bool,
    /// Live forward/reverse throttle percentage (`-100..=100`).
    pub throttle: i8,
    /// Live left/right steering percentage (`-100..=100`).
    pub turn: i8,
}

/// Sent on connect, after each change of settings, and every
/// [`STATUS_INTERVAL_MS`](crate::STATUS_INTERVAL_MS).
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct Status {
    /// What the sensor captures, in tenths of a frame per second; 0 until it
    /// is measured.
    pub capture_fps_x10: u16,
    /// Signal in dBm, `None` when the radio does not report it.
    pub rssi: Option<i8>,
    pub settings: Settings,
    /// Direct Xbox BLE controller status (`Unsupported` when compiled out).
    pub xbox: XboxStatus,
    /// Live Xbox BLE drive telemetry (speed limit, E-stop, throttle/turn).
    pub xbox_telemetry: XboxTelemetry,
}

/// From the rover.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum ServerMessage<'a> {
    /// A frame and its JPEG. Servers send it in two parts: [`ws::frame_head`](crate::ws::frame_head)
    /// and the JPEG straight from the camera buffer.
    Frame(FrameInfo, &'a [u8]),
    /// A cut-through fragmented stream frame (`0x04`): `Some(jpeg)` when the
    /// 1-byte trailer is [`STREAM_VALID`] (`0x00`), or `None` when aborted with
    /// [`STREAM_ABORTED`] (`0x01`).
    StreamFrame(FrameInfo, Option<&'a [u8]>),
    Status(Status),
    /// Answers a ping with its token and the device clock.
    Pong {
        token: u32,
        device_us: u64,
    },
}

impl Status {
    pub const LEN: usize = 11;

    /// Kind, RSSI (0 is unknown), fps (2 bytes), size, quality, toggle bits,
    /// Xbox BLE status, speed/E-stop flags, throttle %, turn %.
    #[must_use]
    pub fn encode(self) -> [u8; Self::LEN] {
        let fps = self.capture_fps_x10.to_le_bytes();
        let set = self.settings;
        let toggles = u8::from(set.mirror) | u8::from(set.flip) << 1 | u8::from(set.flash) << 2;
        let xbox_flags = (self.xbox_telemetry.speed_percent.min(100) & 0x7F)
            | (u8::from(self.xbox_telemetry.estop) << 7);
        let throttle = self.xbox_telemetry.throttle.clamp(-100, 100).to_le_bytes()[0];
        let turn = self.xbox_telemetry.turn.clamp(-100, 100).to_le_bytes()[0];
        [
            STATUS,
            self.rssi.unwrap_or(0).to_le_bytes()[0],
            fps[0],
            fps[1],
            set.size as u8,
            set.quality.get(),
            toggles,
            self.xbox.as_u8(),
            xbox_flags,
            throttle,
            turn,
        ]
    }
}

/// Encodes [`ServerMessage::Pong`].
#[must_use]
pub fn encode_pong(token: u32, device_us: u64) -> [u8; 16] {
    words(PONG, token, device_us)
}

impl<'a> ServerMessage<'a> {
    /// The browser's side, for tests and PC tools.
    ///
    /// # Errors
    ///
    /// [`DecodeError`] if `bytes` is not a known, complete message.
    pub fn decode(bytes: &'a [u8]) -> Result<Self, DecodeError> {
        match *bytes {
            [FRAME, _, _, _, ref rest @ ..] => {
                let (seq, captured_us, jpeg) = split_words(rest)?;
                Ok(Self::Frame(FrameInfo { seq, captured_us }, jpeg))
            }
            [STREAM_FRAME, _, _, _, ref rest @ ..] => {
                let (seq, captured_us, body) = split_words(rest)?;
                let (&trailer, jpeg) = body.split_last().ok_or(DecodeError::Short)?;
                let info = FrameInfo { seq, captured_us };
                match trailer {
                    STREAM_VALID => Ok(Self::StreamFrame(info, Some(jpeg))),
                    STREAM_ABORTED => Ok(Self::StreamFrame(info, None)),
                    _ => Err(DecodeError::Invalid),
                }
            }
            [
                STATUS,
                rssi,
                f0,
                f1,
                size,
                quality,
                toggles,
                xbox,
                xbox_flags,
                throttle,
                turn,
                ..,
            ] => {
                let speed_percent = xbox_flags & 0x7F;
                let estop = (xbox_flags & 0x80) != 0;
                let throttle = i8::from_le_bytes([throttle]);
                let turn = i8::from_le_bytes([turn]);
                if speed_percent > 100
                    || !(-100..=100).contains(&throttle)
                    || !(-100..=100).contains(&turn)
                {
                    return Err(DecodeError::Invalid);
                }
                Ok(Self::Status(Status {
                    capture_fps_x10: u16::from_le_bytes([f0, f1]),
                    rssi: Some(i8::from_le_bytes([rssi])).filter(|&rssi| rssi != 0),
                    settings: Settings {
                        size: FrameSize::from_wire(size).ok_or(DecodeError::Invalid)?,
                        quality: Quality::new(quality).ok_or(DecodeError::Invalid)?,
                        mirror: toggles & 1 != 0,
                        flip: toggles & 2 != 0,
                        flash: toggles & 4 != 0,
                    },
                    xbox: XboxStatus::from_u8(xbox),
                    xbox_telemetry: XboxTelemetry {
                        speed_percent,
                        estop,
                        throttle,
                        turn,
                    },
                }))
            }
            [PONG, _, _, _, ref rest @ ..] => {
                let (token, device_us, _) = split_words(rest)?;
                Ok(Self::Pong { token, device_us })
            }
            [] | [FRAME | STREAM_FRAME | STATUS | PONG, ..] => Err(DecodeError::Short),
            _ => Err(DecodeError::Unknown),
        }
    }
}

/// From the browser.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum ClientMessage {
    /// This frame and all before it arrived, and the page can take another.
    Ack {
        seq: u32,
    },
    /// Wants a pong with the same token.
    Ping {
        token: u32,
    },
    Set(Setting),
    /// Forward throttle and right turn, each `-DRIVE_MAX..=DRIVE_MAX`.
    Drive {
        throttle: i16,
        turn: i16,
    },
    /// Triggers an on-demand Xbox BLE scan / re-pair (`0x85`).
    XboxPair,
}

impl ClientMessage {
    pub const MAX_LEN: usize = 8;

    /// Kind, 3 zero bytes, number or two `i16`s; or kind, field, value, zero;
    /// or `XboxPair` (`[0x85, 0, 0, 0]`). The second is the length used.
    #[must_use]
    pub fn encode(self) -> ([u8; Self::MAX_LEN], usize) {
        let number = |kind, value: u32| {
            let [a, b, c, d] = value.to_le_bytes();
            ([kind, 0, 0, 0, a, b, c, d], 8)
        };
        match self {
            Self::Ack { seq } => number(ACK, seq),
            Self::Ping { token } => number(PING, token),
            Self::Set(setting) => {
                let [field, value] = setting.to_wire();
                ([SET, field, value, 0, 0, 0, 0, 0], 4)
            }
            Self::Drive { throttle, turn } => {
                let [t0, t1] = throttle.to_le_bytes();
                let [r0, r1] = turn.to_le_bytes();
                ([DRIVE, 0, 0, 0, t0, t1, r0, r1], 8)
            }
            Self::XboxPair => ([XBOX_PAIR, 0, 0, 0, 0, 0, 0, 0], 4),
        }
    }

    /// # Errors
    ///
    /// [`DecodeError`] if `bytes` is not a known, complete message.
    pub fn decode(bytes: &[u8]) -> Result<Self, DecodeError> {
        match *bytes {
            [ACK, _, _, _, a, b, c, d, ..] => Ok(Self::Ack {
                seq: u32::from_le_bytes([a, b, c, d]),
            }),
            [PING, _, _, _, a, b, c, d, ..] => Ok(Self::Ping {
                token: u32::from_le_bytes([a, b, c, d]),
            }),
            [SET, field, value, _, ..] => Setting::from_wire(field, value).map(Self::Set),
            [DRIVE, _, _, _, t0, t1, r0, r1, ..] => {
                let throttle = i16::from_le_bytes([t0, t1]);
                let turn = i16::from_le_bytes([r0, r1]);
                let range = -DRIVE_MAX..=DRIVE_MAX;
                if range.contains(&throttle) && range.contains(&turn) {
                    Ok(Self::Drive { throttle, turn })
                } else {
                    Err(DecodeError::Invalid)
                }
            }
            [XBOX_PAIR, _, _, _, ..] => Ok(Self::XboxPair),
            [] | [ACK | PING | SET | DRIVE | XBOX_PAIR, ..] => Err(DecodeError::Short),
            _ => Err(DecodeError::Unknown),
        }
    }
}

fn words(kind: u8, word: u32, long: u64) -> [u8; 16] {
    let mut out = [0; 16];
    out[0] = kind;
    out[4..8].copy_from_slice(&word.to_le_bytes());
    out[8..].copy_from_slice(&long.to_le_bytes());
    out
}

fn split_words(bytes: &[u8]) -> Result<(u32, u64, &[u8]), DecodeError> {
    let (word, rest) = bytes.split_first_chunk().ok_or(DecodeError::Short)?;
    let (long, rest) = rest.split_first_chunk().ok_or(DecodeError::Short)?;
    Ok((u32::from_le_bytes(*word), u64::from_le_bytes(*long), rest))
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec::Vec;

    use super::*;

    const STATUS_SAMPLE: Status = Status {
        capture_fps_x10: 253,
        rssi: Some(-57),
        settings: Settings {
            size: FrameSize::Uxga,
            quality: Quality::new(40).unwrap(),
            mirror: true,
            flip: false,
            flash: true,
        },
        xbox: XboxStatus::Connected,
        xbox_telemetry: XboxTelemetry {
            speed_percent: 60,
            estop: true,
            throttle: 45,
            turn: -25,
        },
    };

    /// The page reads and writes these offsets by hand, so the bytes are
    /// spelled out here.
    #[test]
    fn wire_layout() {
        assert_eq!(
            FrameInfo {
                seq: 0x0403_0201,
                captured_us: 0x0c0b_0a09_0807_0605
            }
            .encode(),
            [1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
        );
        assert_eq!(
            FrameInfo {
                seq: 0x0403_0201,
                captured_us: 0x0c0b_0a09_0807_0605
            }
            .encode_stream(),
            [4, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
        );
        assert_eq!(
            STATUS_SAMPLE.encode(),
            [2, 199, 253, 0, 4, 40, 0b101, 4, 0x80 | 60, 45, (-25i8).to_le_bytes()[0]]
        );
        assert_eq!(
            encode_pong(1, 2),
            [3, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            ClientMessage::decode(&[0x81, 0, 0, 0, 1, 2, 0, 0]),
            Ok(ClientMessage::Ack { seq: 0x201 })
        );
        assert_eq!(
            ClientMessage::decode(&[0x82, 0, 0, 0, 1, 2, 0, 0]),
            Ok(ClientMessage::Ping { token: 0x201 })
        );
        assert_eq!(
            ClientMessage::decode(&[0x83, 4, 1, 0]),
            Ok(ClientMessage::Set(Setting::Flash(true)))
        );
        assert_eq!(
            ClientMessage::Drive {
                throttle: 600,
                turn: -450
            }
            .encode(),
            ([0x84, 0, 0, 0, 0x58, 0x02, 0x3e, 0xfe], 8)
        );
        assert_eq!(
            ClientMessage::decode(&[0x84, 0, 0, 0, 0x58, 0x02, 0x3e, 0xfe]),
            Ok(ClientMessage::Drive {
                throttle: 600,
                turn: -450
            })
        );
        assert_eq!(ClientMessage::XboxPair.encode(), ([0x85, 0, 0, 0, 0, 0, 0, 0], 4));
        assert_eq!(
            ClientMessage::decode(&[0x85, 0, 0, 0]),
            Ok(ClientMessage::XboxPair)
        );
    }

    #[test]
    fn messages_survive_the_round_trip() {
        for message in [
            ClientMessage::Ack { seq: u32::MAX },
            ClientMessage::Ping { token: 7 },
            ClientMessage::Set(Setting::Size(FrameSize::Xga)),
            ClientMessage::Set(Setting::Quality(Quality::new(4).unwrap())),
            ClientMessage::Set(Setting::Mirror(true)),
            ClientMessage::Set(Setting::Flip(false)),
            ClientMessage::Set(Setting::Flash(true)),
            ClientMessage::Drive {
                throttle: 0,
                turn: 0,
            },
            ClientMessage::Drive {
                throttle: DRIVE_MAX,
                turn: -DRIVE_MAX,
            },
            ClientMessage::Drive {
                throttle: -DRIVE_MAX,
                turn: DRIVE_MAX,
            },
            ClientMessage::XboxPair,
        ] {
            let (bytes, len) = message.encode();
            assert_eq!(ClientMessage::decode(&bytes[..len]), Ok(message));
        }
        let info = FrameInfo {
            seq: 9,
            captured_us: u64::MAX,
        };
        let mut frame = Vec::from(info.encode());
        frame.extend([0xff, 0xd8]);
        for (bytes, message) in [
            (&frame[..], ServerMessage::Frame(info, &[0xff, 0xd8])),
            (
                &STATUS_SAMPLE.encode(),
                ServerMessage::Status(STATUS_SAMPLE),
            ),
            (
                &encode_pong(3, 4),
                ServerMessage::Pong {
                    token: 3,
                    device_us: 4,
                },
            ),
        ] {
            assert_eq!(ServerMessage::decode(bytes), Ok(message));
        }
    }

    #[test]
    fn cut_messages_are_short_at_every_length() {
        for message in [
            ClientMessage::Ack { seq: 1 },
            ClientMessage::Set(Setting::Flip(true)),
            ClientMessage::Drive {
                throttle: 600,
                turn: -600,
            },
            ClientMessage::XboxPair,
        ] {
            let (bytes, len) = message.encode();
            for cut in 0..len {
                assert_eq!(
                    ClientMessage::decode(&bytes[..cut]),
                    Err(DecodeError::Short)
                );
            }
        }
        let info = FrameInfo {
            seq: 1,
            captured_us: 1,
        };
        for bytes in [
            &info.encode()[..],
            &STATUS_SAMPLE.encode(),
            &encode_pong(1, 1),
        ] {
            for cut in 0..bytes.len() {
                assert_eq!(
                    ServerMessage::decode(&bytes[..cut]),
                    Err(DecodeError::Short)
                );
            }
        }
    }

    #[test]
    fn values_outside_the_range_never_reach_the_sensor() {
        for (field, value) in [(0, 5), (1, 3), (1, 41), (2, 2), (3, 255), (4, 2)] {
            assert_eq!(
                ClientMessage::decode(&[0x83, field, value, 0]),
                Err(DecodeError::Invalid)
            );
        }
        assert_eq!(
            ClientMessage::decode(&[0x83, 5, 0, 0]),
            Err(DecodeError::Unknown)
        );
        for (throttle, turn) in [
            (DRIVE_MAX + 1, 0),
            (-DRIVE_MAX - 1, 0),
            (0, DRIVE_MAX + 1),
            (0, -DRIVE_MAX - 1),
            (i16::MAX, 0),
            (0, i16::MIN),
            (i16::MIN, i16::MAX),
        ] {
            let [t0, t1] = throttle.to_le_bytes();
            let [r0, r1] = turn.to_le_bytes();
            assert_eq!(
                ClientMessage::decode(&[0x84, 0, 0, 0, t0, t1, r0, r1]),
                Err(DecodeError::Invalid)
            );
        }
        assert_eq!(
            ClientMessage::decode(&[0x90, 0, 0, 0]),
            Err(DecodeError::Unknown)
        );
    }

    #[test]
    fn an_unknown_signal_is_not_zero_dbm() {
        let status = Status {
            rssi: None,
            ..STATUS_SAMPLE
        };
        assert_eq!(
            ServerMessage::decode(&status.encode()),
            Ok(ServerMessage::Status(status))
        );
    }

    #[test]
    fn status_byte_7_encodes_and_decodes_xbox_status() {
        for (raw, expected) in [
            (0, XboxStatus::Unsupported),
            (1, XboxStatus::Idle),
            (2, XboxStatus::Scanning),
            (3, XboxStatus::Connecting),
            (4, XboxStatus::Connected),
            (99, XboxStatus::Unsupported),
        ] {
            let mut raw_bytes = STATUS_SAMPLE.encode();
            raw_bytes[7] = raw;
            let Ok(ServerMessage::Status(decoded)) = ServerMessage::decode(&raw_bytes) else {
                panic!("expected Status");
            };
            assert_eq!(decoded.xbox, expected);
        }
        for variant in [
            XboxStatus::Unsupported,
            XboxStatus::Idle,
            XboxStatus::Scanning,
            XboxStatus::Connecting,
            XboxStatus::Connected,
        ] {
            let status = Status {
                xbox: variant,
                ..STATUS_SAMPLE
            };
            let encoded = status.encode();
            assert_eq!(encoded[7], variant.as_u8());
            assert_eq!(ServerMessage::decode(&encoded), Ok(ServerMessage::Status(status)));
        }
        for (idx, bad) in [
            (8, 101),
            (9, 101u8),
            (9, (-101i8) as u8),
            (10, 101u8),
            (10, (-101i8) as u8),
        ] {
            let mut raw = STATUS_SAMPLE.encode();
            raw[idx] = bad;
            assert_eq!(ServerMessage::decode(&raw), Err(DecodeError::Invalid));
        }
        let mut raw_estop_max = STATUS_SAMPLE.encode();
        raw_estop_max[8] = 0x80 | 100;
        raw_estop_max[9] = 100;
        raw_estop_max[10] = (-100i8) as u8;
        assert_eq!(
            ServerMessage::decode(&raw_estop_max),
            Ok(ServerMessage::Status(Status {
                xbox_telemetry: XboxTelemetry {
                    speed_percent: 100,
                    estop: true,
                    throttle: 100,
                    turn: -100,
                },
                ..STATUS_SAMPLE
            }))
        );
    }

    #[test]
    fn stream_frame_decodes_valid_and_aborted_trailers() {
        let info = FrameInfo {
            seq: 17,
            captured_us: 987_654,
        };
        let mut valid = Vec::from(info.encode_stream());
        valid.extend([0xff, 0xd8, 0x11, 0xff, 0xd9, STREAM_VALID]);
        assert_eq!(
            ServerMessage::decode(&valid),
            Ok(ServerMessage::StreamFrame(
                info,
                Some(&[0xff, 0xd8, 0x11, 0xff, 0xd9])
            ))
        );

        let mut aborted = Vec::from(info.encode_stream());
        aborted.extend([0xff, 0xd8, 0x11, STREAM_ABORTED]);
        assert_eq!(
            ServerMessage::decode(&aborted),
            Ok(ServerMessage::StreamFrame(info, None))
        );

        let mut bad_trailer = Vec::from(info.encode_stream());
        bad_trailer.push(0x02);
        assert_eq!(
            ServerMessage::decode(&bad_trailer),
            Err(DecodeError::Invalid)
        );

        // Fewer than 17 bytes (missing the 1-byte trailer) is Short.
        let header_only = info.encode_stream();
        for cut in 0..=header_only.len() {
            assert_eq!(
                ServerMessage::decode(&header_only[..cut]),
                Err(DecodeError::Short)
            );
        }
    }
}
