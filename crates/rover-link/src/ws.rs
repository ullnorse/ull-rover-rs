//! Rover WebSocket framing and client-message receiver wrappers built on
//! [`ull_esp_core::ws`].

pub use ull_esp_core::ws::{CONTROL_MAX_PAYLOAD, Error, FILLER, Frame, Head, Opcode, Packet};

pub use crate::message::{STREAM_ABORTED, STREAM_VALID};
use crate::message::{ClientMessage, FrameInfo, encode_pong};

/// 1-byte validity trailer appended at the end of a completed `0x04` stream
/// frame (`FIN=1, opcode=Continue`).
pub const STREAM_VALID_TRAILER: [u8; 1] = [STREAM_VALID];

/// Complete final fragment (`FIN=1, opcode=Continue`, 1-byte payload `0x01`)
/// terminating an aborted `0x04` stream frame cleanly so the WebSocket remains
/// valid for subsequent messages.
pub const STREAM_ABORT_FINAL: [u8; 3] = [0x80, 0x01, STREAM_ABORTED];

/// Unmasked binary WebSocket header + 16-byte `0x01` [`FrameInfo`] prefix to
/// write ahead of `jpeg_len` bytes of JPEG (`FIN=1, opcode=Binary`).
#[must_use]
pub fn frame_head(info: FrameInfo, jpeg_len: usize) -> Head {
    ull_esp_core::ws::binary_head_with_prefix(&info.encode(), jpeg_len)
}

/// Opening fragment header + 16-byte `0x04` [`FrameInfo`] prefix
/// (`FIN=0, opcode=Binary`) to write ahead of the initial `chunk_len` JPEG bytes.
#[must_use]
pub fn stream_start_head(info: FrameInfo, chunk_len: usize) -> Head {
    ull_esp_core::ws::fragment_start_head_with_prefix(&info.encode_stream(), chunk_len)
}

/// Middle continuation fragment header (`FIN=0, opcode=Continue`) to write
/// ahead of `chunk_len` middle JPEG bytes.
#[must_use]
pub fn stream_chunk_head(chunk_len: usize) -> Head {
    ull_esp_core::ws::fragment_continue_head(chunk_len)
}

/// Final continuation fragment header (`FIN=1, opcode=Continue`) to write ahead
/// of `tail_len` remaining JPEG bytes plus the 1-byte validity trailer
/// ([`STREAM_VALID_TRAILER`] or `[STREAM_ABORTED]`).
#[must_use]
pub fn stream_end_head(tail_len: usize) -> Head {
    ull_esp_core::ws::fragment_end_head(tail_len + STREAM_VALID_TRAILER.len())
}

/// Unmasked binary WebSocket frame encoding [`ServerMessage::Status`](crate::ServerMessage::Status) (`0x02`).
#[must_use]
pub fn status(status: crate::Status) -> Packet {
    ull_esp_core::ws::binary_packet(&status.encode())
}

/// Unmasked binary WebSocket frame encoding [`ServerMessage::Pong`](crate::ServerMessage::Pong) (`0x03`).
#[must_use]
pub fn pong(token: u32, device_us: u64) -> Packet {
    ull_esp_core::ws::binary_packet(&encode_pong(token, device_us))
}

/// Decodes a binary WebSocket message payload into a [`ClientMessage`],
/// returning `None` for unknown, truncated, or out-of-range messages that the
/// server skips without closing the connection.
#[must_use]
pub fn decode_binary(payload: &[u8]) -> Option<ClientMessage> {
    ClientMessage::decode(payload).ok()
}

/// Maps one [`ull_esp_core::ws::Frame`] into a rover [`Event`], or `Ok(None)`
/// when a binary frame carries a skipped message kind.
///
/// # Errors
///
/// Returns [`Error::Unsupported`] for text frames, which the rover protocol
/// does not use.
pub fn decode_frame(frame: Frame<'_>) -> Result<Option<Event>, Error> {
    match frame {
        Frame::Binary(payload) => Ok(decode_binary(payload).map(Event::Message)),
        Frame::Ping(reply) => Ok(Some(Event::Reply(reply))),
        Frame::Close(reply) => Ok(Some(Event::Close(reply))),
        Frame::Text(_) => Err(Error::Unsupported),
    }
}

/// One decoded client action from [`Receiver::next`] or [`decode_frame`].
#[derive(Debug, Clone, Eq, PartialEq)]
pub enum Event {
    Message(ClientMessage),
    /// Write this `Pong` control reply to the WebSocket peer.
    Reply(Packet),
    /// Write this `Close` control reply, then close the connection.
    Close(Packet),
}

/// Streaming client-frame receiver yielding rover [`Event`]s, backed by
/// [`ull_esp_core::ws::Receiver`].
#[derive(Debug, Default)]
pub struct Receiver(ull_esp_core::ws::Receiver);

impl Receiver {
    #[must_use]
    pub const fn new() -> Self {
        Self(ull_esp_core::ws::Receiver::new())
    }

    /// Free buffer space to read socket bytes into.
    #[must_use]
    pub fn space(&mut self) -> &mut [u8] {
        self.0.space()
    }

    /// Reports that `count` bytes were written at the start of [`space`](Self::space).
    pub fn advance(&mut self, count: usize) {
        self.0.advance(count);
    }

    /// Returns the next decoded [`Event`], or `Ok(None)` when more bytes are
    /// needed. Unknown binary message kinds are skipped.
    ///
    /// # Errors
    ///
    /// [`Error`] if the client breaks the WebSocket or rover framing protocol.
    #[expect(clippy::should_implement_trait, reason = "it fails and it waits")]
    pub fn next(&mut self) -> Result<Option<Event>, Error> {
        loop {
            match self.0.next_frame() {
                Ok(Some(frame)) => {
                    if let Some(event) = decode_frame(frame)? {
                        return Ok(Some(event));
                    }
                }
                Ok(None) => return Ok(None),
                Err(Error::InvalidUtf8) => return Err(Error::Unsupported),
                Err(err) => return Err(err),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec::Vec;

    use ull_esp_core::ws::FrameHeader;

    use super::*;
    use crate::message::{ServerMessage, Setting};

    fn client_frame(first: u8, body: &[u8]) -> Vec<u8> {
        let mask = [0x12, 0x34, 0x56, 0x78];
        let mut out = std::vec![first, 0x80 | body.len() as u8];
        out.extend(mask);
        out.extend(body.iter().zip(mask.iter().cycle()).map(|(b, m)| b ^ m));
        out
    }

    fn feed(receiver: &mut Receiver, bytes: &[u8]) {
        receiver.space()[..bytes.len()].copy_from_slice(bytes);
        receiver.advance(bytes.len());
    }

    #[test]
    fn receiver_decodes_rover_messages_skips_unknown_and_rejects_text() {
        let mut receiver = Receiver::new();
        // Unknown and empty binary payloads are skipped cleanly.
        feed(&mut receiver, &client_frame(0x82, &[0x90, 1, 2, 3]));
        feed(&mut receiver, &client_frame(0x82, &[]));
        let (drive_bytes, drive_len) = ClientMessage::Drive {
            throttle: 600,
            turn: -300,
        }
        .encode();
        feed(&mut receiver, &client_frame(0x82, &drive_bytes[..drive_len]));
        let (set_bytes, set_len) = ClientMessage::Set(Setting::Flash(true)).encode();
        feed(&mut receiver, &client_frame(0x82, &set_bytes[..set_len]));
        feed(&mut receiver, &client_frame(0x89, b"ping"));
        feed(&mut receiver, &client_frame(0x88, &[0x03, 0xe8]));

        assert_eq!(
            receiver.next(),
            Ok(Some(Event::Message(ClientMessage::Drive {
                throttle: 600,
                turn: -300,
            })))
        );
        assert_eq!(
            receiver.next(),
            Ok(Some(Event::Message(ClientMessage::Set(Setting::Flash(true)))))
        );
        assert!(matches!(receiver.next(), Ok(Some(Event::Reply(p))) if *p == *b"\x8a\x04ping"));
        assert!(matches!(
            receiver.next(),
            Ok(Some(Event::Close(p))) if *p == [0x88, 2, 0x03, 0xe8]
        ));
        assert_eq!(receiver.next(), Ok(None));

        for text in [&client_frame(0x81, b"hi"), &client_frame(0x81, &[0xff])] {
            let mut rx = Receiver::new();
            feed(&mut rx, text);
            assert_eq!(rx.next(), Err(Error::Unsupported));
        }
    }

    #[test]
    fn server_frame_wrappers_encode_0x01_0x02_0x03_and_0x04() {
        let info = FrameInfo {
            seq: 42,
            captured_us: 123_456_789,
        };
        // Unfragmented 0x01 frame across 7-bit, 16-bit, and 64-bit WS lengths.
        for jpeg_len in [0, 109, 110, 65_520] {
            let mut wire = Vec::from(&*frame_head(info, jpeg_len));
            wire.resize(wire.len() + jpeg_len, 0xaa);
            let (hdr, start) = FrameHeader::parse(&wire).unwrap().unwrap();
            assert!(hdr.fin && hdr.opcode == Opcode::Binary && hdr.mask_key.is_none());
            assert_eq!(
                ServerMessage::decode(&wire[start..]),
                Ok(ServerMessage::Frame(info, &wire[start + FrameInfo::LEN..]))
            );
        }

        // Cut-through 0x04 fragments + valid/abort trailers, plus Status (0x02) & Pong (0x03).
        let jpeg = [0xff, 0xd8, 1, 2, 3, 4, 0xff, 0xd9];
        let mut msg = Vec::new();
        let h0 = stream_start_head(info, 3);
        assert_eq!(h0[0], 0x02);
        let (_, s0) = FrameHeader::parse(&h0).unwrap().unwrap();
        msg.extend_from_slice(&h0[s0..]);
        msg.extend_from_slice(&jpeg[..3]);

        let h1 = stream_chunk_head(3);
        assert_eq!(h1[0], 0x00);
        msg.extend_from_slice(&jpeg[3..6]);

        let h2 = stream_end_head(2);
        assert_eq!(h2[0], 0x80);
        let (end_hdr, _) = FrameHeader::parse(&h2).unwrap().unwrap();
        assert_eq!(end_hdr.payload_len, 3);
        msg.extend_from_slice(&jpeg[6..]);
        msg.extend_from_slice(&STREAM_VALID_TRAILER);
        assert_eq!(
            ServerMessage::decode(&msg),
            Ok(ServerMessage::StreamFrame(info, Some(&jpeg)))
        );

        assert_eq!(STREAM_ABORT_FINAL, [0x80, 0x01, 0x01]);
        let pong_pkt = pong(7, 500);
        let (_, ps) = FrameHeader::parse(&pong_pkt).unwrap().unwrap();
        assert_eq!(
            ServerMessage::decode(&pong_pkt[ps..]),
            Ok(ServerMessage::Pong {
                token: 7,
                device_us: 500
            })
        );

        let st = crate::Status {
            capture_fps_x10: 250,
            rssi: Some(-55),
            settings: crate::Settings::default(),
            xbox: crate::XboxStatus::Scanning,
            xbox_telemetry: crate::XboxTelemetry {
                speed_percent: 70,
                estop: false,
                throttle: -35,
                turn: 80,
            },
        };
        let status_pkt = status(st);
        let (_, ss) = FrameHeader::parse(&status_pkt).unwrap().unwrap();
        assert_eq!(
            ServerMessage::decode(&status_pkt[ss..]),
            Ok(ServerMessage::Status(st))
        );
    }
}
