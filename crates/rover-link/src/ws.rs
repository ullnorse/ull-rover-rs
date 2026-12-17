//! The WebSocket layer (RFC 6455), server side. Header parsing and masking
//! come from `edge-ws`; here are the limits and the order of calls.

use edge_ws::{FrameHeader, FrameType};

use crate::message::{ClientMessage, DecodeError, FrameInfo};

/// Payload limit for what a client sends. It is also the RFC's limit for
/// control frames, and no client message comes near it.
const MAX_PAYLOAD: usize = 125;
/// Header, mask and payload of the longest accepted frame.
const MAX_FRAME: usize = 2 + 4 + MAX_PAYLOAD;

/// A complete frame to write to the socket; dereferences to its bytes.
#[derive(Debug, Clone)]
pub struct Packet {
    bytes: [u8; 2 + MAX_PAYLOAD],
    len: usize,
}

impl Packet {
    fn new(kind: FrameType, body: &[u8], payload_len: u64) -> Self {
        let mut bytes = [0; 2 + MAX_PAYLOAD];
        let header = FrameHeader {
            frame_type: kind,
            payload_len,
            mask_key: None,
        };
        // The longest header is 10 bytes. A longer `body` than fits would
        // break the stream, so callers stay within MAX_PAYLOAD.
        let start = header.serialize(&mut bytes).unwrap_or(0);
        let len = bytes.len().min(start + body.len());
        bytes[start..len].copy_from_slice(&body[..len - start]);
        Self { bytes, len }
    }
}

impl core::ops::Deref for Packet {
    type Target = [u8];

    fn deref(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

/// A pong nobody asked for. A receiver ignores it (RFC 6455, section 5.5.3),
/// so it can go between two messages just to have something on the way.
pub const FILLER: [u8; 2] = [0x8A, 0];

/// The bytes to write before `jpeg_len` bytes of JPEG.
#[must_use]
pub fn frame_head(info: FrameInfo, jpeg_len: usize) -> Packet {
    let payload_len = FrameInfo::LEN as u64 + jpeg_len as u64;
    Packet::new(FrameType::Binary(false), &info.encode(), payload_len)
}

/// A status message.
#[must_use]
pub fn status(status: crate::Status) -> Packet {
    binary(&status.encode())
}

/// The answer to [`ClientMessage::Ping`].
#[must_use]
pub fn pong(token: u32, device_us: u64) -> Packet {
    binary(&crate::message::encode_pong(token, device_us))
}

fn binary(body: &[u8]) -> Packet {
    Packet::new(FrameType::Binary(false), body, body.len() as u64)
}

/// What a client sent.
#[derive(Debug, Clone)]
pub enum Event {
    Message(ClientMessage),
    /// Write this answer to a ping of the WebSocket layer.
    Reply(Packet),
    /// Write this answer, then close the connection.
    Close(Packet),
}

/// The client broke the protocol; close the connection.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum Error {
    /// Not a valid frame header.
    Header,
    /// Client frames must be masked.
    Unmasked,
    /// More than 125 bytes.
    TooLong,
    /// Fragmented or text. The page sends neither, and browsers do not
    /// fragment messages this short.
    Unsupported,
}

/// Collects bytes from the socket and takes client messages out of them.
///
/// Read into [`space`](Self::space), report the count to
/// [`advance`](Self::advance), then call [`next`](Self::next) until it returns
/// `None`.
#[derive(Debug)]
pub struct Receiver {
    buf: [u8; 2 * MAX_FRAME],
    pos: usize,
    len: usize,
}

impl Default for Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Receiver {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [0; 2 * MAX_FRAME],
            pos: 0,
            len: 0,
        }
    }

    /// Free space to read into. Never empty once `next` has returned `None`.
    #[must_use]
    pub fn space(&mut self) -> &mut [u8] {
        if self.pos == self.len {
            self.pos = 0;
            self.len = 0;
        } else if self.pos > 0 && self.buf.len() - self.len < MAX_FRAME {
            self.buf.copy_within(self.pos..self.len, 0);
            self.len -= self.pos;
            self.pos = 0;
        }
        &mut self.buf[self.len..]
    }

    /// `count` bytes were written to the start of [`space`](Self::space).
    pub fn advance(&mut self, count: usize) {
        self.len = self.buf.len().min(self.len + count);
    }

    /// The next event, or `None` when more bytes are needed. Messages this
    /// version does not know are skipped.
    ///
    /// # Errors
    ///
    /// [`Error`] if the stream cannot be followed any further.
    #[expect(clippy::should_implement_trait, reason = "it fails and it waits")]
    pub fn next(&mut self) -> Result<Option<Event>, Error> {
        loop {
            let unread = &self.buf[self.pos..self.len];
            let (header, start) = match FrameHeader::deserialize(unread) {
                Ok(parsed) => parsed,
                Err(edge_ws::Error::Incomplete(_)) => return Ok(None),
                Err(_) => return Err(Error::Header),
            };
            let Some(mask_key) = header.mask_key else {
                return Err(Error::Unmasked);
            };
            let payload_len = usize::try_from(header.payload_len)
                .ok()
                .filter(|&len| len <= MAX_PAYLOAD)
                .ok_or(Error::TooLong)?;
            // RFC 6455 §5.2 requires the minimal payload length encoding:
            // masked frames with payload <= 125 bytes always have a 6-byte header.
            if start != 6 {
                return Err(Error::Header);
            }
            let end = start + payload_len;
            if end > unread.len() {
                return Ok(None);
            }
            let payload_start = self.pos + start;
            let payload_end = self.pos + end;
            self.pos = payload_end;
            if self.pos == self.len {
                self.pos = 0;
                self.len = 0;
            }
            let payload = &mut self.buf[payload_start..payload_end];
            unmask_in_place(payload, mask_key);

            let reply = |kind, body: &[u8]| Packet::new(kind, body, body.len() as u64);
            match header.frame_type {
                FrameType::Binary(false) => match ClientMessage::decode(payload) {
                    Ok(message) => return Ok(Some(Event::Message(message))),
                    Err(DecodeError::Short | DecodeError::Unknown | DecodeError::Invalid) => {}
                },
                FrameType::Ping => {
                    return Ok(Some(Event::Reply(reply(FrameType::Pong, payload))));
                }
                FrameType::Close => {
                    // Echo the status code only, as RFC 6455 section 5.5.1
                    // suggests.
                    let code = &payload[..if payload_len < 2 { 0 } else { 2 }];
                    return Ok(Some(Event::Close(reply(FrameType::Close, code))));
                }
                FrameType::Pong => {}
                FrameType::Binary(true) | FrameType::Text(_) | FrameType::Continue(_) => {
                    return Err(Error::Unsupported);
                }
            }
        }
    }
}

fn unmask_in_place(payload: &mut [u8], mask_key: u32) {
    let mask_bytes = mask_key.to_be_bytes();
    let mask_word = u32::from_ne_bytes(mask_bytes);
    let (chunks, tail) = payload.as_chunks_mut::<4>();
    for chunk in chunks {
        *chunk = (u32::from_ne_bytes(*chunk) ^ mask_word).to_ne_bytes();
    }
    for (byte, mask) in tail.iter_mut().zip(mask_bytes) {
        *byte ^= mask;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec::Vec;

    use super::*;
    use crate::message::{ServerMessage, Setting};

    /// A frame as a browser sends it.
    fn client_frame(first: u8, body: &[u8]) -> Vec<u8> {
        let mask = [0x12, 0x34, 0x56, 0x78];
        let mut out = std::vec![first, 0x80 | body.len() as u8];
        out.extend(mask);
        out.extend(body.iter().zip(mask.iter().cycle()).map(|(b, m)| b ^ m));
        out
    }

    fn message_frame(message: ClientMessage) -> Vec<u8> {
        let (bytes, len) = message.encode();
        client_frame(0x82, &bytes[..len])
    }

    fn feed(receiver: &mut Receiver, bytes: &[u8]) {
        receiver.space()[..bytes.len()].copy_from_slice(bytes);
        receiver.advance(bytes.len());
    }

    fn message(receiver: &mut Receiver) -> Option<ClientMessage> {
        match receiver.next().expect("valid stream") {
            Some(Event::Message(message)) => Some(message),
            None => None,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn frames_arrive_in_any_pieces() {
        let sent = [
            ClientMessage::Ping { token: 1 },
            ClientMessage::Set(Setting::Mirror(true)),
            ClientMessage::Drive {
                throttle: 600,
                turn: -300,
            },
            ClientMessage::Ack { seq: 2 },
        ];
        let stream: Vec<u8> = sent.iter().flat_map(|&m| message_frame(m)).collect();
        for piece in 1..=stream.len() {
            let mut receiver = Receiver::new();
            let mut got = Vec::new();
            for bytes in stream.chunks(piece) {
                feed(&mut receiver, bytes);
                got.extend(core::iter::from_fn(|| message(&mut receiver)));
            }
            assert_eq!(got, sent, "pieces of {piece}");
        }
    }

    #[test]
    fn messages_of_a_newer_page_are_skipped() {
        let mut receiver = Receiver::new();
        feed(&mut receiver, &client_frame(0x82, &[0x90, 1, 2, 3]));
        feed(&mut receiver, &client_frame(0x82, &[]));
        feed(&mut receiver, &message_frame(ClientMessage::Ack { seq: 2 }));
        assert_eq!(message(&mut receiver), Some(ClientMessage::Ack { seq: 2 }));
    }

    #[test]
    fn broken_streams_are_refused() {
        let cases: [(&[u8], Error); 7] = [
            (&[0x82, 0x04], Error::Unmasked),
            (&[0xf2, 0x84], Error::Header),
            (&[0x83, 0x84], Error::Header),
            (&[0x82, 0xfe, 0xff, 0xff, 0, 0, 0, 0], Error::TooLong),
            (
                &[
                    0x82, 0xff, 255, 255, 255, 255, 255, 255, 255, 255, 0, 0, 0, 0,
                ],
                Error::TooLong,
            ),
            (&client_frame(0x02, &[0x81]), Error::Unsupported),
            (&client_frame(0x81, b"hi"), Error::Unsupported),
        ];
        for (bytes, error) in cases {
            let mut receiver = Receiver::new();
            feed(&mut receiver, bytes);
            assert_eq!(receiver.next().expect_err("refused"), error, "{bytes:02x?}");
        }
    }

    #[test]
    fn non_minimal_extended_lengths_are_refused() {
        // 16-bit extended length (126) encoding 4 bytes of payload.
        let len16 = [0x82, 0xfe, 0x00, 0x04, 0x12, 0x34, 0x56, 0x78, 0, 0, 0, 0];
        let mut receiver = Receiver::new();
        feed(&mut receiver, &len16);
        assert_eq!(receiver.next().expect_err("non-minimal 16-bit"), Error::Header);

        // 64-bit extended length (127) encoding 125 bytes of payload.
        let mut len64 = std::vec![0x82, 0xff, 0, 0, 0, 0, 0, 0, 0, 125, 0x12, 0x34, 0x56, 0x78];
        len64.resize(len64.len() + 125, 0);
        let mut receiver = Receiver::new();
        feed(&mut receiver, &len64);
        assert_eq!(receiver.next().expect_err("non-minimal 64-bit"), Error::Header);
    }

    /// The receiver must always make room, or a reader would spin on an
    /// empty buffer.
    #[test]
    fn random_bytes_neither_panic_nor_fill_the_buffer() {
        let mut state = 1_u32;
        for _ in 0..20_000 {
            let mut receiver = Receiver::new();
            for _ in 0..4 {
                let space = receiver.space();
                assert!(!space.is_empty());
                let mut count = 0;
                for byte in space.iter_mut() {
                    state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    *byte = (state >> 24) as u8;
                    count += 1;
                }
                // Start like a real frame, to get past the header.
                if state & 1 == 0 {
                    space[0] = 0x82;
                    space[1] |= 0x80;
                }
                receiver.advance(count);
                let failed = loop {
                    match receiver.next() {
                        Ok(Some(_)) => {}
                        Ok(None) => break false,
                        Err(_) => break true,
                    }
                };
                if failed {
                    break;
                }
            }
        }
    }

    #[test]
    fn control_frames_get_their_answers() {
        let mut receiver = Receiver::new();
        let long = [7; 125];
        feed(&mut receiver, &client_frame(0x89, &long));
        let Ok(Some(Event::Reply(pong))) = receiver.next() else {
            panic!("no pong");
        };
        assert_eq!(pong[..2], [0x8a, 125]);
        assert_eq!(pong[2..], long);

        feed(&mut receiver, &client_frame(0x88, &[0x03, 0xe9, b'x']));
        let Ok(Some(Event::Close(close))) = receiver.next() else {
            panic!("no close");
        };
        assert_eq!(*close, [0x88, 2, 0x03, 0xe9]);
    }

    #[test]
    fn pipelined_and_partial_frames_advance_and_compact_cursor() {
        // Fill a single read with many pipelined frames plus a partial trailing frame,
        // repeated across hundreds of reads to exercise cursor advance, reset, and tail compaction.
        let batch = [
            ClientMessage::Drive {
                throttle: 800,
                turn: 0,
            },
            ClientMessage::Ack { seq: 41 },
            ClientMessage::Ping { token: 99 },
            ClientMessage::Set(Setting::Flash(true)),
            ClientMessage::Drive {
                throttle: 0,
                turn: 0,
            },
        ];
        let mut wire = Vec::new();
        for round in 0..40_u32 {
            for &msg in &batch {
                wire.extend(message_frame(msg));
            }
            // Add a WS Ping with variable payload (0..=125 bytes) to test all 4-byte tail alignments 0..4.
            let len = (round as usize * 17) % (MAX_PAYLOAD + 1);
            let ping_body: Vec<u8> = (0..len).map(|i| (i as u8).wrapping_mul(37)).collect();
            wire.extend(client_frame(0x89, &ping_body));
        }

        for chunk_size in [7, 19, 64, 131, 200] {
            let mut receiver = Receiver::new();
            let mut cursor = 0;
            let mut msgs = 0_usize;
            let mut pongs = 0_usize;
            while cursor < wire.len() {
                let space = receiver.space();
                assert!(!space.is_empty());
                let take = space.len().min(chunk_size).min(wire.len() - cursor);
                space[..take].copy_from_slice(&wire[cursor..cursor + take]);
                receiver.advance(take);
                cursor += take;
                while let Some(event) = receiver.next().expect("valid stream") {
                    match event {
                        Event::Message(_) => msgs += 1,
                        Event::Reply(pkt) => {
                            assert_eq!(pkt[0], 0x8a);
                            pongs += 1;
                        }
                        Event::Close(_) => panic!("unexpected close"),
                    }
                }
            }
            assert_eq!(msgs, 40 * batch.len(), "chunk {chunk_size}");
            assert_eq!(pongs, 40, "chunk {chunk_size}");
        }
    }

    #[test]
    fn a_frame_head_announces_the_jpeg_behind_it() {
        let info = FrameInfo {
            seq: 5,
            captured_us: 6,
        };
        for jpeg_len in [0, 109, 110, 65_519, 65_520, 200_000] {
            let mut wire = Vec::from(&*frame_head(info, jpeg_len));
            wire.resize(wire.len() + jpeg_len, 0xaa);
            let (header, start) = FrameHeader::deserialize(&wire).expect("header");
            assert_eq!(header.frame_type, FrameType::Binary(false));
            assert_eq!(header.payload_len as usize, wire.len() - start);
            assert_eq!(
                ServerMessage::decode(&wire[start..]),
                Ok(ServerMessage::Frame(info, &wire[wire.len() - jpeg_len..]))
            );
        }
    }
}
