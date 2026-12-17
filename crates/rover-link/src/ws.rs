//! The WebSocket layer (RFC 6455), server side. Header parsing and masking
//! come from `edge-ws`; here are the limits and the order of calls.

use edge_ws::{FrameHeader, FrameType};

use crate::message::{ClientMessage, DecodeError, FrameInfo, STREAM_ABORTED, STREAM_VALID};

/// Payload limit for what a client sends. It is also the RFC's limit for
/// control frames, and no client message comes near it.
const MAX_PAYLOAD: usize = 125;
/// Header, mask and payload of the longest accepted frame.
const MAX_FRAME: usize = 2 + 4 + MAX_PAYLOAD;
/// Longest WebSocket frame header (10 bytes) plus 16-byte `FrameInfo`.
const MAX_HEAD: usize = 10 + FrameInfo::LEN;

/// A frame header (and optional [`FrameInfo`] prefix) to write ahead of a JPEG
/// slice or fragment; dereferences to its bytes.
#[derive(Debug, Copy, Clone)]
pub struct Head {
    bytes: [u8; MAX_HEAD],
    len: u8,
}

impl Head {
    fn new(kind: FrameType, prefix: &[u8], payload_len: u64) -> Self {
        let mut bytes = [0; MAX_HEAD];
        let header = FrameHeader {
            frame_type: kind,
            payload_len,
            mask_key: None,
        };
        let start = header.serialize(&mut bytes).unwrap_or(0);
        let len = bytes.len().min(start + prefix.len());
        bytes[start..len].copy_from_slice(&prefix[..len - start]);
        #[expect(clippy::cast_possible_truncation, reason = "MAX_HEAD is 26 bytes")]
        Self {
            bytes,
            len: len as u8,
        }
    }
}

impl core::ops::Deref for Head {
    type Target = [u8];

    fn deref(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
}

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

/// 1-byte validity trailer appended at the end of a completed `0x04` stream
/// frame (`FIN=1, opcode=Continue`).
pub const STREAM_VALID_TRAILER: [u8; 1] = [STREAM_VALID];

/// Complete final fragment (`FIN=1, opcode=Continue`, 1-byte payload `0x01`)
/// terminating an aborted `0x04` stream frame cleanly so the WebSocket remains
/// valid for subsequent messages.
pub const STREAM_ABORT_FINAL: [u8; 3] = [0x80, 0x01, STREAM_ABORTED];

/// The bytes to write before `jpeg_len` bytes of JPEG (`0x01` unfragmented).
#[must_use]
pub fn frame_head(info: FrameInfo, jpeg_len: usize) -> Head {
    let payload_len = FrameInfo::LEN as u64 + jpeg_len as u64;
    Head::new(FrameType::Binary(false), &info.encode(), payload_len)
}

/// First RFC 6455 fragment header + 16-byte `0x04` `FrameInfo` prefix
/// (`FIN=0, opcode=Binary (0x02)`) to write before the initial `chunk_len`
/// JPEG bytes.
#[must_use]
pub fn stream_start_head(info: FrameInfo, chunk_len: usize) -> Head {
    let payload_len = FrameInfo::LEN as u64 + chunk_len as u64;
    Head::new(FrameType::Binary(true), &info.encode_stream(), payload_len)
}

/// Middle RFC 6455 continuation fragment header (`FIN=0, opcode=Continue (0x00)`)
/// to write before `chunk_len` middle JPEG bytes.
#[must_use]
pub fn stream_chunk_head(chunk_len: usize) -> Head {
    Head::new(FrameType::Continue(false), &[], chunk_len as u64)
}

/// Final RFC 6455 continuation fragment header (`FIN=1, opcode=Continue (0x00)`)
/// to write before `tail_len` remaining JPEG bytes plus the 1-byte validity
/// trailer ([`STREAM_VALID_TRAILER`] or `[STREAM_ABORTED]`).
#[must_use]
pub fn stream_end_head(tail_len: usize) -> Head {
    Head::new(FrameType::Continue(true), &[], tail_len as u64 + 1)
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

    /// Reassembles server-to-client RFC 6455 frames from `wire` and asserts
    /// strict non-interleaving of data frames between `FIN=0` and `FIN=1`.
    fn reassemble_server_messages(mut wire: &[u8]) -> Vec<Vec<u8>> {
        let mut messages = Vec::new();
        let mut partial: Option<Vec<u8>> = None;
        while !wire.is_empty() {
            let first_byte = wire[0];
            let fin = first_byte & 0x80 != 0;
            let opcode = first_byte & 0x0F;
            let (header, start) = FrameHeader::deserialize(wire).expect("valid server frame");
            assert!(header.mask_key.is_none(), "server frames are unmasked");
            let end = start + header.payload_len as usize;
            let payload = &wire[start..end];
            wire = &wire[end..];

            match opcode {
                0x02 => {
                    assert!(
                        partial.is_none(),
                        "RFC 6455 violation: Binary frame interleaved inside fragmented message"
                    );
                    if fin {
                        messages.push(payload.to_vec());
                    } else {
                        assert_eq!(header.frame_type, FrameType::Binary(true));
                        partial = Some(payload.to_vec());
                    }
                }
                0x00 => {
                    let buf = partial
                        .as_mut()
                        .expect("Continue frame without open fragmented message");
                    buf.extend_from_slice(payload);
                    if fin {
                        assert_eq!(header.frame_type, FrameType::Continue(true));
                        messages.push(partial.take().unwrap());
                    } else {
                        assert_eq!(header.frame_type, FrameType::Continue(false));
                    }
                }
                0x08..=0x0A => {
                    assert!(fin, "control frames must have FIN=1");
                }
                other => panic!("unexpected opcode {other:#x}"),
            }
        }
        assert!(partial.is_none(), "unterminated fragmented message");
        messages
    }

    #[test]
    fn cut_through_stream_fragments_reassemble_with_valid_and_abort_trailers() {
        let info = FrameInfo {
            seq: 42,
            captured_us: 123_456_789,
        };
        let jpeg: Vec<u8> = (0..18_500_usize)
            .map(|i| match i {
                0 => 0xFF,
                1 => 0xD8,
                18_498 => 0xFF,
                18_499 => 0xD9,
                _ => ((i * 31 + 7) % 250 + 1) as u8,
            })
            .collect();

        // Exercise 7-bit (<=125), 16-bit (4096..16384), and 0-byte tail fragment headers,
        // followed (after FIN=1) by deferred Status and Pong messages.
        let (c0, rest) = jpeg.split_at(4_096);
        let (c1, tail) = rest.split_at(12_288);

        let mut wire = Vec::new();
        let h0 = stream_start_head(info, c0.len());
        assert_eq!(h0[0], 0x02, "first fragment must be FIN=0, opcode=Binary");
        wire.extend_from_slice(&h0);
        wire.extend_from_slice(c0);

        let h1 = stream_chunk_head(c1.len());
        assert_eq!(h1[0], 0x00, "middle fragment must be FIN=0, opcode=Continue");
        wire.extend_from_slice(&h1);
        wire.extend_from_slice(c1);

        let h2 = stream_end_head(tail.len());
        assert_eq!(h2[0], 0x80, "final fragment must be FIN=1, opcode=Continue");
        wire.extend_from_slice(&h2);
        wire.extend_from_slice(tail);
        wire.extend_from_slice(&STREAM_VALID_TRAILER);

        // Deferred Pong & Status written strictly AFTER FIN=1.
        wire.extend_from_slice(&pong(7, 500));
        wire.extend_from_slice(&status(crate::Status {
            capture_fps_x10: 270,
            rssi: Some(-55),
            settings: crate::Settings::default(),
        }));

        // Followed by an aborted cut-through stream frame terminated with STREAM_ABORT_FINAL,
        // and then a normal 0x01 completed frame.
        let abort_info = FrameInfo {
            seq: 43,
            captured_us: 123_500_000,
        };
        wire.extend_from_slice(&stream_start_head(abort_info, 100));
        wire.extend_from_slice(&jpeg[..100]);
        assert_eq!(STREAM_ABORT_FINAL, [0x80, 0x01, 0x01]);
        wire.extend_from_slice(&STREAM_ABORT_FINAL);

        let next_info = FrameInfo {
            seq: 44,
            captured_us: 123_540_000,
        };
        wire.extend_from_slice(&frame_head(next_info, 4));
        wire.extend_from_slice(&[0xFF, 0xD8, 0xFF, 0xD9]);

        let msgs = reassemble_server_messages(&wire);
        assert_eq!(msgs.len(), 5);
        assert_eq!(
            ServerMessage::decode(&msgs[0]),
            Ok(ServerMessage::StreamFrame(info, Some(&jpeg)))
        );
        assert_eq!(
            ServerMessage::decode(&msgs[1]),
            Ok(ServerMessage::Pong {
                token: 7,
                device_us: 500
            })
        );
        assert!(matches!(
            ServerMessage::decode(&msgs[2]),
            Ok(ServerMessage::Status(_))
        ));
        assert_eq!(
            ServerMessage::decode(&msgs[3]),
            Ok(ServerMessage::StreamFrame(abort_info, None))
        );
        assert_eq!(
            ServerMessage::decode(&msgs[4]),
            Ok(ServerMessage::Frame(next_info, &[0xFF, 0xD8, 0xFF, 0xD9]))
        );
    }
}
