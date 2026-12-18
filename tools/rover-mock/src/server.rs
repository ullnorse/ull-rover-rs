//! One connection: the page, or a video socket.

use std::io::{self, Read, Write};
use std::net::TcpStream;
use std::sync::mpsc::{RecvTimeoutError, Sender, channel};
use std::thread;
use std::time::{Duration, Instant};

use rover_link::http::{self, PageHead, Request};
use rover_link::ws::{self, Event};
use rover_link::{
    AdaptiveQuality, CLIENT_SILENCE_MS, ClientMessage, FrameInfo, STATUS_INTERVAL_MS, SendWindow,
    WINDOW,
};

use crate::camera::{Camera, Viewer};
use crate::link::{LinkConfig, SlowWriter, sleep_until};

/// How often to look for a new frame. The firmware waits on the capture
/// interrupt instead.
const POLL: Duration = Duration::from_millis(2);
const STREAM_CHUNK: usize = 4 * 1024;

fn write_stream_frame(
    info: FrameInfo,
    jpeg: &[u8],
    chunk_size: usize,
    mut emit: impl FnMut(&[u8]) -> io::Result<()>,
) -> io::Result<()> {
    let chunk_size = chunk_size.max(1);
    if jpeg.len() <= chunk_size {
        emit(&ws::frame_head(info, jpeg.len()))?;
        return emit(jpeg);
    }
    let (first, mut rest) = jpeg.split_at(chunk_size);
    emit(&ws::stream_start_head(info, first.len()))?;
    emit(first)?;
    while rest.len() > chunk_size {
        let (mid, next) = rest.split_at(chunk_size);
        emit(&ws::stream_chunk_head(mid.len()))?;
        emit(mid)?;
        rest = next;
    }
    emit(&ws::stream_end_head(rest.len()))?;
    emit(rest)?;
    emit(&ws::STREAM_VALID_TRAILER)
}

pub fn serve(mut stream: TcpStream, camera: &Camera, link: LinkConfig) -> io::Result<()> {
    let silence = Duration::from_millis(CLIENT_SILENCE_MS.into());
    stream.set_nodelay(true)?;
    stream.set_read_timeout(Some(silence))?;

    let mut head = Vec::new();
    let request = loop {
        if let Some(request) = http::parse(&head) {
            break request;
        }
        let mut chunk = [0; 512];
        let count = stream.read(&mut chunk)?;
        if count == 0 || head.len() + count > http::MAX_HEAD {
            return Ok(());
        }
        head.extend_from_slice(&chunk[..count]);
    };
    match request {
        Request::Page { gzip } => {
            let head = PageHead { gzip };
            write!(stream, "{head}")?;
            stream.write_all(head.body())
        }
        Request::Refuse(response) => stream.write_all(response.as_bytes()),
        Request::Upgrade(key) => {
            let Some(viewer) = camera.viewer() else {
                return stream.write_all(http::SERVICE_UNAVAILABLE.as_bytes());
            };
            stream.write_all(&http::upgrade_response(&key))?;
            video(stream, viewer, link)
        }
    }
}

fn video(stream: TcpStream, viewer: Viewer<'_>, link: LinkConfig) -> io::Result<()> {
    let (events, inbox) = channel();
    let reader = stream.try_clone()?;
    thread::spawn(move || {
        if let Err(err) = read(reader, &events) {
            println!("video socket: {err}");
        }
    });

    let mut out = SlowWriter::new(stream, link);
    let mut window = SendWindow::<WINDOW>::new();
    let mut next_status = Instant::now();
    let mut last_sent: Option<u32> = None;
    let mut congested = false;
    loop {
        match inbox.recv_timeout(POLL) {
            Ok((arrived, event)) => {
                sleep_until(arrived + link.delay);
                match event {
                    Event::Message(ClientMessage::Ping { token }) => {
                        out.write_all(&ws::pong(token, viewer.now_us()))?;
                        window.open();
                    }
                    Event::Message(ClientMessage::Ack { seq }) => window.ack(seq),
                    Event::Message(ClientMessage::Set(setting)) => {
                        println!("{setting:?}");
                        viewer.set(setting);
                        next_status = Instant::now();
                    }
                    Event::Message(ClientMessage::Drive { throttle, turn }) => {
                        viewer.drive(throttle, turn);
                    }
                    Event::Message(ClientMessage::XboxPair) => {}
                    Event::Reply(packet) => out.write_all(&packet)?,
                    Event::Close(packet) => return out.write_all(&packet),
                }
                // Everything the client said comes before the next frame.
                continue;
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return Ok(()),
        }
        if Instant::now() >= next_status {
            out.write_all(&ws::status(viewer.status()))?;
            next_status = Instant::now() + Duration::from_millis(STATUS_INTERVAL_MS.into());
        }
        if let Some(frame) = viewer.newest_after(last_sent)
            && window.send(frame.info.seq)
        {
            let start = Instant::now();
            if viewer.viewers() == 1 && !congested {
                write_stream_frame(frame.info, &frame.jpeg, STREAM_CHUNK, |b| out.write_all(b))?;
            } else {
                out.write_all(&ws::frame_head(frame.info, frame.jpeg.len()))?;
                out.write_all(&frame.jpeg)?;
            }
            let drain_ms = u32::try_from(start.elapsed().as_millis()).unwrap_or(u32::MAX);
            congested = drain_ms > AdaptiveQuality::DRAIN_BACKOFF_MS;
            let skipped = last_sent.map_or(0, |last| {
                frame.info.seq.wrapping_sub(last).saturating_sub(1)
            });
            last_sent = Some(frame.info.seq);
            viewer.observe_delivery(skipped, drain_ms);
        }
    }
}

/// Ends, and with it the connection, when the client closes, breaks the
/// protocol or goes silent.
fn read(mut stream: TcpStream, events: &Sender<(Instant, Event)>) -> io::Result<()> {
    let mut receiver = ws::Receiver::new();
    loop {
        let count = stream.read(receiver.space())?;
        if count == 0 {
            return Ok(());
        }
        receiver.advance(count);
        loop {
            match receiver.next() {
                Ok(Some(event)) => {
                    if events.send((Instant::now(), event)).is_err() {
                        return Ok(());
                    }
                }
                Ok(None) => break,
                Err(err) => return Err(io::Error::other(format!("{err:?}"))),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rover_link::ServerMessage;

    #[test]
    fn write_stream_frame_emits_rfc6455_fragments_that_reassemble_cleanly() {
        let info = FrameInfo {
            seq: 9,
            captured_us: 42_000,
        };
        let mut jpeg = vec![0xFF, 0xD8];
        jpeg.extend((0..10_000_usize).map(|i| ((i % 250) + 1) as u8));
        jpeg.extend([0xFF, 0xD9]);

        let mut wire = Vec::new();
        write_stream_frame(info, &jpeg, 4096, |b| {
            wire.extend_from_slice(b);
            Ok(())
        })
        .unwrap();

        // Parse the 3 unmasked RFC 6455 fragments (`0x02`, `0x00`, `0x80`).
        let mut cursor = 0;
        let mut opcodes = Vec::new();
        let mut payload = Vec::new();
        while cursor < wire.len() {
            let b0 = wire[cursor];
            let b1 = wire[cursor + 1];
            assert_eq!(b1 & 0x80, 0, "server frames must be unmasked");
            let (hdr, len) = match b1 & 0x7F {
                n @ 0..=125 => (2, n as usize),
                126 => (
                    4,
                    u16::from_be_bytes([wire[cursor + 2], wire[cursor + 3]]) as usize,
                ),
                _ => panic!("unexpected 64-bit length"),
            };
            opcodes.push(b0);
            payload.extend_from_slice(&wire[cursor + hdr..cursor + hdr + len]);
            cursor += hdr + len;
        }
        assert_eq!(opcodes, [0x02, 0x00, 0x80]);
        assert_eq!(
            ServerMessage::decode(&payload),
            Ok(ServerMessage::StreamFrame(info, Some(&jpeg)))
        );
    }
}
