//! One connection: the page, or a video socket.

use std::io::{self, Read, Write};
use std::net::TcpStream;
use std::sync::mpsc::{RecvTimeoutError, Sender, channel};
use std::thread;
use std::time::{Duration, Instant};

use rover_link::http::{self, PageHead, Request};
use rover_link::ws::{self, Event};
use rover_link::{CLIENT_SILENCE_MS, ClientMessage, STATUS_INTERVAL_MS, SendWindow, WINDOW};

use crate::camera::Camera;
use crate::link::{LinkConfig, SlowWriter, sleep_until};

/// How often to look for a new frame. The firmware waits on the capture
/// interrupt instead.
const POLL: Duration = Duration::from_millis(2);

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
        Request::Upgrade(response) => {
            stream.write_all(response.as_bytes())?;
            video(stream, camera, link)
        }
    }
}

fn video(stream: TcpStream, camera: &Camera, link: LinkConfig) -> io::Result<()> {
    let (events, inbox) = channel();
    let reader = stream.try_clone()?;
    thread::spawn(move || {
        if let Err(err) = read(reader, &events) {
            println!("video socket: {err}");
        }
    });

    let viewer = camera.viewer();
    let mut out = SlowWriter::new(stream, link);
    let mut window = SendWindow::<WINDOW>::new();
    let mut next_status = Instant::now();
    let mut last_sent: Option<u32> = None;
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
        if let Some(frame) = viewer.newest()
            && window.send(frame.info.seq)
        {
            let start = Instant::now();
            out.write_all(&ws::frame_head(frame.info, frame.jpeg.len()))?;
            out.write_all(&frame.jpeg)?;
            let drain_ms = u32::try_from(start.elapsed().as_millis()).unwrap_or(u32::MAX);
            let skipped = last_sent.map_or(0, |last| frame.info.seq.wrapping_sub(last).saturating_sub(1));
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
