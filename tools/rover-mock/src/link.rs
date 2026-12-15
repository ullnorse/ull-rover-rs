//! A slow network in front of a fast one.

use std::io::{self, Write};
use std::net::TcpStream;
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Copy, Clone)]
pub struct LinkConfig {
    pub bytes_per_second: Option<f64>,
    /// One way.
    pub delay: Duration,
}

/// About one TCP segment.
const SEGMENT: usize = 1400;

/// Writes at the link's speed, so a caller blocks like on a full TCP send
/// buffer, and hands the bytes to the socket one delay later.
pub struct SlowWriter {
    segments: SyncSender<(Instant, Vec<u8>)>,
    config: LinkConfig,
    /// When the last segment has left.
    free_at: Instant,
}

impl SlowWriter {
    pub fn new(mut stream: TcpStream, config: LinkConfig) -> Self {
        let (segments, queue): (_, Receiver<(Instant, Vec<u8>)>) = sync_channel(4096);
        thread::spawn(move || {
            for (due, bytes) in queue {
                sleep_until(due);
                if stream.write_all(&bytes).is_err() {
                    break;
                }
            }
            // Also wakes the reader of this connection.
            let _ = stream.shutdown(std::net::Shutdown::Both);
        });
        Self {
            segments,
            config,
            free_at: Instant::now(),
        }
    }

    pub fn write_all(&mut self, bytes: &[u8]) -> io::Result<()> {
        for segment in bytes.chunks(SEGMENT) {
            if let Some(rate) = self.config.bytes_per_second {
                let start = self.free_at.max(Instant::now());
                self.free_at = start + Duration::from_secs_f64(segment.len() as f64 / rate);
                sleep_until(self.free_at);
            }
            self.segments
                .send((Instant::now() + self.config.delay, segment.to_vec()))
                .map_err(|_| io::Error::from(io::ErrorKind::BrokenPipe))?;
        }
        Ok(())
    }
}

pub fn sleep_until(due: Instant) {
    thread::sleep(due.saturating_duration_since(Instant::now()));
}
