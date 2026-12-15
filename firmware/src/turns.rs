//! Sharing the radio between connections.
//!
//! The network stack serves its sockets in a fixed order, so on a slow link
//! one video would leave nothing for the sockets behind it. A video therefore
//! waits before its next frame while another connection is getting data out.
//! The wait is short, and a connection that makes no progress is not waited
//! for, so a phone that went away costs the others a moment at most.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_time::{Duration, Instant, Timer};

use crate::server::WORKERS;

/// Longest wait before one frame.
const PATIENCE: Duration = Duration::from_millis(300);
/// A connection without progress for this long is not waited for.
const STUCK_MS: u32 = 1000;
const POLL: Duration = Duration::from_millis(5);

/// When each connection last got data out, in milliseconds; 0 while it has
/// nothing to send.
static PROGRESS: [AtomicU32; WORKERS] = [const { AtomicU32::new(0) }; WORKERS];

/// Never 0. Wraps after 49 days, like the subtraction that uses it.
#[expect(clippy::cast_possible_truncation, reason = "wraps on purpose")]
fn now_ms() -> u32 {
    Instant::now().as_millis() as u32 | 1
}

/// Connection `index` is sending, until this is dropped.
pub struct Sending(usize);

impl Sending {
    pub fn new(index: usize) -> Self {
        let sending = Self(index);
        sending.progress();
        sending
    }

    /// Some data went out.
    pub fn progress(&self) {
        PROGRESS[self.0].store(now_ms(), Ordering::Relaxed);
    }
}

impl Drop for Sending {
    fn drop(&mut self) {
        PROGRESS[self.0].store(0, Ordering::Relaxed);
    }
}

fn others_sending(index: usize) -> bool {
    let now = now_ms();
    PROGRESS.iter().enumerate().any(|(other, progress)| {
        let at = progress.load(Ordering::Relaxed);
        other != index && at != 0 && now.wrapping_sub(at) < STUCK_MS
    })
}

/// Waits for the connections other than `index`, until [`PATIENCE`] after
/// `since` at most.
pub async fn wait(index: usize, since: Instant) {
    let end = since + PATIENCE;
    while others_sending(index) && Instant::now() < end {
        Timer::after(POLL).await;
    }
}
