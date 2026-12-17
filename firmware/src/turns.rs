//! Sharing the radio between connections.
//!
//! The network stack serves its sockets in a fixed order, so on a slow link
//! one video would leave nothing for the sockets behind it. A video therefore
//! waits before its next frame while another connection is getting data out.
//! The wait is short, and a connection that makes no progress is not waited
//! for, so a phone that went away costs the others a moment at most.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_futures::select::select;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Instant, Timer};

use crate::server::WORKERS;

/// Longest wait before one frame.
const PATIENCE: Duration = Duration::from_millis(300);
/// A connection without progress for this long is not waited for.
const STUCK_MS: u32 = 1000;

/// When each connection last got data out, in milliseconds; 0 while it has
/// nothing to send.
static PROGRESS: [AtomicU32; WORKERS] = [const { AtomicU32::new(0) }; WORKERS];
/// Wakes waiting videos as soon as a [`Sending`] guard drops.
static FINISHED: Watch<CriticalSectionRawMutex, (), WORKERS> = Watch::new_with(());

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
        FINISHED.sender().send(());
    }
}

fn others_sending(index: usize) -> bool {
    let now = now_ms();
    PROGRESS.iter().enumerate().any(|(other, progress)| {
        let at = progress.load(Ordering::Relaxed);
        other != index && at != 0 && now.wrapping_sub(at) < STUCK_MS
    })
}

/// Earliest deadline at which an active peer becomes stuck, capped at `end`;
/// `None` when no other connection is sending right now.
fn next_deadline(index: usize, end: Instant) -> Option<Instant> {
    let now_instant = Instant::now();
    let now = now_ms();
    let mut earliest: Option<u32> = None;
    for (other, progress) in PROGRESS.iter().enumerate() {
        if other == index {
            continue;
        }
        let at = progress.load(Ordering::Relaxed);
        if at == 0 {
            continue;
        }
        let elapsed = now.wrapping_sub(at);
        if elapsed < STUCK_MS {
            let left = STUCK_MS - elapsed;
            earliest = Some(earliest.map_or(left, |min| min.min(left)));
        }
    }
    earliest.map(|ms| end.min(now_instant + Duration::from_millis(u64::from(ms))))
}

/// Waits for the connections other than `index`, until [`PATIENCE`] after
/// `since` at most.
pub async fn wait(index: usize, since: Instant) {
    let end = since + PATIENCE;
    while let Some(wake) = next_deadline(index, end) {
        if Instant::now() >= wake {
            return;
        }
        let Some(mut finished) = FINISHED.receiver() else {
            return;
        };
        let _ = select(
            finished.get_and(|()| !others_sending(index)),
            Timer::at(wake),
        )
        .await;
        if Instant::now() >= end {
            return;
        }
    }
}
