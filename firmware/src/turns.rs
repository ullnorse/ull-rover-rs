//! Sharing the radio between connections.
//!
//! The network stack serves its sockets in a fixed order, so on a slow link
//! one video would leave nothing for the sockets behind it. A video therefore
//! waits before its next frame while another connection is getting data out or
//! has already been waiting longer. The wait is short, and a connection that
//! makes no progress is not waited for, so a phone that went away costs the
//! others a moment at most.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_futures::select::select;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Instant, Timer};

use crate::server::WORKERS;

/// Longest wait before one frame, in milliseconds.
const PATIENCE_MS: u32 = 300;
const PATIENCE: Duration = Duration::from_millis(PATIENCE_MS as u64);
/// A connection without progress for this long is not waited for.
const STUCK_MS: u32 = 1000;

/// When each connection last got data out, in milliseconds; 0 while it has
/// nothing to send.
static PROGRESS: [AtomicU32; WORKERS] = [const { AtomicU32::new(0) }; WORKERS];
/// Non-zero `since` timestamp in milliseconds while a connection is inside
/// [`wait`]; 0 otherwise.
static WAITING: [AtomicU32; WORKERS] = [const { AtomicU32::new(0) }; WORKERS];
/// Monotonic entry order to break equal-millisecond `since` ties fairly.
static WAIT_SEQ: [AtomicU32; WORKERS] = [const { AtomicU32::new(0) }; WORKERS];
static NEXT_SEQ: AtomicU32 = AtomicU32::new(1);
/// Wakes waiting videos as soon as a [`Sending`] or [`Waiting`] guard drops.
static FINISHED: Watch<CriticalSectionRawMutex, (), WORKERS> = Watch::new_with(());

/// Never 0. Wraps after 49 days, like the subtraction that uses it.
#[expect(clippy::cast_possible_truncation, reason = "wraps on purpose")]
const fn nonzero_ms(instant: Instant) -> u32 {
    instant.as_millis() as u32 | 1
}

fn now_ms() -> u32 {
    nonzero_ms(Instant::now())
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
        PROGRESS[self.0].store(0, Ordering::Release);
        FINISHED.sender().send(());
    }
}

/// Connection `index` is waiting for a turn, until this is dropped.
struct Waiting(usize);

impl Waiting {
    fn new(index: usize, since_ms: u32, seq: u32) -> Self {
        WAIT_SEQ[index].store(seq, Ordering::Relaxed);
        WAITING[index].store(since_ms, Ordering::Release);
        Self(index)
    }
}

impl Drop for Waiting {
    fn drop(&mut self) {
        WAITING[self.0].store(0, Ordering::Release);
        FINISHED.sender().send(());
    }
}

const fn peer_is_ahead(my_since_ms: u32, my_seq: u32, other_since_ms: u32, other_seq: u32) -> bool {
    if other_since_ms == my_since_ms {
        my_seq != other_seq && my_seq.wrapping_sub(other_seq) < 0x8000_0000
    } else {
        my_since_ms.wrapping_sub(other_since_ms) < 0x8000_0000
    }
}

/// Earliest deadline at which an active or ahead-waiting peer expires, capped
/// at `end`; `None` when no other connection is ahead of `index` right now.
fn next_deadline(index: usize, my_since_ms: u32, my_seq: u32, end: Instant) -> Option<Instant> {
    let now_instant = Instant::now();
    let now = nonzero_ms(now_instant);
    let mut earliest: Option<u32> = None;
    for other in 0..WORKERS {
        if other == index {
            continue;
        }
        let at = PROGRESS[other].load(Ordering::Relaxed);
        if at != 0 {
            let elapsed = now.wrapping_sub(at);
            if elapsed < STUCK_MS {
                let left = STUCK_MS - elapsed;
                earliest = Some(earliest.map_or(left, |min| min.min(left)));
            }
        }
        let other_since = WAITING[other].load(Ordering::Acquire);
        if other_since != 0 {
            let other_seq = WAIT_SEQ[other].load(Ordering::Relaxed);
            if peer_is_ahead(my_since_ms, my_seq, other_since, other_seq) {
                let elapsed = now.wrapping_sub(other_since);
                if elapsed < PATIENCE_MS {
                    let left = PATIENCE_MS - elapsed;
                    earliest = Some(earliest.map_or(left, |min| min.min(left)));
                }
            }
        }
    }
    earliest.map(|ms| end.min(now_instant + Duration::from_millis(u64::from(ms))))
}

/// Waits for connections that are actively sending or started waiting earlier
/// than `index`, until [`PATIENCE`] after `since` at most.
pub async fn wait(index: usize, since: Instant) {
    let since_ms = nonzero_ms(since);
    let seq = NEXT_SEQ.fetch_add(1, Ordering::Relaxed);
    let _waiting = Waiting::new(index, since_ms, seq);
    let end = since + PATIENCE;
    while let Some(wake) = next_deadline(index, since_ms, seq, end) {
        if Instant::now() >= end {
            return;
        }
        if Instant::now() >= wake {
            continue;
        }
        let Some(mut finished) = FINISHED.receiver() else {
            return;
        };
        let _ = select(
            finished.get_and(|()| next_deadline(index, since_ms, seq, end).is_none()),
            Timer::at(wake),
        )
        .await;
        if Instant::now() >= end {
            return;
        }
    }
}
