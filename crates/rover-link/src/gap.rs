//! Why a viewer had no new picture for a while.

use core::fmt;

/// Watches one viewer for gaps in its video, and keeps what tells their
/// causes apart. A frame counts when the page acknowledges it.
///
/// Times are in milliseconds from any start.
#[derive(Debug, Clone)]
pub struct GapWatch {
    shown_ms: u64,
    captured: u32,
    stuck_ms: u64,
    queued: usize,
    unread_ms: u64,
    silent_ms: u64,
    heap_free: usize,
}

/// What the server sees at one moment.
#[derive(Debug, Copy, Clone)]
pub struct Moment {
    /// Unconfirmed bytes in the send buffer.
    pub queued: usize,
    /// Time since the phone last confirmed some of them.
    pub stuck_ms: u64,
    /// Time since frames that the phone received wait for an
    /// acknowledgement; 0 when none does.
    pub unread_ms: u64,
    /// Time since the viewer was last heard.
    pub silent_ms: u64,
    /// Free internal heap in bytes.
    pub heap_free: usize,
}

/// A time without a new picture. Displays as one log line.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct Gap {
    pub length_ms: u64,
    /// Frames captured meanwhile.
    pub captured: u32,
    /// Longest time without the phone confirming anything, and the most that
    /// waited for it.
    pub stuck_ms: u64,
    pub queued: usize,
    /// Longest time the phone had frames without acknowledging one.
    pub unread_ms: u64,
    /// Longest time without a word from the viewer. It pings every second.
    pub silent_ms: u64,
    /// Lowest free internal heap seen meanwhile.
    pub heap_free: usize,
}

impl GapWatch {
    /// A shorter time without a picture is not a gap.
    pub const MIN_MS: u64 = 700;

    #[must_use]
    pub const fn new(now_ms: u64, captured: u32) -> Self {
        Self {
            shown_ms: now_ms,
            captured,
            stuck_ms: 0,
            queued: 0,
            unread_ms: 0,
            silent_ms: 0,
            heap_free: usize::MAX,
        }
    }

    pub fn observe(&mut self, moment: &Moment) {
        self.stuck_ms = self.stuck_ms.max(moment.stuck_ms);
        self.queued = self.queued.max(moment.queued);
        self.unread_ms = self.unread_ms.max(moment.unread_ms);
        self.silent_ms = self.silent_ms.max(moment.silent_ms);
        self.heap_free = self.heap_free.min(moment.heap_free);
    }

    /// The time since the last picture, as a gap.
    #[must_use]
    pub const fn so_far(&self, now_ms: u64, captured: u32) -> Gap {
        Gap {
            length_ms: now_ms.saturating_sub(self.shown_ms),
            captured: captured.wrapping_sub(self.captured),
            stuck_ms: self.stuck_ms,
            queued: self.queued,
            unread_ms: self.unread_ms,
            silent_ms: self.silent_ms,
            heap_free: self.heap_free,
        }
    }

    /// A frame was acknowledged. Returns the time since the one before.
    pub const fn shown(&mut self, now_ms: u64, captured: u32) -> Gap {
        let gap = self.so_far(now_ms, captured);
        *self = Self::new(now_ms, captured);
        gap
    }
}

impl Gap {
    #[must_use]
    pub const fn is_long(&self) -> bool {
        self.length_ms >= GapWatch::MIN_MS
    }
}

impl fmt::Display for Gap {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "no new picture for {} ms: captured {}, sending stuck {} ms with {} bytes, \
             unacknowledged {} ms, viewer silent {} ms, lowest free heap {} KiB",
            self.length_ms,
            self.captured,
            self.stuck_ms,
            self.queued,
            self.unread_ms,
            self.silent_ms,
            self.heap_free / 1024,
        )
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::string::ToString;

    use super::*;

    const CALM: Moment = Moment {
        queued: 0,
        stuck_ms: 0,
        unread_ms: 0,
        silent_ms: 0,
        heap_free: 100 << 10,
    };

    #[test]
    fn a_gap_keeps_the_worst_of_each_and_starts_over() {
        let mut watch = GapWatch::new(1000, u32::MAX);
        watch.observe(&Moment {
            queued: 20_000,
            stuck_ms: 900,
            heap_free: 40 << 10,
            ..CALM
        });
        watch.observe(&Moment {
            queued: 5000,
            silent_ms: 400,
            ..CALM
        });
        let gap = watch.shown(2200, 31);
        assert!(gap.is_long());
        assert_eq!(
            gap.to_string(),
            "no new picture for 1200 ms: captured 32, sending stuck 900 ms with 20000 bytes, \
             unacknowledged 0 ms, viewer silent 400 ms, lowest free heap 40 KiB"
        );
        watch.observe(&CALM);
        let next = watch.shown(2240, 32);
        assert!(!next.is_long());
        assert_eq!((next.captured, next.stuck_ms, next.queued), (1, 0, 0));
    }
}
