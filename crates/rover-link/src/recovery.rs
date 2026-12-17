//! When to probe a connection that stopped delivering.

/// Follows what a TCP socket still has to deliver and says when to probe.
///
/// smoltcp repeats lost data at once when the other end reports a hole three
/// times. If the end of what was sent is lost, nothing follows it, so nobody
/// reports the hole, and smoltcp waits for its timer: at least a second, and
/// twice as long after each repeat. [`PROBES`](Self::PROBES) small segments
/// of new data make the other end report the hole. If nothing was lost they
/// only arrive as data.
///
/// Times are in milliseconds from any start.
#[derive(Debug, Copy, Clone, Default)]
pub struct Recovery {
    queued: usize,
    progress_ms: u64,
    probed_ms: u64,
}

impl Recovery {
    /// Probe after this long without progress, and again each time it passes.
    pub const WAIT_MS: u64 = 100;
    /// Segments per probe: smoltcp repeats data after three reports.
    pub const PROBES: usize = 3;

    /// `count` bytes were added to the send buffer.
    pub const fn wrote(&mut self, now_ms: u64, count: usize) {
        if self.queued == 0 {
            self.progress_ms = now_ms;
        }
        self.queued += count;
    }

    /// The send buffer now holds `queued` bytes, sent or not, that the other
    /// end has not confirmed. Returns whether it confirmed some.
    pub const fn observe(&mut self, now_ms: u64, queued: usize) -> bool {
        let progress = queued < self.queued;
        if progress || queued == 0 {
            self.progress_ms = now_ms;
        }
        self.queued = queued;
        progress
    }

    /// How long data has been waiting without progress.
    #[must_use]
    pub const fn stuck_ms(&self, now_ms: u64) -> u64 {
        if self.queued == 0 {
            0
        } else {
            now_ms.saturating_sub(self.progress_ms)
        }
    }

    /// Whether to probe now; counts from here to the next one if so.
    pub const fn probe(&mut self, now_ms: u64) -> bool {
        let due = self.stuck_ms(now_ms) >= Self::WAIT_MS
            && now_ms.saturating_sub(self.probed_ms) >= Self::WAIT_MS;
        if due {
            self.probed_ms = now_ms;
        }
        due
    }

    /// When [`probe`](Self::probe) will next become true if nothing is
    /// confirmed meanwhile; `None` while the send buffer is empty.
    #[must_use]
    pub const fn next_probe_ms(&self) -> Option<u64> {
        if self.queued == 0 {
            None
        } else if self.progress_ms >= self.probed_ms {
            Some(self.progress_ms + Self::WAIT_MS)
        } else {
            Some(self.probed_ms + Self::WAIT_MS)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_connection_that_delivers_is_not_probed() {
        let mut recovery = Recovery::default();
        recovery.wrote(1000, 5000);
        for step in 1..50 {
            assert!(recovery.observe(1000 + step * 90, 5000 - step as usize));
            assert!(!recovery.probe(1000 + step * 90));
        }
    }

    #[test]
    fn an_empty_buffer_is_not_probed() {
        let mut recovery = Recovery::default();
        assert!(!recovery.probe(10_000));
        recovery.wrote(10_000, 10);
        assert!(!recovery.probe(10_099));
        assert!(recovery.observe(10_099, 0));
        assert!(!recovery.probe(20_000));
        assert_eq!(recovery.stuck_ms(20_000), 0);
    }

    #[test]
    fn a_stuck_connection_is_probed_at_the_interval() {
        let mut recovery = Recovery::default();
        recovery.wrote(1000, 10);
        let probes = (1000..2000).filter(|&now| recovery.probe(now)).count();
        assert_eq!(probes, 9);
        // New data, the probes included, is not progress.
        recovery.wrote(2000, 3);
        assert!(!recovery.observe(2000, 13));
        assert_eq!(recovery.stuck_ms(2000), 1000);
        assert_eq!(recovery.next_probe_ms(), Some(2000));
        assert!(recovery.probe(2000));
        assert_eq!(recovery.next_probe_ms(), Some(2100));
    }
}
