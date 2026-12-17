/// Decides which frames one client gets: only frames newer than the last one
/// sent, and at most `N` that the client has not acknowledged.
///
/// Sequence numbers count captured frames and may wrap.
#[derive(Debug, Clone)]
pub struct SendWindow<const N: usize> {
    open: bool,
    last: Option<u32>,
    /// Unacknowledged frames, oldest first.
    sent: [u32; N],
    len: usize,
}

impl<const N: usize> Default for SendWindow<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> SendWindow<N> {
    /// Closed until [`open`](Self::open).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            open: false,
            last: None,
            sent: [0; N],
            len: 0,
        }
    }

    /// Call on the first ping. Its answer then travels before any video, so
    /// the page starts with a good clock estimate.
    pub const fn open(&mut self) {
        self.open = true;
    }

    /// Whether the newest captured frame, `seq`, may be sent now.
    #[must_use]
    pub fn can_send(&self, seq: u32) -> bool {
        self.open && self.len < N && self.last.is_none_or(|last| is_newer(seq, last))
    }

    /// Records `seq` as sent. Returns `false`, and records nothing, when
    /// [`can_send`](Self::can_send) would have refused it.
    #[must_use]
    pub fn send(&mut self, seq: u32) -> bool {
        if !self.can_send(seq) {
            return false;
        }
        self.sent[self.len] = seq;
        self.len += 1;
        self.last = Some(seq);
        true
    }

    /// The client has `seq` and every frame sent before it. A number that is
    /// not in flight is ignored.
    pub fn ack(&mut self, seq: u32) {
        if let Some(index) = self.sent[..self.len].iter().position(|&sent| sent == seq) {
            self.sent.copy_within(index + 1..self.len, 0);
            self.len -= index + 1;
        }
    }

    /// Drops `seq` from the unacknowledged window when a cut-through frame
    /// aborts mid-stream (`0x01` trailer), since the viewer silently discards
    /// it without sending [`ClientMessage::Ack`](crate::ClientMessage::Ack).
    /// `seq` remains the newest attempted sequence so older frames are refused.
    pub fn abort(&mut self, seq: u32) {
        if let Some(index) = self.sent[..self.len].iter().position(|&sent| sent == seq) {
            self.sent.copy_within(index + 1..self.len, 0);
            self.len -= 1;
        }
    }

    /// Stops waiting for the frames in flight. For when TCP has delivered
    /// them and their acknowledgements are held up: the page drops all but
    /// the newest frame by itself.
    pub const fn release(&mut self) {
        self.len = 0;
    }

    #[must_use]
    pub const fn in_flight(&self) -> usize {
        self.len
    }
}

const fn is_newer(seq: u32, than: u32) -> bool {
    seq != than && seq.wrapping_sub(than) <= u32::MAX / 2
}

#[cfg(test)]
mod tests {
    use super::*;

    fn opened() -> SendWindow<2> {
        let mut window = SendWindow::new();
        window.open();
        window
    }

    #[test]
    fn nothing_goes_out_before_the_first_ping() {
        let mut window = SendWindow::<2>::new();
        assert!(!window.send(1));
        window.open();
        assert!(window.send(1));
    }

    #[test]
    fn a_silent_client_stops_the_stream() {
        let mut window = opened();
        assert!(window.send(1));
        assert!(window.send(2));
        for seq in 3..1000 {
            assert!(!window.send(seq));
        }
        assert_eq!(window.in_flight(), 2);
    }

    #[test]
    fn an_ack_lets_the_newest_frame_through_not_the_skipped_ones() {
        let mut window = opened();
        assert!(window.send(1) && window.send(2));
        window.ack(1);
        assert!(window.send(9));
        window.ack(2);
        assert!(!window.can_send(5));
        assert!(!window.can_send(9), "the same frame twice");
        assert!(window.can_send(10));
    }

    #[test]
    fn an_ack_covers_the_frames_before_it() {
        let mut window = opened();
        assert!(window.send(1) && window.send(2));
        window.ack(2);
        assert_eq!(window.in_flight(), 0);
    }

    #[test]
    fn acks_for_frames_not_in_flight_open_nothing() {
        let mut window = opened();
        assert!(window.send(5) && window.send(6));
        for seq in [0, 4, 7, u32::MAX] {
            window.ack(seq);
        }
        assert_eq!(window.in_flight(), 2);
        window.ack(5);
        window.ack(5);
        assert_eq!(window.in_flight(), 1);
    }

    #[test]
    fn a_release_opens_the_window_and_late_acks_do_not_count() {
        let mut window = opened();
        assert!(window.send(5) && window.send(6));
        window.release();
        assert!(!window.can_send(6), "the same frame twice");
        assert!(window.send(7) && window.send(8));
        window.ack(6);
        assert_eq!(window.in_flight(), 2);
    }

    #[test]
    fn sequence_numbers_wrap() {
        let mut window = opened();
        assert!(window.send(u32::MAX));
        assert!(window.send(0));
        assert!(!window.can_send(u32::MAX));
        window.ack(0);
        assert_eq!(window.in_flight(), 0);
        assert!(window.can_send(1));
    }

    #[test]
    fn aborted_cut_through_frames_do_not_leak_window_slots() {
        let mut window = opened();
        assert!(window.send(4));
        assert!(window.send(5));
        assert_eq!(window.in_flight(), 2);
        // Frame 5 aborts mid-stream: slot frees up, frame 4 stays in flight,
        // and <= 5 cannot be sent again.
        window.abort(5);
        assert_eq!(window.in_flight(), 1);
        assert!(!window.can_send(4));
        assert!(!window.can_send(5));
        assert!(window.send(6));
        assert_eq!(window.in_flight(), 2);
        window.abort(6);
        assert_eq!(window.in_flight(), 1);
        window.ack(4);
        assert_eq!(window.in_flight(), 0);
    }
}
