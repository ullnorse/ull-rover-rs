//! Live JPEG quantization AIMD controller for variable Wi-Fi links.

use crate::message::{Quality, Settings};

/// Adjusts the sensor's live JPEG quantization scale (`effective`) between the
/// user's chosen `target` and [`MAX_ADAPT`](Self::MAX_ADAPT) (or
/// [`Quality::MAX`] when `target > MAX_ADAPT`) while keeping `target` untouched
/// for the browser's slider.
///
/// Congestion backs off quickly (`+6` at most every
/// [`BACKOFF_COOLDOWN_MS`](Self::BACKOFF_COOLDOWN_MS)) so frame byte sizes drop
/// before socket buffers stall; sustained clean delivery recovers additively
/// (`-2` after [`RECOVERY_MS`](Self::RECOVERY_MS) of continuous health) back to
/// `target`.
///
/// Times are in milliseconds from any monotonic start.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct AdaptiveQuality {
    target: Quality,
    effective: Quality,
    last_backoff_ms: Option<u64>,
    healthy_since_ms: Option<u64>,
}

impl Default for AdaptiveQuality {
    fn default() -> Self {
        Self::new(Settings::default().quality)
    }
}

impl AdaptiveQuality {
    /// Highest quantization scale automatic backoff reaches when
    /// `target <= MAX_ADAPT`. If the user sets `target > MAX_ADAPT`, backoff can
    /// still reach [`Quality::MAX`].
    pub const MAX_ADAPT: u8 = 36;
    /// Quantization step added on congestion (coarser, smaller JPEG).
    pub const BACKOFF_STEP: u8 = 6;
    /// Quantization step subtracted after sustained healthy delivery (finer).
    pub const RECOVERY_STEP: u8 = 2;
    /// Minimum time between two consecutive backoff steps.
    pub const BACKOFF_COOLDOWN_MS: u64 = 250;
    /// Continuous healthy window required before each recovery step.
    pub const RECOVERY_MS: u64 = 1500;
    /// Frame drain duration above which the link is treated as congested.
    pub const DRAIN_BACKOFF_MS: u32 = 50;
    /// Frame drain duration below which delivery counts as healthy.
    pub const DRAIN_HEALTHY_MS: u32 = 25;
    /// Outbound TCP progress stall at or above which the link is congested.
    pub const STUCK_BACKOFF_MS: u32 = 80;

    /// Starts with `effective == target` and clear timers.
    #[must_use]
    pub const fn new(target: Quality) -> Self {
        Self {
            target,
            effective: target,
            last_backoff_ms: None,
            healthy_since_ms: None,
        }
    }

    /// The user-selected quality reported in [`Status`](crate::Status).
    #[must_use]
    pub const fn target(&self) -> Quality {
        self.target
    }

    /// The live quality to program on the camera sensor.
    #[must_use]
    pub const fn effective(&self) -> Quality {
        self.effective
    }

    /// Upper bound for `effective` given the current `target`.
    #[must_use]
    pub const fn ceiling(&self) -> u8 {
        if self.target.get() > Self::MAX_ADAPT {
            Quality::MAX
        } else {
            Self::MAX_ADAPT
        }
    }

    /// Applies a user-chosen target immediately to both `target` and
    /// `effective`, clearing backoff and recovery timers.
    pub const fn set_target(&mut self, target: Quality) {
        self.target = target;
        self.effective = target;
        self.last_backoff_ms = None;
        self.healthy_since_ms = None;
    }

    /// Resets `effective` back to `target` and clears timers. Returns
    /// `Some((previous, target))` when `effective` actually changed.
    pub const fn reset(&mut self) -> Option<(Quality, Quality)> {
        let prev = self.effective;
        self.effective = self.target;
        self.last_backoff_ms = None;
        self.healthy_since_ms = None;
        if prev.get() != self.target.get() {
            Some((prev, self.target))
        } else {
            None
        }
    }

    /// Feeds one delivery observation and updates `effective`. Returns
    /// `Some((previous, next))` only when `effective` changed.
    ///
    /// When `any_stalled` is `true` (another active viewer is stalled on its
    /// `SendWindow`), healthy observations on this viewer reset the recovery
    /// streak without advancing recovery, preventing two-viewer oscillation.
    pub fn observe(
        &mut self,
        now_ms: u64,
        skipped: u32,
        drain_ms: u32,
        stuck_ms: u32,
        viewers_active: bool,
        any_stalled: bool,
    ) -> Option<(Quality, Quality)> {
        if !viewers_active {
            return self.reset();
        }

        let congested = skipped > 0
            || drain_ms > Self::DRAIN_BACKOFF_MS
            || stuck_ms >= Self::STUCK_BACKOFF_MS;
        if congested {
            self.healthy_since_ms = None;
            let ready = self
                .last_backoff_ms
                .is_none_or(|at| now_ms.saturating_sub(at) >= Self::BACKOFF_COOLDOWN_MS);
            if !ready {
                return None;
            }
            let prev = self.effective;
            let next_raw = prev.get().saturating_add(Self::BACKOFF_STEP).min(self.ceiling());
            if next_raw != prev.get()
                && let Some(next) = Quality::new(next_raw)
            {
                self.effective = next;
                self.last_backoff_ms = Some(now_ms);
                return Some((prev, next));
            }
            return None;
        }

        let healthy =
            !any_stalled && skipped == 0 && drain_ms < Self::DRAIN_HEALTHY_MS && stuck_ms == 0;
        if !healthy {
            // Hysteresis band (`25..=50 ms` drain, `1..79 ms` stuck, or another
            // viewer stalled on SendWindow): hold steady without oscillating,
            // and require a fresh 1500 ms healthy streak afterwards before
            // recovering.
            self.healthy_since_ms = None;
            return None;
        }

        if self.effective.get() <= self.target.get() {
            self.healthy_since_ms = None;
            return None;
        }

        let since = *self.healthy_since_ms.get_or_insert(now_ms);
        if now_ms.saturating_sub(since) < Self::RECOVERY_MS {
            return None;
        }

        let prev = self.effective;
        let next_raw = prev
            .get()
            .saturating_sub(Self::RECOVERY_STEP)
            .max(self.target.get());
        let next = Quality::new(next_raw)?;
        self.effective = next;
        self.healthy_since_ms = if next.get() > self.target.get() {
            Some(now_ms)
        } else {
            None
        };
        (next != prev).then_some((prev, next))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn q(scale: u8) -> Quality {
        Quality::new(scale).expect("valid test quality")
    }

    #[test]
    fn starts_at_default_target_twelve() {
        let aq = AdaptiveQuality::default();
        assert_eq!(aq.target(), q(12));
        assert_eq!(aq.effective(), q(12));
        assert_eq!(aq.ceiling(), 36);
    }

    #[test]
    fn backs_off_on_each_congestion_signal_with_cooldown_and_clamps_at_max_adapt() {
        let mut aq = AdaptiveQuality::default();

        // 1) skipped > 0 triggers immediate +6 backoff (12 -> 18).
        assert_eq!(aq.observe(1000, 1, 10, 0, true, false), Some((q(12), q(18))));
        assert_eq!(aq.target(), q(12));
        assert_eq!(aq.effective(), q(18));

        // Within 250 ms cooldown, further congestion holds at 18.
        assert_eq!(aq.observe(1100, 3, 90, 120, true, false), None);
        assert_eq!(aq.observe(1249, 1, 0, 0, true, false), None);

        // 2) At 1250 ms, drain_ms > 50 triggers +6 (18 -> 24).
        assert_eq!(aq.observe(1250, 0, 51, 0, true, false), Some((q(18), q(24))));

        // 3) At 1500 ms, stuck_ms >= 80 triggers +6 (24 -> 30).
        assert_eq!(aq.observe(1500, 0, 0, 80, true, false), Some((q(24), q(30))));

        // 4) At 1750 ms, another congestion event reaches MAX_ADAPT = 36.
        assert_eq!(aq.observe(1750, 2, 0, 0, true, false), Some((q(30), q(36))));

        // Clamped at 36 while target <= 36.
        assert_eq!(aq.observe(2100, 5, 200, 300, true, false), None);
        assert_eq!(aq.effective(), q(36));
        assert_eq!(aq.target(), q(12));
    }

    #[test]
    fn high_user_target_above_max_adapt_can_still_back_off_to_forty() {
        let mut aq = AdaptiveQuality::new(q(37));
        assert_eq!(aq.ceiling(), Quality::MAX);
        assert_eq!(aq.effective(), q(37));

        assert_eq!(aq.observe(500, 1, 0, 0, true, false), Some((q(37), q(40))));
        assert_eq!(aq.observe(900, 1, 0, 0, true, false), None);
        assert_eq!(aq.effective(), q(40));
        assert_eq!(aq.target(), q(37));

        // Recovers back to 37 after 1500 ms + 1500 ms of healthy frames.
        assert_eq!(aq.observe(1000, 0, 5, 0, true, false), None);
        assert_eq!(aq.observe(2500, 0, 5, 0, true, false), Some((q(40), q(38))));
        assert_eq!(aq.observe(4000, 0, 5, 0, true, false), Some((q(38), q(37))));
        assert_eq!(aq.observe(6000, 0, 5, 0, true, false), None);
    }

    #[test]
    fn recovers_smoothly_only_after_continuous_healthy_window() {
        let mut aq = AdaptiveQuality::default();
        assert_eq!(aq.observe(100, 1, 0, 0, true, false), Some((q(12), q(18))));

        // Start healthy streak at t = 200 ms.
        assert_eq!(aq.observe(200, 0, 10, 0, true, false), None);
        assert_eq!(aq.observe(1699, 0, 24, 0, true, false), None);

        // Hysteresis band (drain_ms == 25 or stuck_ms > 0) breaks the streak
        // without backing off!
        assert_eq!(aq.observe(1699, 0, 25, 0, true, false), None);
        assert_eq!(aq.observe(1800, 0, 10, 0, true, false), None); // new streak starts at 1800
        assert_eq!(aq.observe(3299, 0, 10, 0, true, false), None);

        // 1500 ms after 1800 -> steps down by 2 (18 -> 16).
        assert_eq!(aq.observe(3300, 0, 10, 0, true, false), Some((q(18), q(16))));
        // Next step needs another full 1500 ms.
        assert_eq!(aq.observe(4799, 0, 10, 0, true, false), None);
        assert_eq!(aq.observe(4800, 0, 10, 0, true, false), Some((q(16), q(14))));
        assert_eq!(aq.observe(6300, 0, 10, 0, true, false), Some((q(14), q(12))));
        // Clamped at target (12).
        assert_eq!(aq.observe(9000, 0, 5, 0, true, false), None);
        assert_eq!(aq.effective(), q(12));
    }

    #[test]
    fn congestion_during_cooldown_still_resets_healthy_timer() {
        let mut aq = AdaptiveQuality::default();
        assert_eq!(aq.observe(1000, 1, 0, 0, true, false), Some((q(12), q(18))));
        // Healthy frame at 1050 starts timer, then congestion at 1150 (inside
        // cooldown) must clear the healthy timer so 2550 does not recover early.
        assert_eq!(aq.observe(1050, 0, 5, 0, true, false), None);
        assert_eq!(aq.observe(1150, 0, 60, 0, true, false), None);
        assert_eq!(aq.observe(1200, 0, 5, 0, true, false), None);
        assert_eq!(aq.observe(2650, 0, 5, 0, true, false), None);
        assert_eq!(aq.observe(2700, 0, 5, 0, true, false), Some((q(18), q(16))));
    }

    #[test]
    fn set_target_and_zero_viewers_reset_immediately() {
        let mut aq = AdaptiveQuality::default();
        assert_eq!(aq.observe(100, 2, 80, 0, true, false), Some((q(12), q(18))));
        assert_eq!(aq.observe(400, 2, 80, 0, true, false), Some((q(18), q(24))));

        // User moves slider to 8 -> immediate target=8, effective=8, timers cleared.
        aq.set_target(q(8));
        assert_eq!(aq.target(), q(8));
        assert_eq!(aq.effective(), q(8));
        // Cooldown was cleared too, so immediate congestion from 8 can back off right away.
        assert_eq!(aq.observe(450, 1, 0, 0, true, false), Some((q(8), q(14))));

        // Last viewer disconnects -> resets back to target (8) so next viewer starts crisp.
        assert_eq!(aq.observe(500, 0, 0, 0, false, false), Some((q(14), q(8))));
        assert_eq!(aq.effective(), q(8));
        assert_eq!(aq.observe(600, 0, 0, 0, false, false), None);
    }

    #[test]
    fn recovery_stays_suppressed_while_another_viewer_is_stalled() {
        let mut aq = AdaptiveQuality::default();
        assert_eq!(aq.observe(1000, 1, 0, 0, true, false), Some((q(12), q(18))));

        // Viewer 0 starts a healthy streak at 1100, almost reaching 1500 ms.
        assert_eq!(aq.observe(1100, 0, 5, 0, true, false), None);
        assert_eq!(aq.observe(2500, 0, 5, 0, true, false), None);

        // Viewer 1 stalls on SendWindow (`any_stalled == true`): recovery must
        // stay suppressed and clear the streak even across > 1500 ms of healthy
        // frames from Viewer 0.
        assert_eq!(aq.observe(2600, 0, 5, 0, true, true), None);
        assert_eq!(aq.observe(5000, 0, 5, 0, true, true), None);
        assert_eq!(aq.effective(), q(18));

        // Once Viewer 1 clears, a full fresh 1500 ms healthy streak is required.
        assert_eq!(aq.observe(5100, 0, 5, 0, true, false), None);
        assert_eq!(aq.observe(6599, 0, 5, 0, true, false), None);
        assert_eq!(aq.observe(6600, 0, 5, 0, true, false), Some((q(18), q(16))));
    }
}
