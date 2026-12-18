#![no_std]
//! Differential drive math, torque-floor mapping, and slew-rate limiting.
//! No hardware access, so it is tested on the host.

/// Full scale of every speed, throttle and turn: 1000 is 100 %.
pub const FULL: i16 = 1000;

/// Default minimum non-zero wheel duty (40.0 %) to overcome TT gear-motor
/// stiction on a 4WD skid-steer chassis.
pub const DEFAULT_MIN_DUTY: i16 = 400;

/// Default upward acceleration step per 20 ms tick (12.0 % duty per tick,
/// ramping from the 40 % floor to 100 % in 100 ms).
pub const DEFAULT_SLEW_STEP: i16 = 120;

/// Control-loop tick period in milliseconds while ramping wheel speeds.
pub const DEFAULT_SLEW_TICK_MS: u64 = 20;

const fn clamp_range(value: i16, min: i16, max: i16) -> i16 {
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

/// Speed of each side, `-FULL..=FULL`, positive is forward. The two wheels of
/// a side share one H-bridge and always turn together.
#[derive(Debug, Copy, Clone, Default, Eq, PartialEq)]
pub struct Drive {
    left: i16,
    right: i16,
}

impl Drive {
    pub const STOP: Self = Self { left: 0, right: 0 };

    /// Sets each side directly, clamped to full scale.
    #[must_use]
    pub fn new(left: i16, right: i16) -> Self {
        Self {
            left: left.clamp(-FULL, FULL),
            right: right.clamp(-FULL, FULL),
        }
    }

    /// Mixes a joystick: `throttle` forward, `turn` to the right. When a side
    /// would pass full scale both are scaled down together, so the ratio of
    /// the two, and with it the curve driven, stays the same.
    #[must_use]
    pub fn mix(throttle: i16, turn: i16) -> Self {
        let throttle = i32::from(throttle.clamp(-FULL, FULL));
        let turn = i32::from(turn.clamp(-FULL, FULL));
        let (left, right) = (throttle + turn, throttle - turn);
        let full = i32::from(FULL);
        let peak = left.abs().max(right.abs()).max(full);
        Self {
            left: (left * full / peak) as i16,
            right: (right * full / peak) as i16,
        }
    }

    /// Applies a minimum torque floor `min_duty` (`0..=FULL`) to both sides,
    /// keeping exact `0` at `0`.
    #[must_use]
    pub const fn with_min_duty(self, min_duty: i16) -> Self {
        Self {
            left: map_wheel_duty(self.left, min_duty),
            right: map_wheel_duty(self.right, min_duty),
        }
    }

    #[must_use]
    pub const fn left(self) -> i16 {
        self.left
    }

    #[must_use]
    pub const fn right(self) -> i16 {
        self.right
    }
}

/// Maps a single wheel command in `-FULL..=FULL` so non-zero magnitudes lie in
/// `min_duty..=FULL`, keeping exact `0` at `0` and preserving sign symmetry.
///
/// Cheap TT gear motors on a 4WD skid-steer chassis stall below ~38–42 % PWM
/// duty; lifting non-zero commands past that stiction floor lets low-speed
/// straight driving, gentle curves, and in-place turns start reliably without
/// saturating mid-range speeds.
#[must_use]
pub const fn map_wheel_duty(speed: i16, min_duty: i16) -> i16 {
    let clamped = clamp_range(speed, -FULL, FULL);
    if clamped == 0 {
        return 0;
    }
    let floor = clamp_range(min_duty, 0, FULL);
    if floor == 0 {
        return clamped;
    }
    let mag = clamped.unsigned_abs() as i32;
    let floor_i = floor as i32;
    let full_i = FULL as i32;
    let span = full_i - 1;
    // Linearly interpolate 1..=FULL onto floor..=FULL with round-to-nearest.
    let mapped = floor_i + ((mag - 1) * (full_i - floor_i) + span / 2) / span;
    if clamped < 0 {
        -(mapped as i16)
    } else {
        mapped as i16
    }
}

/// Tuning parameters for wheel torque-floor compensation and acceleration slew limiting.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct DriveTuning {
    /// Minimum non-zero wheel duty (`0..=FULL`). `0` disables the floor.
    pub min_duty: i16,
    /// Maximum upward magnitude change per control tick (`1..=FULL`).
    pub slew_step: i16,
}

impl DriveTuning {
    /// Default tuning for a 2S 18650 + L298N + 4WD TT-motor chassis.
    pub const DEFAULT: Self = Self {
        min_duty: DEFAULT_MIN_DUTY,
        slew_step: DEFAULT_SLEW_STEP,
    };

    /// Creates a tuning profile, clamping fields to valid ranges.
    #[must_use]
    pub const fn new(min_duty: i16, slew_step: i16) -> Self {
        Self {
            min_duty: clamp_range(min_duty, 0, FULL),
            slew_step: clamp_range(slew_step, 1, FULL),
        }
    }

    /// Maps each non-zero wheel of `drive` into `self.min_duty..=FULL`.
    #[must_use]
    pub const fn apply_floor(self, drive: Drive) -> Drive {
        drive.with_min_duty(self.min_duty)
    }
}

impl Default for DriveTuning {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Per-wheel acceleration slew-rate limiter.
///
/// Ramps each wheel smoothly *up* in magnitude so taps and stick flicks do not
/// pitch the camera nose violently, while preserving immediate safety stops:
/// - Commanded `0` on either wheel (or [`Drive::STOP`]) snaps to `0` immediately.
/// - [`Self::reset`] snaps both wheels to `0` immediately (deadman / emergency stop).
/// - Crossing zero (reversing direction) drops that wheel to `0` immediately on
///   the reversal tick before ramping into the opposite direction.
/// - Reducing magnitude in the same direction applies immediately without lag.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct SlewLimiter {
    current: Drive,
    max_step: i16,
    start_floor: i16,
}

impl Default for SlewLimiter {
    fn default() -> Self {
        Self::from_tuning(DriveTuning::DEFAULT)
    }
}

impl SlewLimiter {
    /// Creates a slew limiter starting ramps from `0` with `max_step` per tick.
    #[must_use]
    pub const fn new(max_step: i16) -> Self {
        Self::with_start_floor(max_step, 0)
    }

    /// Creates a slew limiter whose first step away from `0` starts at
    /// `start_floor` (clamped to the target magnitude), avoiding dead ticks
    /// inside the motor stall zone before ramping by `max_step`.
    #[must_use]
    pub const fn with_start_floor(max_step: i16, start_floor: i16) -> Self {
        Self {
            current: Drive::STOP,
            max_step: clamp_range(max_step, 1, FULL),
            start_floor: clamp_range(start_floor, 0, FULL),
        }
    }

    /// Creates a slew limiter matched to `tuning`.
    #[must_use]
    pub const fn from_tuning(tuning: DriveTuning) -> Self {
        Self::with_start_floor(tuning.slew_step, tuning.min_duty)
    }

    /// Last output produced by [`Self::step`] / [`Self::step_with_tick`].
    #[must_use]
    pub const fn current(&self) -> Drive {
        self.current
    }

    /// Immediately zeros the internal state (for deadman timeout or `stop_all`).
    pub const fn reset(&mut self) {
        self.current = Drive::STOP;
    }

    /// Advances both sides one control tick toward `target`.
    pub fn step(&mut self, target: Drive) -> Drive {
        self.step_with_tick(target, true)
    }

    /// Updates toward `target`, advancing upward acceleration ramps only when
    /// `advance_ramp` is `true` while always applying stops, reversals, and
    /// speed reductions immediately.
    pub fn step_with_tick(&mut self, target: Drive, advance_ramp: bool) -> Drive {
        let target = Drive::new(target.left, target.right);
        if target == Drive::STOP {
            self.current = Drive::STOP;
            return Drive::STOP;
        }
        self.current = Drive {
            left: step_axis(
                self.current.left,
                target.left,
                self.max_step,
                self.start_floor,
                advance_ramp,
            ),
            right: step_axis(
                self.current.right,
                target.right,
                self.max_step,
                self.start_floor,
                advance_ramp,
            ),
        };
        self.current
    }
}

const fn step_axis(
    cur: i16,
    tgt: i16,
    max_step: i16,
    start_floor: i16,
    advance_ramp: bool,
) -> i16 {
    if tgt == 0 {
        return 0;
    }
    if cur != 0 && (cur > 0) != (tgt > 0) {
        // Direction reversal: drop to zero on this tick before ramping opposite.
        return 0;
    }
    let tgt_mag = tgt.unsigned_abs();
    let cur_mag = cur.unsigned_abs();
    if cur != 0 && tgt_mag <= cur_mag {
        return tgt;
    }
    if !advance_ramp {
        return cur;
    }
    let step = if cur == 0 {
        let initial = if start_floor > max_step {
            start_floor
        } else {
            max_step
        };
        let initial_u = initial.unsigned_abs();
        if tgt_mag < initial_u {
            tgt_mag
        } else {
            initial_u
        }
    } else {
        let next = cur_mag.saturating_add(max_step.unsigned_abs());
        if tgt_mag < next { tgt_mag } else { next }
    };
    let signed = step as i16;
    if tgt < 0 { -signed } else { signed }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn straight_and_spin() {
        assert_eq!(Drive::mix(600, 0), Drive::new(600, 600));
        assert_eq!(Drive::mix(-600, 0), Drive::new(-600, -600));
        assert_eq!(Drive::mix(0, 600), Drive::new(600, -600));
        assert_eq!(Drive::mix(0, 0), Drive::STOP);
    }

    #[test]
    fn saturation_keeps_the_curve() {
        // 1500 : 500 becomes 1000 : 333.
        assert_eq!(Drive::mix(1000, 500), Drive::new(1000, 333));
        assert_eq!(Drive::mix(-1000, 500), Drive::new(-333, -1000));
    }

    #[test]
    fn out_of_range_is_clamped() {
        assert_eq!(Drive::new(i16::MAX, i16::MIN), Drive::new(FULL, -FULL));
        assert_eq!(Drive::mix(i16::MIN, 0), Drive::new(-FULL, -FULL));
    }

    #[test]
    fn torque_floor_keeps_zero_and_scales_small_inputs() {
        let tuning = DriveTuning::DEFAULT;
        assert_eq!(tuning.apply_floor(Drive::STOP), Drive::STOP);
        assert_eq!(map_wheel_duty(0, tuning.min_duty), 0);
        // Smallest positive/negative inputs land on the exact floor.
        assert_eq!(map_wheel_duty(1, tuning.min_duty), tuning.min_duty);
        assert_eq!(map_wheel_duty(-1, tuning.min_duty), -tuning.min_duty);
        // Half-scale maps to exact midpoint of 400..=1000 (700).
        assert_eq!(map_wheel_duty(500, tuning.min_duty), 700);
    }

    #[test]
    fn torque_floor_full_scale_and_symmetry() {
        let tuning = DriveTuning::DEFAULT;
        assert_eq!(map_wheel_duty(FULL, tuning.min_duty), FULL);
        assert_eq!(map_wheel_duty(-FULL, tuning.min_duty), -FULL);
        assert_eq!(map_wheel_duty(i16::MAX, tuning.min_duty), FULL);
        assert_eq!(map_wheel_duty(i16::MIN, tuning.min_duty), -FULL);

        for x in 1..=FULL {
            let pos = map_wheel_duty(x, tuning.min_duty);
            let neg = map_wheel_duty(-x, tuning.min_duty);
            assert_eq!(pos, -neg, "asymmetric at {x}");
            assert!(
                (tuning.min_duty..=FULL).contains(&pos),
                "out of floor range at {x}: {pos}"
            );
            if x > 1 {
                assert!(pos >= map_wheel_duty(x - 1, tuning.min_duty));
            }
        }
    }

    #[test]
    fn torque_floor_skid_steer_at_30_percent() {
        let tuning = DriveTuning::DEFAULT;
        let spin_right = tuning.apply_floor(Drive::mix(0, 300));
        assert_eq!(spin_right, Drive::new(580, -580));

        let straight = tuning.apply_floor(Drive::mix(300, 0));
        assert_eq!(straight, Drive::new(580, 580));

        // Pivot keeps the inner stopped wheel at exact 0.
        let pivot = tuning.apply_floor(Drive::mix(300, 300));
        assert_eq!(pivot, Drive::new(760, 0));
    }

    #[test]
    fn slew_smooth_ramp_up_from_zero() {
        let tuning = DriveTuning::DEFAULT;
        let mut slew = SlewLimiter::from_tuning(tuning);
        let target = tuning.apply_floor(Drive::mix(1000, 0));
        assert_eq!(target, Drive::new(1000, 1000));

        let expected = [400, 520, 640, 760, 880, 1000];
        for duty in expected {
            assert_eq!(slew.step(target), Drive::new(duty, duty));
        }
        // Holding target stays steady.
        assert_eq!(slew.step(target), Drive::new(1000, 1000));
    }

    #[test]
    fn slew_instant_stop_and_reset() {
        let mut slew = SlewLimiter::from_tuning(DriveTuning::DEFAULT);
        slew.step(Drive::new(1000, 1000));
        slew.step(Drive::new(1000, 1000));
        assert_eq!(slew.current(), Drive::new(520, 520));

        // Explicit (0, 0) snaps immediately with zero ramp-down lag.
        assert_eq!(slew.step(Drive::STOP), Drive::STOP);
        assert_eq!(slew.current(), Drive::STOP);

        // Reset also snaps immediately (deadman / stop_all).
        slew.step(Drive::new(800, -800));
        assert_ne!(slew.current(), Drive::STOP);
        slew.reset();
        assert_eq!(slew.current(), Drive::STOP);
    }

    #[test]
    fn slew_drops_to_zero_on_direction_reversal() {
        let mut slew = SlewLimiter::from_tuning(DriveTuning::DEFAULT);
        assert_eq!(slew.step(Drive::new(600, 600)), Drive::new(400, 400));
        assert_eq!(slew.step(Drive::new(600, 600)), Drive::new(520, 520));
        assert_eq!(slew.step(Drive::new(600, 600)), Drive::new(600, 600));

        // Reverse both wheels: tick 0 must drop to 0 immediately.
        assert_eq!(slew.step(Drive::new(-500, -500)), Drive::STOP);
        // Subsequent ticks ramp smoothly into reverse from the floor.
        assert_eq!(slew.step(Drive::new(-500, -500)), Drive::new(-400, -400));
        assert_eq!(slew.step(Drive::new(-500, -500)), Drive::new(-500, -500));
    }

    #[test]
    fn slew_mid_tick_respects_stop_and_reversal_without_accelerating_ramp() {
        let mut slew = SlewLimiter::from_tuning(DriveTuning::DEFAULT);
        // First tick starts at the floor.
        assert_eq!(
            slew.step_with_tick(Drive::new(1000, 1000), true),
            Drive::new(400, 400)
        );
        // Early command wake before 20 ms tick must not accelerate upward ramp.
        assert_eq!(
            slew.step_with_tick(Drive::new(1000, 1000), false),
            Drive::new(400, 400)
        );
        // Reversal mid-tick still drops the reversed wheel to 0 immediately.
        assert_eq!(
            slew.step_with_tick(Drive::new(-600, 1000), false),
            Drive::new(0, 400)
        );
        // Explicit stop mid-tick still snaps to STOP immediately.
        assert_eq!(slew.step_with_tick(Drive::STOP, false), Drive::STOP);
    }

    #[test]
    fn slew_same_direction_deceleration_is_immediate() {
        let mut slew = SlewLimiter::from_tuning(DriveTuning::DEFAULT);
        for _ in 0..6 {
            slew.step(Drive::new(1000, 1000));
        }
        assert_eq!(slew.current(), Drive::new(1000, 1000));
        assert_eq!(slew.step(Drive::new(580, 0)), Drive::new(580, 0));
    }
}
