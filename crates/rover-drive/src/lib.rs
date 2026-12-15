#![no_std]
//! Differential drive math. No hardware access, so it is tested on the host.

/// Full scale of every speed, throttle and turn: 1000 is 100 %.
pub const FULL: i16 = 1000;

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

    #[must_use]
    pub const fn left(self) -> i16 {
        self.left
    }

    #[must_use]
    pub const fn right(self) -> i16 {
        self.right
    }
}

/// Duty of the two inputs of an H-bridge channel, `0..=FULL`. At most one is
/// above zero.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct Duty {
    pub forward: u16,
    pub reverse: u16,
}

impl Duty {
    #[must_use]
    pub fn from_speed(speed: i16) -> Self {
        let duty = speed.unsigned_abs().min(FULL.unsigned_abs());
        if speed >= 0 {
            Self {
                forward: duty,
                reverse: 0,
            }
        } else {
            Self {
                forward: 0,
                reverse: duty,
            }
        }
    }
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
        assert_eq!(
            Duty::from_speed(i16::MIN),
            Duty {
                forward: 0,
                reverse: 1000
            }
        );
    }

    #[test]
    fn only_one_input_is_driven() {
        assert_eq!(
            Duty::from_speed(250),
            Duty {
                forward: 250,
                reverse: 0
            }
        );
        assert_eq!(
            Duty::from_speed(-250),
            Duty {
                forward: 0,
                reverse: 250
            }
        );
        assert_eq!(
            Duty::from_speed(0),
            Duty {
                forward: 0,
                reverse: 0
            }
        );
    }
}
