//! The L298N, driven from MCPWM0. LEDC is left to the camera, which makes
//! its sensor clock with it.

use core::fmt;

use esp_hal::mcpwm::operator::{PwmPin, PwmPinConfig};
use esp_hal::mcpwm::timer::{PwmWorkingMode, Timer};
use esp_hal::mcpwm::{FrequencyError, McPwm, PeripheralClockConfig};
use esp_hal::peripherals::{GPIO12, GPIO13, GPIO14, GPIO15, MCPWM0};
use esp_hal::time::Rate;
use rover_drive::{Drive, Duty, FULL};

type Pwm = MCPWM0<'static>;

/// The vendor firmware's PWM frequency.
const FREQUENCY: Rate = Rate::from_khz(2);
/// The timer counts `0..=PERIOD`, one step per duty step, so a duty of
/// [`FULL`] is never reached and the output stays high.
const PERIOD: u16 = FULL.unsigned_abs() - 1;

#[derive(Debug)]
pub struct MotorError(FrequencyError);

impl fmt::Display for MotorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "motor PWM frequency: {:?}", self.0)
    }
}

impl From<FrequencyError> for MotorError {
    fn from(err: FrequencyError) -> Self {
        Self(err)
    }
}

/// Both H-bridge channels. Each side has a forward and a reverse input; the
/// enable jumpers stay on the L298N, so both inputs low brakes.
pub struct Motors {
    left_forward: PwmPin<'static, Pwm, 0, true>,
    left_reverse: PwmPin<'static, Pwm, 0, false>,
    right_forward: PwmPin<'static, Pwm, 1, true>,
    right_reverse: PwmPin<'static, Pwm, 1, false>,
    /// Keeps the MCPWM clock on: the pins do not.
    timer: Timer<0, Pwm>,
}

impl Motors {
    /// Takes the motor pins and starts stopped.
    pub fn new(
        mcpwm: Pwm,
        left_forward: GPIO12<'static>,
        left_reverse: GPIO13<'static>,
        right_forward: GPIO15<'static>,
        right_reverse: GPIO14<'static>,
    ) -> Result<Self, MotorError> {
        let clock = PeripheralClockConfig::with_frequency(Rate::from_mhz(40))?;
        let mut mcpwm = McPwm::new(mcpwm, clock);
        mcpwm.operator0.set_timer(&mcpwm.timer0);
        mcpwm.operator1.set_timer(&mcpwm.timer0);
        let (left_forward, left_reverse) = mcpwm.operator0.with_pins(
            left_forward,
            PwmPinConfig::UP_ACTIVE_HIGH,
            left_reverse,
            PwmPinConfig::UP_ACTIVE_HIGH,
        );
        let (right_forward, right_reverse) = mcpwm.operator1.with_pins(
            right_forward,
            PwmPinConfig::UP_ACTIVE_HIGH,
            right_reverse,
            PwmPinConfig::UP_ACTIVE_HIGH,
        );
        let mut motors = Self {
            left_forward,
            left_reverse,
            right_forward,
            right_reverse,
            timer: mcpwm.timer0,
        };
        motors.set(Drive::STOP);
        motors.timer.start(clock.timer_clock_with_frequency(
            PERIOD,
            PwmWorkingMode::Increase,
            FREQUENCY,
        )?);
        Ok(motors)
    }

    /// Applies `drive` from the next PWM period.
    pub fn set(&mut self, drive: Drive) {
        let left = Duty::from_speed(drive.left());
        let right = Duty::from_speed(drive.right());
        self.left_forward.set_timestamp(left.forward);
        self.left_reverse.set_timestamp(left.reverse);
        self.right_forward.set_timestamp(right.forward);
        self.right_reverse.set_timestamp(right.reverse);
    }
}
