//! The car's motor wiring: two `ull-l298n` channels on MCPWM0. LEDC is left
//! to the camera, which makes its sensor clock with it.

use core::convert::Infallible;

use esp_hal::mcpwm::operator::{PwmPin, PwmPinConfig};
use esp_hal::mcpwm::timer::{PwmWorkingMode, Timer};
use esp_hal::mcpwm::{FrequencyError, McPwm, PeripheralClockConfig};
use esp_hal::peripherals::{GPIO12, GPIO13, GPIO14, GPIO15, MCPWM0};
use esp_hal::time::Rate;
use rover_drive::Drive;
use ull_l298n::{Channel, Speed};

type Pwm = MCPWM0<'static>;
type Side<const OP: u8> = Channel<PwmPin<'static, Pwm, OP, true>, PwmPin<'static, Pwm, OP, false>>;

/// The vendor firmware's PWM frequency.
const FREQUENCY: Rate = Rate::from_khz(2);
/// The timer counts `0..=PERIOD`: 1000 duty steps.
const PERIOD: u16 = 999;

/// Both sides of the car.
pub struct Motors {
    left: Side<0>,
    right: Side<1>,
    /// Keeps the MCPWM clock on: the pins do not.
    _timer: Timer<0, Pwm>,
}

impl Motors {
    /// Takes the motor pins and starts stopped.
    pub fn new(
        mcpwm: Pwm,
        left_forward: GPIO12<'static>,
        left_reverse: GPIO13<'static>,
        right_forward: GPIO15<'static>,
        right_reverse: GPIO14<'static>,
    ) -> Result<Self, FrequencyError> {
        const PIN_A: PwmPinConfig<true> = PwmPinConfig::UP_ACTIVE_HIGH;
        const PIN_B: PwmPinConfig<false> = PwmPinConfig::UP_ACTIVE_HIGH;

        let clock = PeripheralClockConfig::with_frequency(Rate::from_mhz(40))?;
        let timer_clock =
            clock.timer_clock_with_frequency(PERIOD, PwmWorkingMode::Increase, FREQUENCY)?;
        let McPwm {
            timer0: mut timer,
            operator0: mut left,
            operator1: mut right,
            ..
        } = McPwm::new(mcpwm, clock);
        left.set_timer(&timer);
        right.set_timer(&timer);
        // The compare values are 0 after reset, so the outputs start low.
        let (forward, reverse) = left.with_pins(left_forward, PIN_A, left_reverse, PIN_B);
        let left = Channel::new(forward, reverse);
        let (forward, reverse) = right.with_pins(right_forward, PIN_A, right_reverse, PIN_B);
        let right = Channel::new(forward, reverse);
        timer.start(timer_clock);
        Ok(Self {
            left,
            right,
            _timer: timer,
        })
    }

    /// Applies `drive` from the next PWM period.
    pub fn set(&mut self, drive: Drive) {
        let Ok(()) = self.try_set(drive);
    }

    fn try_set(&mut self, drive: Drive) -> Result<(), Infallible> {
        self.left.set_speed(Speed::new(drive.left()))?;
        self.right.set_speed(Speed::new(drive.right()))
    }
}
