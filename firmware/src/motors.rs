//! The car's motor wiring: two `ull-l298n` channels on `MCPWM0` (`GPIO14`/`15`
//! on the left, `GPIO13`/`12` on the right). `LEDC` stays free for the camera.

use esp_hal::peripherals::{GPIO12, GPIO13, GPIO14, GPIO15, MCPWM0};
use rover_drive::Drive;
use ull_esp_platform::mcpwm::{DualPwm, DualPwmConfig, FrequencyError, PwmPin, Rate, Timer};
use ull_l298n::{Channel, Speed};

type Pwm = MCPWM0<'static>;
type Side<const OP: u8> = Channel<PwmPin<'static, Pwm, OP, true>, PwmPin<'static, Pwm, OP, false>>;

/// 2 kHz carrier (`0..=999`, 1000 duty steps), matching the vendor firmware.
const CONFIG: DualPwmConfig = DualPwmConfig::new(Rate::from_khz(2), 999);

/// Both sides of the car.
pub struct Motors {
    left: Side<0>,
    right: Side<1>,
    /// Keeps the `MCPWM0` peripheral clock enabled.
    _timer: Timer<0, Pwm>,
}

impl Motors {
    /// Takes the motor pins and starts with all four outputs low.
    pub fn new(
        mcpwm: Pwm,
        left_forward: GPIO14<'static>,
        left_reverse: GPIO15<'static>,
        right_forward: GPIO13<'static>,
        right_reverse: GPIO12<'static>,
    ) -> Result<Self, FrequencyError> {
        let pwm = DualPwm::new(
            mcpwm,
            CONFIG,
            left_forward,
            left_reverse,
            right_forward,
            right_reverse,
        )?;
        Ok(Self {
            left: Channel::new(pwm.op0.0, pwm.op0.1),
            right: Channel::new(pwm.op1.0, pwm.op1.1),
            _timer: pwm.timer,
        })
    }

    /// Applies `drive` from the next PWM period.
    pub fn set(&mut self, drive: Drive) {
        let Ok(()) = self.left.set_speed(Speed::new(drive.left()));
        let Ok(()) = self.right.set_speed(Speed::new(drive.right()));
    }
}
