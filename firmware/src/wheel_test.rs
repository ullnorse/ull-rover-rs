#![no_std]
#![no_main]
//! Wheel test: five seconds after boot, runs each side forward and backward,
//! then the whole car, then stops until the next reset. Lift the wheels off
//! the table first.

use embassy_executor::Spawner;
use embassy_time::Timer;
use rover_drive::Drive;
use ull_esp_platform::{mcpwm, restart, runtime};

use crate::motors::Motors;

mod motors;

ull_esp_platform::firmware_app_desc!();

/// 60 %: enough to start the gear motors, below full speed.
const SPEED: i16 = 600;

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    runtime::run_app(spawner, run).await;
}

async fn run(_spawner: Spawner) -> Result<(), &'static str> {
    restart::set_emergency_shutdown(mcpwm::force_mcpwm0_outputs_low);
    let peripherals = esp_hal::init(runtime::max_clock_config());
    runtime::init_default_heap();
    runtime::start(peripherals.TIMG0);
    let mut motors = Motors::new(
        peripherals.MCPWM0,
        peripherals.GPIO14,
        peripherals.GPIO15,
        peripherals.GPIO13,
        peripherals.GPIO12,
    )
    .map_err(|_| "motor PWM frequency")?;

    log::info!("wheel test in 5 s, lift the wheels");
    Timer::after_secs(5).await;

    let steps = [
        ("left side forward", Drive::new(SPEED, 0)),
        ("left side backward", Drive::new(-SPEED, 0)),
        ("right side forward", Drive::new(0, SPEED)),
        ("right side backward", Drive::new(0, -SPEED)),
        ("forward", Drive::mix(SPEED, 0)),
        ("backward", Drive::mix(-SPEED, 0)),
        ("spin right", Drive::mix(0, SPEED)),
        ("spin left", Drive::mix(0, -SPEED)),
    ];
    for (name, drive) in steps {
        log::info!("{name}");
        motors.set(drive);
        Timer::after_millis(1500).await;
        motors.set(Drive::STOP);
        Timer::after_millis(500).await;
    }
    log::info!("done, reset to repeat");

    // Returning would drop `motors` and with it the PWM clock.
    core::future::pending().await
}
