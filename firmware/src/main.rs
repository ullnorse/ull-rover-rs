#![no_std]
#![no_main]
//! Rover firmware: a phone joins the rover's Wi-Fi network, opens its page,
//! sees the camera live and drives the car.

use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_net::Stack;
use embassy_time::{Duration, Instant, Timer};
use esp_alloc::MemoryCapability;
use static_cell::StaticCell;
use ull_esp_board_esp32_cam::{Board, BoardError};
use ull_esp_platform::{restart, runtime};

use crate::camera::{Camera, Losses};
use crate::server::Counters;

mod camera;
mod drive;
mod heap;
mod listen;
mod motors;
mod network;
mod server;
mod turns;

esp_bootloader_esp_idf::esp_app_desc!();

/// Time between two lines of counters in the log.
const REPORT_INTERVAL: Duration = Duration::from_secs(5);

#[derive(Debug, thiserror::Error)]
enum StartError {
    #[error("{0}")]
    Board(#[from] BoardError),
    #[error("motor PWM frequency")]
    Motors,
    #[error("cannot spawn the {0} task")]
    Task(&'static str),
    #[cfg(feature = "home-wifi")]
    #[error("no home Wi-Fi name in this build and none saved on the board")]
    NoCredentials,
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    runtime::run_app(spawner, run).await;
}

async fn run(spawner: Spawner) -> Result<(), StartError> {
    static CAMERA: StaticCell<Camera> = StaticCell::new();

    let peripherals = esp_hal::init(Board::default_config());
    runtime::init_default_heap();
    runtime::start(peripherals.TIMG0);
    let board = ull_esp_board_esp32_cam::take_board!(peripherals);
    // The motor inputs share the SD card's pins: GPIO12/13 on the left and
    // GPIO15/14 on the right. Start MCPWM0 stopped at once so none of them
    // floats while the camera starts.
    drive::start(
        spawner,
        peripherals.MCPWM0,
        board.sd.d2,
        board.sd.d3,
        board.sd.cmd,
        board.sd.clk,
    )?;
    let reset = restart::last();
    log::info!(
        "ull-rover, last reset: {:?} {}",
        reset.cause,
        reset.detail().unwrap_or("")
    );

    let (camera, driver) = match camera::start(board.camera, board.flash_led).await {
        Ok(started) => started,
        Err(err) => {
            log::error!("camera: {err}");
            log::error!("camera: check the ribbon cable and the 5 V supply; restarting in 5 s");
            Timer::after_secs(5).await;
            return Err(err.into());
        }
    };
    let camera = CAMERA.init(camera);
    spawner.spawn(camera::task(camera, driver).map_err(|_| StartError::Task("camera"))?);

    let stack = network::start(spawner, board.wifi, board.flash)?;
    server::start(spawner, stack, camera)?;
    join(announce(stack), report(camera)).await.0
}

/// Logs the address to open, each time the network comes up.
async fn announce(stack: Stack<'static>) -> ! {
    loop {
        stack.wait_config_up().await;
        if let Some(config) = stack.config_v4() {
            log::info!("open http://{}/", config.address.address());
        }
        stack.wait_config_down().await;
    }
}

/// Logs the counters for good, and the camera's losses when they grew.
async fn report(camera: &Camera) -> ! {
    let mut last = (Instant::now(), server::counters());
    let mut last_losses = Losses::default();
    loop {
        Timer::after(REPORT_INTERVAL).await;
        let (now, counters) = (Instant::now(), server::counters());
        let Counters { sent, skipped } = counters.since(last.1);
        let millis = (now - last.0).as_millis().max(1);
        let sent_x10 = u64::from(sent) * 10_000 / millis;
        last = (now, counters);

        let captured_x10 = camera.fps_x10();
        let free = heap::free_internal();
        let free_psram = esp_alloc::HEAP.free_caps(MemoryCapability::External.into());
        let (stack, stack_size) = runtime::main_stack_peak();
        log::info!(
            "captured {}.{} fps, sent {}.{} fps, skipped {skipped}, longest gap {} ms, \
             viewers {}, free {} KiB, lowest {} KiB, PSRAM {} KiB, stack {stack} of {stack_size}",
            captured_x10 / 10,
            captured_x10 % 10,
            sent_x10 / 10,
            sent_x10 % 10,
            server::take_longest_gap_ms(),
            server::viewers(),
            free / 1024,
            heap::lowest_internal() / 1024,
            free_psram / 1024,
        );
        let losses = camera.losses();
        if losses != last_losses {
            log::warn!("camera since boot: {losses:?}");
            last_losses = losses;
        }
    }
}
