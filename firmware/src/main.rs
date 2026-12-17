#![no_std]
#![no_main]
//! Rover firmware: a phone joins the rover's Wi-Fi network, opens its page,
//! sees the camera live and drives the car.

use embassy_executor::Spawner;
use embassy_net::Stack;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use esp_alloc::MemoryCapability;
use esp_hal::peripherals::MCPWM0;
use esp_hal::system::Cpu;
use ull_esp_board_esp32_cam::{Board, BoardError, CameraParts, Led, PsramVaddrMode, SdPins};
use ull_esp_platform::{restart, runtime};

use crate::camera::{Camera, Local as CameraLocal, Losses};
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
/// Second-core (`AppCpu`) main stack in internal SRAM: runs `drive::task`,
/// `camera::task`, `camera::relay`, `report`, and the `I2S0` camera DMA ISR.
const APP_STACK_BYTES: usize = 8192;

static APP_READY: Signal<CriticalSectionRawMutex, Result<&'static Camera, StartError>> =
    Signal::new();

struct AppParts {
    mcpwm: MCPWM0<'static>,
    sd: SdPins,
    camera: CameraParts,
    flash_led: Led,
}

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
    let peripherals = esp_hal::init(Board::default_config());
    runtime::init_default_heap();
    runtime::start(peripherals.TIMG0);
    let mcpwm = peripherals.MCPWM0;
    let parts = ull_esp_board_esp32_cam::board_parts!(peripherals);
    // Start Core 1 (`AppCpu`) first so its cache is enabled while Core 0 probes
    // and maps all 4 MiB of PSRAM in hardware-coherent `Evenodd` mode and arms
    // `esp-hal`'s TIMG1 WDT-3.15 cache-livelock workaround.
    let (_watchdog, wifi, flash) =
        runtime::start_second_core_with_setup::<APP_STACK_BYTES, _, _>(
            peripherals.CPU_CTRL,
            move || {
                let board = Board::from_parts_with_psram(parts, PsramVaddrMode::Evenodd);
                let app_parts = AppParts {
                    mcpwm,
                    sd: board.sd,
                    camera: board.camera,
                    flash_led: board.flash_led,
                };
                ((board.watchdog, board.wifi, board.flash), app_parts)
            },
            |app_spawner, app_parts| match run_app_core(app_spawner, app_parts) {
                Ok(token) => app_spawner.spawn(token),
                Err(_) => APP_READY.signal(Err(StartError::Task("app-core"))),
            },
        );
    let reset = restart::last();
    log::info!(
        "ull-rover on {:?}, last reset: {:?} {}",
        Cpu::current(),
        reset.cause,
        reset.detail().unwrap_or("")
    );

    let camera = APP_READY.wait().await?;
    let stack = network::start(spawner, wifi, flash)?;
    server::start(spawner, stack, camera)?;
    announce(stack).await
}

/// Core 1 (`AppCpu`) owns MCPWM0 motor control, I2S0 camera DMA + SCCB sensor
/// control, and the 5-second UART telemetry report, keeping Core 0 (`ProCpu`)
/// dedicated to Wi-Fi, `smoltcp` and the HTTP/WebSocket workers.
#[embassy_executor::task]
async fn run_app_core(spawner: Spawner, parts: AppParts) {
    // The motor inputs share the SD card's pins: GPIO14/15 on the left and
    // GPIO13/12 on the right. Start MCPWM0 stopped at once so none of them
    // floats while the camera starts.
    if let Err(err) = drive::start(
        spawner,
        parts.mcpwm,
        parts.sd.clk,
        parts.sd.cmd,
        parts.sd.d3,
        parts.sd.d2,
    ) {
        APP_READY.signal(Err(err));
        return;
    }
    log::info!(
        "core 1 ({:?}): drive ready, starting camera and telemetry",
        Cpu::current()
    );

    let (camera, local) = match camera::start(spawner, parts.camera, parts.flash_led).await {
        Ok(started) => started,
        Err(err) => {
            log::error!("camera: {err}");
            log::error!("camera: check the ribbon cable and the 5 V supply; restarting in 5 s");
            Timer::after_secs(5).await;
            APP_READY.signal(Err(err));
            return;
        }
    };
    APP_READY.signal(Ok(camera));
    report(camera, local).await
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
async fn report(camera: &Camera, local: CameraLocal) -> ! {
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
        let (stack0, stack0_size) = runtime::main_stack_peak();
        let (stack1, stack1_size) = runtime::app_stack_peak();
        log::info!(
            "captured {}.{} fps, sent {}.{} fps, skipped {skipped}, longest gap {} ms, \
             viewers {}, free {} KiB, lowest {} KiB, PSRAM {} KiB, \
             stack {stack0} of {stack0_size}, core1 stack {stack1} of {stack1_size}",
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
        let losses = local.losses();
        if losses != last_losses {
            log::warn!("camera since boot: {losses:?}");
            last_losses = losses;
        }
    }
}
