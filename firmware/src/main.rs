#![no_std]
#![no_main]
//! Rover firmware: a phone joins the rover's Wi-Fi network, opens its page,
//! sees the camera live and drives the car.

use embassy_executor::Spawner;
use embassy_net::Stack;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::peripherals::MCPWM0;
use esp_hal::system::Cpu;
use ull_esp_board_esp32_cam::{
    Board, BoardError, CameraHandle, CameraParts, CaptureLosses, ImageTuning, Led,
    ManagedCameraConfig, PsramVaddrMode, SdPins, Wifi, controller,
};
use ull_esp_platform::error::EspError;
use ull_esp_platform::flash::Flash;
use ull_esp_platform::heap::SystemHealth;
use ull_esp_platform::watchdog::{self, Pulse};
use ull_esp_platform::wifi::{self, WifiLink, WifiStackResources};
use ull_esp_platform::{mcpwm, restart, runtime};

use crate::server::Counters;

mod drive;
mod motors;
mod server;
#[cfg(feature = "xbox-ble")]
mod xbox;

ull_esp_platform::firmware_app_desc!();

const REPORT_INTERVAL: Duration = Duration::from_secs(5);
const APP_STACK_BYTES: usize = 8192;
const TX_POWER_QDBM: i8 = match option_env!("ROVER_WIFI_TX_POWER_QDBM") {
    Some(power) => match i8::from_str_radix(power, 10) {
        Ok(power @ 8..=80) => power,
        _ => panic!("ROVER_WIFI_TX_POWER_QDBM must be 8 to 80"),
    },
    None => 68,
};

static RESOURCES: WifiStackResources<{ server::SOCKETS + 1 }> = WifiStackResources::new();
static CAMERA: CameraHandle<{ server::VIEWERS }> = CameraHandle::new();
static CORE1_PULSE: Pulse = Pulse::new("core1");
static APP_READY: Signal<CriticalSectionRawMutex, Result<(), StartError>> = Signal::new();

#[cfg(not(feature = "home-wifi"))]
static PULSES: &[&Pulse] = &[
    &wifi::PULSE,
    &wifi::DHCP_PULSE,
    &controller::PULSE,
    &drive::PULSE,
    &CORE1_PULSE,
];
#[cfg(feature = "home-wifi")]
static PULSES: &[&Pulse] = &[
    &wifi::PULSE,
    &controller::PULSE,
    &drive::PULSE,
    &CORE1_PULSE,
];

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
    #[error("{0}")]
    Platform(#[from] EspError),
    #[error("motor PWM frequency")]
    Motors,
    #[error("socket buffer allocation failed")]
    Buffers,
    #[error("cannot spawn the {0} task")]
    Task(&'static str),
    #[cfg(feature = "xbox-ble")]
    #[error("BLE init: {0}")]
    Ble(#[from] ull_esp_platform::ble::BleInitError),
    #[cfg(all(feature = "home-wifi", feature = "xbox-ble"))]
    #[error("no Wi-Fi credentials saved or built in (provision with home-wifi first)")]
    NoWifiCredentials,
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    runtime::run_app(spawner, run).await;
}

async fn run(spawner: Spawner) -> Result<(), StartError> {
    restart::set_emergency_shutdown(mcpwm::force_mcpwm0_outputs_low);
    let peripherals = esp_hal::init(Board::default_config());
    #[cfg(not(feature = "xbox-ble"))]
    runtime::init_default_heap();
    #[cfg(feature = "xbox-ble")]
    ull_esp_platform::init_default_heap_sized!(16 * 1024);
    runtime::start(peripherals.TIMG0);
    let mcpwm = peripherals.MCPWM0;
    let parts = ull_esp_board_esp32_cam::board_parts!(peripherals);

    let (watchdog, wifi, flash, bt) = runtime::start_second_core_with_setup::<APP_STACK_BYTES, _, _>(
        peripherals.CPU_CTRL,
        move || {
            let board = Board::from_parts_with_psram(parts, PsramVaddrMode::Evenodd);
            let app_parts = AppParts {
                mcpwm,
                sd: board.sd,
                camera: board.camera,
                flash_led: board.flash_led,
            };
            ((board.watchdog, board.wifi, board.flash, board.bt), app_parts)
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

    APP_READY.wait().await?;
    watchdog.start(spawner, PULSES)?;
    let link = start_wifi(spawner, wifi, flash).await?;
    server::start(spawner, link, &CAMERA)?;
    #[cfg(feature = "xbox-ble")]
    xbox::start(spawner, bt, &CAMERA)?;
    #[cfg(not(feature = "xbox-ble"))]
    let _ = bt;
    announce(link.stack()).await
}

#[embassy_executor::task]
async fn run_app_core(spawner: Spawner, parts: AppParts) {
    if let Err(err) = watchdog::spawn_core_heartbeat(spawner, &CORE1_PULSE, Duration::from_secs(2))
    {
        APP_READY.signal(Err(err.into()));
        return;
    }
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
    if let Err(err) = controller::start(
        spawner,
        &CAMERA,
        parts.camera,
        parts.flash_led,
        ManagedCameraConfig::default().with_image_tuning(ImageTuning::INDOOR),
    )
    .await
    {
        log::error!("camera: {err}");
        log::error!("camera: check the ribbon cable and the 5 V supply; restarting in 5 s");
        Timer::after_secs(5).await;
        APP_READY.signal(Err(err.into()));
        return;
    }
    APP_READY.signal(Ok(()));
    report().await
}

#[cfg(not(feature = "home-wifi"))]
async fn start_wifi(spawner: Spawner, wifi: Wifi, _: Flash) -> Result<WifiLink, StartError> {
    use ull_esp_platform::config::WifiConfig;
    const NAME: &str = match option_env!("ROVER_AP_SSID") {
        Some(name) => name,
        None => "ull-rover",
    };
    const DEFAULT_PASSWORD: &str = "rover-camera";
    const PASSWORD: &str = match option_env!("ROVER_AP_PASSWORD") {
        Some(password) => password,
        None => DEFAULT_PASSWORD,
    };
    const CHANNEL: u8 = match option_env!("ROVER_AP_CHANNEL") {
        Some(ch) => match u8::from_str_radix(ch, 10) {
            Ok(ch @ 1..=11) => ch,
            _ => panic!("ROVER_AP_CHANNEL must be 1 to 11"),
        },
        None => 1,
    };
    const _: () = {
        assert!(!NAME.is_empty() && NAME.len() <= 32);
        assert!(PASSWORD.len() >= 8 && PASSWORD.len() <= 63);
    };
    const NETWORK: wifi::AccessPointNetwork = {
        let net = wifi::AccessPointNetwork::new(
            embassy_net::Ipv4Address::new(192, 168, 4, 1),
            wifi::Gateway::None,
            CHANNEL,
        )
        .with_max_tx_power_qdbm(TX_POWER_QDBM);
        #[cfg(feature = "xbox-ble")]
        let net = net.with_memory_profile(ull_esp_board_esp32_cam::WifiMemoryProfile::CoexLowRam);
        net
    };

    let link = wifi.into_access_point_link(
        spawner,
        &WifiConfig::new(NAME, PASSWORD),
        NETWORK,
        &RESOURCES,
    )?;
    let shown_pw = match option_env!("ROVER_AP_PASSWORD") {
        Some(_) => "set by ROVER_AP_PASSWORD",
        None => DEFAULT_PASSWORD,
    };
    log::info!(
        "join the Wi-Fi network \"{NAME}\", password: {shown_pw}, channel {CHANNEL} \
         (HT20, DTIM 1, TX power {}.{:02} dBm / {TX_POWER_QDBM} qdBm)",
        TX_POWER_QDBM / 4,
        (TX_POWER_QDBM % 4) * 25,
    );
    Ok(link)
}

#[cfg(feature = "home-wifi")]
async fn start_wifi(spawner: Spawner, wifi: Wifi, flash: Flash) -> Result<WifiLink, StartError> {
    use ull_esp_platform::settings::Source;
    use ull_esp_platform::wifi::StationNetworkConfig;

    #[cfg_attr(not(feature = "xbox-ble"), allow(unused_mut))]
    let mut flash = flash.into_storage().map_err(BoardError::from)?;
    let net_config = StationNetworkConfig::dhcpv4().with_max_tx_power_qdbm(TX_POWER_QDBM);
    #[cfg(feature = "xbox-ble")]
    let net_config =
        net_config.with_memory_profile(ull_esp_board_esp32_cam::WifiMemoryProfile::CoexLowRam);

    #[cfg(not(feature = "xbox-ble"))]
    let (link, settings, source, _) = wifi
        .into_station_or_setup(
            spawner,
            flash,
            ull_esp_platform::built_in_settings!(),
            ESP_APP_DESC.version(),
            net_config,
            &RESOURCES,
        )
        .await?;

    #[cfg(feature = "xbox-ble")]
    let (link, settings, source) = {
        use ull_esp_platform::config::WifiConfig;
        use ull_esp_platform::settings;
        let (settings, source) =
            settings::load(&mut flash, ull_esp_platform::built_in_settings!());
        if !settings.has_wifi() {
            return Err(StartError::NoWifiCredentials);
        }
        let config = WifiConfig::new(settings.wifi_ssid.as_str(), settings.wifi_password.as_str());
        let link = wifi.into_station_link_with(spawner, &config, net_config, &RESOURCES)?;
        (link, settings, source)
    };

    let origin = match source {
        Source::Saved => "saved on the board",
        Source::BuiltIn => "from the build",
        Source::None => "setup",
    };
    log::info!(
        "joining the Wi-Fi network \"{}\" ({origin}, HT20, TX power {}.{:02} dBm / \
         {TX_POWER_QDBM} qdBm)",
        settings.wifi_ssid.as_str(),
        TX_POWER_QDBM / 4,
        (TX_POWER_QDBM % 4) * 25,
    );
    Ok(link)
}

async fn announce(stack: Stack<'static>) -> ! {
    loop {
        stack.wait_config_up().await;
        if let Some(config) = stack.config_v4() {
            log::info!("open http://{}/", config.address.address());
        }
        stack.wait_config_down().await;
    }
}

async fn report() -> ! {
    let mut last = (Instant::now(), server::counters());
    let mut last_losses = CaptureLosses::default();
    loop {
        Timer::after(REPORT_INTERVAL).await;
        let (now, counters) = (Instant::now(), server::counters());
        let Counters { sent, skipped } = counters.since(last.1);
        let millis = (now - last.0).as_millis().max(1);
        let sent_x10 = u64::from(sent) * 10_000 / millis;
        last = (now, counters);

        let captured_x10 = CAMERA.fps_x10();
        let health = SystemHealth::snapshot();
        let (stack1, stack1_size) = (
            health.app_stack_peak.unwrap_or(0),
            health.app_stack_size.unwrap_or(0),
        );
        log::info!(
            "captured {}.{} fps, sent {}.{} fps, skipped {skipped}, longest gap {} ms, \
             viewers {}, free {} KiB, lowest {} KiB, PSRAM {} KiB, \
             stack {} of {}, core1 stack {stack1} of {stack1_size}",
            captured_x10 / 10,
            captured_x10 % 10,
            sent_x10 / 10,
            sent_x10 % 10,
            server::take_longest_gap_ms(),
            server::viewers(),
            health.free_internal / 1024,
            health.lowest_internal / 1024,
            health.free_external / 1024,
            health.main_stack_peak,
            health.main_stack_size,
        );
        let losses = CAMERA.losses();
        if losses != last_losses {
            log::warn!("camera since boot: {losses:?}");
            last_losses = losses;
        }
    }
}
