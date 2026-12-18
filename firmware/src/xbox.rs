//! Direct Xbox Series X|S (and BLE-updated One S) HOGP controller support
//! running on Core 0 alongside Wi-Fi via `esp-radio` coex and `trouble-host`.

use core::cell::RefCell;
use core::future::pending;
use core::sync::atomic::{AtomicU8, Ordering};

use bt_hci::param::{FilterDuplicates, LeAdvEventKind, LeAdvReportsIter};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_hal::peripherals::BT;
use trouble_host::prelude::*;
use ull_esp_board_esp32_cam::controller::CameraHandle;
use ull_esp_platform::ble::{BleConfig, BleConnector, CoexPreference, init_ble, set_coex_preference};
use ull_xbox_ble::{
    HID_PROTOCOL_MODE_UUID, HID_REPORT_UUID, HID_SERVICE_UUID, REPORT_REFERENCE_UUID, Rumble,
    XboxDriveMapper, XboxReport, parse_adv_info,
};

use crate::server::VIEWERS;
use crate::{StartError, drive};

/// Dedicated driver ID passed to [`drive::set`] and [`drive::release`], distinct
/// from HTTP viewer worker indices `0..WORKERS`.
const XBOX_DRIVER_ID: usize = u8::MAX as usize;

const BOOT_SCAN_TIMEOUT: Duration = Duration::from_secs(30);
const MANUAL_SCAN_TIMEOUT: Duration = Duration::from_secs(30);
const RECONNECT_SCAN_TIMEOUT: Duration = Duration::from_secs(20);
const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const PAIRING_TIMEOUT: Duration = Duration::from_secs(15);
const KEEPALIVE_INTERVAL: Duration = Duration::from_millis(150);
const LOG_INTERVAL: Duration = Duration::from_secs(2);

const SCAN_INTERVAL: Duration = Duration::from_millis(160);
const SCAN_WINDOW: Duration = Duration::from_millis(25);
const CONNECT_SCAN_WINDOW: Duration = Duration::from_millis(40);

const HCI_SLOTS: usize = 10;
const MAX_CONNS: usize = 1;
const MAX_CHANNELS: usize = 4;
const MAX_ADV_SETS: usize = 1;
const MAX_BONDS: usize = 4;
const ADV_PEERS: usize = 8;

type BleController = ExternalController<BleConnector<'static>, HCI_SLOTS>;
type BleResources =
    HostResources<BleController, DefaultPacketPool, MAX_CONNS, MAX_CHANNELS, MAX_ADV_SETS, MAX_BONDS>;

/// Current Xbox BLE connection lifecycle state exposed to the HTTP status route.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[repr(u8)]
pub enum XboxState {
    Idle = 0,
    Scanning = 1,
    Connecting = 2,
    Connected = 3,
}

impl XboxState {
    #[must_use]
    pub const fn from_u8(raw: u8) -> Self {
        match raw {
            1 => Self::Scanning,
            2 => Self::Connecting,
            3 => Self::Connected,
            _ => Self::Idle,
        }
    }
}

static STATE: AtomicU8 = AtomicU8::new(XboxState::Idle as u8);
static SCAN_REQ: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Returns the current Xbox BLE controller state.
#[must_use]
pub fn state() -> XboxState {
    XboxState::from_u8(STATE.load(Ordering::Relaxed))
}

fn set_state(next: XboxState) {
    STATE.store(next as u8, Ordering::Relaxed);
}

/// Triggers a 30-second BLE scan window for an Xbox controller (or disconnects
/// and starts a fresh scan if already connected), returning the expected state.
pub fn start_scan() -> XboxState {
    SCAN_REQ.signal(());
    match state() {
        XboxState::Connecting => XboxState::Connecting,
        XboxState::Idle | XboxState::Scanning | XboxState::Connected => XboxState::Scanning,
    }
}

/// Initializes the ESP32 BLE HCI controller in Wi-Fi/BT coexistence mode and
/// spawns the Core 0 Xbox HOGP host + central task.
pub fn start(
    spawner: Spawner,
    bt: BT<'static>,
    camera: &'static CameraHandle<VIEWERS>,
) -> Result<(), StartError> {
    let connector = init_ble(bt, BleConfig::low_ram())?;
    let coex_ok = set_coex_preference(CoexPreference::PreferWifi);
    log::info!("xbox: BLE coex initialized (prefer_wifi={coex_ok})");
    spawner.spawn(task(connector, camera).map_err(|_| StartError::Task("xbox"))?);
    Ok(())
}

#[derive(Copy, Clone)]
struct PeerEntry {
    addr: Address,
    info: ull_xbox_ble::AdvInfo,
    connectable: bool,
}

struct AdvTable {
    active: bool,
    entries: [Option<PeerEntry>; ADV_PEERS],
    next_evict: usize,
}

impl AdvTable {
    const fn new() -> Self {
        Self {
            active: false,
            entries: [None; ADV_PEERS],
            next_evict: 0,
        }
    }

    fn reset(&mut self, active: bool) {
        self.active = active;
        self.entries = [None; ADV_PEERS];
        self.next_evict = 0;
    }

    fn feed(&mut self, addr: Address, data: &[u8], connectable: bool) -> bool {
        if !self.active {
            return false;
        }
        let parsed = parse_adv_info(data);
        let idx = if let Some(pos) = self
            .entries
            .iter()
            .position(|slot| slot.is_some_and(|e| e.addr == addr))
        {
            pos
        } else if let Some(pos) = self.entries.iter().position(Option::is_none) {
            pos
        } else {
            let pos = self.next_evict;
            self.next_evict = (self.next_evict + 1) % ADV_PEERS;
            self.entries[pos] = None;
            pos
        };

        let entry = self.entries[idx].get_or_insert(PeerEntry {
            addr,
            info: ull_xbox_ble::AdvInfo::default(),
            connectable: false,
        });
        entry.info = entry.info.merge(parsed);
        entry.connectable |= connectable;

        if entry.connectable && entry.info.is_xbox() {
            self.active = false;
            return true;
        }
        false
    }
}

struct AdvMatcher {
    table: RefCell<AdvTable>,
    found: Signal<CriticalSectionRawMutex, Address>,
}

impl AdvMatcher {
    const fn new() -> Self {
        Self {
            table: RefCell::new(AdvTable::new()),
            found: Signal::new(),
        }
    }

    fn start_window(&self) {
        self.found.reset();
        self.table.borrow_mut().reset(true);
    }

    fn stop_window(&self) {
        self.table.borrow_mut().active = false;
    }
}

impl EventHandler for AdvMatcher {
    fn on_adv_reports(&self, reports: LeAdvReportsIter<'_>) {
        let mut table = self.table.borrow_mut();
        if !table.active {
            return;
        }
        for report in reports.flatten() {
            let connectable = match report.event_kind {
                LeAdvEventKind::AdvInd | LeAdvEventKind::AdvDirectInd => true,
                LeAdvEventKind::ScanRsp => false,
                LeAdvEventKind::AdvScanInd | LeAdvEventKind::AdvNonconnInd => continue,
            };
            let addr = Address::new(report.addr_kind, report.addr);
            if table.feed(addr, report.data, connectable) {
                self.found.signal(addr);
                break;
            }
        }
    }
}

struct DriveReleaseGuard;

impl Drop for DriveReleaseGuard {
    fn drop(&mut self) {
        drive::release(XBOX_DRIVER_ID);
    }
}

#[embassy_executor::task]
async fn task(connector: BleConnector<'static>, camera: &'static CameraHandle<VIEWERS>) {
    let controller = BleController::new(connector);
    let mut resources = BleResources::new();
    let stack = trouble_host::new(controller, &mut resources)
        .set_io_capabilities(IoCapabilities::NoInputNoOutput)
        .build();
    let mut runner = stack.runner();
    let matcher = AdvMatcher::new();

    let (runner_res, ()) = join(
        runner.run_with_handler(&matcher),
        central_loop(&stack, &matcher, camera),
    )
    .await;
    if let Err(err) = runner_res {
        log::error!("xbox: BLE host runner stopped: {err:?}");
    }
    set_state(XboxState::Idle);
    drive::release(XBOX_DRIVER_ID);
}

async fn central_loop(
    stack: &Stack<'_, BleController, DefaultPacketPool>,
    matcher: &AdvMatcher,
    camera: &'static CameraHandle<VIEWERS>,
) {
    let mut next_scan = Some(BOOT_SCAN_TIMEOUT);

    loop {
        let Some(window) = next_scan.take() else {
            set_state(XboxState::Idle);
            SCAN_REQ.wait().await;
            next_scan = Some(MANUAL_SCAN_TIMEOUT);
            continue;
        };

        let Some(peer) = scan_for_xbox(stack, matcher, window).await else {
            set_state(XboxState::Idle);
            log::info!("xbox: scan window ended with no controller found");
            continue;
        };

        log::info!("xbox: found controller {peer}, connecting");
        let rescan_requested = connect_and_drive(stack, peer, camera).await;
        next_scan = Some(if rescan_requested {
            MANUAL_SCAN_TIMEOUT
        } else {
            RECONNECT_SCAN_TIMEOUT
        });
    }
}

async fn scan_for_xbox(
    stack: &Stack<'_, BleController, DefaultPacketPool>,
    matcher: &AdvMatcher,
    initial_window: Duration,
) -> Option<Address> {
    set_state(XboxState::Scanning);
    SCAN_REQ.reset();
    matcher.start_window();
    log::info!("xbox: scanning for {} s", initial_window.as_secs());

    let mut scanner = Scanner::new(stack.central());
    let scan_config = ScanConfig {
        active: true,
        filter_accept_list: &[],
        phys: PhySet::M1,
        interval: SCAN_INTERVAL,
        window: SCAN_WINDOW,
        timeout: Duration::from_secs(0),
        filter_duplicates: FilterDuplicates::Disabled,
    };

    let session = match scanner.scan(&scan_config).await {
        Ok(session) => session,
        Err(err) => {
            matcher.stop_window();
            log::warn!("xbox: scan failed to start: {err:?}");
            return None;
        }
    };

    let mut deadline = Instant::now() + initial_window;
    let found = loop {
        match select3(
            matcher.found.wait(),
            Timer::at(deadline),
            SCAN_REQ.wait(),
        )
        .await
        {
            Either3::First(addr) => break Some(addr),
            Either3::Second(()) => break None,
            Either3::Third(()) => {
                deadline = Instant::now() + MANUAL_SCAN_TIMEOUT;
                log::info!("xbox: scan window refreshed for {} s", MANUAL_SCAN_TIMEOUT.as_secs());
            }
        }
    };

    matcher.stop_window();
    drop(session);
    // Let ControlRunner send LeSetScanEnable(false) before LeCreateConn.
    Timer::after_millis(50).await;
    found
}

async fn connect_and_drive(
    stack: &Stack<'_, BleController, DefaultPacketPool>,
    peer: Address,
    camera: &'static CameraHandle<VIEWERS>,
) -> bool {
    let _release_guard = DriveReleaseGuard;
    set_state(XboxState::Connecting);
    trim_bonds(stack);

    let filter = [peer];
    let connect_config = ConnectConfig {
        scan_config: ScanConfig {
            active: true,
            filter_accept_list: &filter,
            phys: PhySet::M1,
            interval: SCAN_INTERVAL,
            window: CONNECT_SCAN_WINDOW,
            timeout: CONNECT_TIMEOUT,
            filter_duplicates: FilterDuplicates::Disabled,
        },
        connect_params: RequestedConnParams {
            min_connection_interval: Duration::from_millis(15),
            max_connection_interval: Duration::from_millis(30),
            max_latency: 0,
            min_event_length: Duration::from_millis(0),
            max_event_length: Duration::from_millis(0),
            supervision_timeout: Duration::from_secs(3),
        },
    };

    let mut central = stack.central();
    let conn = match with_timeout(CONNECT_TIMEOUT, central.connect(&connect_config)).await {
        Ok(Ok(conn)) => conn,
        Ok(Err(err)) => {
            log::warn!("xbox: connect failed: {err:?}");
            return false;
        }
        Err(_) => {
            log::warn!("xbox: connect timed out");
            return false;
        }
    };

    let params = conn.params();
    log::info!(
        "xbox: connected to {} (interval {} ms, timeout {} ms)",
        conn.peer_address(),
        params.conn_interval.as_millis(),
        params.supervision_timeout.as_millis(),
    );

    let _ = conn.set_bondable(true);
    if let Err(err) = conn.request_security() {
        log::debug!("xbox: request_security returned {err:?}");
    }

    if !wait_encrypted(stack, &conn).await {
        conn.disconnect();
        return false;
    }

    let client = match GattClient::<BleController, DefaultPacketPool, 4>::new(stack, &conn).await {
        Ok(client) => client,
        Err(err) => {
            log::warn!("xbox: GATT client init failed: {err:?}");
            conn.disconnect();
            return false;
        }
    };
    log::info!("xbox: GATT ready (ATT MTU {})", conn.att_mtu());

    SCAN_REQ.reset();
    let outcome = select3(
        client.task(),
        drive_conn_events(stack, &conn),
        run_hid_session(&client, &conn, camera),
    )
    .await;

    let rescan = match outcome {
        Either3::First(res) => {
            if let Err(err) = res {
                log::warn!("xbox: GATT task ended: {err:?}");
            }
            false
        }
        Either3::Second(()) => false,
        Either3::Third(rescan) => rescan,
    };

    conn.disconnect();
    rescan
}

fn trim_bonds(stack: &Stack<'_, BleController, DefaultPacketPool>) {
    let oldest = stack.with_bond_information(|bonds| {
        if bonds.len() >= MAX_BONDS - 1 {
            bonds.first().map(|b| b.identity)
        } else {
            None
        }
    });
    if let Some(identity) = oldest {
        let _ = stack.remove_bond_information(identity);
    }
}

async fn wait_encrypted(
    stack: &Stack<'_, BleController, DefaultPacketPool>,
    conn: &Connection<'_, DefaultPacketPool>,
) -> bool {
    let wait_fut = async {
        loop {
            if conn.security_level().is_ok_and(|lvl| lvl.encrypted()) {
                return true;
            }
            match conn.next().await {
                ConnectionEvent::PairingComplete {
                    security_level,
                    bond,
                } => {
                    log::info!(
                        "xbox: pairing complete ({security_level:?}, bonded={})",
                        bond.is_some()
                    );
                    if security_level.encrypted() {
                        return true;
                    }
                }
                ConnectionEvent::Encrypted {
                    security_level,
                    bond,
                } => {
                    log::info!(
                        "xbox: link encrypted ({security_level:?}, bonded={})",
                        bond.is_some()
                    );
                    if security_level.encrypted() {
                        return true;
                    }
                }
                ConnectionEvent::PairingFailed(err) => {
                    log::warn!("xbox: pairing failed: {err:?}");
                    return false;
                }
                ConnectionEvent::BondLost => {
                    log::warn!("xbox: peer bond lost, clearing bond and retrying");
                    let _ = stack.remove_bond_information(conn.peer_identity());
                    let _ = conn.request_security();
                }
                ConnectionEvent::RequestConnectionParams(req) => {
                    let _ = req.accept(None, stack).await;
                }
                ConnectionEvent::PassKeyConfirm(_) => {
                    let _ = conn.pass_key_confirm();
                }
                ConnectionEvent::Disconnected { reason } => {
                    log::warn!("xbox: disconnected while pairing (reason={reason:?})");
                    return false;
                }
                _ => {}
            }
        }
    };

    match with_timeout(PAIRING_TIMEOUT, wait_fut).await {
        Ok(encrypted) => encrypted,
        Err(_) => {
            log::warn!("xbox: pairing timed out after {} s", PAIRING_TIMEOUT.as_secs());
            false
        }
    }
}

async fn drive_conn_events(
    stack: &Stack<'_, BleController, DefaultPacketPool>,
    conn: &Connection<'_, DefaultPacketPool>,
) {
    loop {
        match conn.next().await {
            ConnectionEvent::Disconnected { reason } => {
                log::info!("xbox: disconnected (reason={reason:?})");
                return;
            }
            ConnectionEvent::RequestConnectionParams(req) => {
                let _ = req.accept(None, stack).await;
            }
            ConnectionEvent::ConnectionParamsUpdated {
                conn_interval,
                peripheral_latency,
                supervision_timeout,
            } => {
                log::info!(
                    "xbox: conn params updated ({} ms, latency {}, timeout {} ms)",
                    conn_interval.as_millis(),
                    peripheral_latency,
                    supervision_timeout.as_millis(),
                );
            }
            ConnectionEvent::PairingFailed(err) => {
                log::warn!("xbox: security error: {err:?}");
            }
            ConnectionEvent::BondLost => {
                log::warn!("xbox: bond lost while connected");
                let _ = stack.remove_bond_information(conn.peer_identity());
                let _ = conn.request_security();
            }
            ConnectionEvent::PassKeyConfirm(_) => {
                let _ = conn.pass_key_confirm();
            }
            _ => {}
        }
    }
}

async fn run_hid_session(
    client: &GattClient<'_, BleController, DefaultPacketPool, 4>,
    conn: &Connection<'_, DefaultPacketPool>,
    camera: &'static CameraHandle<VIEWERS>,
) -> bool {
    let hid_uuid = Uuid::new_short(HID_SERVICE_UUID);
    let services = match client.services_by_uuid(&hid_uuid).await {
        Ok(svcs) => svcs,
        Err(err) => {
            log::warn!("xbox: HID service discovery failed: {err:?}");
            return false;
        }
    };
    let Some(hid_service) = services.first() else {
        log::warn!("xbox: HID service 0x1812 not found");
        return false;
    };

    let chars = match client.characteristics::<16>(hid_service).await {
        Ok(chars) => chars,
        Err(err) => {
            log::warn!("xbox: HID characteristic discovery failed: {err:?}");
            return false;
        }
    };

    let proto_uuid = Uuid::new_short(HID_PROTOCOL_MODE_UUID);
    if let Some(proto) = chars.iter().find(|c| c.uuid == proto_uuid) {
        let _ = if proto.props.any(&[CharacteristicProp::WriteWithoutResponse]) {
            client.write_characteristic_without_response(proto, &[0x01]).await
        } else {
            client.write_characteristic(proto, &[0x01]).await
        };
    }

    let mut listener = match client.listen_all() {
        Ok(listener) => listener,
        Err(err) => {
            log::warn!("xbox: notification listener failed: {err:?}");
            return false;
        }
    };

    let report_uuid = Uuid::new_short(HID_REPORT_UUID);
    let report_ref_uuid = Uuid::new_short(REPORT_REFERENCE_UUID);
    let mut subscribed = 0usize;
    let mut rumble_target: Option<(u16, bool)> = None;
    let mut fallback_rumble: Option<(u16, bool)> = None;

    for c in &chars {
        if c.uuid != report_uuid {
            continue;
        }
        if c.props.any(&[CharacteristicProp::Notify])
            && let Some(cccd) = c.cccd_handle
        {
            match client.write_handle(cccd, &1u16.to_le_bytes()).await {
                Ok(()) => subscribed += 1,
                Err(err) => {
                    log::warn!("xbox: CCCD subscribe failed on handle {}: {err:?}", c.handle);
                }
            }
        }
        if c.props.any(&[CharacteristicProp::Write, CharacteristicProp::WriteWithoutResponse]) {
            let no_rsp = c.props.any(&[CharacteristicProp::WriteWithoutResponse]);
            if fallback_rumble.is_none() && !c.props.any(&[CharacteristicProp::Notify]) {
                fallback_rumble = Some((c.handle, no_rsp));
            }
            if let Ok(desc) = client.descriptor_by_uuid::<[u8], [u8]>(c, &report_ref_uuid).await {
                let mut ref_buf = [0u8; 4];
                if let Ok(n) = client.read_descriptor(&desc, &mut ref_buf).await
                    && n >= 2
                    && ref_buf[1] == 0x02
                    && (ref_buf[0] == Rumble::REPORT_ID || rumble_target.is_none())
                {
                    rumble_target = Some((c.handle, no_rsp));
                }
            }
        }
    }

    if subscribed == 0 {
        log::warn!("xbox: no notifying HID report characteristics subscribed");
        return false;
    }

    set_state(XboxState::Connected);
    log::info!("xbox: subscribed to {subscribed} HID report(s), ready to drive");

    if let Some((handle, no_rsp)) = rumble_target.or(fallback_rumble) {
        let pulse = Rumble::pulse(40, 20, 15).to_bytes();
        let res = if no_rsp {
            client.write_handle_without_response(handle, &pulse).await
        } else {
            client.write_handle(handle, &pulse).await
        };
        if let Err(err) = res {
            log::debug!("xbox: confirmation rumble skipped: {err:?}");
        }
    }

    let mut mapper = XboxDriveMapper::new();
    let mut last_drive = (0i16, 0i16);
    let mut estop = false;
    let mut last_sent = Instant::now();
    let mut last_log = Instant::now();

    loop {
        let keepalive = async {
            if !estop && last_drive != (0, 0) {
                Timer::at(last_sent + KEEPALIVE_INTERVAL).await;
            } else {
                pending::<()>().await;
            }
        };

        match select(select(listener.next(), keepalive), SCAN_REQ.wait()).await {
            Either::First(Either::First(notif)) => {
                let Some(report) = parse_hid_report(notif.as_ref()) else {
                    continue;
                };
                let mapped = mapper.update(&report);
                if mapped.speed_changed {
                    log::info!("xbox: speed limit {}%", mapped.speed_percent);
                }
                if mapped.toggle_aux {
                    let next_flash = !camera.settings().flash;
                    camera.set_flash(next_flash);
                    log::info!("xbox: flash {}", if next_flash { "on" } else { "off" });
                }

                if mapped.emergency_stop {
                    if !estop || last_drive != (0, 0) {
                        drive::set(XBOX_DRIVER_ID, 0, 0);
                        log::warn!("xbox: emergency stop (B)");
                    }
                    estop = true;
                    last_drive = (0, 0);
                    last_sent = Instant::now();
                    continue;
                }

                estop = false;
                let next_drive = (mapped.throttle, mapped.turn);
                let now = Instant::now();
                let moving = next_drive != (0, 0);
                if next_drive != last_drive
                    || (moving && now.saturating_duration_since(last_sent) >= KEEPALIVE_INTERVAL)
                {
                    drive::set(XBOX_DRIVER_ID, next_drive.0, next_drive.1);
                    last_drive = next_drive;
                    last_sent = now;
                }

                if moving && now.saturating_duration_since(last_log) >= LOG_INTERVAL {
                    log::info!(
                        "xbox: throttle {}, turn {}, speed {}%",
                        next_drive.0,
                        next_drive.1,
                        mapped.speed_percent,
                    );
                    last_log = now;
                }
            }
            Either::First(Either::Second(())) => {
                if !estop && last_drive != (0, 0) {
                    drive::set(XBOX_DRIVER_ID, last_drive.0, last_drive.1);
                    last_sent = Instant::now();
                    if last_sent.saturating_duration_since(last_log) >= LOG_INTERVAL {
                        log::info!(
                            "xbox: throttle {}, turn {} (hold, speed {}%)",
                            last_drive.0,
                            last_drive.1,
                            mapper.speed_percent(),
                        );
                        last_log = last_sent;
                    }
                }
            }
            Either::Second(()) => {
                log::info!("xbox: re-scan requested, disconnecting current controller");
                drive::release(XBOX_DRIVER_ID);
                conn.disconnect();
                return true;
            }
        }
    }
}

fn parse_hid_report(bytes: &[u8]) -> Option<XboxReport> {
    if bytes.len() == XboxReport::REPORT_LEN {
        XboxReport::parse(bytes).ok()
    } else if bytes.len() == XboxReport::REPORT_LEN + 1 {
        XboxReport::parse_with_id(bytes).ok()
    } else {
        None
    }
}
