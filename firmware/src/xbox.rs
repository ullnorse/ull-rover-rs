//! Direct Xbox Series X|S (and BLE-updated One S) HOGP controller support
//! running on Core 0 alongside Wi-Fi via `esp-radio` coex and `trouble-host`.

use core::cell::RefCell;
use core::future::pending;
use core::sync::atomic::{AtomicU32, Ordering};

use bt_hci::param::{BdAddr, FilterDuplicates, LeAdvEventKind, LeAdvReportsIter};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::watch::{DynReceiver, Watch};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_hal::peripherals::BT;
use rover_link::{XboxStatus, XboxTelemetry};
use trouble_host::prelude::*;
use ull_esp_board_esp32_cam::controller::CameraHandle;
use ull_esp_platform::ble::{BleConfig, BleConnector, CoexPreference, init_ble, set_coex_preference};
use ull_xbox_ble::{
    AdvMatcherCache, DEFAULT_SPEED_PERCENT, HID_PROTOCOL_MODE_UUID, HID_REPORT_UUID,
    HID_SERVICE_UUID, PROTOCOL_MODE_REPORT, REPORT_REFERENCE_UUID, ReportReference, Rumble,
    XboxDriveMapper, XboxReport,
};

use crate::server::VIEWERS;
use crate::{StartError, drive};

/// Dedicated driver ID passed to [`drive::set`], [`drive::estop`], and
/// [`drive::release`], distinct from HTTP viewer worker indices `0..WORKERS`.
const XBOX_DRIVER_ID: usize = u8::MAX as usize;

const BOOT_SCAN_TIMEOUT: Duration = Duration::from_secs(30);
const MANUAL_SCAN_TIMEOUT: Duration = Duration::from_secs(30);
const RECONNECT_SCAN_TIMEOUT: Duration = Duration::from_secs(20);
const CONNECT_TIMEOUT: Duration = Duration::from_secs(10);
const PAIRING_TIMEOUT: Duration = Duration::from_secs(15);
const DISCONNECT_WAIT: Duration = Duration::from_millis(500);
const KEEPALIVE_INTERVAL: Duration = Duration::from_millis(150);
const HUD_THROTTLE: Duration = Duration::from_millis(80);
const LOG_INTERVAL: Duration = Duration::from_secs(2);

const SCAN_INTERVAL: Duration = Duration::from_millis(160);
const SCAN_WINDOW: Duration = Duration::from_millis(25);
const CONNECT_SCAN_WINDOW: Duration = Duration::from_millis(40);
const MIN_CONN_INTERVAL: Duration = Duration::from_millis(15);
const MAX_CONN_INTERVAL_FLOOR: Duration = Duration::from_millis(30);
const MIN_SUPERVISION_TIMEOUT: Duration = Duration::from_millis(800);

const HCI_SLOTS: usize = 10;
const MAX_CONNS: usize = 1;
const MAX_CHANNELS: usize = 0;
const MAX_ADV_SETS: usize = 0;
const MAX_BONDS: usize = 2;

type BleController = ExternalController<BleConnector<'static>, HCI_SLOTS>;
type BleResources =
    HostResources<BleController, DefaultPacketPool, MAX_CONNS, MAX_CHANNELS, MAX_ADV_SETS, MAX_BONDS>;

const ZERO_TELEMETRY: XboxTelemetry = XboxTelemetry {
    speed_percent: 0,
    estop: false,
    throttle: 0,
    turn: 0,
};

const fn pack_telemetry(status: XboxStatus, t: XboxTelemetry) -> u32 {
    let b0 = status.as_u8() as u32;
    let speed = if t.speed_percent > 100 {
        100
    } else {
        t.speed_percent
    };
    let b1 = ((speed & 0x7F) | ((t.estop as u8) << 7)) as u32;
    let tb = if t.throttle < -100 {
        -100
    } else if t.throttle > 100 {
        100
    } else {
        t.throttle
    };
    let rb = if t.turn < -100 {
        -100
    } else if t.turn > 100 {
        100
    } else {
        t.turn
    };
    let b2 = tb.to_le_bytes()[0] as u32;
    let b3 = rb.to_le_bytes()[0] as u32;
    b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)
}

fn unpack_telemetry(raw: u32) -> (XboxStatus, XboxTelemetry) {
    let status = XboxStatus::from_u8((raw & 0xFF) as u8);
    if status != XboxStatus::Connected {
        return (status, ZERO_TELEMETRY);
    }
    let b1 = ((raw >> 8) & 0xFF) as u8;
    let b2 = ((raw >> 16) & 0xFF) as u8;
    let b3 = ((raw >> 24) & 0xFF) as u8;
    (
        status,
        XboxTelemetry {
            speed_percent: (b1 & 0x7F).min(100),
            estop: (b1 & 0x80) != 0,
            throttle: i8::from_le_bytes([b2]).clamp(-100, 100),
            turn: i8::from_le_bytes([b3]).clamp(-100, 100),
        },
    )
}

static TELEMETRY: AtomicU32 =
    AtomicU32::new(pack_telemetry(XboxStatus::Idle, ZERO_TELEMETRY));
static STATUS_GEN: AtomicU32 = AtomicU32::new(0);
static STATUS_WATCH: Watch<CriticalSectionRawMutex, u32, VIEWERS> = Watch::new();
static SCAN_REQ: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Returns the current Xbox BLE controller status and live drive telemetry for
/// WebSocket HUD updates.
#[must_use]
pub fn telemetry() -> (XboxStatus, XboxTelemetry) {
    unpack_telemetry(TELEMETRY.load(Ordering::Relaxed))
}

/// Subscribes a WebSocket viewer session to Xbox BLE status and HUD updates.
#[must_use]
pub fn subscribe_status() -> Option<DynReceiver<'static, u32>> {
    STATUS_WATCH.dyn_receiver()
}

/// Wakes subscribed WebSocket viewers to push an updated [`Status`](rover_link::Status).
pub fn notify_status() {
    let generation = STATUS_GEN.fetch_add(1, Ordering::Relaxed).wrapping_add(1);
    STATUS_WATCH.sender().send(generation);
}

fn set_state(next: XboxStatus) {
    let telem = if next == XboxStatus::Connected {
        XboxTelemetry {
            speed_percent: DEFAULT_SPEED_PERCENT,
            ..ZERO_TELEMETRY
        }
    } else {
        ZERO_TELEMETRY
    };
    let packed = pack_telemetry(next, telem);
    let prev = TELEMETRY.swap(packed, Ordering::Relaxed);
    if prev != packed {
        notify_status();
    }
}

/// Triggers an on-demand BLE scan (interrupting an active connection, pairing,
/// or connect attempt if one is in progress).
pub fn request_scan() {
    SCAN_REQ.signal(());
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

struct AdvState {
    active: bool,
    cache: AdvMatcherCache<BdAddr, 16>,
}

impl AdvState {
    const fn new() -> Self {
        Self {
            active: false,
            cache: AdvMatcherCache::new(),
        }
    }

    fn reset(&mut self, active: bool) {
        self.active = active;
        self.cache.clear();
    }
}

struct AdvMatcher {
    state: RefCell<AdvState>,
    found: Signal<CriticalSectionRawMutex, Address>,
}

impl AdvMatcher {
    const fn new() -> Self {
        Self {
            state: RefCell::new(AdvState::new()),
            found: Signal::new(),
        }
    }

    fn start_window(&self) {
        self.found.reset();
        self.state.borrow_mut().reset(true);
    }

    fn stop_window(&self) {
        self.state.borrow_mut().reset(false);
    }
}

impl EventHandler for AdvMatcher {
    fn on_adv_reports(&self, reports: LeAdvReportsIter<'_>) {
        let mut state = self.state.borrow_mut();
        if !state.active {
            return;
        }
        for report in reports.flatten() {
            let connectable = match report.event_kind {
                LeAdvEventKind::AdvInd | LeAdvEventKind::AdvDirectInd => true,
                LeAdvEventKind::ScanRsp => false,
                LeAdvEventKind::AdvScanInd | LeAdvEventKind::AdvNonconnInd => continue,
            };
            if state.cache.record(report.addr, connectable, report.data) {
                state.active = false;
                self.found.signal(Address::new(report.addr_kind, report.addr));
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
    set_state(XboxStatus::Idle);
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
            set_state(XboxStatus::Idle);
            SCAN_REQ.wait().await;
            next_scan = Some(MANUAL_SCAN_TIMEOUT);
            continue;
        };

        let Some(peer) = scan_for_xbox(stack, matcher, window).await else {
            set_state(XboxStatus::Idle);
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
    set_state(XboxStatus::Scanning);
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

async fn disconnect_and_wait(conn: &Connection<'_, DefaultPacketPool>) {
    if !conn.is_connected() {
        return;
    }
    conn.disconnect();
    let _ = with_timeout(DISCONNECT_WAIT, async {
        while !matches!(conn.next().await, ConnectionEvent::Disconnected { .. }) {}
    })
    .await;
}

async fn connect_and_drive(
    stack: &Stack<'_, BleController, DefaultPacketPool>,
    peer: Address,
    camera: &'static CameraHandle<VIEWERS>,
) -> bool {
    let _release_guard = DriveReleaseGuard;
    set_state(XboxStatus::Connecting);
    trim_bonds(stack, peer);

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
            min_connection_interval: MIN_CONN_INTERVAL,
            max_connection_interval: MAX_CONN_INTERVAL_FLOOR,
            max_latency: 0,
            min_event_length: Duration::from_millis(0),
            max_event_length: Duration::from_millis(0),
            supervision_timeout: Duration::from_millis(1000),
        },
    };

    let mut central = stack.central();
    let conn = match select(
        with_timeout(CONNECT_TIMEOUT, central.connect(&connect_config)),
        SCAN_REQ.wait(),
    )
    .await
    {
        Either::First(Ok(Ok(conn))) => conn,
        Either::First(Ok(Err(err))) => {
            log::warn!("xbox: connect failed: {err:?}");
            return false;
        }
        Either::First(Err(_)) => {
            log::warn!("xbox: connect timed out");
            return false;
        }
        Either::Second(()) => {
            log::info!("xbox: re-scan requested while connecting");
            return true;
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

    match select(wait_encrypted(stack, &conn), SCAN_REQ.wait()).await {
        Either::First(true) => {}
        Either::First(false) => {
            disconnect_and_wait(&conn).await;
            return false;
        }
        Either::Second(()) => {
            log::info!("xbox: re-scan requested while pairing");
            disconnect_and_wait(&conn).await;
            return true;
        }
    }

    let client = match select(
        GattClient::<BleController, DefaultPacketPool, 4>::new(stack, &conn),
        SCAN_REQ.wait(),
    )
    .await
    {
        Either::First(Ok(client)) => client,
        Either::First(Err(err)) => {
            log::warn!("xbox: GATT client init failed: {err:?}");
            disconnect_and_wait(&conn).await;
            return false;
        }
        Either::Second(()) => {
            log::info!("xbox: re-scan requested during GATT init");
            disconnect_and_wait(&conn).await;
            return true;
        }
    };
    log::info!("xbox: GATT ready (ATT MTU {})", conn.att_mtu());

    let outcome = select3(
        client.task(),
        drive_conn_events(stack, &conn),
        run_hid_session(&client, camera),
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

    disconnect_and_wait(&conn).await;
    rescan
}

fn trim_bonds(stack: &Stack<'_, BleController, DefaultPacketPool>, peer: Address) {
    let peer_id = Identity::from(peer);
    let evict = stack.with_bond_information(|bonds| {
        if bonds.iter().any(|b| b.identity.match_identity(&peer_id)) {
            return None;
        }
        if bonds.len() >= MAX_BONDS {
            bonds
                .iter()
                .find(|b| !b.identity.match_identity(&peer_id))
                .map(|b| b.identity)
        } else {
            None
        }
    });
    if let Some(identity) = evict {
        let _ = stack.remove_bond_information(identity);
    }
}

async fn handle_conn_params_request(
    req: ConnectionParamsRequest,
    stack: &Stack<'_, BleController, DefaultPacketPool>,
) {
    let p = req.params().clone();
    if p.min_connection_interval < MIN_CONN_INTERVAL
        || p.supervision_timeout < MIN_SUPERVISION_TIMEOUT
    {
        let min_ci = p.min_connection_interval.max(MIN_CONN_INTERVAL);
        let max_ci = p.max_connection_interval.max(MAX_CONN_INTERVAL_FLOOR).max(min_ci);
        let sup = p.supervision_timeout.max(MIN_SUPERVISION_TIMEOUT);
        let clamped = RequestedConnParams {
            min_connection_interval: min_ci,
            max_connection_interval: max_ci,
            supervision_timeout: sup,
            ..p
        };
        if clamped.is_valid() {
            log::debug!(
                "xbox: clamping conn params ({}..{} ms, timeout {} ms -> {}..{} ms, {} ms)",
                p.min_connection_interval.as_millis(),
                p.max_connection_interval.as_millis(),
                p.supervision_timeout.as_millis(),
                clamped.min_connection_interval.as_millis(),
                clamped.max_connection_interval.as_millis(),
                clamped.supervision_timeout.as_millis(),
            );
            let _ = req.accept(Some(&clamped), stack).await;
        } else {
            log::debug!(
                "xbox: rejecting invalid conn params ({}..{} ms, latency {}, timeout {} ms)",
                p.min_connection_interval.as_millis(),
                p.max_connection_interval.as_millis(),
                p.max_latency,
                p.supervision_timeout.as_millis(),
            );
            let _ = req.reject(stack).await;
        }
    } else {
        let _ = req.accept(None, stack).await;
    }
}

async fn wait_encrypted(
    stack: &Stack<'_, BleController, DefaultPacketPool>,
    conn: &Connection<'_, DefaultPacketPool>,
) -> bool {
    let wait_fut = async {
        loop {
            match conn.next().await {
                ConnectionEvent::PairingComplete {
                    security_level,
                    bond,
                } => {
                    log::info!(
                        "xbox: pairing complete ({security_level:?}, bonded={})",
                        bond.is_some()
                    );
                    return security_level.encrypted();
                }
                ConnectionEvent::Encrypted {
                    security_level,
                    bond,
                } => {
                    log::debug!(
                        "xbox: link encrypted ({security_level:?}, bonded={}), waiting for pairing complete",
                        bond.is_some()
                    );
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
                    handle_conn_params_request(req, stack).await;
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
                handle_conn_params_request(req, stack).await;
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

struct HidHandles {
    input_handle: Option<u16>,
    rumble: Option<(u16, bool)>,
    subscribed: usize,
}

async fn discover_hid_handles(
    client: &GattClient<'_, BleController, DefaultPacketPool, 4>,
) -> Option<HidHandles> {
    let hid_uuid = Uuid::new_short(HID_SERVICE_UUID);
    let services = match client.services_by_uuid(&hid_uuid).await {
        Ok(svcs) => svcs,
        Err(err) => {
            log::warn!("xbox: HID service discovery failed: {err:?}");
            return None;
        }
    };
    let Some(hid_service) = services.first() else {
        log::warn!("xbox: HID service 0x1812 not found");
        return None;
    };

    let chars = match client.characteristics::<16>(hid_service).await {
        Ok(chars) => chars,
        Err(err) => {
            log::warn!("xbox: HID characteristic discovery failed: {err:?}");
            return None;
        }
    };

    let proto_uuid = Uuid::new_short(HID_PROTOCOL_MODE_UUID);
    if let Some(proto) = chars.iter().find(|c| c.uuid == proto_uuid) {
        let _ = if proto.props.any(&[CharacteristicProp::WriteWithoutResponse]) {
            client
                .write_characteristic_without_response(proto, &[PROTOCOL_MODE_REPORT])
                .await
        } else {
            client
                .write_characteristic(proto, &[PROTOCOL_MODE_REPORT])
                .await
        };
    }

    let report_uuid = Uuid::new_short(HID_REPORT_UUID);
    let report_ref_uuid = Uuid::new_short(REPORT_REFERENCE_UUID);
    let mut notifying: heapless::Vec<(u16, u16, Option<ReportReference>), 8> = heapless::Vec::new();
    let mut rumble_target: Option<(u16, bool)> = None;
    let mut fallback_rumble: Option<(u16, bool)> = None;

    for c in &chars {
        if c.uuid != report_uuid {
            continue;
        }
        let can_notify =
            c.props.any(&[CharacteristicProp::Notify]) && c.cccd_handle.is_some();
        let can_write = c
            .props
            .any(&[CharacteristicProp::Write, CharacteristicProp::WriteWithoutResponse]);
        if !can_notify && !can_write {
            continue;
        }

        let report_ref = if let Ok(desc) = client
            .descriptor_by_uuid::<[u8], [u8]>(c, &report_ref_uuid)
            .await
        {
            let mut ref_buf = [0u8; 4];
            match client.read_descriptor(&desc, &mut ref_buf).await {
                Ok(n) if n >= 2 => ReportReference::parse(&ref_buf[..2]),
                _ => None,
            }
        } else {
            None
        };

        if let Some(cccd) = c.cccd_handle
            && c.props.any(&[CharacteristicProp::Notify])
        {
            let _ = notifying.push((c.handle, cccd, report_ref));
        }

        if can_write {
            let no_rsp = c.props.any(&[CharacteristicProp::WriteWithoutResponse]);
            if fallback_rumble.is_none() && !c.props.any(&[CharacteristicProp::Notify]) {
                fallback_rumble = Some((c.handle, no_rsp));
            }
            if let Some(r) = report_ref
                && r.is_rumble_output()
            {
                rumble_target = Some((c.handle, no_rsp));
            }
        }
    }

    let has_gamepad_ref = notifying
        .iter()
        .any(|(_, _, r)| r.is_some_and(|r| r.is_gamepad_input()));
    let has_any_ref = notifying.iter().any(|(_, _, r)| r.is_some());

    let mut subscribed = 0usize;
    let mut input_handle: Option<u16> = None;

    if has_gamepad_ref {
        for &(handle, cccd, report_ref) in &notifying {
            if report_ref.is_some_and(|r| r.is_gamepad_input()) {
                match client.write_handle(cccd, &1u16.to_le_bytes()).await {
                    Ok(()) => {
                        subscribed += 1;
                        if input_handle.is_none() {
                            input_handle = Some(handle);
                        }
                    }
                    Err(err) => {
                        log::warn!("xbox: CCCD subscribe failed on handle {handle}: {err:?}");
                    }
                }
            }
        }
    } else if !has_any_ref {
        for &(handle, cccd, _) in &notifying {
            match client.write_handle(cccd, &1u16.to_le_bytes()).await {
                Ok(()) => {
                    subscribed += 1;
                    if subscribed == 1 {
                        input_handle = Some(handle);
                    } else {
                        input_handle = None;
                    }
                }
                Err(err) => {
                    log::warn!("xbox: CCCD subscribe failed on handle {handle}: {err:?}");
                }
            }
        }
    } else {
        log::warn!("xbox: no gamepad input HID report (0x2908) found");
        return None;
    }

    if subscribed == 0 {
        log::warn!("xbox: no notifying HID report characteristics subscribed");
        return None;
    }

    Some(HidHandles {
        input_handle,
        rumble: rumble_target.or(fallback_rumble),
        subscribed,
    })
}

struct MomentaryFlashGuard {
    camera: &'static CameraHandle<VIEWERS>,
    active: bool,
    restore: bool,
}

impl Drop for MomentaryFlashGuard {
    fn drop(&mut self) {
        if self.active {
            self.camera.set_flash(self.restore);
            notify_status();
        }
    }
}

async fn send_rumble(
    client: &GattClient<'_, BleController, DefaultPacketPool, 4>,
    target: Option<(u16, bool)>,
    rumble: Rumble,
) {
    let Some((handle, no_rsp)) = target else {
        return;
    };
    let bytes = rumble.to_bytes();
    if no_rsp {
        if let Err(err) = client.write_handle_without_response(handle, &bytes).await {
            log::debug!("xbox: rumble write skipped: {err:?}");
        }
    } else {
        match with_timeout(Duration::from_millis(80), client.write_handle(handle, &bytes)).await {
            Ok(Ok(())) => {}
            Ok(Err(err)) => log::debug!("xbox: rumble write skipped: {err:?}"),
            Err(_) => log::debug!("xbox: rumble write timed out"),
        }
    }
}

async fn run_hid_session(
    client: &GattClient<'_, BleController, DefaultPacketPool, 4>,
    camera: &'static CameraHandle<VIEWERS>,
) -> bool {
    let handles = match select(discover_hid_handles(client), SCAN_REQ.wait()).await {
        Either::First(Some(handles)) => handles,
        Either::First(None) => return false,
        Either::Second(()) => {
            log::info!("xbox: re-scan requested during HID discovery");
            return true;
        }
    };

    let mut listener = match client.listen_all() {
        Ok(listener) => listener,
        Err(err) => {
            log::warn!("xbox: notification listener failed: {err:?}");
            return false;
        }
    };

    set_state(XboxStatus::Connected);
    log::info!(
        "xbox: subscribed to {} HID report(s), ready to drive",
        handles.subscribed
    );

    send_rumble(client, handles.rumble, Rumble::pulse(40, 20, 15)).await;

    let mut mapper = XboxDriveMapper::new();
    let mut last_drive = (0i16, 0i16);
    let mut estop = false;
    let mut flash_guard = MomentaryFlashGuard {
        camera,
        active: false,
        restore: false,
    };
    let mut last_sent = Instant::now();
    let mut last_log = Instant::now();
    let mut last_hud_telem = XboxTelemetry {
        speed_percent: mapper.speed_percent(),
        ..ZERO_TELEMETRY
    };
    let mut last_hud_notify = Instant::now();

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
                if let Some(expected) = handles.input_handle
                    && notif.handle() != expected
                {
                    continue;
                }
                let Some(report) = XboxReport::parse_auto(notif.as_ref()) else {
                    continue;
                };
                let mapped = mapper.update(&report);
                if mapped.speed_changed {
                    log::info!("xbox: speed limit {}%", mapped.speed_percent);
                    send_rumble(client, handles.rumble, Rumble::tick()).await;
                }

                let mut flash_notified = false;
                if mapped.flash_momentary && !flash_guard.active {
                    flash_guard.restore = camera.settings().flash;
                    flash_guard.active = true;
                    if !flash_guard.restore {
                        camera.set_flash(true);
                        flash_notified = true;
                    }
                } else if !mapped.flash_momentary && flash_guard.active {
                    flash_guard.active = false;
                    camera.set_flash(flash_guard.restore);
                    flash_notified = true;
                }

                if mapped.toggle_aux {
                    let next_flash = !camera.settings().flash;
                    camera.set_flash(next_flash);
                    if flash_guard.active {
                        flash_guard.restore = next_flash;
                    }
                    log::info!("xbox: flash {}", if next_flash { "on" } else { "off" });
                    send_rumble(client, handles.rumble, Rumble::tick()).await;
                    flash_notified = true;
                }

                if mapped.estop_pressed {
                    send_rumble(client, handles.rumble, Rumble::thump()).await;
                }

                let now = Instant::now();
                if mapped.emergency_stop {
                    if !estop {
                        drive::estop(XBOX_DRIVER_ID, true);
                        log::warn!("xbox: emergency stop (B)");
                    }
                    estop = true;
                    last_drive = (0, 0);
                    last_sent = now;
                } else {
                    if estop {
                        drive::estop(XBOX_DRIVER_ID, false);
                        estop = false;
                    }

                    let next_drive = (mapped.throttle, mapped.turn);
                    let moving = next_drive != (0, 0);
                    if next_drive != last_drive
                        || (moving && now.saturating_duration_since(last_sent) >= KEEPALIVE_INTERVAL)
                    {
                        drive::set(XBOX_DRIVER_ID, next_drive.0, next_drive.1);
                        last_drive = next_drive;
                        last_sent = now;
                    }

                    if moving && now.saturating_duration_since(last_log) >= LOG_INTERVAL {
                        log::debug!(
                            "xbox: throttle {}, turn {}, speed {}%",
                            next_drive.0,
                            next_drive.1,
                            mapped.speed_percent,
                        );
                        last_log = now;
                    }
                }

                let current_telem = XboxTelemetry {
                    speed_percent: mapped.speed_percent,
                    estop,
                    throttle: (i32::from(last_drive.0) / 10).clamp(-100, 100) as i8,
                    turn: (i32::from(last_drive.1) / 10).clamp(-100, 100) as i8,
                };
                TELEMETRY.store(
                    pack_telemetry(XboxStatus::Connected, current_telem),
                    Ordering::Relaxed,
                );

                let returned_to_zero = (last_hud_telem.throttle != 0 || last_hud_telem.turn != 0)
                    && current_telem.throttle == 0
                    && current_telem.turn == 0;
                let vec_changed = current_telem.throttle.abs_diff(last_hud_telem.throttle) >= 2
                    || current_telem.turn.abs_diff(last_hud_telem.turn) >= 2;
                let immediate_telem = current_telem.speed_percent != last_hud_telem.speed_percent
                    || current_telem.estop != last_hud_telem.estop
                    || returned_to_zero;
                let throttled_telem =
                    vec_changed && now.saturating_duration_since(last_hud_notify) >= HUD_THROTTLE;

                if flash_notified || immediate_telem || throttled_telem {
                    notify_status();
                    last_hud_telem = current_telem;
                    last_hud_notify = now;
                }
            }
            Either::First(Either::Second(())) => {
                if !estop && last_drive != (0, 0) {
                    drive::set(XBOX_DRIVER_ID, last_drive.0, last_drive.1);
                    last_sent = Instant::now();
                    if last_sent.saturating_duration_since(last_log) >= LOG_INTERVAL {
                        log::debug!(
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
                return true;
            }
        }
    }
}
