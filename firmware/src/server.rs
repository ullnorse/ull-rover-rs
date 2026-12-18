//! Thin rover HTTP and WebSocket server built on `ull_esp_platform::{net, ws}`,
//! `ull_esp_board_esp32_cam::controller`, and `rover_link`.

extern crate alloc;

use alloc::boxed::Box;
use core::cell::RefCell;
use core::future::pending;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::Spawner;
use embassy_futures::select::{Either, Either3, Either4, select, select3, select4};
use embassy_net::tcp::TcpSocket;
use embassy_time::{Duration, Instant, Timer};
use heapless::Deque;
use rover_link::http::{self, PageHead, Request};
use rover_link::ws;
use rover_link::{
    AdaptiveQuality, CLIENT_SILENCE_MS, ClientMessage, FrameInfo, GapWatch, Moment, Recovery,
    STATUS_INTERVAL_MS, SendWindow, Setting, Settings, Status, WINDOW,
};
use ull_esp_board_esp32_cam::controller::{
    CameraHandle, CameraSettings, DEFAULT_FRAME_BYTES, Frame, StreamFrame,
};
use ull_esp_board_esp32_cam::{FrameSize as BoardSize, psram_buffer};
use ull_esp_platform::heap;
use ull_esp_platform::net::{
    SocketPoolConfig, TcpAcceptPool, TrackedWriteError, TrackedWriter, TurnScheduler, abort_reset,
    finish_close, install_syn_dropper,
};
use ull_esp_platform::wifi::WifiLink;
use ull_esp_platform::ws::{
    DEFAULT_PIPELINE_BYTES, DEFAULT_STALLED_TIMEOUT, REQUEST_WAIT, RequestError, Seat, SeatPool,
    StreamSendOutcome, WsConfig, WsIoError, WsMessage, WsSession, drive_session, read_http_request,
};

use crate::StartError;

const PORT: u16 = 80;
pub const VIEWERS: usize = 2;
pub const WORKERS: usize = 6;
pub const SOCKETS: usize = WORKERS + 1;

const PRIMARY_TX_BYTES: usize = 24 * 1024;
#[cfg(not(feature = "xbox-ble"))]
const PRIMARY_WORKERS: usize = VIEWERS;
#[cfg(feature = "xbox-ble")]
const PRIMARY_WORKERS: usize = 0;
const POOL: SocketPoolConfig =
    SocketPoolConfig::new(PRIMARY_WORKERS, 2048, PRIMARY_TX_BYTES, 32 * 1024);
const PAGE_WAIT: Duration = Duration::from_secs(15);
const SILENCE: Duration = Duration::from_millis(CLIENT_SILENCE_MS as u64);
const STATUS_INTERVAL: Duration = Duration::from_millis(STATUS_INTERVAL_MS as u64);
const ACK_WAIT: Duration = Duration::from_millis(100);
const ACK_STALL_MS: u64 = AdaptiveQuality::DRAIN_BACKOFF_MS as u64 + 1;
const HEAP_SAMPLE_INTERVAL: Duration = Duration::from_millis(250);
const GAP_LOG_INTERVAL: Duration = Duration::from_secs(2);

static ACCEPT: TcpAcceptPool<WORKERS> = TcpAcceptPool::new();
static TURNS: TurnScheduler<WORKERS> = TurnScheduler::new();
static SEATS: SeatPool<VIEWERS> = SeatPool::new();
static SENT: AtomicU32 = AtomicU32::new(0);
static SKIPPED: AtomicU32 = AtomicU32::new(0);
static LONGEST_GAP_MS: AtomicU32 = AtomicU32::new(0);

#[derive(Copy, Clone)]
pub struct Counters {
    pub sent: u32,
    pub skipped: u32,
}

impl Counters {
    pub const fn since(self, earlier: Self) -> Self {
        Self {
            sent: self.sent.wrapping_sub(earlier.sent),
            skipped: self.skipped.wrapping_sub(earlier.skipped),
        }
    }
}

pub fn counters() -> Counters {
    Counters {
        sent: SENT.load(Ordering::Relaxed),
        skipped: SKIPPED.load(Ordering::Relaxed),
    }
}

pub fn viewers() -> u32 {
    SEATS.active_count()
}

pub fn take_longest_gap_ms() -> u32 {
    LONGEST_GAP_MS.swap(0, Ordering::Relaxed)
}

pub fn start(
    spawner: Spawner,
    link: WifiLink,
    camera: &'static CameraHandle<VIEWERS>,
) -> Result<(), StartError> {
    let stack = link.stack();
    install_syn_dropper(stack);
    for index in 0..WORKERS {
        let socket = POOL
            .allocate(index)
            .ok_or(StartError::Buffers)?
            .into_socket(stack);
        let buf = psram_buffer(http::MAX_HEAD);
        spawner
            .spawn(worker(socket, index, link, camera, buf).map_err(|_| StartError::Task("http"))?);
    }
    Ok(())
}

#[embassy_executor::task(pool_size = WORKERS)]
async fn worker(
    mut socket: TcpSocket<'static>,
    index: usize,
    link: WifiLink,
    camera: &'static CameraHandle<VIEWERS>,
    buf: &'static mut [u8],
) {
    loop {
        ACCEPT.accept(&mut socket, index, PORT, link).await;
        if serve(&mut socket, index, link, camera, buf).await {
            finish_close(&mut socket).await;
        }
        abort_reset(&mut socket).await;
    }
}

async fn serve(
    socket: &mut TcpSocket<'_>,
    index: usize,
    link: WifiLink,
    camera: &'static CameraHandle<VIEWERS>,
    buf: &mut [u8],
) -> bool {
    let read_req = async {
        match read_http_request(socket, buf, REQUEST_WAIT).await {
            Ok((head, trailing)) => Some((http::route(&head), head.header_end, trailing.len())),
            Err(RequestError::Malformed) => Some((Request::Refuse(http::BAD_REQUEST), 0, 0)),
            Err(RequestError::Timeout | RequestError::Closed | RequestError::TooLarge) => None,
        }
    };
    let (request, head_end, trailing_len) =
        match select(read_req, link.wait_disconnect_to_zero()).await {
            Either::First(Some(parsed)) => parsed,
            Either::First(None) => return false,
            Either::Second(()) => {
                crate::drive::stop_all();
                return false;
            }
        };

    let end = Instant::now() + PAGE_WAIT;
    match request {
        Request::Page { gzip } => {
            match select(
                send_page(socket, index, gzip, end),
                link.wait_disconnect_to_zero(),
            )
            .await
            {
                Either::First(Ok(())) => true,
                Either::First(Err(_)) => false,
                Either::Second(()) => {
                    crate::drive::stop_all();
                    false
                }
            }
        }
        Request::XboxPair => {
            #[cfg(feature = "xbox-ble")]
            {
                let next = crate::xbox::start_scan();
                reply(socket, index, xbox_status_response(next), end)
                    .await
                    .is_ok()
            }
            #[cfg(not(feature = "xbox-ble"))]
            {
                reply(socket, index, http::NOT_FOUND.as_bytes(), end)
                    .await
                    .is_ok()
            }
        }
        Request::XboxStatus => {
            #[cfg(feature = "xbox-ble")]
            {
                let current = crate::xbox::state();
                reply(socket, index, xbox_status_response(current), end)
                    .await
                    .is_ok()
            }
            #[cfg(not(feature = "xbox-ble"))]
            {
                reply(socket, index, http::NOT_FOUND.as_bytes(), end)
                    .await
                    .is_ok()
            }
        }
        Request::Refuse(resp) => reply(socket, index, resp.as_bytes(), end).await.is_ok(),
        Request::Upgrade(upgrade) => {
            let Some(seat) = SEATS.try_take_on_empty(|| camera.reset_adaptation()) else {
                log::info!("viewer refused, {VIEWERS} are watching");
                return reply(socket, index, http::SERVICE_UNAVAILABLE.as_bytes(), end)
                    .await
                    .is_ok();
            };
            let upgraded = {
                let resp = upgrade;
                reply(socket, index, resp.as_bytes(), end).await.is_ok()
            };
            if !upgraded {
                return false;
            }
            Box::pin(video(
                socket,
                index,
                &seat,
                link,
                camera,
                &buf[head_end..head_end + trailing_len],
            ))
            .await
        }
    }
}

async fn send_page(
    socket: &mut TcpSocket<'_>,
    index: usize,
    gzip: bool,
    end: Instant,
) -> Result<(), TrackedWriteError> {
    let page = PageHead { gzip };
    let sending = TURNS.sending(index);
    {
        let (_, tx) = socket.split();
        let mut writer = TrackedWriter::new(tx, index, &TURNS);
        {
            let mut head_buf = [0u8; 256];
            let head = page.encode(&mut head_buf).unwrap_or(&[]);
            writer.send_with_probes(&sending, head, end).await?;
        }
        writer.send_with_probes(&sending, page.body(), end).await?;
    }
    socket.close();
    let (_, tx) = socket.split();
    TrackedWriter::new(tx, index, &TURNS)
        .drain(&sending, 0, end)
        .await
}

#[cfg(feature = "xbox-ble")]
const fn xbox_status_response(state: crate::xbox::XboxState) -> &'static [u8] {
    match state {
        crate::xbox::XboxState::Idle => {
            b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nContent-Length: 16\r\nConnection: close\r\n\r\n{\"state\":\"idle\"}"
        }
        crate::xbox::XboxState::Scanning => {
            b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nContent-Length: 20\r\nConnection: close\r\n\r\n{\"state\":\"scanning\"}"
        }
        crate::xbox::XboxState::Connecting => {
            b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nContent-Length: 22\r\nConnection: close\r\n\r\n{\"state\":\"connecting\"}"
        }
        crate::xbox::XboxState::Connected => {
            b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nContent-Length: 21\r\nConnection: close\r\n\r\n{\"state\":\"connected\"}"
        }
    }
}

async fn reply(
    socket: &mut TcpSocket<'_>,
    index: usize,
    bytes: &[u8],
    end: Instant,
) -> Result<(), TrackedWriteError> {
    let (_, tx) = socket.split();
    TrackedWriter::new(tx, index, &TURNS)
        .reply(bytes, end)
        .await
}

enum Outbound {
    Completed(Frame<'static>),
    Stream(StreamFrame<'static>),
}

enum WakeEvent {
    Wake,
    Drained(Result<(), WsIoError>),
    Frame(Outbound),
}

struct SessionState {
    window: SendWindow<WINDOW>,
    pongs: Deque<(u32, u64), 4>,
    status_at: Instant,
    gaps: GapWatch,
    unacknowledged: Option<Instant>,
    cut: bool,
    released: Instant,
    gap_logged: Option<Instant>,
    heap_at: Instant,
    heap_free: usize,
}

impl SessionState {
    fn new(now: Instant, captured: u32) -> Self {
        Self {
            window: SendWindow::new(),
            pongs: Deque::new(),
            status_at: now,
            gaps: GapWatch::new(now.as_millis(), captured),
            unacknowledged: None,
            cut: false,
            released: now,
            gap_logged: None,
            heap_at: now,
            heap_free: heap::free_internal(),
        }
    }

    fn observe(
        &mut self,
        now: Instant,
        queued: usize,
        stuck_ms: u64,
        heard: Instant,
        seat: &Seat<'_, VIEWERS, impl FnOnce()>,
        camera: &CameraHandle<VIEWERS>,
    ) {
        if now >= self.heap_at + HEAP_SAMPLE_INTERVAL {
            self.heap_at = now;
            self.heap_free = heap::free_internal();
        }
        self.cut |= stuck_ms >= Recovery::WAIT_MS;
        let unread_ms = self
            .unacknowledged
            .map_or(0, |since| now.saturating_duration_since(since).as_millis());
        if unread_ms >= ACK_STALL_MS {
            seat.set_stalled(true);
        }
        let silent_ms = now.saturating_duration_since(heard).as_millis();
        self.gaps.observe(&Moment {
            queued,
            stuck_ms,
            unread_ms,
            silent_ms,
            heap_free: self.heap_free,
        });
        let stuck_u32 = u32::try_from(stuck_ms).unwrap_or(u32::MAX);
        if stuck_u32 >= AdaptiveQuality::STUCK_BACKOFF_MS {
            camera.observe_delivery(0, 0, stuck_u32, true, SEATS.any_stalled());
        }
    }
}

async fn video(
    socket: &mut TcpSocket<'_>,
    index: usize,
    seat: &Seat<'_, VIEWERS, impl FnOnce()>,
    link: WifiLink,
    camera: &'static CameraHandle<VIEWERS>,
    trailing: &[u8],
) -> bool {
    log::info!("viewer {index} joined");
    let config = WsConfig::new(SILENCE, DEFAULT_STALLED_TIMEOUT);
    let mut session = WsSession::<WORKERS>::new(socket, index, &TURNS, link, config);
    let (session_link, mut reader, mut writer) = session.split();
    reader.seed_bytes(trailing);
    let control = reader.control();
    let state = RefCell::new(SessionState::new(Instant::now(), camera.finished()));

    let rx_loop = async {
        reader
            .try_for_each(|msg| match msg {
                WsMessage::Text(_) => Err(WsIoError::Protocol(ws::Error::Unsupported)),
                WsMessage::Binary(payload) => {
                    let now = Instant::now();
                    state.borrow_mut().cut = false;
                    match ws::decode_binary(payload) {
                        Some(ClientMessage::Ping { token }) => {
                            let mut s = state.borrow_mut();
                            if s.pongs.is_full() {
                                let _ = s.pongs.pop_front();
                            }
                            let _ = s.pongs.push_back((token, now.as_micros()));
                            s.window.open();
                            control.wake_tx();
                        }
                        Some(ClientMessage::Ack { seq }) => {
                            let mut s = state.borrow_mut();
                            let before = s.window.in_flight();
                            s.window.ack(seq);
                            if s.window.in_flight() < before {
                                s.unacknowledged = None;
                                seat.set_stalled(false);
                                let gap = s.gaps.shown(now.as_millis(), camera.finished());
                                let len = u32::try_from(gap.length_ms).unwrap_or(u32::MAX);
                                LONGEST_GAP_MS.fetch_max(len, Ordering::Relaxed);
                                if gap.is_long()
                                    && s.gap_logged.is_none_or(|at| now >= at + GAP_LOG_INTERVAL)
                                {
                                    s.gap_logged = Some(now);
                                    log::warn!("viewer {index}: {gap}");
                                }
                                control.wake_tx();
                            }
                        }
                        Some(ClientMessage::Set(setting)) => {
                            log::info!("viewer {index}: {setting:?}");
                            apply_setting(camera, setting);
                            state.borrow_mut().status_at = now;
                            control.wake_tx();
                        }
                        Some(ClientMessage::Drive { throttle, turn }) => {
                            crate::drive::set(index, throttle, turn);
                        }
                        None => {}
                    }
                    Ok(())
                }
            })
            .await
    };

    let tx_loop = async {
        let (mut last_seen, mut last_delivered): (Option<u32>, Option<u32>) = (None, None);
        let mut ready: Option<Instant> = None;
        let mut prev_heard = writer.last_heard();
        let (mut congested, mut consecutive_aborts) = (false, 0u32);

        loop {
            writer.reset_wake();
            if writer.is_closing() {
                crate::drive::release(index);
            }
            if writer.flush_control().await? {
                return Ok(());
            }
            loop {
                let pong = state.borrow_mut().pongs.pop_front();
                let Some((token, device_us)) = pong else {
                    break;
                };
                writer.send_packet(&ws::pong(token, device_us)).await?;
            }

            let now = Instant::now();
            let status_due = now >= state.borrow().status_at;
            if status_due {
                state.borrow_mut().status_at = now + STATUS_INTERVAL;
                let pkt = ws::status(Status {
                    capture_fps_x10: camera.fps_x10(),
                    rssi: link.rssi_dbm(),
                    settings: link_settings(camera.settings()),
                });
                writer.send_packet(&pkt).await?;
            }

            let _ = writer.probe().await?;
            let now = Instant::now();
            let heard = writer.last_heard();
            if heard > prev_heard {
                prev_heard = heard;
                state.borrow_mut().cut = false;
            }
            let (queued, stuck_ms) = (writer.writer().queued(), writer.writer().stuck_ms());
            let mut wake = {
                let mut s = state.borrow_mut();
                s.observe(now, queued, stuck_ms, heard, seat, camera);
                s.status_at
            };

            if queued > 0 {
                if let Some(at) = writer.writer().next_probe_at() {
                    wake = wake.min(at);
                }
            } else {
                let mut s = state.borrow_mut();
                if s.window.in_flight() > 0 {
                    let since = *s.unacknowledged.get_or_insert(now);
                    let stall_at = since + Duration::from_millis(ACK_STALL_MS);
                    if now >= stall_at {
                        seat.set_stalled(true);
                    } else {
                        wake = wake.min(stall_at);
                    }
                    if s.cut {
                        let release_at = since.max(s.released) + ACK_WAIT;
                        if now >= release_at {
                            s.released = now;
                            s.window.release();
                        } else {
                            wake = wake.min(release_at);
                        }
                    }
                }
            }

            let next_seq = last_seen.map_or(0, |seq| seq.wrapping_add(1));
            let (may_send, is_cut) = {
                let s = state.borrow();
                (s.window.can_send(next_seq), s.cut)
            };
            let since = *ready.get_or_insert(now);
            if !may_send {
                ready = None;
            }
            let use_cut_through = SEATS.active_count() == 1
                && !SEATS.any_stalled()
                && !congested
                && queued <= DEFAULT_PIPELINE_BYTES
                && stuck_ms == 0
                && !is_cut;

            let next_frame = async {
                if !may_send {
                    pending::<()>().await;
                }
                TURNS.wait(index, since).await;
                if use_cut_through {
                    Outbound::Stream(camera.stream_frame(seat.index(), last_seen).await)
                } else {
                    Outbound::Completed(camera.frame(seat.index(), last_seen).await)
                }
            };

            let event = if queued == 0 {
                match select3(control.wait_wake(), Timer::at(wake), next_frame).await {
                    Either3::First(()) | Either3::Second(()) => WakeEvent::Wake,
                    Either3::Third(out) => WakeEvent::Frame(out),
                }
            } else {
                match select4(
                    control.wait_wake(),
                    Timer::at(wake),
                    writer.wait_drained(0),
                    next_frame,
                )
                .await
                {
                    Either4::First(()) | Either4::Second(()) => WakeEvent::Wake,
                    Either4::Third(res) => WakeEvent::Drained(res),
                    Either4::Fourth(out) => WakeEvent::Frame(out),
                }
            };

            let outbound = match event {
                WakeEvent::Wake => continue,
                WakeEvent::Drained(res) => {
                    res?;
                    continue;
                }
                WakeEvent::Frame(out) => out,
            };

            let (seq, captured_us) = match &outbound {
                Outbound::Completed(f) => (f.sequence, f.started.as_micros()),
                Outbound::Stream(s) => (s.sequence, s.started.as_micros()),
            };
            if !state.borrow_mut().window.send(seq) {
                continue;
            }
            let info = FrameInfo { seq, captured_us };
            writer.writer_mut().take_peak_stuck_ms();
            let outcome = match outbound {
                Outbound::Completed(frame) => {
                    let elapsed = writer
                        .send_unfragmented_frame(&info.encode(), frame, DEFAULT_PIPELINE_BYTES)
                        .await?;
                    Ok(elapsed)
                }
                Outbound::Stream(stream) => match writer
                    .send_cut_through_stream(
                        stream,
                        &info.encode_stream(),
                        &ws::STREAM_VALID_TRAILER,
                        &ws::STREAM_ABORT_FINAL,
                        DEFAULT_PIPELINE_BYTES,
                    )
                    .await?
                {
                    StreamSendOutcome::Delivered { io_elapsed, .. } => Ok(io_elapsed),
                    StreamSendOutcome::Aborted {
                        io_elapsed,
                        bytes_sent,
                        congested: io_congested,
                    } => Err((io_elapsed, bytes_sent, io_congested)),
                },
            };

            let peak_stuck_ms = writer.writer_mut().take_peak_stuck_ms();
            state.borrow_mut().observe(
                Instant::now(),
                writer.writer().queued(),
                u64::from(peak_stuck_ms).max(writer.writer().stuck_ms()),
                writer.last_heard(),
                seat,
                camera,
            );
            last_seen = Some(seq);
            ready = None;

            match outcome {
                Ok(io_elapsed) => {
                    consecutive_aborts = 0;
                    let drain_ms = u32::try_from(io_elapsed.as_millis()).unwrap_or(u32::MAX);
                    congested = drain_ms > AdaptiveQuality::DRAIN_BACKOFF_MS
                        || peak_stuck_ms >= AdaptiveQuality::STUCK_BACKOFF_MS;
                    SENT.fetch_add(1, Ordering::Relaxed);
                    let skipped =
                        last_delivered.map_or(0, |last| seq.wrapping_sub(last).saturating_sub(1));
                    SKIPPED.fetch_add(skipped, Ordering::Relaxed);
                    camera.observe_delivery(
                        skipped,
                        drain_ms,
                        peak_stuck_ms,
                        true,
                        SEATS.any_stalled(),
                    );
                    last_delivered = Some(seq);
                }
                Err((io_elapsed, bytes_sent, io_congested)) => {
                    state.borrow_mut().window.abort(seq);
                    consecutive_aborts = consecutive_aborts.saturating_add(1);
                    let drain_ms = u32::try_from(io_elapsed.as_millis()).unwrap_or(u32::MAX);
                    let heavy = bytes_sent >= DEFAULT_FRAME_BYTES / 2 || consecutive_aborts >= 2;
                    if io_congested || heavy {
                        congested = true;
                        camera.observe_delivery(
                            u32::from(heavy),
                            drain_ms,
                            peak_stuck_ms,
                            true,
                            SEATS.any_stalled(),
                        );
                    }
                }
            }
        }
    };

    let result = drive_session(session_link, rx_loop, tx_loop).await;
    crate::drive::release(index);
    if matches!(result, Err(WsIoError::ClientGone)) {
        crate::drive::stop_all();
    }
    let gap = state
        .into_inner()
        .gaps
        .so_far(Instant::now().as_millis(), camera.finished());
    if gap.is_long() {
        log::warn!("viewer {index}: at the end {gap}");
    }
    match result {
        Ok(()) => {
            log::info!("viewer {index} left");
            true
        }
        Err(err) => {
            log::info!("viewer {index} lost: {err}");
            false
        }
    }
}

fn apply_setting(camera: &CameraHandle<VIEWERS>, setting: Setting) {
    match setting {
        Setting::Size(size) => camera.set_size(match size {
            rover_link::FrameSize::Qvga => BoardSize::Qvga,
            rover_link::FrameSize::Vga => BoardSize::Vga,
            rover_link::FrameSize::Svga => BoardSize::Svga,
            rover_link::FrameSize::Xga => BoardSize::Xga,
            rover_link::FrameSize::Uxga => BoardSize::Uxga,
        }),
        Setting::Quality(q) => camera.set_quality(q.get()),
        Setting::Mirror(on) => camera.set_mirror(on),
        Setting::Flip(on) => camera.set_flip(on),
        Setting::Flash(on) => camera.set_flash(on),
    }
}

fn link_settings(s: CameraSettings) -> Settings {
    let size = match s.size {
        BoardSize::Qvga => rover_link::FrameSize::Qvga,
        BoardSize::Vga => rover_link::FrameSize::Vga,
        BoardSize::Svga => rover_link::FrameSize::Svga,
        BoardSize::Xga => rover_link::FrameSize::Xga,
        BoardSize::Uxga => rover_link::FrameSize::Uxga,
        _ => rover_link::FrameSize::Svga,
    };
    Settings {
        size,
        quality: rover_link::Quality::new(s.quality).unwrap_or(rover_link::Quality::DEFAULT),
        mirror: s.mirror,
        flip: s.flip,
        flash: s.flash,
    }
}
