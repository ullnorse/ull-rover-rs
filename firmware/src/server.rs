//! The web server: the page, and a WebSocket with the video. What is said on
//! them is `rover-link`'s; here are the sockets, the limits and the waits.
//!
//! Every connection has its own task and socket. A task never holds a lock
//! while it waits for its client, and every such wait has a limit. On a
//! WebSocket, reading and writing run side by side in the same worker task so
//! drive and stop commands take effect at once even while a JPEG frame is
//! draining. A video task holds one frame buffer while it copies the frame
//! into its socket, for [`STALLED`] at most; with [`VIEWERS`] of them the
//! capture still has a buffer to fill.

extern crate alloc;

use core::cell::RefCell;
use core::fmt::Write as _;
use core::future::{Future as _, pending, poll_fn};
use core::pin::pin;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::Poll;

use embassy_executor::Spawner;
use embassy_futures::select::{Either, Either4, select, select4};
use embassy_net::Stack;
use embassy_net::raw::{IpProtocol, IpVersion, RawSocket};
use embassy_net::tcp::{State, TcpSocket, TcpWriter};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, TimeoutError, Timer, with_deadline, with_timeout};
use heapless::Deque;
use rover_link::http::{self, PageHead, Request};
use rover_link::ws::{self, Event};
use rover_link::{
    AdaptiveQuality, CLIENT_SILENCE_MS, ClientMessage, FrameInfo, GapWatch, Moment, Recovery,
    STATUS_INTERVAL_MS, SendWindow, Status, WINDOW,
};
use static_cell::ConstStaticCell;
use ull_esp_board_esp32_cam::psram_buffer;
use ull_esp_platform::camera::{FRAMES, Frame, STREAM_CHUNK_MIN, StreamData, StreamFrame};

use crate::StartError;
use crate::camera::Camera;
use crate::turns::{self, Sending};

const PORT: u16 = 80;
/// Videos at once. Each holds a frame buffer while it sends, and the capture
/// needs one of the [`FRAMES`] for itself. A further viewer is answered 503;
/// its page keeps trying.
const VIEWERS: u32 = 2;
const _: () = assert!((VIEWERS as usize) < FRAMES);
const _: () = assert!((VIEWERS as usize) == crate::camera::READERS);
/// Connections at once: the videos, and room for pages to load and for the
/// spare connections browsers open.
pub const WORKERS: usize = 6;
/// The workers' sockets and the raw one.
pub const SOCKETS: usize = WORKERS + 1;

/// Primary workers (`0..PRIMARY_WORKERS`) keep their TCP buffers in internal
/// SRAM so JPEG copies and smoltcp checksums/retransmits avoid external SPI
/// PSRAM wait states. [`crate::listen`] hands incoming connections to the
/// lowest idle worker first, so active viewers normally take these sockets;
/// during concurrent page loads or browser preconnects, `/ws` also works
/// seamlessly on PSRAM overflow sockets (`PRIMARY_WORKERS..WORKERS`).
const PRIMARY_WORKERS: usize = VIEWERS as usize;
const RX_BYTES: usize = 2048;
const PRIMARY_TX_BYTES: usize = 24 * 1024;
/// Overflow HTTP/WebSocket sockets (`PRIMARY_WORKERS..WORKERS`) live in PSRAM.
const OVERFLOW_TX_BYTES: usize = 32 * 1024;

/// Worker 0's 24 KiB TX buffer lives in static `.bss` (keeping main stack > 20 KiB);
/// worker 0's 2 KiB RX buffer and worker 1's 24 KiB TX + 2 KiB RX buffers come
/// from the internal SRAM heap (keeping > 70 KiB free internal heap for Wi-Fi).
static PRIMARY_0_TX: ConstStaticCell<[u8; PRIMARY_TX_BYTES]> =
    ConstStaticCell::new([0; PRIMARY_TX_BYTES]);

/// Room that frames and the page leave in the send buffer, so a probe still
/// fits when nothing gets out. See [`Recovery`].
const PROBE_BYTES: usize = 512;
/// Pause between the segments of a probe. Written at once they would go out
/// as one.
const PROBE_PAUSE: Duration = Duration::from_millis(2);
/// A video takes its next frame once no more than this is left in the send
/// buffer: enough to keep the link busy, too little to go stale.
const PIPELINE_BYTES: usize = 6 * 1024;
/// Maximum JPEG payload per RFC 6455 fragment in cut-through `0x04` mode
/// (`4..=16 KiB` for crisp TCP MSS packing and prompt abort/close handling).
const STREAM_FRAGMENT_MAX: usize = 16 * 1024;
const _: () = assert!(STREAM_FRAGMENT_MAX >= STREAM_CHUNK_MIN);
/// Maximum wait for the next camera DMA chunk inside an open `0x04` message
/// before terminating the message cleanly with an abort trailer (`0x01`).
const STREAM_CAPTURE_WAIT: Duration = Duration::from_millis(500);
/// Minimum interval between `heap::free_internal()` checks inside `observe`,
/// avoiding critical-section interrupt masking on every TCP wakeup.
const HEAP_SAMPLE_INTERVAL: Duration = Duration::from_millis(250);

/// After an outage, the longest wait for the acknowledgement of frames that
/// TCP has delivered. The acknowledgements are lost with the rest, and the
/// phone's own TCP may repeat them seconds later.
const ACK_WAIT: Duration = Duration::from_millis(100);

/// Longest wait for a request. Browsers open connections they may not use.
const REQUEST_WAIT: Duration = Duration::from_secs(10);
/// Longest time for sending the page.
const PAGE_WAIT: Duration = Duration::from_secs(15);
/// A viewer is gone when it says nothing for this long. It pings every
/// second.
const SILENCE: Duration = Duration::from_millis(CLIENT_SILENCE_MS as u64);
/// Longest time for getting one message out to a viewer. The page gives up
/// after the same time without one.
const STALLED: Duration = Duration::from_secs(5);
/// Longest wait for a client to close after the last byte.
const LINGER: Duration = Duration::from_secs(2);
/// Longest wait for a reset to leave the board.
const RESET_WAIT: Duration = Duration::from_millis(200);
const STATUS_INTERVAL: Duration = Duration::from_millis(STATUS_INTERVAL_MS as u64);

/// At most one line about a gap in this time, for each viewer.
const GAP_LOG_INTERVAL: Duration = Duration::from_secs(2);

const BUSY: &str =
    "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";

static SENT: AtomicU32 = AtomicU32::new(0);
static SKIPPED: AtomicU32 = AtomicU32::new(0);
static VIEWER_SEATS: AtomicU32 = AtomicU32::new(0);
static STALLED_VIEWERS: AtomicU32 = AtomicU32::new(0);
static LONGEST_GAP_MS: AtomicU32 = AtomicU32::new(0);

const ACK_STALL_MS: u64 = AdaptiveQuality::DRAIN_BACKOFF_MS as u64 + 1;

fn set_viewer_stalled(index: usize, stalled: bool) {
    let bit = 1_u32 << index;
    if stalled {
        STALLED_VIEWERS.fetch_or(bit, Ordering::Relaxed);
    } else {
        STALLED_VIEWERS.fetch_and(!bit, Ordering::Relaxed);
    }
}

fn any_viewer_stalled() -> bool {
    STALLED_VIEWERS.load(Ordering::Relaxed) != 0
}

/// Frames since boot, all viewers together.
#[derive(Copy, Clone)]
pub struct Counters {
    pub sent: u32,
    /// Captured while a viewer watched, but not sent to it.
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

/// Videos open now.
pub fn viewers() -> u32 {
    VIEWER_SEATS.load(Ordering::Relaxed).count_ones()
}

/// The longest time a viewer went without a new picture since the last call.
/// A gap counts when it ends.
pub fn take_longest_gap_ms() -> u32 {
    LONGEST_GAP_MS.swap(0, Ordering::Relaxed)
}

/// Why a connection ended before its time.
#[derive(Debug, thiserror::Error)]
enum Lost {
    #[error("connection reset")]
    Reset,
    #[error("no progress while sending")]
    Stalled,
    #[error("silent for {} s", SILENCE.as_secs())]
    Silent,
    #[error("protocol error: {0:?}")]
    Protocol(ws::Error),
}

impl From<embassy_net::tcp::Error> for Lost {
    fn from(_: embassy_net::tcp::Error) -> Self {
        Self::Reset
    }
}

impl From<TimeoutError> for Lost {
    fn from(_: TimeoutError) -> Self {
        Self::Stalled
    }
}

fn socket_buffers(index: usize) -> (&'static mut [u8], &'static mut [u8], &'static mut [u8]) {
    if index == 0 {
        let rx = alloc::vec![0u8; RX_BYTES].leak();
        let tx = PRIMARY_0_TX.take();
        (rx, tx, psram_buffer(http::MAX_HEAD))
    } else if index < PRIMARY_WORKERS {
        let internal = alloc::vec![0u8; RX_BYTES + PRIMARY_TX_BYTES].leak();
        let (rx, tx) = internal.split_at_mut(RX_BYTES);
        (rx, tx, psram_buffer(http::MAX_HEAD))
    } else {
        let (rx, rest) =
            psram_buffer(RX_BYTES + OVERFLOW_TX_BYTES + http::MAX_HEAD).split_at_mut(RX_BYTES);
        let (tx, request) = rest.split_at_mut(OVERFLOW_TX_BYTES);
        (rx, tx, request)
    }
}

/// Starts the workers.
pub fn start(
    spawner: Spawner,
    stack: Stack<'static>,
    camera: &'static Camera,
) -> Result<(), StartError> {
    // With a raw TCP socket, here without buffers and kept for good, smoltcp
    // drops a SYN that no worker takes instead of refusing it, and the client
    // tries again after a second.
    core::mem::forget(RawSocket::new(
        stack,
        Some(IpVersion::Ipv4),
        Some(IpProtocol::Tcp),
        &mut [],
        &mut [],
        &mut [],
        &mut [],
    ));
    // Sockets are created here, in the order of their index: see `listen`.
    for index in 0..WORKERS {
        let (rx, tx, request) = socket_buffers(index);
        let mut socket = TcpSocket::new(stack, rx, tx);
        socket.set_nagle_enabled(false);
        let connection = Connection {
            socket,
            index,
            camera,
        };
        spawner.spawn(worker(connection, request).map_err(|_| StartError::Task("http"))?);
    }
    Ok(())
}

#[embassy_executor::task(pool_size = WORKERS)]
async fn worker(mut connection: Connection, request: &'static mut [u8]) {
    loop {
        crate::listen::accept(&mut connection.socket, connection.index, PORT).await;
        if connection.serve(request).await.is_ok() {
            connection.finish().await;
        }
        connection.reset().await;
    }
}

struct Connection {
    socket: TcpSocket<'static>,
    index: usize,
    camera: &'static Camera,
}

/// Follows one viewer, for the log.
struct Watch {
    index: usize,
    gaps: GapWatch,
    heard: Instant,
    /// Since when the viewer has every frame sent to it, some of them not
    /// acknowledged.
    unacknowledged: Option<Instant>,
    /// Nothing got out for a while, and the viewer was not heard since.
    cut: bool,
    /// When the window was last opened without an acknowledgement.
    released: Instant,
    logged: Option<Instant>,
    heap_at: Instant,
    heap_free: usize,
}

impl Watch {
    fn new(index: usize, camera: &Camera) -> Self {
        let now = Instant::now();
        Self {
            index,
            gaps: GapWatch::new(now.as_millis(), camera.finished()),
            heard: now,
            unacknowledged: None,
            cut: false,
            released: now,
            logged: None,
            heap_at: now,
            heap_free: crate::heap::free_internal(),
        }
    }

    fn sampled_heap_free(&mut self, now: Instant) -> usize {
        if now >= self.heap_at + HEAP_SAMPLE_INTERVAL {
            self.heap_at = now;
            self.heap_free = crate::heap::free_internal();
        }
        self.heap_free
    }

    /// The viewer sent new bytes.
    fn heard_now(&mut self, now: Instant) {
        self.heard = now;
        self.cut = false;
    }

    /// The viewer has a new picture.
    fn shown(&mut self, camera: &Camera) {
        self.unacknowledged = None;
        set_viewer_stalled(self.index, false);
        let now = Instant::now();
        let gap = self.gaps.shown(now.as_millis(), camera.finished());
        let length = u32::try_from(gap.length_ms).unwrap_or(u32::MAX);
        LONGEST_GAP_MS.fetch_max(length, Ordering::Relaxed);
        if gap.is_long() && self.logged.is_none_or(|at| now >= at + GAP_LOG_INTERVAL) {
            self.logged = Some(now);
            log::warn!("viewer {}: {gap}", self.index);
        }
    }
}

/// Outbound progress and video gap tracking for one connection.
struct Track {
    recovery: Recovery,
    watch: Option<Watch>,
    camera: Option<&'static Camera>,
    peak_stuck_ms: u32,
}

impl Track {
    fn new(watch: Option<Watch>, camera: Option<&'static Camera>) -> Self {
        Self {
            recovery: Recovery::default(),
            watch,
            camera,
            peak_stuck_ms: 0,
        }
    }

    fn take_peak_stuck_ms(&mut self) -> u32 {
        core::mem::take(&mut self.peak_stuck_ms)
    }

    fn observe(&mut self, now: Instant, queued: usize) -> bool {
        let now_ms = now.as_millis();
        let progress = self.recovery.observe(now_ms, queued);
        let stuck_ms = self.recovery.stuck_ms(now_ms);
        let stuck_u32 = u32::try_from(stuck_ms).unwrap_or(u32::MAX);
        self.peak_stuck_ms = self.peak_stuck_ms.max(stuck_u32);
        if let Some(watch) = &mut self.watch {
            watch.cut |= stuck_ms >= Recovery::WAIT_MS;
            let heap_free = watch.sampled_heap_free(now);
            let unread_ms = watch
                .unacknowledged
                .map_or(0, |since| now.saturating_duration_since(since).as_millis());
            if unread_ms >= ACK_STALL_MS {
                set_viewer_stalled(watch.index, true);
            }
            let silent_ms = now.saturating_duration_since(watch.heard).as_millis();
            watch.gaps.observe(&Moment {
                queued,
                stuck_ms,
                unread_ms,
                silent_ms,
                heap_free,
            });
            if stuck_u32 >= AdaptiveQuality::STUCK_BACKOFF_MS
                && let Some(camera) = self.camera
            {
                camera.observe_delivery(0, 0, stuck_u32, true, any_viewer_stalled());
            }
        }
        progress
    }

    fn record_moment(&mut self, now: Instant) {
        let stuck_ms = self.recovery.stuck_ms(now.as_millis());
        if let Some(watch) = &mut self.watch {
            let heap_free = watch.sampled_heap_free(now);
            let unread_ms = watch
                .unacknowledged
                .map_or(0, |since| now.saturating_duration_since(since).as_millis());
            if unread_ms >= ACK_STALL_MS {
                set_viewer_stalled(watch.index, true);
            }
            let silent_ms = now.saturating_duration_since(watch.heard).as_millis();
            watch.gaps.observe(&Moment {
                queued: 0,
                stuck_ms,
                unread_ms,
                silent_ms,
                heap_free,
            });
        }
    }
}

enum OutboundFrame {
    Completed(Frame<'static>),
    Stream(StreamFrame<'static>),
}

/// Shared state between `rx_loop` and `tx_loop` within one WebSocket worker task.
struct VideoControl {
    window: SendWindow<WINDOW>,
    pongs: Deque<(u32, u64), 4>,
    ws_reply: Option<ws::Packet>,
    closing: Option<ws::Packet>,
    status_at: Instant,
}

impl Connection {
    /// Answers one request. `Ok` means the connection can be closed in order.
    async fn serve(&mut self, buffer: &mut [u8]) -> Result<(), Lost> {
        let Some(request) = self.request(buffer).await? else {
            return Ok(());
        };
        let end = Instant::now() + PAGE_WAIT;
        match request {
            Request::Page { gzip } => {
                let page = PageHead { gzip };
                let mut head = heapless::String::<224>::new();
                let _ = write!(head, "{page}");
                let sending = Sending::new(self.index);
                let track = RefCell::new(Track::new(None, None));
                {
                    let (_, mut tx) = self.socket.split();
                    send(&mut tx, &track, &sending, head.as_bytes(), end).await?;
                    send(&mut tx, &track, &sending, page.body(), end).await?;
                }
                // Queue FIN before draining so smoltcp piggybacks it on the last segment.
                self.socket.close();
                let (_, mut tx) = self.socket.split();
                drain(&mut tx, &track, &sending, 0, end).await
            }
            Request::Refuse(response) => {
                {
                    let track = RefCell::new(Track::new(None, None));
                    let (_, mut tx) = self.socket.split();
                    reply(&mut tx, &track, response.as_bytes(), end).await?;
                }
                self.socket.close();
                Ok(())
            }
            Request::Upgrade(response) => {
                let Some(seat) = Seat::take(self.camera, self.index) else {
                    log::info!("viewer refused, {VIEWERS} are watching");
                    {
                        let track = RefCell::new(Track::new(None, None));
                        let (_, mut tx) = self.socket.split();
                        reply(&mut tx, &track, BUSY.as_bytes(), end).await?;
                    }
                    self.socket.close();
                    return Ok(());
                };
                {
                    let track = RefCell::new(Track::new(None, None));
                    let (_, mut tx) = self.socket.split();
                    reply(&mut tx, &track, response.as_bytes(), end).await?;
                }
                log::info!("viewer {} joined", self.index);
                let track = RefCell::new(Track::new(
                    Some(Watch::new(self.index, self.camera)),
                    Some(self.camera),
                ));
                let result = self.video(&track, seat.reader).await;
                crate::drive::release(self.index);
                if let Some(watch) = track.into_inner().watch {
                    let now = Instant::now().as_millis();
                    let gap = watch.gaps.so_far(now, self.camera.finished());
                    if gap.is_long() {
                        log::warn!("viewer {}: at the end {gap}", self.index);
                    }
                }
                match &result {
                    Ok(()) => log::info!("viewer {} left", self.index),
                    Err(lost) => log::info!("viewer {} lost: {lost}", self.index),
                }
                result
            }
        }
    }

    /// Reads a request; `None` when the client closes or stays silent, or
    /// the request does not fit.
    async fn request(&mut self, buffer: &mut [u8]) -> Result<Option<Request>, Lost> {
        let end = Instant::now() + REQUEST_WAIT;
        let mut len = 0;
        while len < buffer.len() {
            let Ok(read) = with_deadline(end, self.socket.read(&mut buffer[len..])).await else {
                return Ok(None);
            };
            match read? {
                0 => return Ok(None),
                count => len += count,
            }
            if let Some(request) = http::parse(&buffer[..len]) {
                return Ok(Some(request));
            }
        }
        Ok(None)
    }

    /// Runs a WebSocket with concurrent RX and TX loops until the viewer closes
    /// it or the link fails.
    async fn video(&mut self, track: &RefCell<Track>, reader: usize) -> Result<(), Lost> {
        let camera = self.camera;
        let index = self.index;
        let (mut rx, mut tx) = self.socket.split();
        let control = RefCell::new(VideoControl {
            window: SendWindow::<WINDOW>::new(),
            pongs: Deque::new(),
            ws_reply: None,
            closing: None,
            status_at: Instant::now(),
        });
        let wake_tx: Signal<NoopRawMutex, ()> = Signal::new();

        let rx_loop = async {
            let mut receiver = ws::Receiver::new();
            loop {
                let read = with_timeout(SILENCE, rx.read(receiver.space()))
                    .await
                    .map_err(|_| Lost::Silent)?;
                let count = read?;
                if count == 0 {
                    return Ok(());
                }
                let now = Instant::now();
                {
                    let mut t = track.borrow_mut();
                    t.record_moment(now);
                    if let Some(watch) = &mut t.watch {
                        watch.heard_now(now);
                    }
                }
                receiver.advance(count);
                let mut notify_tx = false;
                while let Some(event) = receiver.next().map_err(Lost::Protocol)? {
                    match event {
                        Event::Message(ClientMessage::Ping { token }) => {
                            let arrived_us = Instant::now().as_micros();
                            let mut c = control.borrow_mut();
                            if c.pongs.is_full() {
                                let _ = c.pongs.pop_front();
                            }
                            let _ = c.pongs.push_back((token, arrived_us));
                            c.window.open();
                            notify_tx = true;
                        }
                        Event::Message(ClientMessage::Ack { seq }) => {
                            let acknowledged = {
                                let mut c = control.borrow_mut();
                                let before = c.window.in_flight();
                                c.window.ack(seq);
                                c.window.in_flight() < before
                            };
                            if acknowledged {
                                let now = Instant::now();
                                let mut t = track.borrow_mut();
                                t.record_moment(now);
                                if let Some(watch) = &mut t.watch {
                                    watch.shown(camera);
                                }
                                notify_tx = true;
                            }
                        }
                        Event::Message(ClientMessage::Set(setting)) => {
                            log::info!("viewer {index}: {setting:?}");
                            camera.set(setting);
                            control.borrow_mut().status_at = Instant::now();
                            notify_tx = true;
                        }
                        Event::Message(ClientMessage::Drive { throttle, turn }) => {
                            crate::drive::set(index, throttle, turn);
                        }
                        Event::Reply(packet) => {
                            control.borrow_mut().ws_reply = Some(packet);
                            notify_tx = true;
                        }
                        Event::Close(packet) => {
                            crate::drive::release(index);
                            control.borrow_mut().closing = Some(packet);
                            wake_tx.signal(());
                            return pending().await;
                        }
                    }
                }
                if notify_tx {
                    wake_tx.signal(());
                }
            }
        };

        let tx_loop = async {
            let mut last_seen: Option<u32> = None;
            let mut last_delivered: Option<u32> = None;
            let mut ready: Option<Instant> = None;
            let mut congested = false;
            let mut consecutive_aborts: u32 = 0;
            loop {
                wake_tx.reset();

                // Control frames go out first, always between complete messages.
                loop {
                    let close = control.borrow_mut().closing.take();
                    if let Some(packet) = close {
                        return reply(&mut tx, track, &packet, Instant::now() + STALLED).await;
                    }
                    let ws_reply = control.borrow_mut().ws_reply.take();
                    if let Some(packet) = ws_reply {
                        reply(&mut tx, track, &packet, Instant::now() + STALLED).await?;
                        continue;
                    }
                    let pong = control.borrow_mut().pongs.pop_front();
                    if let Some((token, device_us)) = pong {
                        let packet = ws::pong(token, device_us);
                        reply(&mut tx, track, &packet, Instant::now() + STALLED).await?;
                        continue;
                    }
                    break;
                }

                let now = Instant::now();
                let status_due = now >= control.borrow().status_at;
                if status_due {
                    control.borrow_mut().status_at = now + STATUS_INTERVAL;
                    let status = ws::status(Status {
                        capture_fps_x10: camera.fps_x10(),
                        rssi: crate::network::signal(),
                        settings: camera.settings(),
                    });
                    reply(&mut tx, track, &status, now + STALLED).await?;
                }

                observe(&mut tx, track);
                probe(&mut tx, track).await?;

                let now = Instant::now();
                let queued = tx.send_queue();
                let mut wake = control.borrow().status_at;
                if queued > 0 {
                    if let Some(ms) = track.borrow().recovery.next_probe_ms() {
                        wake = wake.min(Instant::from_millis(ms));
                    }
                } else if control.borrow().window.in_flight() > 0 {
                    let release_now = {
                        let mut t = track.borrow_mut();
                        if let Some(watch) = &mut t.watch {
                            let since = *watch.unacknowledged.get_or_insert(now);
                            let stall_at = since + Duration::from_millis(ACK_STALL_MS);
                            if now >= stall_at {
                                set_viewer_stalled(index, true);
                            } else {
                                wake = wake.min(stall_at);
                            }
                            if watch.cut {
                                let release_at = since.max(watch.released) + ACK_WAIT;
                                if now >= release_at {
                                    watch.released = now;
                                    true
                                } else {
                                    wake = wake.min(release_at);
                                    false
                                }
                            } else {
                                false
                            }
                        } else {
                            false
                        }
                    };
                    if release_now {
                        control.borrow_mut().window.release();
                    }
                }

                let next_seq = last_seen.map_or(0, |seq| seq.wrapping_add(1));
                let may_send = control.borrow().window.can_send(next_seq);
                let since = *ready.get_or_insert(now);
                if !may_send {
                    ready = None;
                }

                let use_cut_through = viewers() == 1
                    && !any_viewer_stalled()
                    && !congested
                    && queued <= PIPELINE_BYTES
                    && {
                        let t = track.borrow();
                        t.recovery.stuck_ms(now.as_millis()) == 0
                            && t.watch.as_ref().is_none_or(|w| !w.cut)
                    };

                let flushed = async {
                    if queued == 0 {
                        pending::<Result<(), Lost>>().await
                    } else {
                        wait_drained(&mut tx, 0).await
                    }
                };
                let frame = async {
                    if !may_send {
                        pending::<()>().await;
                    }
                    // Only then is the frame taken, so it is the newest.
                    turns::wait(index, since).await;
                    if use_cut_through {
                        OutboundFrame::Stream(camera.stream_frame(reader, last_seen).await)
                    } else {
                        OutboundFrame::Completed(camera.frame(reader, last_seen).await)
                    }
                };

                match select4(wake_tx.wait(), Timer::at(wake), flushed, frame).await {
                    Either4::First(()) | Either4::Second(()) => {}
                    Either4::Third(res) => res?,
                    Either4::Fourth(outbound) => {
                        let (seq, captured_us) = match &outbound {
                            OutboundFrame::Completed(f) => (f.sequence, f.started.as_micros()),
                            OutboundFrame::Stream(s) => (s.sequence, s.started.as_micros()),
                        };
                        if !control.borrow_mut().window.send(seq) {
                            continue;
                        }
                        let end = Instant::now() + STALLED;
                        let info = FrameInfo { seq, captured_us };
                        track.borrow_mut().take_peak_stuck_ms();
                        let sending = Sending::new(index);
                        match send_outbound(&mut tx, track, &sending, &control, outbound, info, end)
                            .await?
                        {
                            SendOutcome::Aborted {
                                io_elapsed,
                                bytes_sent,
                            } => {
                                control.borrow_mut().window.abort(seq);
                                last_seen = Some(seq);
                                ready = None;
                                consecutive_aborts = consecutive_aborts.saturating_add(1);
                                let drain_ms =
                                    u32::try_from(io_elapsed.as_millis()).unwrap_or(u32::MAX);
                                let peak_stuck_ms = track.borrow_mut().take_peak_stuck_ms();
                                let heavy_or_repeated =
                                    bytes_sent >= crate::camera::FRAME_BYTES / 2
                                        || consecutive_aborts >= 2;
                                if peak_stuck_ms >= AdaptiveQuality::STUCK_BACKOFF_MS
                                    || drain_ms > AdaptiveQuality::DRAIN_BACKOFF_MS
                                    || heavy_or_repeated
                                {
                                    congested = true;
                                    camera.observe_delivery(
                                        u32::from(heavy_or_repeated),
                                        drain_ms,
                                        peak_stuck_ms,
                                        true,
                                        any_viewer_stalled(),
                                    );
                                }
                                continue;
                            }
                            SendOutcome::Delivered(mut io_elapsed) => {
                                consecutive_aborts = 0;
                                let io_at = Instant::now();
                                drain(&mut tx, track, &sending, PIPELINE_BYTES, end).await?;
                                io_elapsed += Instant::now().saturating_duration_since(io_at);

                                let drain_ms =
                                    u32::try_from(io_elapsed.as_millis()).unwrap_or(u32::MAX);
                                let peak_stuck_ms = track.borrow_mut().take_peak_stuck_ms();
                                congested = drain_ms > AdaptiveQuality::DRAIN_BACKOFF_MS
                                    || peak_stuck_ms >= AdaptiveQuality::STUCK_BACKOFF_MS;
                                SENT.fetch_add(1, Ordering::Relaxed);
                                let skipped = last_delivered
                                    .map_or(0, |last| seq.wrapping_sub(last).saturating_sub(1));
                                SKIPPED.fetch_add(skipped, Ordering::Relaxed);
                                camera.observe_delivery(
                                    skipped,
                                    drain_ms,
                                    peak_stuck_ms,
                                    true,
                                    any_viewer_stalled(),
                                );
                                last_seen = Some(seq);
                                last_delivered = Some(seq);
                                ready = None;
                            }
                        }
                    }
                }
            }
        };

        match select(rx_loop, tx_loop).await {
            Either::First(result) | Either::Second(result) => result,
        }
    }

    /// Closes after everything was delivered, then waits for the client to
    /// close too: a reset that overtakes the answer makes it drop the answer.
    async fn finish(&mut self) {
        self.socket.close();
        let _ = with_timeout(LINGER, self.socket.flush()).await;
        let _ = with_timeout(LINGER, async {
            let mut sink = [0; 64];
            while let Ok(1..) = self.socket.read(&mut sink).await {}
        })
        .await;
    }

    /// Ends what is left of the connection, so the socket can listen again.
    async fn reset(&mut self) {
        // After an orderly close a reset would be noise.
        if !matches!(self.socket.state(), State::Closed | State::TimeWait) {
            self.socket.abort();
            let _ = with_timeout(RESET_WAIT, self.socket.flush()).await;
        }
    }
}

fn observe(tx: &mut TcpWriter<'_>, track: &RefCell<Track>) -> bool {
    track.borrow_mut().observe(Instant::now(), tx.send_queue())
}

async fn send_whole_jpeg(
    tx: &mut TcpWriter<'_>,
    track: &RefCell<Track>,
    sending: &Sending,
    info: FrameInfo,
    jpeg: &[u8],
    end: Instant,
) -> Result<Duration, Lost> {
    let head = ws::frame_head(info, jpeg.len());
    let io_at = Instant::now();
    send(tx, track, sending, &head, end).await?;
    send(tx, track, sending, jpeg, end).await?;
    Ok(Instant::now().saturating_duration_since(io_at))
}

enum SendOutcome {
    Delivered(Duration),
    Aborted {
        io_elapsed: Duration,
        bytes_sent: usize,
    },
}

/// Sends either a completed `0x01` frame or a cut-through `0x04` fragmented
/// stream frame.
async fn send_outbound(
    tx: &mut TcpWriter<'_>,
    track: &RefCell<Track>,
    sending: &Sending,
    control: &RefCell<VideoControl>,
    outbound: OutboundFrame,
    info: FrameInfo,
    end: Instant,
) -> Result<SendOutcome, Lost> {
    match outbound {
        OutboundFrame::Completed(frame) => {
            let elapsed = send_whole_jpeg(tx, track, sending, info, &frame, end).await?;
            drop(frame);
            Ok(SendOutcome::Delivered(elapsed))
        }
        OutboundFrame::Stream(mut stream) => {
            if let Some(jpeg) = stream.complete_bytes() {
                let elapsed = send_whole_jpeg(tx, track, sending, info, jpeg, end).await?;
                drop(stream);
                return Ok(SendOutcome::Delivered(elapsed));
            }
            let first =
                with_timeout(STREAM_CAPTURE_WAIT, stream.next_chunk(STREAM_FRAGMENT_MAX)).await;
            let first_chunk = match first {
                Ok(StreamData::Complete(jpeg)) => {
                    let elapsed = send_whole_jpeg(tx, track, sending, info, jpeg, end).await?;
                    drop(stream);
                    return Ok(SendOutcome::Delivered(elapsed));
                }
                Ok(StreamData::Aborted) | Err(TimeoutError) => {
                    return Ok(SendOutcome::Aborted {
                        io_elapsed: Duration::from_ticks(0),
                        bytes_sent: 0,
                    });
                }
                Ok(StreamData::Part(chunk)) => chunk,
            };

            // Strict RFC 6455 non-interleaving zone: once `FIN=0, opcode=Binary`
            // is written, no other binary data frame may go out until `FIN=1`.
            let mut bytes_sent = first_chunk.len();
            let head = ws::stream_start_head(info, first_chunk.len());
            let io_at = Instant::now();
            send(tx, track, sending, &head, end).await?;
            send(tx, track, sending, first_chunk, end).await?;
            let mut io_elapsed = Instant::now().saturating_duration_since(io_at);

            let completed = loop {
                if control.borrow().closing.is_some() {
                    break false;
                }
                let next =
                    with_timeout(STREAM_CAPTURE_WAIT, stream.next_chunk(STREAM_FRAGMENT_MAX)).await;
                match next {
                    Ok(StreamData::Part(chunk)) => {
                        bytes_sent = bytes_sent.saturating_add(chunk.len());
                        let head = ws::stream_chunk_head(chunk.len());
                        let io_at = Instant::now();
                        send(tx, track, sending, &head, end).await?;
                        send(tx, track, sending, chunk, end).await?;
                        io_elapsed += Instant::now().saturating_duration_since(io_at);
                    }
                    Ok(StreamData::Complete(tail)) => {
                        let head = ws::stream_end_head(tail.len());
                        let io_at = Instant::now();
                        send(tx, track, sending, &head, end).await?;
                        if !tail.is_empty() {
                            send(tx, track, sending, tail, end).await?;
                        }
                        send(tx, track, sending, &ws::STREAM_VALID_TRAILER, end).await?;
                        io_elapsed += Instant::now().saturating_duration_since(io_at);
                        break true;
                    }
                    Ok(StreamData::Aborted) | Err(TimeoutError) => break false,
                }
            };
            drop(stream);
            if completed {
                Ok(SendOutcome::Delivered(io_elapsed))
            } else {
                let io_at = Instant::now();
                send(tx, track, sending, &ws::STREAM_ABORT_FINAL, end).await?;
                io_elapsed += Instant::now().saturating_duration_since(io_at);
                Ok(SendOutcome::Aborted {
                    io_elapsed,
                    bytes_sent,
                })
            }
        }
    }
}

/// Writes what fits, at least a byte.
async fn write(
    tx: &mut TcpWriter<'_>,
    track: &RefCell<Track>,
    bytes: &[u8],
) -> Result<usize, Lost> {
    let count = tx.write(bytes).await?;
    track
        .borrow_mut()
        .recovery
        .wrote(Instant::now().as_millis(), count);
    Ok(count)
}

/// Writes something short, for which no video needs to wait.
async fn reply(
    tx: &mut TcpWriter<'_>,
    track: &RefCell<Track>,
    bytes: &[u8],
    end: Instant,
) -> Result<(), Lost> {
    with_deadline(end, async {
        let mut rest = bytes;
        while !rest.is_empty() {
            let count = write(tx, track, rest).await?;
            rest = &rest[count..];
        }
        Ok(())
    })
    .await?
}

/// Waits on `smoltcp`'s `tx_waker` until at most `left` bytes remain in `tx`.
async fn wait_drained(tx: &mut TcpWriter<'_>, left: usize) -> Result<(), Lost> {
    poll_fn(|cx| {
        if tx.send_queue() <= left {
            return Poll::Ready(Ok(()));
        }
        let outcome = {
            let mut flush = pin!(tx.flush());
            flush.as_mut().poll(cx)
        };
        match outcome {
            Poll::Pending => Poll::Pending,
            Poll::Ready(Ok(())) => {
                if tx.send_queue() > left {
                    Poll::Ready(Err(Lost::Reset))
                } else {
                    Poll::Ready(Ok(()))
                }
            }
            Poll::Ready(Err(err)) => Poll::Ready(Err(Lost::from(err))),
        }
    })
    .await
}

/// Waits until `tx.send_queue() <= left`, the next 100 ms recovery probe is
/// due, or `end` expires.
async fn wait_until_drained_or_due(
    tx: &mut TcpWriter<'_>,
    track: &RefCell<Track>,
    left: usize,
    end: Instant,
) -> Result<(), Lost> {
    let now = Instant::now();
    if now >= end {
        return Err(Lost::Stalled);
    }
    let wake = match track.borrow().recovery.next_probe_ms() {
        Some(ms) => end.min(Instant::from_millis(ms)),
        None => end,
    };
    match select(wait_drained(tx, left), Timer::at(wake)).await {
        Either::First(res) => res,
        Either::Second(()) => {
            if Instant::now() >= end {
                Err(Lost::Stalled)
            } else {
                Ok(())
            }
        }
    }
}

/// Writes `bytes` to the send buffer, leaving [`PROBE_BYTES`] free for probes.
async fn send(
    tx: &mut TcpWriter<'_>,
    track: &RefCell<Track>,
    sending: &Sending,
    bytes: &[u8],
    end: Instant,
) -> Result<(), Lost> {
    let limit = tx.send_capacity().saturating_sub(PROBE_BYTES);
    let mut rest = bytes;
    while !rest.is_empty() {
        if observe(tx, track) {
            sending.progress();
        }
        let room = limit.saturating_sub(tx.send_queue());
        if room > 0 {
            let count = write(tx, track, &rest[..room.min(rest.len())]).await?;
            sending.progress();
            rest = &rest[count..];
            continue;
        }
        let probe_due = track.borrow_mut().recovery.probe(Instant::now().as_millis());
        if probe_due {
            for _ in 0..Recovery::PROBES.min(rest.len()) {
                if tx.send_queue() < tx.send_capacity() {
                    let count = write(tx, track, &rest[..1]).await?;
                    rest = &rest[count..];
                    if rest.is_empty() {
                        return Ok(());
                    }
                    Timer::after(PROBE_PAUSE).await;
                }
            }
        }
        wait_until_drained_or_due(tx, track, limit.saturating_sub(1), end).await?;
    }
    Ok(())
}

/// Waits until at most `left` bytes are in the send buffer.
async fn drain(
    tx: &mut TcpWriter<'_>,
    track: &RefCell<Track>,
    sending: &Sending,
    left: usize,
    end: Instant,
) -> Result<(), Lost> {
    while tx.send_queue() > left {
        if observe(tx, track) {
            sending.progress();
        }
        probe(tx, track).await?;
        if tx.send_queue() <= left {
            break;
        }
        wait_until_drained_or_due(tx, track, left, end).await?;
    }
    if observe(tx, track) {
        sending.progress();
    }
    Ok(())
}

/// Between two messages of a video: sends a few bytes that mean nothing when
/// the ones before do not arrive.
async fn probe(tx: &mut TcpWriter<'_>, track: &RefCell<Track>) -> Result<(), Lost> {
    let should_probe = {
        let mut t = track.borrow_mut();
        t.watch.is_some() && t.recovery.probe(Instant::now().as_millis())
    };
    if should_probe {
        for _ in 0..Recovery::PROBES {
            if tx.send_capacity().saturating_sub(tx.send_queue()) >= ws::FILLER.len() {
                write(tx, track, &ws::FILLER).await?;
                Timer::after(PROBE_PAUSE).await;
            }
        }
    }
    Ok(())
}

/// One of the [`VIEWERS`] places, given back when dropped.
struct Seat {
    camera: &'static Camera,
    worker: usize,
    reader: usize,
}

impl Seat {
    fn take(camera: &'static Camera, worker: usize) -> Option<Self> {
        let mut reader = 0;
        VIEWER_SEATS
            .try_update(Ordering::AcqRel, Ordering::Relaxed, |mask| {
                let free = (!mask).trailing_zeros();
                if free < VIEWERS {
                    reader = free as usize;
                    Some(mask | (1 << free))
                } else {
                    None
                }
            })
            .ok()
            .map(|_| Self {
                camera,
                worker,
                reader,
            })
    }
}

impl Drop for Seat {
    fn drop(&mut self) {
        set_viewer_stalled(self.worker, false);
        let bit = 1_u32 << self.reader;
        if VIEWER_SEATS.fetch_and(!bit, Ordering::AcqRel) == bit {
            self.camera.observe_delivery(0, 0, 0, false, false);
        }
    }
}
