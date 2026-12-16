//! The web server: the page, and a WebSocket with the video. What is said on
//! them is `rover-link`'s; here are the sockets, the limits and the waits.
//!
//! Every connection has its own task and socket. A task never holds a lock
//! while it waits for its client, and every such wait has a limit. A video
//! task holds one frame buffer while it copies the frame into its socket, for
//! [`STALLED`] at most; with [`VIEWERS`] of them the capture still has a
//! buffer to fill.

use core::fmt::Write as _;
use core::future::pending;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::Spawner;
use embassy_futures::select::{Either3, select3};
use embassy_net::Stack;
use embassy_net::raw::{IpProtocol, IpVersion, RawSocket};
use embassy_net::tcp::{State, TcpSocket};
use embassy_time::{Duration, Instant, TimeoutError, Timer, with_deadline, with_timeout};
use rover_link::http::{self, PageHead, Request};
use rover_link::ws::{self, Event};
use rover_link::{
    CLIENT_SILENCE_MS, ClientMessage, FrameInfo, GapWatch, Moment, PAGE, Recovery,
    STATUS_INTERVAL_MS, SendWindow, Status, WINDOW,
};
use ull_esp_board_esp32_cam::psram_buffer;
use ull_esp_platform::camera::FRAMES;

use crate::StartError;
use crate::camera::Camera;
use crate::turns::{self, Sending};

const PORT: u16 = 80;
/// Videos at once. Each holds a frame buffer while it sends, and the capture
/// needs one of the [`FRAMES`] for itself. A further viewer is answered 503;
/// its page keeps trying.
const VIEWERS: u32 = 2;
const _: () = assert!((VIEWERS as usize) < FRAMES);
/// Connections at once: the videos, and room for pages to load and for the
/// spare connections browsers open.
pub const WORKERS: usize = 6;
/// The workers' sockets and the raw one.
pub const SOCKETS: usize = WORKERS + 1;

/// Socket buffers are in PSRAM: the CPU copies through them, so they need not
/// be reachable by DMA, and internal RAM is short.
const RX_BYTES: usize = 1024;
const TX_BYTES: usize = 32 * 1024;
/// Room that frames and the page leave in the send buffer, so a probe still
/// fits when nothing gets out. See [`Recovery`].
const PROBE_BYTES: usize = 512;
/// Pause between the segments of a probe. Written at once they would go out
/// as one.
const PROBE_PAUSE: Duration = Duration::from_millis(2);
/// How often to look whether the send buffer went down.
const DRAIN_POLL: Duration = Duration::from_millis(5);
/// The same while waiting for something else at the same time.
const IDLE_POLL: Duration = Duration::from_millis(20);
/// A video takes its next frame once no more than this is left in the send
/// buffer: enough to keep the link busy, too little to go stale.
const PIPELINE_BYTES: usize = 6 * 1024;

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
static VIEWERS_NOW: AtomicU32 = AtomicU32::new(0);
static LONGEST_GAP_MS: AtomicU32 = AtomicU32::new(0);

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
    VIEWERS_NOW.load(Ordering::Relaxed)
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
        let (rx, rest) = psram_buffer(RX_BYTES + TX_BYTES + http::MAX_HEAD).split_at_mut(RX_BYTES);
        let (tx, request) = rest.split_at_mut(TX_BYTES);
        let mut socket = TcpSocket::new(stack, rx, tx);
        socket.set_nagle_enabled(false);
        let connection = Connection {
            socket,
            index,
            camera,
            recovery: Recovery::default(),
            watch: None,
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
    recovery: Recovery,
    /// While it is a video.
    watch: Option<Watch>,
}

/// Follows one viewer, for the log.
struct Watch {
    gaps: GapWatch,
    heard: Instant,
    unread: usize,
    /// Since when the viewer has every frame sent to it, some of them not
    /// acknowledged.
    unacknowledged: Option<Instant>,
    /// Nothing got out for a while, and the viewer was not heard since.
    cut: bool,
    /// When the window was last opened without an acknowledgement.
    released: Instant,
    logged: Option<Instant>,
}

impl Watch {
    fn new(camera: &Camera) -> Self {
        let now = Instant::now();
        Self {
            gaps: GapWatch::new(now.as_millis(), camera.finished()),
            heard: now,
            unread: 0,
            unacknowledged: None,
            cut: false,
            released: now,
            logged: None,
        }
    }

    /// `unread` bytes are there to read. What arrived before an outage may be
    /// read after it and is no news then.
    fn received(&mut self, now: Instant, unread: usize) {
        if unread > self.unread {
            self.heard = now;
            self.cut = false;
        }
        self.unread = unread;
    }

    /// The viewer has a new picture.
    fn shown(&mut self, index: usize, camera: &Camera) {
        self.unacknowledged = None;
        let now = Instant::now();
        let gap = self.gaps.shown(now.as_millis(), camera.finished());
        let length = u32::try_from(gap.length_ms).unwrap_or(u32::MAX);
        LONGEST_GAP_MS.fetch_max(length, Ordering::Relaxed);
        if gap.is_long() && self.logged.is_none_or(|at| now >= at + GAP_LOG_INTERVAL) {
            self.logged = Some(now);
            log::warn!("viewer {index}: {gap}");
        }
    }
}

impl Connection {
    /// Answers one request. `Ok` means the connection can be closed in order.
    async fn serve(&mut self, buffer: &mut [u8]) -> Result<(), Lost> {
        let Some(request) = self.request(buffer).await? else {
            return Ok(());
        };
        let end = Instant::now() + PAGE_WAIT;
        match request {
            Request::Page => {
                let mut head = heapless::String::<192>::new();
                let _ = write!(head, "{PageHead}");
                let sending = Sending::new(self.index);
                self.send(&sending, head.as_bytes(), end).await?;
                self.send(&sending, PAGE.as_bytes(), end).await?;
                self.drain(&sending, 0, end).await
            }
            Request::Refuse(response) => self.reply(response.as_bytes(), end).await,
            Request::Upgrade(response) => {
                let Some(_seat) = Seat::take() else {
                    log::info!("viewer refused, {VIEWERS} are watching");
                    return self.reply(BUSY.as_bytes(), end).await;
                };
                self.reply(response.as_bytes(), end).await?;
                log::info!("viewer {} joined", self.index);
                self.watch = Some(Watch::new(self.camera));
                let result = self.video().await;
                crate::drive::release(self.index);
                if let Some(watch) = self.watch.take() {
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

    /// Runs a WebSocket until the viewer closes it.
    async fn video(&mut self) -> Result<(), Lost> {
        let camera = self.camera;
        let mut receiver = ws::Receiver::new();
        let mut window = SendWindow::<WINDOW>::new();
        let mut last_sent: Option<u32> = None;
        let mut heard = Instant::now();
        let mut status_at = heard;
        // Since when the next frame could go out.
        let mut ready: Option<Instant> = None;
        loop {
            // Checked here, not left to the timer below: that one is never
            // ready at once, so on a slow link, where a newer frame always
            // is, it would never get its turn.
            let now = Instant::now();
            if now >= heard + SILENCE && !self.socket.can_recv() {
                return Err(Lost::Silent);
            }
            if now >= status_at {
                let status = ws::status(Status {
                    capture_fps_x10: camera.fps_x10(),
                    rssi: crate::network::signal(),
                    settings: camera.settings(),
                });
                self.reply(&status, now + STALLED).await?;
                status_at = now + STATUS_INTERVAL;
            }
            self.observe();
            self.probe().await?;
            if let Some(watch) = &mut self.watch
                && window.in_flight() > 0
                && self.socket.send_queue() == 0
            {
                let since = *watch.unacknowledged.get_or_insert(now);
                // Only after an outage: otherwise the page is slow or
                // suspended, and the window is there to wait for it.
                if watch.cut && now >= since.max(watch.released) + ACK_WAIT {
                    window.release();
                    watch.released = now;
                }
            }

            let may_send = window.can_send(last_sent.map_or(0, |seq| seq.wrapping_add(1)));
            let since = *ready.get_or_insert(now);
            if !may_send {
                ready = None;
            }
            let index = self.index;
            let frame = async {
                if !may_send {
                    pending::<()>().await;
                }
                // Only then is the frame taken, so it is the newest.
                turns::wait(index, since).await;
                camera.frame(last_sent).await
            };
            let mut wake = status_at.min(heard + SILENCE);
            if self.socket.send_queue() > 0 || window.in_flight() > 0 {
                wake = wake.min(Instant::now() + IDLE_POLL);
            }
            // In this order: everything the viewer said comes before the
            // next frame.
            match select3(self.socket.read(receiver.space()), Timer::at(wake), frame).await {
                Either3::First(read) => {
                    let count = read?;
                    if count == 0 {
                        return Ok(());
                    }
                    heard = Instant::now();
                    if let Some(watch) = &mut self.watch {
                        let unread = self.socket.recv_queue();
                        watch.received(heard, count + unread);
                        watch.unread = unread;
                    }
                    receiver.advance(count);
                    while let Some(event) = receiver.next().map_err(Lost::Protocol)? {
                        match event {
                            Event::Message(ClientMessage::Ping { token }) => {
                                let pong = ws::pong(token, Instant::now().as_micros());
                                self.reply(&pong, Instant::now() + STALLED).await?;
                                window.open();
                            }
                            Event::Message(ClientMessage::Ack { seq }) => {
                                let before = window.in_flight();
                                window.ack(seq);
                                if window.in_flight() < before
                                    && let Some(watch) = &mut self.watch
                                {
                                    watch.shown(self.index, camera);
                                }
                            }
                            Event::Message(ClientMessage::Set(setting)) => {
                                log::info!("viewer {}: {setting:?}", self.index);
                                camera.set(setting);
                                status_at = Instant::now();
                            }
                            Event::Message(ClientMessage::Drive { throttle, turn }) => {
                                crate::drive::set(self.index, throttle, turn);
                            }
                            Event::Reply(packet) => {
                                self.reply(&packet, Instant::now() + STALLED).await?;
                            }
                            Event::Close(packet) => {
                                return self.reply(&packet, Instant::now() + STALLED).await;
                            }
                        }
                    }
                }
                Either3::Second(()) => {}
                Either3::Third(frame) => {
                    let seq = frame.sequence;
                    if !window.send(seq) {
                        continue;
                    }
                    let end = Instant::now() + STALLED;
                    let info = FrameInfo {
                        seq,
                        captured_us: frame.started.as_micros(),
                    };
                    let sending = Sending::new(self.index);
                    let head = ws::frame_head(info, frame.len());
                    self.send(&sending, &head, end).await?;
                    // Straight from the capture's buffer into the socket's.
                    self.send(&sending, &frame, end).await?;
                    drop(frame);
                    self.drain(&sending, PIPELINE_BYTES, end).await?;

                    SENT.fetch_add(1, Ordering::Relaxed);
                    let skipped = last_sent.map_or(0, |last| seq.wrapping_sub(last) - 1);
                    SKIPPED.fetch_add(skipped, Ordering::Relaxed);
                    last_sent = Some(seq);
                    ready = None;
                }
            }
        }
    }

    /// Looks at the socket: what it got out since the last time, and for a
    /// video what tells the causes of a gap apart. Returns whether the other
    /// end confirmed data.
    fn observe(&mut self) -> bool {
        let now = Instant::now();
        let queued = self.socket.send_queue();
        let progress = self.recovery.observe(now.as_millis(), queued);
        if let Some(watch) = &mut self.watch {
            watch.received(now, self.socket.recv_queue());
            watch.cut |= self.recovery.stuck_ms(now.as_millis()) >= Recovery::WAIT_MS;
            watch.gaps.observe(&Moment {
                queued,
                stuck_ms: self.recovery.stuck_ms(now.as_millis()),
                unread_ms: watch
                    .unacknowledged
                    .map_or(0, |since| now.saturating_duration_since(since).as_millis()),
                silent_ms: now.saturating_duration_since(watch.heard).as_millis(),
                heap_free: crate::heap::free_internal(),
            });
        }
        progress
    }

    /// Writes what fits, at least a byte.
    async fn write(&mut self, bytes: &[u8]) -> Result<usize, Lost> {
        let count = self.socket.write(bytes).await?;
        self.recovery.wrote(Instant::now().as_millis(), count);
        Ok(count)
    }

    /// Writes something short, for which no video needs to wait.
    async fn reply(&mut self, bytes: &[u8], end: Instant) -> Result<(), Lost> {
        with_deadline(end, async {
            let mut rest = bytes;
            while !rest.is_empty() {
                let count = self.write(rest).await?;
                rest = &rest[count..];
            }
            Ok(())
        })
        .await?
    }

    /// Writes `bytes` to the send buffer, all but [`PROBE_BYTES`] of it.
    async fn send(&mut self, sending: &Sending, bytes: &[u8], end: Instant) -> Result<(), Lost> {
        let mut rest = bytes;
        while !rest.is_empty() {
            if self.observe() {
                sending.progress();
            }
            let room = (TX_BYTES - PROBE_BYTES).saturating_sub(self.socket.send_queue());
            if room > 0 {
                let count = self.write(&rest[..room.min(rest.len())]).await?;
                sending.progress();
                rest = &rest[count..];
                continue;
            }
            if self.recovery.probe(Instant::now().as_millis()) {
                for _ in 0..Recovery::PROBES.min(rest.len()) {
                    if self.socket.can_send() {
                        self.write(&rest[..1]).await?;
                        rest = &rest[1..];
                        Timer::after(PROBE_PAUSE).await;
                    }
                }
            }
            self.still_sending(end)?;
            Timer::after(DRAIN_POLL).await;
        }
        Ok(())
    }

    /// Waits until at most `left` bytes are in the send buffer.
    async fn drain(&mut self, sending: &Sending, left: usize, end: Instant) -> Result<(), Lost> {
        while self.socket.send_queue() > left {
            self.still_sending(end)?;
            Timer::after(DRAIN_POLL).await;
            if self.observe() {
                sending.progress();
            }
            self.probe().await?;
        }
        Ok(())
    }

    fn still_sending(&self, end: Instant) -> Result<(), Lost> {
        if !self.socket.may_send() {
            return Err(Lost::Reset);
        }
        if Instant::now() >= end {
            return Err(Lost::Stalled);
        }
        Ok(())
    }

    /// Between two messages of a video: sends a few bytes that mean nothing
    /// when the ones before do not arrive.
    async fn probe(&mut self) -> Result<(), Lost> {
        if self.watch.is_some() && self.recovery.probe(Instant::now().as_millis()) {
            for _ in 0..Recovery::PROBES {
                if self.socket.send_capacity() - self.socket.send_queue() >= ws::FILLER.len() {
                    self.write(&ws::FILLER).await?;
                    Timer::after(PROBE_PAUSE).await;
                }
            }
        }
        Ok(())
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
        self.recovery = Recovery::default();
        // After an orderly close a reset would be noise.
        if !matches!(self.socket.state(), State::Closed | State::TimeWait) {
            self.socket.abort();
            let _ = with_timeout(RESET_WAIT, self.socket.flush()).await;
        }
    }
}

/// One of the [`VIEWERS`] places, given back when dropped.
struct Seat;

impl Seat {
    fn take() -> Option<Self> {
        VIEWERS_NOW
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |now| {
                (now < VIEWERS).then_some(now + 1)
            })
            .ok()
            .map(|_| Self)
    }
}

impl Drop for Seat {
    fn drop(&mut self) {
        VIEWERS_NOW.fetch_sub(1, Ordering::Relaxed);
    }
}
