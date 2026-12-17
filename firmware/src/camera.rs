//! The camera: one task owns the sensor, applies the settings the viewers
//! ask for, measures the frame rate and restarts a sensor that went quiet.
//! Viewers only read frames and post settings, so none can hold it up.

use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicU16, AtomicU32, Ordering};

use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, TimeoutError, Timer, with_timeout};
use esp_hal::system::Cpu;
use rover_link::{AdaptiveQuality, FrameSize, Quality, Setting, Settings};
use static_cell::StaticCell;
use ull_esp_board_esp32_cam::{self as board, BoardError, CameraParts, Led, Power, Sensor};
use ull_esp_platform::camera::{Camera as Capture, Frame, StreamFrame};

use crate::StartError;

/// Concurrent cross-core frame readers (matches `server::VIEWERS`).
pub const READERS: usize = 2;

/// Largest JPEG kept; a larger one is dropped. Three of these take 1.9 MB of
/// the 4 MB PSRAM. UXGA at quality 12 was about 140 KB on the board, and a
/// finer quality needs more.
pub(crate) const FRAME_BYTES: usize = 2048 * 1536 / 5;
/// How often the frame rate is measured.
const TICK: Duration = Duration::from_secs(1);
/// Ticks in a row without a frame before the sensor is restarted.
const STALL_TICKS: u32 = 3;
/// Power-off time of a restart.
const POWER_OFF: Duration = Duration::from_millis(50);
/// Longest wait for one change on the sensor's bus. A full set-up takes a few
/// hundred register writes at 100 kHz.
const SENSOR_WAIT: Duration = Duration::from_secs(3);

#[derive(Copy, Clone)]
struct Control {
    wanted: Settings,
    adaptive: AdaptiveQuality,
}

#[derive(Copy, Clone, Eq, PartialEq)]
enum Wanted {
    Completed(Option<u32>),
    Stream(Option<u32>),
}

enum Ready {
    Completed(Frame<'static>),
    Stream(StreamFrame<'static>),
}

struct ReaderSlot {
    wanted: Option<Wanted>,
    ready: Option<Ready>,
}

impl ReaderSlot {
    const fn new() -> Self {
        Self {
            wanted: None,
            ready: None,
        }
    }
}

/// Core-1-only handle to the `I2S0` capture statistics (`Capture` is `!Send`
/// and `!Sync` because its critical sections must mask `Interrupt::I2S0` on
/// the core that bound it).
pub struct Local {
    capture: &'static Capture,
}

impl Local {
    /// Frames lost in the capture since boot. Must run on Core 1 (`AppCpu`).
    pub fn losses(&self) -> Losses {
        let stats = self.capture.stats();
        Losses {
            too_large: stats.overflows,
            cut_off: stats.truncated,
            overruns: stats.overruns,
            no_buffer: stats.dropped,
        }
    }
}

/// Cross-core camera handle (`Send + Sync`): Core 0 viewers request zero-copy
/// PSRAM [`Frame`]s and post settings or delivery metrics; Core 1 owns the
/// `I2S0` DMA capture and SCCB sensor bus.
pub struct Camera {
    control: CriticalSectionMutex<Cell<Control>>,
    changed: Signal<CriticalSectionRawMutex, ()>,
    fps_x10: AtomicU16,
    finished: AtomicU32,
    readers: [CriticalSectionMutex<RefCell<ReaderSlot>>; READERS],
    ask: [Signal<CriticalSectionRawMutex, ()>; READERS],
    ready: [Signal<CriticalSectionRawMutex, ()>; READERS],
    cancel: [Signal<CriticalSectionRawMutex, ()>; READERS],
}

impl Camera {
    fn new(control: Control) -> Self {
        Self {
            control: CriticalSectionMutex::new(Cell::new(control)),
            changed: Signal::new(),
            fps_x10: AtomicU16::new(0),
            finished: AtomicU32::new(0),
            readers: [const { CriticalSectionMutex::new(RefCell::new(ReaderSlot::new())) };
                READERS],
            ask: [const { Signal::new() }; READERS],
            ready: [const { Signal::new() }; READERS],
            cancel: [const { Signal::new() }; READERS],
        }
    }

    /// The newest completed frame in coherent PSRAM newer than `seen`.
    /// Cancellation immediately releases any buffer Core 1 already claimed for
    /// `reader`.
    pub async fn frame(&self, reader: usize, seen: Option<u32>) -> Frame<'static> {
        match self.request(reader, Wanted::Completed(seen)).await {
            Ready::Completed(frame) => frame,
            Ready::Stream(_) => unreachable!(),
        }
    }

    /// A pinned cut-through [`StreamFrame`] newer than `seen` once at least
    /// 4 KiB of JPEG bytes have been captured (or a newer frame has already
    /// completed). Cancellation immediately releases any pinned buffer.
    pub async fn stream_frame(&self, reader: usize, seen: Option<u32>) -> StreamFrame<'static> {
        match self.request(reader, Wanted::Stream(seen)).await {
            Ready::Stream(frame) => frame,
            Ready::Completed(_) => unreachable!(),
        }
    }

    async fn request(&self, reader: usize, wanted: Wanted) -> Ready {
        struct Request<'a> {
            camera: &'a Camera,
            reader: usize,
        }

        impl Drop for Request<'_> {
            fn drop(&mut self) {
                let (stale, had_wanted) = self.camera.readers[self.reader].lock(|cell| {
                    let mut slot = cell.borrow_mut();
                    (slot.ready.take(), slot.wanted.take().is_some())
                });
                drop(stale);
                if had_wanted {
                    self.camera.cancel[self.reader].signal(());
                }
            }
        }

        self.ready[reader].reset();
        let stale = self.readers[reader].lock(|cell| {
            let mut slot = cell.borrow_mut();
            slot.wanted = Some(wanted);
            slot.ready.take()
        });
        drop(stale);
        self.ask[reader].signal(());
        let _request = Request {
            camera: self,
            reader,
        };

        loop {
            if let Some(ready) = self.readers[reader].lock(|cell| cell.borrow_mut().ready.take()) {
                return ready;
            }
            self.ready[reader].wait().await;
        }
    }

    /// Posts a change; the camera task applies it.
    pub fn set(&self, setting: Setting) {
        self.control.lock(|cell| {
            let mut control = cell.get();
            control.wanted.apply(setting);
            if let Setting::Quality(quality) = setting {
                control.adaptive.set_target(quality);
            }
            cell.set(control);
        });
        self.changed.signal(());
    }

    /// Feeds frame delivery metrics into [`AdaptiveQuality`] and wakes the
    /// camera task only when the effective sensor quality changes.
    pub fn observe_delivery(
        &self,
        skipped: u32,
        drain_ms: u32,
        stuck_ms: u32,
        viewers_active: bool,
        any_stalled: bool,
    ) {
        let now_ms = Instant::now().as_millis();
        let changed = self.control.lock(|cell| {
            let mut control = cell.get();
            let changed = control
                .adaptive
                .observe(
                    now_ms,
                    skipped,
                    drain_ms,
                    stuck_ms,
                    viewers_active,
                    any_stalled,
                )
                .is_some();
            cell.set(control);
            changed
        });
        if changed {
            self.changed.signal(());
        }
    }

    /// The settings asked for (`quality` stays the user's target so the
    /// browser's slider never jumps while adaptive quality works). One the
    /// sensor refuses is taken back.
    pub fn settings(&self) -> Settings {
        self.control.lock(|cell| cell.get().wanted)
    }

    /// Frames per second the sensor delivers, in tenths; 0 until measured.
    pub fn fps_x10(&self) -> u16 {
        self.fps_x10.load(Ordering::Relaxed)
    }

    /// Frames that reached the end, whether or not a buffer was free.
    pub fn finished(&self) -> u32 {
        self.finished.load(Ordering::Relaxed)
    }

    /// Refreshes [`Self::finished`] from Core 1's capture counters.
    fn update_finished(&self, capture: &Capture) -> u32 {
        let stats = capture.stats();
        let finished = stats
            .frames
            .wrapping_add(stats.dropped)
            .wrapping_add(stats.overflows);
        self.finished.store(finished, Ordering::Relaxed);
        finished
    }
}

/// Why frames did not reach a viewer.
#[derive(Debug, Copy, Clone, Default, Eq, PartialEq)]
pub struct Losses {
    /// Over [`FRAME_BYTES`].
    too_large: u32,
    /// No end before the next start.
    cut_off: u32,
    /// The interrupt handler was late.
    overruns: u32,
    /// Viewers held the other buffers.
    no_buffer: u32,
}

/// What only the camera task touches.
pub struct Driver {
    sensor: Sensor,
    power: Power,
    flash: Led,
    applied: Settings,
    applied_target: Quality,
}

#[derive(Debug, thiserror::Error)]
enum Fault {
    #[error("{0}")]
    Board(#[from] BoardError),
    #[error("the sensor does not answer")]
    Timeout(#[from] TimeoutError),
}

/// Finds the sensor, binds `Interrupt::I2S0` to the calling core (`AppCpu`),
/// starts capture, and spawns the camera control and frame-relay tasks on
/// `spawner`.
pub async fn start(
    spawner: Spawner,
    parts: CameraParts,
    flash: Led,
) -> Result<(&'static Camera, Local), StartError> {
    static CAMERA: StaticCell<Camera> = StaticCell::new();
    static CAPTURE: StaticCell<Capture> = StaticCell::new();

    let settings = Settings::default();
    let mut running = parts.start(&config(settings), FRAME_BYTES).await?;
    // Which sensor it is was unknown until now.
    set_flip(&mut running.sensor, settings.flip).await?;
    let (width, height) = settings.size.dimensions();
    log::info!(
        "camera: {} {width}x{height} quality {} on {:?}",
        running.sensor.name(),
        settings.quality.get(),
        Cpu::current()
    );
    let control = Control {
        wanted: settings,
        adaptive: AdaptiveQuality::new(settings.quality),
    };
    let capture = CAPTURE.init(running.capture);
    let camera = CAMERA.init(Camera::new(control));
    camera.update_finished(capture);
    let driver = Driver {
        sensor: running.sensor,
        power: running.power,
        flash,
        applied: settings,
        applied_target: settings.quality,
    };
    for reader in 0..READERS {
        spawner.spawn(
            relay(camera, capture, reader).map_err(|_| StartError::Task("camera-relay"))?,
        );
    }
    spawner.spawn(task(camera, capture, driver).map_err(|_| StartError::Task("camera"))?);
    Ok((camera, Local { capture }))
}

#[embassy_executor::task(pool_size = READERS)]
async fn relay(camera: &'static Camera, capture: &'static Capture, reader: usize) {
    loop {
        camera.cancel[reader].reset();
        let wanted = camera.readers[reader].lock(|cell| cell.borrow().wanted);
        let ready = match wanted {
            None => {
                camera.ask[reader].wait().await;
                continue;
            }
            Some(Wanted::Completed(seen)) => {
                match select(capture.frame(seen), camera.cancel[reader].wait()).await {
                    Either::First(frame) => Ready::Completed(frame),
                    Either::Second(()) => continue,
                }
            }
            Some(Wanted::Stream(seen)) => {
                match select(capture.stream_frame(seen), camera.cancel[reader].wait()).await {
                    Either::First(frame) => Ready::Stream(frame),
                    Either::Second(()) => continue,
                }
            }
        };
        camera.update_finished(capture);
        let rejected = camera.readers[reader].lock(|cell| {
            let mut slot = cell.borrow_mut();
            if slot.wanted == wanted {
                slot.wanted = None;
                slot.ready.replace(ready)
            } else {
                Some(ready)
            }
        });
        let delivered = rejected.is_none();
        drop(rejected);
        if delivered {
            camera.ready[reader].signal(());
        }
    }
}

#[embassy_executor::task]
async fn task(camera: &'static Camera, capture: &'static Capture, mut driver: Driver) {
    let mut last = (Instant::now(), camera.update_finished(capture));
    let mut quiet_ticks = 0;
    loop {
        match select(camera.changed.wait(), Timer::at(last.0 + TICK)).await {
            Either::First(()) => driver.follow(camera, capture).await,
            Either::Second(()) => {
                let (now, finished) = (Instant::now(), camera.update_finished(capture));
                let frames = finished.wrapping_sub(last.1);
                let millis = (now - last.0).as_millis().max(1);
                let fps_x10 = u64::from(frames) * 10_000 / millis;
                camera.fps_x10.store(
                    u16::try_from(fps_x10).unwrap_or(u16::MAX),
                    Ordering::Relaxed,
                );
                last = (now, finished);
                quiet_ticks = if frames == 0 { quiet_ticks + 1 } else { 0 };
                if quiet_ticks >= STALL_TICKS {
                    log::warn!("camera: no frames, {:?}", capture.stats());
                    driver.restart(capture).await;
                    quiet_ticks = 0;
                }
            }
        }
    }
}

impl Driver {
    /// Brings the sensor to the settings asked for and the live effective
    /// quality chosen by [`AdaptiveQuality`].
    async fn follow(&mut self, camera: &Camera, capture: &Capture) {
        let (wanted, effective) = camera.control.lock(|cell| {
            let control = cell.get();
            (control.wanted, control.adaptive.effective())
        });
        let desired = Settings {
            quality: effective,
            ..wanted
        };
        let user_quality_changed = wanted.quality != self.applied_target;
        let prev_quality = self.applied.quality;
        match self.apply(capture, desired).await {
            Ok(()) => {
                self.applied_target = wanted.quality;
                if !user_quality_changed && self.applied.quality != prev_quality {
                    log::info!(
                        "camera: adaptive quality {} -> {}",
                        prev_quality.get(),
                        self.applied.quality.get()
                    );
                }
            }
            Err(fault) => {
                log::warn!("camera: cannot apply {desired:?}: {fault}");
                // Unless something newer was asked for meanwhile.
                let rollback = Settings {
                    quality: self.applied_target,
                    ..self.applied
                };
                self.applied.quality = self.applied_target;
                camera.control.lock(|cell| {
                    let mut control = cell.get();
                    if control.wanted == wanted {
                        control.wanted = rollback;
                        control.adaptive.set_target(self.applied_target);
                        cell.set(control);
                    }
                });
                // Part of the change may be in the sensor.
                self.restart(capture).await;
            }
        }
    }

    async fn apply(&mut self, capture: &Capture, wanted: Settings) -> Result<(), Fault> {
        if wanted.flash != self.applied.flash {
            self.flash.set(wanted.flash);
            self.applied.flash = wanted.flash;
        }
        if wanted.size != self.applied.size {
            capture.stop();
            let size = board_size(wanted.size);
            let done = with_timeout(SENSOR_WAIT, self.sensor.set_frame_size(size)).await;
            capture.start();
            done??;
            self.applied.size = wanted.size;
        }
        if wanted.quality != self.applied.quality {
            let quality = wanted.quality.get();
            with_timeout(SENSOR_WAIT, self.sensor.set_quality(quality)).await??;
            self.applied.quality = wanted.quality;
        }
        if wanted.mirror != self.applied.mirror {
            with_timeout(SENSOR_WAIT, set_mirror(&mut self.sensor, wanted.mirror)).await??;
            self.applied.mirror = wanted.mirror;
        }
        if wanted.flip != self.applied.flip {
            with_timeout(SENSOR_WAIT, set_flip(&mut self.sensor, wanted.flip)).await??;
            self.applied.flip = wanted.flip;
        }
        Ok(())
    }

    /// Turns the sensor off and on and sets it up again. If that fails the
    /// missing frames bring the task back here.
    async fn restart(&mut self, capture: &Capture) {
        capture.stop();
        self.power.set(false).await;
        Timer::after(POWER_OFF).await;
        self.power.set(true).await;
        let mut config = config(self.applied);
        config.flip ^= upside_down(&self.sensor);
        let done = with_timeout(SENSOR_WAIT, self.sensor.reinit(&config)).await;
        capture.start();
        match done
            .map_err(Fault::from)
            .and_then(|r| r.map_err(Fault::from))
        {
            Ok(()) => log::info!("camera: sensor restarted"),
            Err(fault) => log::warn!("camera: restart failed: {fault}"),
        }
    }
}

async fn set_mirror(sensor: &mut Sensor, on: bool) -> Result<(), BoardError> {
    match sensor {
        Sensor::Ov2640(sensor) => sensor.set_mirror(on).await?,
        Sensor::Ov3660(sensor) => sensor.set_mirror(on).await?,
    }
    Ok(())
}

/// The OV3660's picture on this board is a mirror image, upside down, until
/// the sensor flips it. "Flip" on the page counts from the corrected picture.
const fn upside_down(sensor: &Sensor) -> bool {
    matches!(sensor, Sensor::Ov3660(_))
}

async fn set_flip(sensor: &mut Sensor, on: bool) -> Result<(), BoardError> {
    let on = on ^ upside_down(sensor);
    match sensor {
        Sensor::Ov2640(sensor) => sensor.set_flip(on).await?,
        Sensor::Ov3660(sensor) => sensor.set_flip(on).await?,
    }
    Ok(())
}

fn config(settings: Settings) -> board::Config {
    board::Config {
        size: board_size(settings.size),
        quality: settings.quality.get(),
        mirror: settings.mirror,
        flip: settings.flip,
    }
}

/// Both sensors have all of these.
const fn board_size(size: FrameSize) -> board::FrameSize {
    match size {
        FrameSize::Qvga => board::FrameSize::Qvga,
        FrameSize::Vga => board::FrameSize::Vga,
        FrameSize::Svga => board::FrameSize::Svga,
        FrameSize::Xga => board::FrameSize::Xga,
        FrameSize::Uxga => board::FrameSize::Uxga,
    }
}
