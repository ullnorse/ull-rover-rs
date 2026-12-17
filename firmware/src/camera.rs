//! The camera: one task owns the sensor, applies the settings the viewers
//! ask for, measures the frame rate and restarts a sensor that went quiet.
//! Viewers only read frames and post settings, so none can hold it up.

use core::cell::Cell;
use core::sync::atomic::{AtomicU16, Ordering};

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, TimeoutError, Timer, with_timeout};
use rover_link::{AdaptiveQuality, FrameSize, Quality, Setting, Settings};
use ull_esp_board_esp32_cam::{self as board, BoardError, CameraParts, Led, Power, Sensor};
use ull_esp_platform::camera::{Camera as Capture, Frame};

/// Largest JPEG kept; a larger one is dropped. Three of these take 1.9 MB of
/// the 4 MB PSRAM. UXGA at quality 12 was about 140 KB on the board, and a
/// finer quality needs more.
const FRAME_BYTES: usize = 2048 * 1536 / 5;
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

/// What the rest of the firmware sees of the camera.
pub struct Camera {
    capture: Capture,
    control: CriticalSectionMutex<Cell<Control>>,
    changed: Signal<CriticalSectionRawMutex, ()>,
    fps_x10: AtomicU16,
}

impl Camera {
    /// The newest frame, unless it is the one numbered `seen`; then the next.
    pub async fn frame(&self, seen: Option<u32>) -> Frame<'_> {
        self.capture.frame(seen).await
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
                .observe(now_ms, skipped, drain_ms, stuck_ms, viewers_active, any_stalled)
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

    /// Frames lost in the capture since boot.
    pub fn losses(&self) -> Losses {
        let stats = self.capture.stats();
        Losses {
            too_large: stats.overflows,
            cut_off: stats.truncated,
            overruns: stats.overruns,
            no_buffer: stats.dropped,
        }
    }

    /// Frames that reached the end, whether or not a buffer was free.
    pub fn finished(&self) -> u32 {
        let stats = self.capture.stats();
        stats
            .frames
            .wrapping_add(stats.dropped)
            .wrapping_add(stats.overflows)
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

/// Finds the sensor and starts the capture.
pub async fn start(parts: CameraParts, flash: Led) -> Result<(Camera, Driver), BoardError> {
    let settings = Settings::default();
    let mut running = parts.start(&config(settings), FRAME_BYTES).await?;
    // Which sensor it is was unknown until now.
    set_flip(&mut running.sensor, settings.flip).await?;
    let (width, height) = settings.size.dimensions();
    log::info!(
        "camera: {} {width}x{height} quality {}",
        running.sensor.name(),
        settings.quality.get()
    );
    let control = Control {
        wanted: settings,
        adaptive: AdaptiveQuality::new(settings.quality),
    };
    let camera = Camera {
        capture: running.capture,
        control: CriticalSectionMutex::new(Cell::new(control)),
        changed: Signal::new(),
        fps_x10: AtomicU16::new(0),
    };
    let driver = Driver {
        sensor: running.sensor,
        power: running.power,
        flash,
        applied: settings,
        applied_target: settings.quality,
    };
    Ok((camera, driver))
}

#[embassy_executor::task]
pub async fn task(camera: &'static Camera, mut driver: Driver) {
    let mut last = (Instant::now(), camera.finished());
    let mut quiet_ticks = 0;
    loop {
        match select(camera.changed.wait(), Timer::at(last.0 + TICK)).await {
            Either::First(()) => driver.follow(camera).await,
            Either::Second(()) => {
                let (now, finished) = (Instant::now(), camera.finished());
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
                    log::warn!("camera: no frames, {:?}", camera.capture.stats());
                    driver.restart(camera).await;
                    quiet_ticks = 0;
                }
            }
        }
    }
}

impl Driver {
    /// Brings the sensor to the settings asked for and the live effective
    /// quality chosen by [`AdaptiveQuality`].
    async fn follow(&mut self, camera: &Camera) {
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
        match self.apply(&camera.capture, desired).await {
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
                self.restart(camera).await;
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
    async fn restart(&mut self, camera: &Camera) {
        camera.capture.stop();
        self.power.set(false).await;
        Timer::after(POWER_OFF).await;
        self.power.set(true).await;
        let mut config = config(self.applied);
        config.flip ^= upside_down(&self.sensor);
        let done = with_timeout(SENSOR_WAIT, self.sensor.reinit(&config)).await;
        camera.capture.start();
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
