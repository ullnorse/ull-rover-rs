//! Captures frames like the sensor: at its own pace, keeping only the newest,
//! and tracks the simulated motor state with the firmware's deadman rule.

use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use jpeg_encoder::{ColorType, Encoder, SamplingFactor};
use rover_drive::{DEFAULT_SLEW_TICK_MS, Drive, DriveTuning, SlewLimiter};
use rover_link::{
    AdaptiveQuality, DRIVE_DEADMAN_MS, FrameInfo, FrameSize, Quality, Setting, Settings, Status,
    XboxStatus, XboxTelemetry,
};

use crate::link::sleep_until;
use crate::picture::Picture;

pub const VIEWERS: usize = 2;
const DEADMAN: Duration = Duration::from_millis(DRIVE_DEADMAN_MS as u64);
const SLEW_TICK: Duration = Duration::from_millis(DEFAULT_SLEW_TICK_MS);

pub struct Frame {
    pub info: FrameInfo,
    pub jpeg: Vec<u8>,
}

/// Motor ownership, torque floor, slew limiter, and deadman watchdog, matching
/// `firmware/src/drive.rs`.
struct DriveState {
    active: Option<(usize, Drive, Instant)>,
    tuning: DriveTuning,
    slew: SlewLimiter,
    last_step: Option<Instant>,
}

impl Default for DriveState {
    fn default() -> Self {
        let tuning = DriveTuning::DEFAULT;
        Self {
            active: None,
            tuning,
            slew: SlewLimiter::from_tuning(tuning),
            last_step: None,
        }
    }
}

impl DriveState {
    fn set(&mut self, viewer: usize, throttle: i16, turn: i16, now: Instant) {
        let drive = Drive::mix(throttle, turn);
        if drive == Drive::STOP {
            if self.active.take().is_some() {
                println!("viewer {viewer}: drive stopped");
            }
            self.slew.reset();
            self.last_step = None;
            return;
        }
        if let Some((owner, _, until)) = self.active
            && owner != viewer
            && now < until
        {
            return;
        }
        let started = self
            .active
            .is_none_or(|(owner, _, until)| now >= until || owner != viewer);
        self.active = Some((viewer, drive, now + DEADMAN));
        if started {
            let floored = self.tuning.apply_floor(drive);
            println!(
                "viewer {viewer}: drive left {}, right {}",
                floored.left(),
                floored.right()
            );
        }
    }

    fn release(&mut self, viewer: usize) {
        if let Some((owner, _, _)) = self.active
            && owner == viewer
        {
            self.active = None;
            self.slew.reset();
            self.last_step = None;
            println!("viewer {viewer}: disconnected, drive stopped");
        }
    }

    fn current(&mut self, now: Instant) -> Drive {
        if let Some((owner, _, until)) = self.active
            && now >= until
        {
            self.active = None;
            self.slew.reset();
            self.last_step = None;
            println!("viewer {owner}: drive stopped, no command for {DRIVE_DEADMAN_MS} ms");
            return Drive::STOP;
        }
        let Some((_, raw_drive, _)) = self.active else {
            self.slew.reset();
            self.last_step = None;
            return Drive::STOP;
        };
        let floored = self.tuning.apply_floor(raw_drive);
        let advance = self
            .last_step
            .is_none_or(|t| now.saturating_duration_since(t) >= SLEW_TICK);
        let prev = self.slew.current();
        let next = self.slew.step_with_tick(floored, advance);
        let reversed_to_zero = (prev.left() != 0 && next.left() == 0 && floored.left() != 0)
            || (prev.right() != 0 && next.right() == 0 && floored.right() != 0);
        if next != floored {
            if reversed_to_zero || advance || self.last_step.is_none() {
                self.last_step = Some(now);
            }
        } else {
            self.last_step = None;
        }
        next
    }
}

#[derive(Default)]
struct State {
    settings: Settings,
    adaptive: AdaptiveQuality,
    drive: DriveState,
    newest: Option<Arc<Frame>>,
    fps_x10: u16,
    viewers: usize,
    next_viewer: usize,
}

struct Shared {
    boot: Instant,
    /// The middle of the reported signal in dBm, if one is reported.
    signal: Option<i8>,
    state: Mutex<State>,
    /// A frame was captured or a viewer came.
    changed: Condvar,
}

pub struct Camera(Arc<Shared>);

impl Camera {
    pub fn start(fps: u16, signal: Option<i8>) -> Self {
        let shared = Arc::new(Shared {
            boot: Instant::now(),
            signal,
            state: Mutex::default(),
            changed: Condvar::new(),
        });
        let capture = Arc::clone(&shared);
        thread::spawn(move || capture.run(fps));
        Self(shared)
    }

    /// Capture runs while a viewer exists (at most [`VIEWERS`] concurrently).
    pub fn viewer(&self) -> Option<Viewer<'_>> {
        let id = {
            let mut state = self.0.state();
            if state.viewers >= VIEWERS {
                return None;
            }
            let id = state.next_viewer;
            state.next_viewer = state.next_viewer.wrapping_add(1);
            state.viewers += 1;
            id
        };
        self.0.changed.notify_all();
        Some(Viewer {
            shared: &self.0,
            id,
        })
    }
}

pub struct Viewer<'a> {
    shared: &'a Shared,
    id: usize,
}

impl Viewer<'_> {
    /// The device clock.
    pub fn now_us(&self) -> u64 {
        self.shared.now_us()
    }

    pub fn set(&self, setting: Setting) {
        let mut state = self.shared.state();
        state.settings.apply(setting);
        if let Setting::Quality(quality) = setting {
            state.adaptive.set_target(quality);
        }
    }

    pub fn observe_delivery(&self, skipped: u32, drain_ms: u32) {
        let now_ms = self.shared.boot.elapsed().as_millis() as u64;
        let mut state = self.shared.state();
        let active = state.viewers > 0;
        if let Some((from, to)) = state
            .adaptive
            .observe(now_ms, skipped, drain_ms, 0, active, false)
        {
            println!("camera: adaptive quality {} -> {}", from.get(), to.get());
        }
    }

    pub fn drive(&self, throttle: i16, turn: i16) {
        self.shared
            .state()
            .drive
            .set(self.id, throttle, turn, Instant::now());
    }

    pub fn status(&self) -> Status {
        let state = self.shared.state();
        // A slow walk, 8 dB up and down.
        let walk = (self.shared.boot.elapsed().as_secs_f32() / 7.0).sin() * 8.0;
        Status {
            capture_fps_x10: state.fps_x10,
            rssi: self.shared.signal.map(|middle| middle + walk as i8),
            settings: state.settings,
            xbox: XboxStatus::Unsupported,
            xbox_telemetry: XboxTelemetry::default(),
        }
    }

    pub fn newest_after(&self, last_seq: Option<u32>) -> Option<Arc<Frame>> {
        let state = self.shared.state();
        let frame = state.newest.as_ref()?;
        if last_seq == Some(frame.info.seq) {
            return None;
        }
        Some(Arc::clone(frame))
    }

    pub fn viewers(&self) -> usize {
        self.shared.state().viewers
    }
}

impl Drop for Viewer<'_> {
    fn drop(&mut self) {
        let now_ms = self.shared.boot.elapsed().as_millis() as u64;
        let mut state = self.shared.state();
        state.viewers -= 1;
        state.drive.release(self.id);
        if state.viewers == 0
            && let Some((from, to)) = state.adaptive.observe(now_ms, 0, 0, 0, false, false)
        {
            println!("camera: adaptive quality {} -> {}", from.get(), to.get());
        }
    }
}

impl Shared {
    fn state(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn now_us(&self) -> u64 {
        self.boot.elapsed().as_micros() as u64
    }

    fn run(&self, fps: u16) {
        let mut picture = Picture::default();
        let mut seq = 0_u32;
        let mut due = Instant::now();
        let mut second = (Instant::now(), 0_u32);
        loop {
            let mut state = self.state();
            if state.viewers == 0 {
                state.newest = None;
                state.fps_x10 = 0;
                while state.viewers == 0 {
                    state = self
                        .changed
                        .wait(state)
                        .unwrap_or_else(PoisonError::into_inner);
                }
                due = Instant::now();
                second = (due, 0);
            }
            let settings = state.settings;
            drop(state);

            // The sensor reads sizes above SVGA out at half the rate.
            let slow = matches!(settings.size, FrameSize::Xga | FrameSize::Uxga);
            let period = Duration::from_secs(if slow { 2 } else { 1 }) / fps.into();
            due = (due + period).max(Instant::now());
            sleep_until(due);

            let (settings, effective, drive) = {
                let mut state = self.state();
                (
                    state.settings,
                    state.adaptive.effective(),
                    state.drive.current(Instant::now()),
                )
            };
            seq = seq.wrapping_add(1);
            let info = FrameInfo {
                seq,
                captured_us: self.now_us(),
            };
            let jpeg = encode(&mut picture, &settings, effective, info, drive);

            second.1 += 1;
            let elapsed = second.0.elapsed().as_secs_f32();
            let mut state = self.state();
            if elapsed >= 1.0 {
                state.fps_x10 = (second.1 as f32 * 10.0 / elapsed).round() as u16;
                second = (Instant::now(), 0);
            }
            state.newest = Some(Arc::new(Frame { info, jpeg }));
        }
    }
}

fn encode(
    picture: &mut Picture,
    settings: &Settings,
    effective: Quality,
    info: FrameInfo,
    drive: Drive,
) -> Vec<u8> {
    let (width, height) = settings.size.dimensions();
    let rgb = picture.draw(settings, info, drive);
    // Sensor scale 4..=40 to 91..=10 of the standard JPEG scale (4:2:0 chroma,
    // matching hardware camera JPEG compression ratios under `--kbps`).
    let quality = 100 - u16::from(effective.get()) * 9 / 4;
    let mut jpeg = Vec::new();
    let mut encoder = Encoder::new(&mut jpeg, quality as u8);
    encoder.set_sampling_factor(SamplingFactor::R_4_2_0);
    encoder
        .encode(rgb, width, height, ColorType::Rgb)
        .expect("the buffer fits the size and a Vec takes all of it");
    jpeg
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deadman_and_multi_viewer_ownership() {
        let t0 = Instant::now();
        let mut drive = DriveState::default();

        // 600 maps via DriveTuning::DEFAULT (floor 400) to 760, slewing 400 -> 520 -> 640 -> 760.
        drive.set(0, 600, 0, t0);
        assert_eq!(drive.current(t0), Drive::new(400, 400));
        assert_eq!(drive.current(t0 + SLEW_TICK), Drive::new(520, 520));
        assert_eq!(drive.current(t0 + SLEW_TICK * 2), Drive::new(640, 640));
        assert_eq!(drive.current(t0 + SLEW_TICK * 3), Drive::new(760, 760));

        // Another viewer cannot hijack non-zero driving while viewer 0 is live.
        drive.set(1, -600, 0, t0 + Duration::from_millis(100));
        assert_eq!(
            drive.current(t0 + Duration::from_millis(100)),
            Drive::new(760, 760)
        );

        // Disconnecting the spectator leaves viewer 0 driving.
        drive.release(1);
        assert_eq!(
            drive.current(t0 + Duration::from_millis(150)),
            Drive::new(760, 760)
        );

        // Any viewer sending (0, 0) stops immediately.
        drive.set(1, 0, 0, t0 + Duration::from_millis(200));
        assert_eq!(drive.current(t0 + Duration::from_millis(200)), Drive::STOP);

        // Viewer 1 can now take control; deadman stops after DRIVE_DEADMAN_MS.
        let t1 = t0 + Duration::from_millis(250);
        drive.set(1, 0, 600, t1);
        assert_eq!(drive.current(t1), Drive::new(400, -400));
        assert_eq!(
            drive.current(t1 + Duration::from_millis(u64::from(DRIVE_DEADMAN_MS) - 1)),
            Drive::new(520, -520)
        );
        assert_eq!(
            drive.current(t1 + Duration::from_millis(u64::from(DRIVE_DEADMAN_MS))),
            Drive::STOP
        );

        // Disconnecting the active driver stops immediately.
        let t2 = t0 + Duration::from_millis(900);
        drive.set(2, -500, 0, t2);
        assert_eq!(drive.current(t2), Drive::new(-400, -400));
        drive.release(2);
        assert_eq!(drive.current(t2 + Duration::from_millis(50)), Drive::STOP);
    }

    #[test]
    fn enforces_max_two_viewers() {
        let camera = Camera::start(10, None);
        let v0 = camera.viewer().expect("first viewer");
        let v1 = camera.viewer().expect("second viewer");
        assert!(camera.viewer().is_none(), "third viewer must be refused");
        drop(v0);
        let _v2 = camera.viewer().expect("slot freed after drop");
        drop(v1);
    }
}
