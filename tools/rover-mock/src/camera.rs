//! Captures frames like the sensor: at its own pace, keeping only the newest,
//! and tracks the simulated motor state with the firmware's deadman rule.

use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use jpeg_encoder::{ColorType, Encoder, SamplingFactor};
use rover_drive::Drive;
use rover_link::{
    AdaptiveQuality, DRIVE_DEADMAN_MS, FrameInfo, FrameSize, Quality, Setting, Settings, Status,
};

use crate::link::sleep_until;
use crate::picture::Picture;

const DEADMAN: Duration = Duration::from_millis(DRIVE_DEADMAN_MS as u64);

pub struct Frame {
    pub info: FrameInfo,
    pub jpeg: Vec<u8>,
}

/// Motor ownership and deadman watchdog, matching `firmware/src/drive.rs`.
#[derive(Default)]
struct DriveState {
    active: Option<(usize, Drive, Instant)>,
}

impl DriveState {
    fn set(&mut self, viewer: usize, throttle: i16, turn: i16, now: Instant) {
        let drive = Drive::mix(throttle, turn);
        if drive == Drive::STOP {
            if self.active.take().is_some() {
                println!("viewer {viewer}: drive stopped");
            }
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
            println!(
                "viewer {viewer}: drive left {}, right {}",
                drive.left(),
                drive.right()
            );
        }
    }

    fn release(&mut self, viewer: usize) {
        if let Some((owner, _, _)) = self.active
            && owner == viewer
        {
            self.active = None;
            println!("viewer {viewer}: disconnected, drive stopped");
        }
    }

    fn current(&mut self, now: Instant) -> Drive {
        if let Some((owner, _, until)) = self.active
            && now >= until
        {
            self.active = None;
            println!("viewer {owner}: drive stopped, no command for {DRIVE_DEADMAN_MS} ms");
        }
        self.active.map_or(Drive::STOP, |(_, drive, _)| drive)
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

    /// Capture runs while a viewer exists.
    pub fn viewer(&self) -> Viewer<'_> {
        let id = {
            let mut state = self.0.state();
            let id = state.next_viewer;
            state.next_viewer = state.next_viewer.wrapping_add(1);
            state.viewers += 1;
            id
        };
        self.0.changed.notify_all();
        Viewer {
            shared: &self.0,
            id,
        }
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
        }
    }

    pub fn newest(&self) -> Option<Arc<Frame>> {
        self.shared.state().newest.clone()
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

        drive.set(0, 600, 0, t0);
        assert_eq!(drive.current(t0), Drive::new(600, 600));

        // Another viewer cannot hijack non-zero driving while viewer 0 is live.
        drive.set(1, -600, 0, t0 + Duration::from_millis(100));
        assert_eq!(
            drive.current(t0 + Duration::from_millis(100)),
            Drive::new(600, 600)
        );

        // Disconnecting the spectator leaves viewer 0 driving.
        drive.release(1);
        assert_eq!(
            drive.current(t0 + Duration::from_millis(150)),
            Drive::new(600, 600)
        );

        // Any viewer sending (0, 0) stops immediately.
        drive.set(1, 0, 0, t0 + Duration::from_millis(200));
        assert_eq!(drive.current(t0 + Duration::from_millis(200)), Drive::STOP);

        // Viewer 1 can now take control; deadman stops after DRIVE_DEADMAN_MS.
        drive.set(1, 0, 600, t0 + Duration::from_millis(250));
        assert_eq!(
            drive.current(t0 + Duration::from_millis(250 + u64::from(DRIVE_DEADMAN_MS) - 1)),
            Drive::new(600, -600)
        );
        assert_eq!(
            drive.current(t0 + Duration::from_millis(250 + u64::from(DRIVE_DEADMAN_MS))),
            Drive::STOP
        );

        // Disconnecting the active driver stops immediately.
        drive.set(2, -500, 0, t0 + Duration::from_millis(900));
        assert_eq!(
            drive.current(t0 + Duration::from_millis(950)),
            Drive::new(-500, -500)
        );
        drive.release(2);
        assert_eq!(drive.current(t0 + Duration::from_millis(950)), Drive::STOP);
    }
}
