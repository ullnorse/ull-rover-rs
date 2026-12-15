//! Captures frames like the sensor: at its own pace, keeping only the newest.

use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use jpeg_encoder::{ColorType, Encoder};
use rover_link::{FrameInfo, FrameSize, Setting, Settings, Status};

use crate::link::sleep_until;
use crate::picture::Picture;

pub struct Frame {
    pub info: FrameInfo,
    pub jpeg: Vec<u8>,
}

#[derive(Default)]
struct State {
    settings: Settings,
    newest: Option<Arc<Frame>>,
    fps_x10: u16,
    viewers: usize,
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
        self.0.state().viewers += 1;
        self.0.changed.notify_all();
        Viewer(&self.0)
    }
}

pub struct Viewer<'a>(&'a Shared);

impl Viewer<'_> {
    /// The device clock.
    pub fn now_us(&self) -> u64 {
        self.0.now_us()
    }

    pub fn set(&self, setting: Setting) {
        self.0.state().settings.apply(setting);
    }

    pub fn status(&self) -> Status {
        let state = self.0.state();
        // A slow walk, 8 dB up and down.
        let walk = (self.0.boot.elapsed().as_secs_f32() / 7.0).sin() * 8.0;
        Status {
            capture_fps_x10: state.fps_x10,
            rssi: self.0.signal.map(|middle| middle + walk as i8),
            settings: state.settings,
        }
    }

    pub fn newest(&self) -> Option<Arc<Frame>> {
        self.0.state().newest.clone()
    }
}

impl Drop for Viewer<'_> {
    fn drop(&mut self) {
        self.0.state().viewers -= 1;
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

            seq = seq.wrapping_add(1);
            let info = FrameInfo {
                seq,
                captured_us: self.now_us(),
            };
            let jpeg = encode(&mut picture, &settings, info);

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

fn encode(picture: &mut Picture, settings: &Settings, info: FrameInfo) -> Vec<u8> {
    let (width, height) = settings.size.dimensions();
    let rgb = picture.draw(settings, info);
    // Sensor scale 4..=40 to about 90..=40 of the usual JPEG scale.
    let quality = 95 - u16::from(settings.quality.get()) * 11 / 8;
    let mut jpeg = Vec::new();
    let encoder = Encoder::new(&mut jpeg, quality as u8);
    encoder
        .encode(rgb, width, height, ColorType::Rgb)
        .expect("the buffer fits the size and a Vec takes all of it");
    jpeg
}
