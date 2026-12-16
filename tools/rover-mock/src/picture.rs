//! A room seen from a car 8 cm above a tiled floor, with the frame number on
//! the far wall and live left/right motor gauges in the lower corners.

use rover_drive::{Drive, FULL};
use rover_link::{FrameInfo, Settings};

/// 3 x 5 digits, one row per 3 bits, top row highest.
const DIGITS: [u16; 10] = [
    0b111_101_101_101_111,
    0b010_110_010_010_111,
    0b111_001_111_100_111,
    0b111_001_111_001_111,
    0b101_101_111_001_001,
    0b111_100_111_001_111,
    0b111_100_111_101_111,
    0b111_001_010_010_010,
    0b111_101_111_101_111,
    0b111_101_111_001_111,
];
/// Digits shown on the wall; the number wraps after them.
const PLACES: u32 = 6;

const FORWARD_COLOR: [u8; 3] = [64, 224, 130];
const REVERSE_COLOR: [u8; 3] = [255, 112, 88];
const IDLE_TEXT: [u8; 3] = [226, 234, 234];
const TRACK_BG: [u8; 3] = [44, 54, 58];
const ZERO_TICK: [u8; 3] = [184, 194, 196];
const BADGE_EDGE: [u8; 3] = [96, 110, 114];

#[derive(Default)]
pub struct Picture {
    rgb: Vec<u8>,
    last_us: Option<u64>,
    distance: f32,
    sway: f32,
}

impl Picture {
    pub fn draw(&mut self, settings: &Settings, info: FrameInfo, drive: Drive) -> &[u8] {
        let (width, height) = settings.size.dimensions();
        let (width, height) = (usize::from(width), usize::from(height));
        self.rgb.resize(width * height * 3, 0);

        let dt = self
            .last_us
            .map_or(0.0, |prev| {
                info.captured_us.saturating_sub(prev) as f32 / 1e6
            })
            .min(0.25);
        self.last_us = Some(info.captured_us);

        let full = f32::from(FULL);
        let forward = f32::from(drive.left() + drive.right()) / (2.0 * full);
        let spin = f32::from(drive.left() - drive.right()) / (2.0 * full);
        self.distance += forward * dt * 2.6;
        self.sway += spin * dt * 2.2;

        let time = info.captured_us as f32 / 1e6;
        let scene = Scene {
            seq: info.seq,
            distance: self.distance + time * 0.25,
            sway: self.sway + (time * 0.6).sin() * 0.12,
            turn: spin * 0.16 + (time * 0.6).cos() * 0.04,
            light: if settings.flash { 1.35 } else { 1.0 },
        };
        let mut noise = info.seq | 1;
        for (row, line) in self.rgb.chunks_exact_mut(width * 3).enumerate() {
            let row = if settings.flip { height - 1 - row } else { row };
            // Both axes in units of the picture height, centre at 0.
            let y = (row as f32 + 0.5) / height as f32 - 0.5;
            for (column, pixel) in line.as_chunks_mut::<3>().0.iter_mut().enumerate() {
                let column = if settings.mirror {
                    width - 1 - column
                } else {
                    column
                };
                let x = (column as f32 + 0.5 - width as f32 / 2.0) / height as f32;
                noise ^= noise << 13;
                noise ^= noise >> 17;
                noise ^= noise << 5;
                let grain = (noise & 7) as f32 - 3.5;
                for (out, value) in pixel.iter_mut().zip(scene.color(x, y)) {
                    *out = (value * scene.light + grain) as u8;
                }
            }
        }
        draw_hud(&mut self.rgb, width, height, drive);
        &self.rgb
    }
}

/// Draws left (`L`) and right (`R`) motor gauges in the lower corners.
fn draw_hud(rgb: &mut [u8], width: usize, height: usize, drive: Drive) {
    let scale = (height / 120).max(2);
    let badge_w = 27 * scale;
    let badge_h = 14 * scale;
    let margin = (height / 25).max(4);
    if width < badge_w * 2 + margin * 3 || height < badge_h + margin * 2 {
        return;
    }
    let y = height - margin - badge_h;
    draw_gauge(rgb, width, margin, y, scale, b'L', drive.left());
    draw_gauge(
        rgb,
        width,
        width - margin - badge_w,
        y,
        scale,
        b'R',
        drive.right(),
    );
}

fn draw_gauge(
    rgb: &mut [u8],
    stride: usize,
    x0: usize,
    y0: usize,
    scale: usize,
    side: u8,
    speed: i16,
) {
    let badge_w = 27 * scale;
    let badge_h = 14 * scale;

    // Translucent dark backing with a thin instrument border.
    for dy in 0..badge_h {
        let border_y = dy == 0 || dy + 1 == badge_h;
        let row_start = (y0 + dy) * stride * 3;
        for dx in 0..badge_w {
            let idx = row_start + (x0 + dx) * 3;
            if border_y || dx == 0 || dx + 1 == badge_w {
                rgb[idx..idx + 3].copy_from_slice(&BADGE_EDGE);
            } else {
                for ch in &mut rgb[idx..idx + 3] {
                    *ch = (*ch as u16 * 3 / 10) as u8;
                }
            }
        }
    }

    let label = format_percent(side, speed);
    let text_color = match speed.cmp(&0) {
        std::cmp::Ordering::Greater => FORWARD_COLOR,
        std::cmp::Ordering::Less => REVERSE_COLOR,
        std::cmp::Ordering::Equal => IDLE_TEXT,
    };
    let text_x = x0 + 2 * scale;
    let text_y = y0 + 2 * scale;
    for (i, &ch) in label.iter().enumerate() {
        draw_glyph(
            rgb,
            stride,
            text_x + i * 4 * scale,
            text_y,
            scale,
            glyph(ch),
            text_color,
        );
    }

    // Center-zero horizontal throttle bar: 23 * scale wide, 3 * scale high.
    let bar_x = x0 + 2 * scale;
    let bar_y = y0 + 9 * scale;
    let bar_w = 23 * scale;
    let bar_h = 3 * scale;
    let mid = 11 * scale;
    fill_rect(rgb, stride, bar_x, bar_y, bar_w, bar_h, TRACK_BG);

    let span = (usize::from(speed.unsigned_abs()) * mid)
        .div_ceil(FULL as usize)
        .min(mid);
    if speed > 0 && span > 0 {
        fill_rect(
            rgb,
            stride,
            bar_x + mid + scale,
            bar_y,
            span,
            bar_h,
            FORWARD_COLOR,
        );
    } else if speed < 0 && span > 0 {
        fill_rect(
            rgb,
            stride,
            bar_x + mid - span,
            bar_y,
            span,
            bar_h,
            REVERSE_COLOR,
        );
    }
    fill_rect(rgb, stride, bar_x + mid, bar_y, scale, bar_h, ZERO_TICK);
}

fn format_percent(side: u8, speed: i16) -> [u8; 6] {
    let mut pct = (i32::from(speed) * 100 / i32::from(FULL)).abs();
    if speed != 0 && pct == 0 {
        pct = 1;
    }
    let sign = match speed.cmp(&0) {
        std::cmp::Ordering::Greater => b'+',
        std::cmp::Ordering::Less => b'-',
        std::cmp::Ordering::Equal => b' ',
    };
    let mut out = [side, b' ', b' ', b' ', b' ', b'0'];
    if pct >= 100 {
        out[2] = sign;
        out[3] = b'1';
        out[4] = b'0';
        out[5] = b'0';
    } else if pct >= 10 {
        out[3] = sign;
        out[4] = b'0' + (pct / 10) as u8;
        out[5] = b'0' + (pct % 10) as u8;
    } else if pct > 0 {
        out[4] = sign;
        out[5] = b'0' + pct as u8;
    }
    out
}

const fn glyph(ch: u8) -> u16 {
    match ch {
        b'0'..=b'9' => DIGITS[(ch - b'0') as usize],
        b'L' => 0b100_100_100_100_111,
        b'R' => 0b110_101_110_101_101,
        b'+' => 0b000_010_111_010_000,
        b'-' => 0b000_000_111_000_000,
        _ => 0,
    }
}

fn draw_glyph(
    rgb: &mut [u8],
    stride: usize,
    x0: usize,
    y0: usize,
    scale: usize,
    bits: u16,
    color: [u8; 3],
) {
    if bits == 0 {
        return;
    }
    for row in 0..5 {
        for col in 0..3 {
            let bit = 14 - (row * 3 + col);
            if bits >> bit & 1 == 1 {
                fill_rect(
                    rgb,
                    stride,
                    x0 + col * scale,
                    y0 + row * scale,
                    scale,
                    scale,
                    color,
                );
            }
        }
    }
}

fn fill_rect(
    rgb: &mut [u8],
    stride: usize,
    x0: usize,
    y0: usize,
    w: usize,
    h: usize,
    color: [u8; 3],
) {
    for y in y0..y0 + h {
        let start = y * stride * 3;
        for x in x0..x0 + w {
            let idx = start + x * 3;
            rgb[idx..idx + 3].copy_from_slice(&color);
        }
    }
}

struct Scene {
    seq: u32,
    distance: f32,
    sway: f32,
    turn: f32,
    light: f32,
}

const HORIZON: f32 = 0.04;

impl Scene {
    fn color(&self, x: f32, y: f32) -> [f32; 3] {
        let x = x + self.turn;
        let below = y - HORIZON;
        if below > 0.0 {
            let depth = 0.16 / below;
            let across = x * depth * 2.2 + self.sway;
            let ahead = depth * 2.2 + self.distance;
            let dark = (across.floor() as i32 + ahead.floor() as i32) & 1 == 0;
            // Far tiles fade into the floor's mean color, as in a small lens.
            let fade = (depth / 4.0).min(1.0);
            let near = if dark {
                [58.0, 74.0, 82.0]
            } else {
                [186.0, 180.0, 166.0]
            };
            let mean = [122.0, 127.0, 124.0];
            return core::array::from_fn(|i| near[i] + (mean[i] - near[i]) * fade);
        }
        if below > -0.025 {
            return [84.0, 66.0, 52.0];
        }
        if self.in_number(x, y) {
            return [32.0, 44.0, 54.0];
        }
        // A wall lit from the upper left, with a door to the right.
        if (0.46..0.66).contains(&x) && y > -0.4 {
            let panel =
                (0.49..0.63).contains(&x) && (y + 0.18).abs() > 0.02 && y > -0.36 && y < -0.02;
            return if panel {
                [150.0, 92.0, 58.0]
            } else {
                [168.0, 106.0, 68.0]
            };
        }
        let light = 1.0 - (x + 0.7) * 0.18 + (y + 0.5) * 0.1;
        [188.0 * light, 186.0 * light, 172.0 * light]
    }

    fn in_number(&self, x: f32, y: f32) -> bool {
        const CELL: f32 = 0.033;
        let width = (PLACES * 4 - 1) as f32 * CELL;
        let column = ((x + 0.05 + width / 2.0) / CELL).floor();
        let row = ((y + 0.33) / CELL).floor();
        if !(0.0..(PLACES * 4) as f32).contains(&column) || !(0.0..5.0).contains(&row) {
            return false;
        }
        let (column, row) = (column as u32, row as u32);
        if column % 4 == 3 {
            return false;
        }
        let digit = self.seq / 10_u32.pow(PLACES - 1 - column / 4) % 10;
        let bit = 14 - (row * 3 + column % 4);
        DIGITS[digit as usize] >> bit & 1 == 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rover_link::FrameSize;

    #[test]
    fn hud_draws_forward_and_reverse_bars_at_every_size() {
        let mut picture = Picture::default();
        for size in [
            FrameSize::Qvga,
            FrameSize::Vga,
            FrameSize::Svga,
            FrameSize::Xga,
            FrameSize::Uxga,
        ] {
            let settings = Settings {
                size,
                ..Settings::default()
            };
            let info = FrameInfo {
                seq: 1,
                captured_us: 100_000,
            };
            let stopped = picture.draw(&settings, info, Drive::STOP).to_vec();
            let moving = picture
                .draw(&settings, info, Drive::new(600, -600))
                .to_vec();
            assert_ne!(stopped, moving);
            assert!(moving.as_chunks::<3>().0.contains(&FORWARD_COLOR));
            assert!(moving.as_chunks::<3>().0.contains(&REVERSE_COLOR));
        }
    }
}
