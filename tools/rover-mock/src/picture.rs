//! A room seen from a car 8 cm above a tiled floor, with the frame number on
//! the far wall.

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
/// Digits shown; the number wraps after them.
const PLACES: u32 = 6;

#[derive(Default)]
pub struct Picture {
    rgb: Vec<u8>,
}

impl Picture {
    pub fn draw(&mut self, settings: &Settings, info: FrameInfo) -> &[u8] {
        let (width, height) = settings.size.dimensions();
        let (width, height) = (usize::from(width), usize::from(height));
        self.rgb.resize(width * height * 3, 0);

        let time = info.captured_us as f32 / 1e6;
        let scene = Scene {
            seq: info.seq,
            distance: time * 1.1,
            sway: (time * 0.6).sin() * 0.35,
            turn: (time * 0.6).cos() * 0.1,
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
        &self.rgb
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
