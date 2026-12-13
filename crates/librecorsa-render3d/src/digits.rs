//! Seven-segment numerals as flat geometry: the braking boards' numbers and the steering wheel's gear and speed.

use crate::mesh::Builder;
use glam::Vec3;

// Segments a..g: top, upper right, lower right, bottom, lower left, upper left, middle
const DIGITS: [u8; 10] = [
    0b0111111, 0b0000110, 0b1011011, 0b1001111, 0b1100110, 0b1101101, 0b1111101, 0b0000111, 0b1111111, 0b1101111,
];

fn segments(c: char) -> u8 {
    match c {
        '0'..='9' => DIGITS[c as usize - '0' as usize],
        'N' | 'n' => 0b1010100,
        'R' | 'r' => 0b1010000,
        '-' => 0b1000000,
        _ => 0,
    }
}

/// Draws `text` centred on `centre`, in the plane of `right` and `up`, `height` tall with strokes `stroke` thick
/// (all in metres); the current material of `b` colours it
pub fn draw_number(b: &mut Builder, text: &str, centre: Vec3, right: Vec3, up: Vec3, height: f32, stroke: f32) {
    let w = height * 0.55;
    let gap = height * 0.22;
    let n = text.chars().count() as f32;
    let total = n * w + (n - 1.0).max(0.0) * gap;
    let normal = right.cross(up).normalize_or_zero();
    for (k, c) in text.chars().enumerate() {
        let x0 = -0.5 * total + k as f32 * (w + gap);
        let seg = segments(c);
        let h2 = height * 0.5;
        // Each segment as (x0, y0, x1, y1) of its centre line, in the digit's box (x 0..w, y -h/2..h/2)
        let lines = [
            (0.0, h2, w, h2),
            (w, h2, w, 0.0),
            (w, 0.0, w, -h2),
            (0.0, -h2, w, -h2),
            (0.0, 0.0, 0.0, -h2),
            (0.0, h2, 0.0, 0.0),
            (0.0, 0.0, w, 0.0),
        ];
        for (i, &(ax, ay, bx, by)) in lines.iter().enumerate() {
            if seg & (1 << i) == 0 {
                continue;
            }
            let half = stroke * 0.5;
            let (ax, bx) = (ax + x0, bx + x0);
            let p = |x: f32, y: f32| centre + right * x + up * y + normal * 0.001;
            if ay == by {
                b.quad(p(ax - half, ay - half), p(bx + half, ay - half), p(bx + half, ay + half), p(ax - half, ay + half));
            } else {
                let (lo, hi) = if ay < by { (ay, by) } else { (by, ay) };
                b.quad(p(ax - half, lo - half), p(ax + half, lo - half), p(ax + half, hi + half), p(ax - half, hi + half));
            }
        }
    }
}
