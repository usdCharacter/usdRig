//! The app's icon: the pink axolotl the outliner draws for a rig, on a dark
//! tile. It is drawn here, so the app ships no image file.

/// A square RGBA picture of the icon, `size` pixels a side, row by row
/// from the top, with straight alpha.
pub fn rgba(size: u32) -> Vec<u8> {
    const SAMPLES: u32 = 4;
    let mut out = Vec::with_capacity((size * size * 4) as usize);
    for y in 0..size {
        for x in 0..size {
            let mut sum = [0.0f32; 4];
            for sy in 0..SAMPLES {
                for sx in 0..SAMPLES {
                    // The picture is laid out on a 16 by 16 grid.
                    let at = |pixel: u32, sample: u32| {
                        (pixel as f32 + (sample as f32 + 0.5) / SAMPLES as f32) * 16.0 / size as f32
                    };
                    let c = colour_at(at(x, sx), at(y, sy));
                    for k in 0..3 {
                        sum[k] += c[k] * c[3];
                    }
                    sum[3] += c[3];
                }
            }
            let alpha = sum[3] / (SAMPLES * SAMPLES) as f32;
            for value in &sum[..3] {
                let straight = if sum[3] > 0.0 { value / sum[3] } else { 0.0 };
                out.push((straight * 255.0).round() as u8);
            }
            out.push((alpha * 255.0).round() as u8);
        }
    }
    out
}

const TILE: [f32; 4] = [0.13, 0.14, 0.17, 1.0];
const PINK: [f32; 4] = [0.98, 0.62, 0.72, 1.0];
const GILL: [f32; 4] = [0.93, 0.36, 0.52, 1.0];
const EYE: [f32; 4] = [0.1, 0.08, 0.1, 1.0];
const CLEAR: [f32; 4] = [0.0; 4];

/// How far `(x, y)` is outside a box of half size `(hx, hy)` about
/// `(cx, cy)` with corners of radius `r`; negative inside.
fn round_box(x: f32, y: f32, cx: f32, cy: f32, hx: f32, hy: f32, r: f32) -> f32 {
    let dx = ((x - cx).abs() - (hx - r)).max(0.0);
    let dy = ((y - cy).abs() - (hy - r)).max(0.0);
    (dx * dx + dy * dy).sqrt() - r
}

/// The distance from `(x, y)` to the segment `a` to `b`.
fn segment(x: f32, y: f32, a: (f32, f32), b: (f32, f32)) -> f32 {
    let (vx, vy) = (b.0 - a.0, b.1 - a.1);
    let length = vx * vx + vy * vy;
    let t = if length > 0.0 {
        (((x - a.0) * vx + (y - a.1) * vy) / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    ((x - a.0 - t * vx).powi(2) + (y - a.1 - t * vy).powi(2)).sqrt()
}

/// The icon's colour at a point of its 16 by 16 grid, topmost shape first.
fn colour_at(x: f32, y: f32) -> [f32; 4] {
    // The head sits a little under the middle, with room for the gills.
    let (ox, oy) = (0.0, 0.3);
    let (x, y) = (x - ox, y - oy);
    let smile = [(6.0, 10.0), (7.0, 10.8), (9.0, 10.8), (10.0, 10.0)];
    if smile.windows(2).any(|s| segment(x, y, s[0], s[1]) < 0.4) {
        return EYE;
    }
    for eye in [(5.4, 7.6), (10.6, 7.6)] {
        if segment(x, y, eye, eye) < 0.95 {
            return EYE;
        }
    }
    if round_box(x, y, 8.0, 8.5, 5.4, 4.3, 4.2) < 0.0 {
        return PINK;
    }
    for (side, from) in [(-1.0, 4.2), (1.0, 11.8)] {
        for (dx, dy) in [(2.6, -4.2), (3.1, -0.8), (2.4, 2.6)] {
            let tip = (from + side * dx, 8.0 + dy);
            if segment(x, y, (from, 8.0), tip) < 0.55 || segment(x, y, tip, tip) < 1.0 {
                return GILL;
            }
        }
    }
    if round_box(x + ox, y + oy, 8.0, 8.0, 8.0, 8.0, 3.4) < 0.0 {
        return TILE;
    }
    CLEAR
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_icon_is_a_pink_head_on_a_dark_tile_with_clear_corners() {
        let size = 64;
        let icon = rgba(size);
        assert_eq!(icon.len(), (size * size * 4) as usize);
        let at = |x: u32, y: u32| {
            let i = ((y * size + x) * 4) as usize;
            [icon[i], icon[i + 1], icon[i + 2], icon[i + 3]]
        };
        assert_eq!(at(0, 0)[3], 0);
        assert_eq!(at(32, 2), [33, 36, 43, 255]);
        // The cheek, between the eyes and the smile.
        assert_eq!(at(32, 36), [250, 158, 184, 255]);
        // An eye.
        assert!(at(22, 31)[0] < 60);
    }
}
