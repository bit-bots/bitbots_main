//! Images (8 bit BGR and mono), conversion from `foxglove.RawImage`, the bilinear resize of OpenCV and the drawing of
//! the debug image (replacing the OpenCV calls of the original).

use anyhow::{Result, bail};

#[derive(Debug, Clone, PartialEq)]
pub struct BgrImage {
    pub width: usize,
    pub height: usize,
    /// Row major, 3 bytes (blue, green, red) per pixel
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MonoImage {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

impl BgrImage {
    /// From raw image data (`bgr8`, `rgb8`, `bgra8`, `rgba8`, `mono8`; rows may be padded to `step`)
    pub fn from_raw(width: usize, height: usize, encoding: &str, step: usize, data: &[u8]) -> Result<Self> {
        let channels = match encoding {
            "bgr8" | "rgb8" => 3,
            "bgra8" | "rgba8" => 4,
            "mono8" => 1,
            other => bail!("Unsupported image encoding {other}"),
        };
        let step = if step == 0 { width * channels } else { step };
        if step < width * channels || data.len() < step * height.saturating_sub(1) + width * channels {
            bail!("Image data too short for {width}x{height} {encoding}");
        }
        let mut out = Vec::with_capacity(width * height * 3);
        for y in 0..height {
            let row = &data[y * step..y * step + width * channels];
            for px in row.chunks_exact(channels) {
                match encoding {
                    "bgr8" | "bgra8" => out.extend_from_slice(&px[..3]),
                    "rgb8" | "rgba8" => out.extend_from_slice(&[px[2], px[1], px[0]]),
                    _ => out.extend_from_slice(&[px[0], px[0], px[0]]),
                }
            }
        }
        Ok(Self { width, height, data: out })
    }
}

/// Source index and weight of the second source pixel for a destination coordinate of a bilinear resize, mapped
/// like OpenCV (pixel centers, clamped at the borders)
fn linear_coefficients(dst: usize, src: usize) -> Vec<(usize, f32)> {
    let scale = src as f64 / dst as f64;
    (0..dst)
        .map(|d| {
            let f = ((d as f64 + 0.5) * scale - 0.5) as f32;
            let mut s = f.floor() as i64;
            let mut frac = f - s as f32;
            if s < 0 {
                s = 0;
                frac = 0.0;
            }
            if s >= src as i64 - 1 {
                s = src as i64 - 1;
                frac = 0.0;
            }
            (s as usize, frac)
        })
        .collect()
}

/// Bilinear resize of a BGR image (`cv::resize` with `INTER_LINEAR`, the default). Like OpenCV, it computes in fixed
/// point with 11 bit weights, and the vertical pass uses the reduced precision of OpenCV's SIMD implementation
/// (`VResizeLinearVec_32s8u`). Compared to OpenCV, a few pixels differ by one (see tests/golden.rs); OpenCV itself
/// differs between its x86 and ARM builds in the same way.
pub fn resize_bgr_linear(src: &BgrImage, width: usize, height: usize) -> BgrImage {
    const BITS: i32 = 11;
    const SCALE: f32 = (1 << BITS) as f32;
    let fixed = |coefs: Vec<(usize, f32)>| -> Vec<(usize, i32, i32)> {
        coefs
            .into_iter()
            .map(|(s, f)| {
                let w1 = (f * SCALE).round() as i32;
                ((s), (SCALE as i32) - w1, w1)
            })
            .collect()
    };
    let xs = fixed(linear_coefficients(width, src.width));
    let ys = fixed(linear_coefficients(height, src.height));
    // Horizontal pass into fixed point rows
    let row_of = |sy: usize| -> Vec<i32> {
        let row = &src.data[sy * src.width * 3..(sy + 1) * src.width * 3];
        let mut out = Vec::with_capacity(width * 3);
        for &(sx, w0, w1) in &xs {
            let sx1 = (sx + 1).min(src.width - 1);
            for c in 0..3 {
                out.push(row[sx * 3 + c] as i32 * w0 + row[sx1 * 3 + c] as i32 * w1);
            }
        }
        out
    };
    let mut data = Vec::with_capacity(width * height * 3);
    for &(sy, w0, w1) in &ys {
        let r0 = row_of(sy);
        let r1 = row_of((sy + 1).min(src.height - 1));
        for (a, b) in r0.iter().zip(&r1) {
            // Multiply high of 16 bit lanes on the rows reduced by 4 bits, then a rounded division by 4
            let v = (((a >> 4) * w0) >> 16) + (((b >> 4) * w1) >> 16);
            data.push(((v + 2) >> 2).clamp(0, 255) as u8);
        }
    }
    BgrImage { width, height, data }
}

/// Bilinear resize of a single channel float image (`cv::resize` with `INTER_LINEAR`)
pub fn resize_f32_linear(src: &[f32], src_w: usize, src_h: usize, width: usize, height: usize) -> Vec<f32> {
    let xs = linear_coefficients(width, src_w);
    let ys = linear_coefficients(height, src_h);
    let row_of = |sy: usize| -> Vec<f32> {
        let row = &src[sy * src_w..(sy + 1) * src_w];
        xs.iter().map(|&(sx, f)| row[sx] * (1.0 - f) + row[(sx + 1).min(src_w - 1)] * f).collect()
    };
    let mut out = Vec::with_capacity(width * height);
    for &(sy, f) in &ys {
        let r0 = row_of(sy);
        let r1 = row_of((sy + 1).min(src_h - 1));
        out.extend(r0.iter().zip(&r1).map(|(a, b)| a * (1.0 - f) + b * f));
    }
    out
}

impl BgrImage {
    fn set(&mut self, x: i32, y: i32, color: [u8; 3]) {
        if x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height {
            let i = (y as usize * self.width + x as usize) * 3;
            self.data[i..i + 3].copy_from_slice(&color);
        }
    }

    /// Rectangle outline from (x1, y1) to (x2, y2) (inclusive), `thickness` centered on the outline
    pub fn draw_rectangle(&mut self, x1: i32, y1: i32, x2: i32, y2: i32, color: [u8; 3], thickness: i32) {
        let half = thickness.max(1) / 2;
        let lo = -half;
        let hi = thickness.max(1) - half - 1;
        for y in (y1 + lo)..=(y2 + hi) {
            for x in (x1 + lo)..=(x2 + hi) {
                let near_x = (x - x1 >= lo && x - x1 <= hi) || (x - x2 >= lo && x - x2 <= hi);
                let near_y = (y - y1 >= lo && y - y1 <= hi) || (y - y2 >= lo && y - y2 <= hi);
                let inside_x = x >= x1 + lo && x <= x2 + hi;
                let inside_y = y >= y1 + lo && y <= y2 + hi;
                if (near_x && inside_y) || (near_y && inside_x) {
                    self.set(x, y, color);
                }
            }
        }
    }

    /// Circle outline with the given thickness
    pub fn draw_circle(&mut self, cx: i32, cy: i32, radius: i32, color: [u8; 3], thickness: i32) {
        let half = thickness.max(1) as f32 / 2.0;
        let outer = radius as f32 + half;
        let reach = outer.ceil() as i32;
        for y in (cy - reach)..=(cy + reach) {
            for x in (cx - reach)..=(cx + reach) {
                let d = (((x - cx) * (x - cx) + (y - cy) * (y - cy)) as f32).sqrt();
                if (d - radius as f32).abs() <= half {
                    self.set(x, y, color);
                }
            }
        }
    }

    /// Blends the color into the pixels where the mask is set (`cv::addWeighted` with rounding)
    pub fn draw_mask(&mut self, mask: &MonoImage, color: [u8; 3], opacity: f64) {
        if mask.width != self.width || mask.height != self.height {
            return;
        }
        for (i, &m) in mask.data.iter().enumerate() {
            if m != 0 {
                for c in 0..3 {
                    let v = self.data[i * 3 + c] as f64 * (1.0 - opacity) + color[c] as f64 * opacity;
                    self.data[i * 3 + c] = v.round().clamp(0.0, 255.0) as u8;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_image_conversion() {
        let rgb = BgrImage::from_raw(2, 1, "rgb8", 0, &[1, 2, 3, 4, 5, 6]).unwrap();
        assert_eq!(rgb.data, [3, 2, 1, 6, 5, 4]);
        // Padded rows, alpha dropped
        let bgra = BgrImage::from_raw(1, 2, "bgra8", 8, &[1, 2, 3, 4, 0, 0, 0, 0, 5, 6, 7, 8]).unwrap();
        assert_eq!(bgra.data, [1, 2, 3, 5, 6, 7]);
        assert!(BgrImage::from_raw(2, 2, "bgr8", 0, &[0; 5]).is_err());
        assert!(BgrImage::from_raw(1, 1, "yuv422", 0, &[0; 2]).is_err());
    }

    #[test]
    fn drawing() {
        let mut img = BgrImage { width: 10, height: 10, data: vec![0; 300] };
        img.draw_rectangle(2, 2, 7, 7, [255, 0, 0], 1);
        assert_eq!(&img.data[(2 * 10 + 2) * 3..(2 * 10 + 2) * 3 + 3], &[255, 0, 0]);
        assert_eq!(img.data[(5 * 10 + 5) * 3], 0, "inside stays empty");
        img.draw_circle(5, 5, 3, [0, 255, 0], 1);
        assert_eq!(img.data[(5 * 10 + 8) * 3 + 1], 255);
        let mask = MonoImage { width: 10, height: 10, data: [vec![255; 10], vec![0; 90]].concat() };
        let mut img = BgrImage { width: 10, height: 10, data: vec![100; 300] };
        img.draw_mask(&mask, [255, 0, 0], 0.5);
        assert_eq!(&img.data[..3], &[178, 50, 50]);
        assert_eq!(img.data[30], 100);
    }
}
