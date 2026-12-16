//! LCD screen test-pattern generators (checkerboard, grid, exposure-bar
//! masks) and 2D bilinear UV uniformity lookup grid for MSLA printers.

use crate::codecs::encode_grayscale_png;
use crate::rasterizer::RleLayer;

/// A coarse 2D bilinear spatial intensity multiplier grid (values in `[0.0, 1.5]`)
/// used to apply screen-wide brightness or uniformity calibration maps.
#[derive(Debug, Clone)]
pub struct UniformityGrid {
    pub cols: usize,
    pub rows: usize,
    pub weights: Vec<f64>,
}

impl UniformityGrid {
    /// Creates a flat `cols x rows` uniformity grid initialized to `1.0`.
    pub fn flat(cols: usize, rows: usize) -> Self {
        let c = cols.max(2);
        let r = rows.max(2);
        Self {
            cols: c,
            rows: r,
            weights: vec![1.0; c * r],
        }
    }

    /// Creates a radial center-to-corner falloff compensation grid.
    pub fn radial_compensation(cols: usize, rows: usize, edge_boost: f64) -> Self {
        let c = cols.max(2);
        let r = rows.max(2);
        let mut weights = Vec::with_capacity(c * r);
        for y in 0..r {
            let ny = ((y as f64) / ((r - 1) as f64)) * 2.0 - 1.0;
            for x in 0..c {
                let nx = ((x as f64) / ((c - 1) as f64)) * 2.0 - 1.0;
                let dist_sq = ((nx * nx + ny * ny) * 0.5).clamp(0.0, 1.0);
                weights.push(1.0 + edge_boost * dist_sq);
            }
        }
        Self {
            cols: c,
            rows: r,
            weights,
        }
    }

    /// Bilinearly samples the multiplier at normalized coordinates `(u, v)` in `[0, 1]`.
    pub fn sample(&self, u: f64, v: f64) -> f64 {
        let fu = u.clamp(0.0, 1.0) * ((self.cols - 1) as f64);
        let fv = v.clamp(0.0, 1.0) * ((self.rows - 1) as f64);
        let x0 = (fu.floor() as usize).min(self.cols - 2);
        let y0 = (fv.floor() as usize).min(self.rows - 2);
        let tx = fu - (x0 as f64);
        let ty = fv - (y0 as f64);

        let w00 = self.weights[y0 * self.cols + x0];
        let w10 = self.weights[y0 * self.cols + x0 + 1];
        let w01 = self.weights[(y0 + 1) * self.cols + x0];
        let w11 = self.weights[(y0 + 1) * self.cols + x0 + 1];

        let top = w00 + (w10 - w00) * tx;
        let bot = w01 + (w11 - w01) * tx;
        top + (bot - top) * ty
    }

    /// Applies the uniformity grid to an `RleLayer`, returning a modulated `RleLayer`.
    pub fn apply_to_layer(&self, layer: &RleLayer) -> RleLayer {
        let w = layer.width as usize;
        let h = layer.height as usize;
        let mut pixels = layer.decode();
        if w == 0 || h == 0 {
            return layer.clone();
        }
        for y in 0..h {
            let v = (y as f64 + 0.5) / (h as f64);
            let row = y * w;
            for x in 0..w {
                let px = pixels[row + x];
                if px == 0 {
                    continue;
                }
                let u = (x as f64 + 0.5) / (w as f64);
                let factor = self.sample(u, v);
                pixels[row + x] = ((px as f64) * factor).round().clamp(1.0, 255.0) as u8;
            }
        }
        RleLayer::encode(layer.width, layer.height, &pixels)
    }
}

/// Generates a checkerboard LCD screen diagnostic test mask (`cell_px x cell_px` squares).
pub fn generate_checkerboard_mask(width: u32, height: u32, cell_px: u32) -> RleLayer {
    let w = width as usize;
    let h = height as usize;
    let c = cell_px.max(1) as usize;
    let mut buf = vec![0u8; w * h];
    for y in 0..h {
        let cy = y / c;
        let row = y * w;
        for x in 0..w {
            let cx = x / c;
            if (cx + cy) % 2 == 0 {
                buf[row + x] = 255;
            }
        }
    }
    RleLayer::encode(width, height, &buf)
}

/// Generates an LCD calibration test PNG with stepped grayscale bars (`10%..100%`).
pub fn generate_grayscale_step_png(width: u32, height: u32, steps: usize) -> Vec<u8> {
    let w = width.max(16) as usize;
    let h = height.max(16) as usize;
    let s = steps.max(2);
    let mut buf = vec![0u8; w * h];
    for y in 0..h {
        let row = y * w;
        for x in 0..w {
            let band = (x * s) / w;
            let val = (((band + 1) as f64 / s as f64) * 255.0).round().clamp(0.0, 255.0) as u8;
            buf[row + x] = val;
        }
    }
    encode_grayscale_png(width, height, &buf)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uniformity_grid_and_checkerboard_patterns() {
        let grid = UniformityGrid::radial_compensation(5, 5, 0.2);
        assert!((grid.sample(0.5, 0.5) - 1.0).abs() < 1e-9);
        assert!((grid.sample(0.0, 0.0) - 1.2).abs() < 1e-9);

        let cb = generate_checkerboard_mask(64, 64, 8);
        assert_eq!(cb.lit_pixels, 64 * 64 / 2);

        let png = generate_grayscale_step_png(100, 40, 5);
        assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
    }
}
