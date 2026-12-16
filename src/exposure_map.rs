//! LCD mask grayscale histogram, edge/interior pixel classification,
//! and separable 3x3 box/Gaussian anti-aliasing filter helpers.

use crate::rasterizer::RleLayer;

/// Intensity distribution statistics for an 8-bit grayscale slice mask.
#[derive(Debug, Clone, Default)]
pub struct MaskHistogram {
    pub total_pixels: u64,
    pub zero_pixels: u64,
    pub full_white_pixels: u64,
    pub anti_aliased_gray_pixels: u64,
    /// 16-bin histogram (each bin covers 16 intensity levels: 0..15, 16..31, ..., 240..255).
    pub bins: [u64; 16],
}

/// Computes intensity distribution metrics for an `RleLayer`.
pub fn compute_mask_histogram(layer: &RleLayer) -> MaskHistogram {
    let mut hist = MaskHistogram::default();
    for &(val, count) in &layer.runs {
        let c = count as u64;
        hist.total_pixels += c;
        if val == 0 {
            hist.zero_pixels += c;
        } else if val == 255 {
            hist.full_white_pixels += c;
        } else {
            hist.anti_aliased_gray_pixels += c;
        }
        hist.bins[(val as usize) >> 4] += c;
    }
    hist
}

/// Applies a separable 3x3 Gaussian-like blur `[1, 2, 1] / 4` to an 8-bit grayscale
/// buffer to soften sharp binary edges.
pub fn blur_3x3_grayscale(src: &[u8], w: usize, h: usize) -> Vec<u8> {
    if w < 3 || h < 3 || src.len() < w * h {
        return src.to_vec();
    }
    let mut horiz = vec![0u8; w * h];
    for y in 0..h {
        let row = y * w;
        horiz[row] = src[row];
        horiz[row + w - 1] = src[row + w - 1];
        for x in 1..(w - 1) {
            let v = (src[row + x - 1] as u16)
                + 2 * (src[row + x] as u16)
                + (src[row + x + 1] as u16);
            horiz[row + x] = (v >> 2) as u8;
        }
    }

    let mut out = vec![0u8; w * h];
    out[..w].copy_from_slice(&horiz[..w]);
    out[((h - 1) * w)..(h * w)].copy_from_slice(&horiz[((h - 1) * w)..(h * w)]);

    for y in 1..(h - 1) {
        let row = y * w;
        for x in 0..w {
            let v = (horiz[row - w + x] as u16)
                + 2 * (horiz[row + x] as u16)
                + (horiz[row + w + x] as u16);
            out[row + x] = (v >> 2) as u8;
        }
    }
    out
}

/// Counts boundary (edge) pixels where a lit pixel borders an unlit (`0`) pixel.
pub fn count_perimeter_pixels(pixels: &[u8], w: usize, h: usize) -> u64 {
    if w < 3 || h < 3 || pixels.len() < w * h {
        return 0;
    }
    let mut edges = 0u64;
    for y in 1..(h - 1) {
        let row = y * w;
        for x in 1..(w - 1) {
            if pixels[row + x] == 0 {
                continue;
            }
            if pixels[row + x - 1] == 0
                || pixels[row + x + 1] == 0
                || pixels[row - w + x] == 0
                || pixels[row + w + x] == 0
            {
                edges += 1;
            }
        }
    }
    edges
}

/// Applies gamma/brightness scaling to non-zero pixels in an `RleLayer`.
pub fn scale_gray_levels(layer: &RleLayer, factor: f64) -> RleLayer {
    let f = factor.clamp(0.0, 2.0);
    let runs: Vec<(u8, u32)> = layer
        .runs
        .iter()
        .map(|&(v, c)| {
            let nv = if v == 0 {
                0
            } else {
                ((v as f64) * f).round().clamp(1.0, 255.0) as u8
            };
            (nv, c)
        })
        .collect();

    RleLayer {
        width: layer.width,
        height: layer.height,
        runs,
        lit_pixels: layer.lit_pixels,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn histogram_and_blur_work_on_sample_mask() {
        let mut img = vec![0u8; 25];
        for y in 1..4 {
            for x in 1..4 {
                img[y * 5 + x] = 255;
            }
        }
        let rle = RleLayer::encode(5, 5, &img);
        let h = compute_mask_histogram(&rle);
        assert_eq!(h.full_white_pixels, 9);
        assert_eq!(h.zero_pixels, 16);
        assert_eq!(count_perimeter_pixels(&img, 5, 5), 8);

        let blurred = blur_3x3_grayscale(&img, 5, 5);
        let b_rle = RleLayer::encode(5, 5, &blurred);
        let bh = compute_mask_histogram(&b_rle);
        assert!(bh.anti_aliased_gray_pixels > 0);
    }
}
