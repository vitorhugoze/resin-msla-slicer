//! Grayscale edge anti-aliasing and distance-based edge feathering
//! for MSLA / DLP slice masks.

use crate::rasterizer::RleLayer;

/// Anti-aliasing preset for grayscale edge smoothing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AaPreset {
    Off,
    Soft2x,
    Smooth4x,
    Ultra8x,
}

impl AaPreset {
    pub fn radius_px(self) -> usize {
        match self {
            Self::Off => 0,
            Self::Soft2x => 1,
            Self::Smooth4x => 2,
            Self::Ultra8x => 3,
        }
    }
}

/// Applies inward grayscale edge feathering to an `RleLayer`:
/// pixels within `radius_px` of a `0` background pixel receive a smooth
/// linear ramp `[gray_min..255]`, while deep interior pixels stay at `255`.
pub fn apply_inward_edge_feather(
    layer: &RleLayer,
    radius_px: usize,
    gray_min: u8,
) -> RleLayer {
    if radius_px == 0 {
        return layer.clone();
    }
    let w = layer.width as usize;
    let h = layer.height as usize;
    let pixels = layer.decode();
    if w < 3 || h < 3 || pixels.len() < w * h {
        return layer.clone();
    }

    // 2D Manhattan/Chamfer distance from zero pixels.
    let inf = u16::MAX / 4;
    let mut dist = vec![0u16; w * h];
    for (i, &p) in pixels.iter().enumerate() {
        if p > 0 {
            dist[i] = inf;
        }
    }

    for y in 1..(h - 1) {
        let row = y * w;
        for x in 1..(w - 1) {
            if dist[row + x] == 0 {
                continue;
            }
            let d = dist[row + x]
                .min(dist[row + x - 1] + 2)
                .min(dist[row - w + x] + 2)
                .min(dist[row - w + x - 1] + 3)
                .min(dist[row - w + x + 1] + 3);
            dist[row + x] = d;
        }
    }

    for y in (1..(h - 1)).rev() {
        let row = y * w;
        for x in (1..(w - 1)).rev() {
            if dist[row + x] == 0 {
                continue;
            }
            let d = dist[row + x]
                .min(dist[row + x + 1] + 2)
                .min(dist[row + w + x] + 2)
                .min(dist[row + w + x + 1] + 3)
                .min(dist[row + w + x - 1] + 3);
            dist[row + x] = d;
        }
    }

    let max_d = (radius_px as f64) * 2.0;
    let min_g = gray_min as f64;
    let mut out = vec![0u8; w * h];

    for (i, &p) in pixels.iter().enumerate() {
        if p == 0 {
            continue;
        }
        let d = dist[i] as f64;
        if d >= max_d {
            out[i] = p;
        } else {
            let t = (d / max_d).clamp(0.0, 1.0);
            let ramp = min_g + (255.0 - min_g) * t;
            out[i] = ((p as f64) * (ramp / 255.0)).round().clamp(1.0, 255.0) as u8;
        }
    }

    RleLayer::encode(layer.width, layer.height, &out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inward_edge_feather_ramps_border_and_keeps_center_white() {
        let mut img = vec![0u8; 11 * 11];
        for y in 2..9 {
            for x in 2..9 {
                img[y * 11 + x] = 255;
            }
        }
        let rle = RleLayer::encode(11, 11, &img);
        let feathered = apply_inward_edge_feather(&rle, 2, 96);
        let out = feathered.decode();
        // Border of solid square (2,2) should be feathered < 255.
        assert!(out[2 * 11 + 2] < 255);
        assert!(out[2 * 11 + 2] >= 96);
        // Deep center (5,5) should remain 255.
        assert_eq!(out[5 * 11 + 5], 255);
    }
}
