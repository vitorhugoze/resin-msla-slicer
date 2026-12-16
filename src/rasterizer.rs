//! High-resolution scanline polygon rasterizer, NxN Supersampling Anti-Aliasing
//! (SSAA), morphological elephant-foot erosion, voxel-hollowing mask application,
//! and Run-Length Encoded (RLE) 8-bit slice buffers for Resin MSLA / DLP.

use crate::hollowing::VoxelVolume;
use crate::math::Vec2;
use crate::slicer::PolygonWithHoles;

/// Configuration for LCD mask rasterization.
#[derive(Debug, Clone)]
pub struct RasterConfig {
    pub width_px: u32,
    pub height_px: u32,
    /// Physical LCD width in mm.
    pub screen_width_mm: f64,
    /// Physical LCD depth in mm.
    pub screen_depth_mm: f64,
    /// Supersampling factor per axis (1 = binary, 2 = 4-level AA, 4 = 16-level AA, 8 = 64-level AA).
    pub ssaa_level: u8,
    /// Number of bottom layers to apply elephant-foot erosion to.
    pub bottom_erosion_layers: usize,
    /// Number of morphological erosion pixels for elephant-foot compensation.
    pub bottom_erosion_px: u8,
    /// Mirror X axis (common for bottom-up MSLA LCDs).
    pub mirror_x: bool,
}

impl Default for RasterConfig {
    fn default() -> Self {
        Self {
            width_px: 3840,
            height_px: 2160,
            screen_width_mm: 218.88,
            screen_depth_mm: 122.904,
            ssaa_level: 2,
            bottom_erosion_layers: 4,
            bottom_erosion_px: 1,
            mirror_x: true,
        }
    }
}

/// A compact Run-Length Encoded (RLE) 8-bit grayscale slice image.
/// Each run `(value, count)` represents `count` consecutive pixels of intensity `value`.
#[derive(Debug, Clone)]
pub struct RleLayer {
    pub width: u32,
    pub height: u32,
    pub runs: Vec<(u8, u32)>,
    pub lit_pixels: u64,
}

impl RleLayer {
    /// Encodes a flat `width * height` grayscale buffer into RLE runs.
    pub fn encode(width: u32, height: u32, pixels: &[u8]) -> Self {
        let mut runs = Vec::new();
        let mut lit_pixels = 0u64;
        if pixels.is_empty() {
            return Self {
                width,
                height,
                runs,
                lit_pixels,
            };
        }

        let mut cur_val = pixels[0];
        let mut cur_len = 1u32;
        if cur_val > 0 {
            lit_pixels += 1;
        }

        for &px in &pixels[1..] {
            if px > 0 {
                lit_pixels += 1;
            }
            if px == cur_val && cur_len < u32::MAX {
                cur_len += 1;
            } else {
                runs.push((cur_val, cur_len));
                cur_val = px;
                cur_len = 1;
            }
        }
        runs.push((cur_val, cur_len));

        Self {
            width,
            height,
            runs,
            lit_pixels,
        }
    }

    /// Decodes the RLE runs back into a flat `width * height` grayscale buffer.
    pub fn decode(&self) -> Vec<u8> {
        let total = (self.width as usize) * (self.height as usize);
        let mut out = Vec::with_capacity(total);
        for &(val, count) in &self.runs {
            out.resize(out.len() + count as usize, val);
        }
        out.resize(total, 0);
        out
    }

    /// Returns the number of RLE runs.
    pub fn run_count(&self) -> usize {
        self.runs.len()
    }

    /// Estimated exposed area in mm^2 given pixel dimensions.
    pub fn exposed_area_mm2(&self, pixel_w_mm: f64, pixel_h_mm: f64) -> f64 {
        (self.lit_pixels as f64) * pixel_w_mm * pixel_h_mm
    }
}

/// Rasterizes part regions and support regions at `z_mm` into a grayscale `RleLayer`,
/// optionally applying a 3D `VoxelVolume` hollowing mask and bottom-layer erosion.
pub fn rasterize_layer(
    layer_index: usize,
    z_mm: f64,
    part_regions: &[PolygonWithHoles],
    support_regions: &[PolygonWithHoles],
    voxel_mask: Option<&VoxelVolume>,
    config: &RasterConfig,
) -> RleLayer {
    let w = config.width_px as usize;
    let h = config.height_px as usize;
    let mut buf = vec![0u8; w * h];

    let ssaa = (config.ssaa_level as usize).clamp(1, 8);
    let px_per_mm_x = (w as f64) / config.screen_width_mm.max(1.0);
    let px_per_mm_y = (h as f64) / config.screen_depth_mm.max(1.0);

    // 1. Rasterize part regions (with optional hollowing voxel mask).
    if !part_regions.is_empty() {
        rasterize_regions_into(
            part_regions,
            &mut buf,
            w,
            h,
            px_per_mm_x,
            px_per_mm_y,
            ssaa,
            config.mirror_x,
        );

        if let Some(vox) = voxel_mask {
            let inv_px_x = config.screen_width_mm / (w as f64);
            let inv_px_y = config.screen_depth_mm / (h as f64);
            for y in 0..h {
                let wy = (y as f64 + 0.5) * inv_px_y;
                let row_off = y * w;
                for x in 0..w {
                    if buf[row_off + x] == 0 {
                        continue;
                    }
                    let wx_raw = (x as f64 + 0.5) * inv_px_x;
                    let wx = if config.mirror_x {
                        config.screen_width_mm - wx_raw
                    } else {
                        wx_raw
                    };
                    if !vox.sample_solid_at(wx, wy, z_mm) {
                        buf[row_off + x] = 0;
                    }
                }
            }
        }

        // Apply elephant-foot morphological erosion to bottom layers of the part.
        if layer_index < config.bottom_erosion_layers && config.bottom_erosion_px > 0 {
            buf = erode_grayscale(&buf, w, h, config.bottom_erosion_px as usize);
        }
    }

    // 2. Rasterize support regions on top (supports are not eroded or hollowed).
    if !support_regions.is_empty() {
        let mut sup_buf = vec![0u8; w * h];
        rasterize_regions_into(
            support_regions,
            &mut sup_buf,
            w,
            h,
            px_per_mm_x,
            px_per_mm_y,
            ssaa.min(2),
            config.mirror_x,
        );
        for (dst, &src) in buf.iter_mut().zip(sup_buf.iter()) {
            if src > *dst {
                *dst = src;
            }
        }
    }

    RleLayer::encode(config.width_px, config.height_px, &buf)
}

/// Scanline polygon rasterizer with `ssaa x ssaa` sub-pixel supersampling.
#[allow(clippy::too_many_arguments)]
fn rasterize_regions_into(
    regions: &[PolygonWithHoles],
    buf: &mut [u8],
    w: usize,
    h: usize,
    px_per_mm_x: f64,
    px_per_mm_y: f64,
    ssaa: usize,
    mirror_x: bool,
) {
    let mut all_loops: Vec<Vec<Vec2>> = Vec::new();
    let mut min_y_px = h;
    let mut max_y_px = 0usize;

    for reg in regions {
        let outer_px = to_pixel_loop(&reg.outer.points, w, px_per_mm_x, px_per_mm_y, mirror_x);
        update_y_span(&outer_px, h, &mut min_y_px, &mut max_y_px);
        all_loops.push(outer_px);
        for hole in &reg.holes {
            let hole_px = to_pixel_loop(&hole.points, w, px_per_mm_x, px_per_mm_y, mirror_x);
            update_y_span(&hole_px, h, &mut min_y_px, &mut max_y_px);
            all_loops.push(hole_px);
        }
    }

    if min_y_px > max_y_px {
        return;
    }

    let total_sub = (ssaa * ssaa) as f64;
    let mut crossings: Vec<f64> = Vec::with_capacity(32);
    let mut row_accum: Vec<u16> = vec![0; w];

    for py in min_y_px..=max_y_px {
        row_accum.fill(0);

        for sy in 0..ssaa {
            let y_sample = (py as f64) + ((sy as f64) + 0.5) / (ssaa as f64);
            crossings.clear();

            for lp in &all_loops {
                let n = lp.len();
                for i in 0..n {
                    let a = lp[i];
                    let b = lp[(i + 1) % n];
                    if (a.y <= y_sample && b.y > y_sample) || (b.y <= y_sample && a.y > y_sample) {
                        let t = (y_sample - a.y) / (b.y - a.y);
                        crossings.push(a.x + t * (b.x - a.x));
                    }
                }
            }

            crossings.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));

            for pair in crossings.chunks_exact(2) {
                let x0 = pair[0];
                let x1 = pair[1];
                if x1 <= 0.0 || x0 >= w as f64 {
                    continue;
                }
                let px_start = (x0.floor() as isize).clamp(0, w as isize - 1) as usize;
                let px_end = (x1.ceil() as isize).clamp(0, w as isize - 1) as usize;

                if ssaa == 1 {
                    for acc in &mut row_accum[px_start..=px_end] {
                        // For ssaa=1, test pixel center.
                        *acc += 1;
                    }
                    // Fix endpoints for exact pixel-center coverage.
                    if x0 > (px_start as f64) + 0.5 && row_accum[px_start] > 0 {
                        row_accum[px_start] -= 1;
                    }
                    if x1 < (px_end as f64) + 0.5 && row_accum[px_end] > 0 {
                        row_accum[px_end] -= 1;
                    }
                } else {
                    for px in px_start..=px_end {
                        let mut hits = 0u16;
                        for sx in 0..ssaa {
                            let x_sample = (px as f64) + ((sx as f64) + 0.5) / (ssaa as f64);
                            if x_sample >= x0 && x_sample <= x1 {
                                hits += 1;
                            }
                        }
                        row_accum[px] += hits;
                    }
                }
            }
        }

        let row_off = py * w;
        for (x, &cnt) in row_accum.iter().enumerate() {
            if cnt > 0 {
                let val = (((cnt as f64) / total_sub) * 255.0).round().clamp(0.0, 255.0) as u8;
                if val > buf[row_off + x] {
                    buf[row_off + x] = val;
                }
            }
        }
    }
}

fn to_pixel_loop(
    pts: &[Vec2],
    w: usize,
    px_per_mm_x: f64,
    px_per_mm_y: f64,
    mirror_x: bool,
) -> Vec<Vec2> {
    pts.iter()
        .map(|p| {
            let x = if mirror_x {
                (w as f64) - p.x * px_per_mm_x
            } else {
                p.x * px_per_mm_x
            };
            Vec2::new(x, p.y * px_per_mm_y)
        })
        .collect()
}

fn update_y_span(lp: &[Vec2], h: usize, min_y: &mut usize, max_y: &mut usize) {
    for p in lp {
        let y_lo = (p.y.floor() as isize).clamp(0, h as isize - 1) as usize;
        let y_hi = (p.y.ceil() as isize).clamp(0, h as isize - 1) as usize;
        *min_y = (*min_y).min(y_lo);
        *max_y = (*max_y).max(y_hi);
    }
}

/// Applies 4-connected morphological erosion of `radius` pixels to an 8-bit image
/// for bottom-layer elephant-foot compensation.
pub fn erode_grayscale(src: &[u8], w: usize, h: usize, radius: usize) -> Vec<u8> {
    if radius == 0 || w < 3 || h < 3 {
        return src.to_vec();
    }
    let mut current = src.to_vec();
    let mut next = vec![0u8; w * h];

    for _ in 0..radius {
        next.fill(0);
        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let c = current[row + x];
                if c == 0 {
                    continue;
                }
                let m = c
                    .min(current[row + x - 1])
                    .min(current[row + x + 1])
                    .min(current[row - w + x])
                    .min(current[row + w + x]);
                next[row + x] = m;
            }
        }
        std::mem::swap(&mut current, &mut next);
    }

    current
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::slicer::Contour;

    #[test]
    fn rle_encode_decode_round_trip() {
        let img = vec![0, 0, 255, 255, 255, 128, 0, 0, 0, 0];
        let rle = RleLayer::encode(5, 2, &img);
        assert_eq!(rle.run_count(), 4);
        assert_eq!(rle.lit_pixels, 4);
        assert_eq!(rle.decode(), img);
    }

    #[test]
    fn rasterize_square_with_hole_and_ssaa() {
        let outer = Contour::from_points(
            vec![
                Vec2::new(10.0, 10.0),
                Vec2::new(30.0, 10.0),
                Vec2::new(30.0, 30.0),
                Vec2::new(10.0, 30.0),
            ],
            false,
        );
        let hole = Contour::from_points(
            vec![
                Vec2::new(15.0, 15.0),
                Vec2::new(15.0, 25.0),
                Vec2::new(25.0, 25.0),
                Vec2::new(25.0, 15.0),
            ],
            true,
        );
        let reg = PolygonWithHoles {
            outer,
            holes: vec![hole],
        };

        let cfg = RasterConfig {
            width_px: 400,
            height_px: 400,
            screen_width_mm: 40.0,
            screen_depth_mm: 40.0,
            ssaa_level: 2,
            bottom_erosion_layers: 0,
            bottom_erosion_px: 0,
            mirror_x: false,
        };

        let rle = rasterize_layer(0, 1.0, &[reg], &[], None, &cfg);
        // Expected area = 20*20 - 10*10 = 300 mm^2; pixel area = 0.01 mm^2 -> ~30,000 px.
        let area = rle.exposed_area_mm2(0.1, 0.1);
        assert!((area - 300.0).abs() < 8.0);
    }
}
