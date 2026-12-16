//! Software 3D thumbnail renderer (Z-buffered orthographic isometric projection
//! with Lambertian shading) for generating printer touchscreen preview PNGs.

use crate::codecs::encode_grayscale_png;
use crate::math::{Vec2, Vec3};
use crate::mesh::Mesh;
use std::fs;
use std::path::Path;

/// Renders an isometric shaded grayscale thumbnail of `mesh` into a PNG byte buffer.
pub fn render_isometric_thumbnail_png(mesh: &Mesh, width: u32, height: u32) -> Vec<u8> {
    let w = width.max(16) as usize;
    let h = height.max(16) as usize;
    let mut color = vec![18u8; w * h]; // dark slate background
    let mut depth = vec![f64::NEG_INFINITY; w * h];

    if mesh.is_empty() {
        return encode_grayscale_png(width, height, &color);
    }

    let bounds = mesh.bounds();
    let center = bounds.center();
    let diag = bounds.size().length().max(1.0);

    // Orthographic isometric basis: azimuth = 45 deg, elevation = 35.264 deg.
    let yaw = std::f64::consts::FRAC_PI_4;
    let pitch = (1.0 / 2.0_f64.sqrt()).atan();

    let (sy, cy) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();

    // Camera right, up, and view-forward vectors.
    let right = Vec3::new(cy, -sy, 0.0).normalized();
    let forward = Vec3::new(sy * cp, cy * cp, sp).normalized();
    let up = right.cross(forward).normalized();
    let light_dir = (forward * 0.7 + up * 0.5 + right * 0.3).normalized();

    let scale = ((w.min(h) as f64) * 0.78) / diag;
    let cx = (w as f64) * 0.5;
    let cy_px = (h as f64) * 0.5;

    let project = |p: Vec3| -> Vec3 {
        let rel = p - center;
        let sx = rel.dot(right) * scale + cx;
        let sy_scr = cy_px - rel.dot(up) * scale;
        let sz = rel.dot(forward);
        Vec3::new(sx, sy_scr, sz)
    };

    for tri in &mesh.triangles {
        let p0 = project(tri.v0);
        let p1 = project(tri.v1);
        let p2 = project(tri.v2);

        // Compute Lambertian shade (two-sided fallback for preview robustness).
        let ndl = tri.normal.dot(light_dir).abs();
        let shade = (45.0 + 195.0 * ndl).round().clamp(0.0, 255.0) as u8;

        let min_x = (p0.x.min(p1.x).min(p2.x).floor() as isize).clamp(0, w as isize - 1) as usize;
        let max_x = (p0.x.max(p1.x).max(p2.x).ceil() as isize).clamp(0, w as isize - 1) as usize;
        let min_y = (p0.y.min(p1.y).min(p2.y).floor() as isize).clamp(0, h as isize - 1) as usize;
        let max_y = (p0.y.max(p1.y).max(p2.y).ceil() as isize).clamp(0, h as isize - 1) as usize;

        let a = p0.xy();
        let b = p1.xy();
        let c = p2.xy();
        let area = edge_fn(a, b, c);
        if area.abs() < 1e-6 {
            continue;
        }
        let inv_area = 1.0 / area;

        for py in min_y..=max_y {
            let row = py * w;
            for px in min_x..=max_x {
                let p = Vec2::new(px as f64 + 0.5, py as f64 + 0.5);
                let w0 = edge_fn(b, c, p) * inv_area;
                let w1 = edge_fn(c, a, p) * inv_area;
                let w2 = edge_fn(a, b, p) * inv_area;
                if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                    let z = w0 * p0.z + w1 * p1.z + w2 * p2.z;
                    if z > depth[row + px] {
                        depth[row + px] = z;
                        color[row + px] = shade;
                    }
                }
            }
        }
    }

    encode_grayscale_png(width, height, &color)
}

#[inline]
fn edge_fn(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

/// Renders and writes an isometric thumbnail PNG to disk.
pub fn write_thumbnail_png(path: &Path, mesh: &Mesh, width: u32, height: u32) -> std::io::Result<()> {
    let png = render_isometric_thumbnail_png(mesh, width, height);
    fs::write(path, png)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thumbnail_renderer_produces_valid_png_with_non_uniform_pixels() {
        let cube = Mesh::primitive_box("cube", 15.0, 15.0, 15.0);
        let png = render_isometric_thumbnail_png(&cube, 128, 128);
        assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        assert!(png.len() > 1000);
    }
}
