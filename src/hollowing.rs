//! 3D Voxel hollowing, internal lattice infill, and drain-hole CSG subtraction
//! for Resin MSLA / DLP 3D printing.

use crate::math::{Aabb3, Vec3};
use crate::mesh::{Mesh, Triangle};

/// Cylindrical drain hole specification in millimeter coordinates.
#[derive(Debug, Clone, Copy)]
pub struct DrainHole {
    pub start: Vec3,
    pub end: Vec3,
    pub radius_mm: f64,
}

impl DrainHole {
    /// Creates a vertical drain hole centered at `(x, y)` from `z_min` to `z_max`.
    pub fn vertical(x: f64, y: f64, z_min: f64, z_max: f64, radius_mm: f64) -> Self {
        Self {
            start: Vec3::new(x, y, z_min),
            end: Vec3::new(x, y, z_max),
            radius_mm,
        }
    }

    /// Returns `true` if point `p` lies inside this cylindrical drain hole.
    pub fn contains(&self, p: Vec3) -> bool {
        let axis = self.end - self.start;
        let len_sq = axis.length_sq();
        if len_sq < 1e-12 {
            return false;
        }
        let t = (p - self.start).dot(axis) / len_sq;
        if !(0.0..=1.0).contains(&t) {
            return false;
        }
        let proj = self.start + axis * t;
        p.distance(proj) <= self.radius_mm
    }
}

/// Internal infill pattern inside hollowed resin models.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HollowInfill {
    None,
    Grid3D,
}

impl Default for HollowInfill {
    fn default() -> Self {
        Self::None
    }
}

/// Configuration for 3D voxel hollowing.
#[derive(Debug, Clone)]
pub struct HollowConfig {
    pub enabled: bool,
    /// Target shell wall thickness in mm (typical MSLA: 1.5 - 3.0 mm).
    pub wall_thickness_mm: f64,
    /// Voxel resolution in mm (smaller = higher accuracy, more RAM).
    pub voxel_size_mm: f64,
    /// Optional internal infill lattice inside the hollowed cavity.
    pub infill: HollowInfill,
    /// Spacing between internal infill struts (mm).
    pub infill_spacing_mm: f64,
    /// Drain holes to bore through the outer shell.
    pub drain_holes: Vec<DrainHole>,
}

impl Default for HollowConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            wall_thickness_mm: 2.0,
            voxel_size_mm: 0.4,
            infill: HollowInfill::None,
            infill_spacing_mm: 6.0,
            drain_holes: Vec::new(),
        }
    }
}

/// 3D Voxel grid storing binary solid occupancy after hollowing & drain holes.
#[derive(Debug, Clone)]
pub struct VoxelVolume {
    pub origin: Vec3,
    pub voxel_size: f64,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    /// Occupancy grid (`1` = solid resin, `0` = empty/hollow).
    pub data: Vec<u8>,
}

impl VoxelVolume {
    #[inline]
    pub fn idx(&self, x: usize, y: usize, z: usize) -> usize {
        (z * self.ny + y) * self.nx + x
    }

    #[inline]
    pub fn get(&self, x: usize, y: usize, z: usize) -> u8 {
        self.data[self.idx(x, y, z)]
    }

    #[inline]
    pub fn set(&mut self, x: usize, y: usize, z: usize, val: u8) {
        let i = self.idx(x, y, z);
        self.data[i] = val;
    }

    /// World-space center of voxel `(x, y, z)`.
    #[inline]
    pub fn voxel_center(&self, x: usize, y: usize, z: usize) -> Vec3 {
        Vec3::new(
            self.origin.x + (x as f64 + 0.5) * self.voxel_size,
            self.origin.y + (y as f64 + 0.5) * self.voxel_size,
            self.origin.z + (z as f64 + 0.5) * self.voxel_size,
        )
    }

    /// Counts solid voxels.
    pub fn solid_voxel_count(&self) -> usize {
        self.data.iter().filter(|&&v| v != 0).count()
    }

    /// Solid volume in mm^3.
    pub fn solid_volume_mm3(&self) -> f64 {
        (self.solid_voxel_count() as f64) * self.voxel_size.powi(3)
    }

    /// Samples whether world XY point `(wx, wy)` at height `z_mm` is solid inside the voxel grid.
    pub fn sample_solid_at(&self, wx: f64, wy: f64, z_mm: f64) -> bool {
        let ix = ((wx - self.origin.x) / self.voxel_size).floor() as isize;
        let iy = ((wy - self.origin.y) / self.voxel_size).floor() as isize;
        let iz = ((z_mm - self.origin.z) / self.voxel_size).floor() as isize;
        if ix < 0
            || iy < 0
            || iz < 0
            || ix >= self.nx as isize
            || iy >= self.ny as isize
            || iz >= self.nz as isize
        {
            return false;
        }
        self.get(ix as usize, iy as usize, iz as usize) != 0
    }
}

/// Statistics returned after hollowing a mesh.
#[derive(Debug, Clone, Default)]
pub struct HollowReport {
    pub original_volume_mm3: f64,
    pub hollowed_volume_mm3: f64,
    pub resin_saved_percent: f64,
    pub grid_dims: (usize, usize, usize),
}

/// Voxelizes `mesh`, computes a 3D Chamfer distance transform from the exterior,
/// hollows out the interior deeper than `config.wall_thickness_mm`, applies optional
/// internal infill, and subtracts all `config.drain_holes`.
pub fn hollow_mesh_to_voxels(mesh: &Mesh, config: &HollowConfig) -> (VoxelVolume, HollowReport) {
    let b = mesh.bounds();
    let vs = config.voxel_size_mm.max(0.1);
    let pad = vs * 2.0;
    let padded = Aabb3::new(
        Vec3::new(b.min.x - pad, b.min.y - pad, b.min.z - pad),
        Vec3::new(b.max.x + pad, b.max.y + pad, b.max.z + pad),
    );
    let sz = padded.size();
    let nx = ((sz.x / vs).ceil() as usize).clamp(3, 512);
    let ny = ((sz.y / vs).ceil() as usize).clamp(3, 512);
    let nz = ((sz.z / vs).ceil() as usize).clamp(3, 512);

    let mut vol = VoxelVolume {
        origin: padded.min,
        voxel_size: vs,
        nx,
        ny,
        nz,
        data: vec![0u8; nx * ny * nz],
    };

    // Step 1: Z-ray parity voxelization for each (x, y) column.
    // Small irrational jitter avoids hitting shared triangle edges/diagonals twice.
    let mut z_hits: Vec<f64> = Vec::with_capacity(16);
    for iy in 0..ny {
        let wy = vol.origin.y + (iy as f64 + 0.5) * vs + 1.37e-5;
        for ix in 0..nx {
            let wx = vol.origin.x + (ix as f64 + 0.5) * vs + 1.13e-5;
            z_hits.clear();
            for tri in &mesh.triangles {
                if let Some(z) = ray_z_triangle(wx, wy, tri) {
                    z_hits.push(z);
                }
            }
            if z_hits.len() < 2 {
                continue;
            }
            z_hits.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            // Pairwise even-odd intervals.
            for pair in z_hits.chunks_exact(2) {
                let z0 = (((pair[0] - vol.origin.z) / vs).ceil() as isize).clamp(0, nz as isize - 1)
                    as usize;
                let z1 = (((pair[1] - vol.origin.z) / vs).floor() as isize).clamp(0, nz as isize - 1)
                    as usize;
                for iz in z0..=z1 {
                    vol.set(ix, iy, iz, 1);
                }
            }
        }
    }

    let orig_vol = vol.solid_volume_mm3();

    // Step 2: Two-pass 3D Chamfer distance transform (3-4-5 metric scaled by 1/3).
    // Empty voxels have distance 0; solid voxels start at INF.
    let inf = u32::MAX / 4;
    let mut dist = vec![0u32; nx * ny * nz];
    for (i, &occ) in vol.data.iter().enumerate() {
        if occ != 0 {
            dist[i] = inf;
        }
    }

    // Forward pass.
    for z in 1..(nz - 1) {
        for y in 1..(ny - 1) {
            for x in 1..(nx - 1) {
                let i = vol.idx(x, y, z);
                if dist[i] == 0 {
                    continue;
                }
                let mut d = dist[i];
                d = d.min(dist[vol.idx(x - 1, y, z)] + 3);
                d = d.min(dist[vol.idx(x, y - 1, z)] + 3);
                d = d.min(dist[vol.idx(x, y, z - 1)] + 3);
                d = d.min(dist[vol.idx(x - 1, y - 1, z)] + 4);
                d = d.min(dist[vol.idx(x + 1, y - 1, z)] + 4);
                d = d.min(dist[vol.idx(x - 1, y, z - 1)] + 4);
                d = d.min(dist[vol.idx(x + 1, y, z - 1)] + 4);
                d = d.min(dist[vol.idx(x, y - 1, z - 1)] + 4);
                d = d.min(dist[vol.idx(x, y + 1, z - 1)] + 4);
                dist[i] = d;
            }
        }
    }

    // Backward pass.
    for z in (1..(nz - 1)).rev() {
        for y in (1..(ny - 1)).rev() {
            for x in (1..(nx - 1)).rev() {
                let i = vol.idx(x, y, z);
                if dist[i] == 0 {
                    continue;
                }
                let mut d = dist[i];
                d = d.min(dist[vol.idx(x + 1, y, z)] + 3);
                d = d.min(dist[vol.idx(x, y + 1, z)] + 3);
                d = d.min(dist[vol.idx(x, y, z + 1)] + 3);
                d = d.min(dist[vol.idx(x + 1, y + 1, z)] + 4);
                d = d.min(dist[vol.idx(x - 1, y + 1, z)] + 4);
                d = d.min(dist[vol.idx(x + 1, y, z + 1)] + 4);
                d = d.min(dist[vol.idx(x - 1, y, z + 1)] + 4);
                d = d.min(dist[vol.idx(x, y + 1, z + 1)] + 4);
                d = d.min(dist[vol.idx(x, y - 1, z + 1)] + 4);
                dist[i] = d;
            }
        }
    }

    // Step 3: Keep only shell voxels within `wall_thickness_mm`, plus optional infill.
    let wall_thresh = ((config.wall_thickness_mm / vs) * 3.0).round() as u32;
    let infill_period = ((config.infill_spacing_mm / vs).round() as usize).max(3);

    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                let i = vol.idx(x, y, z);
                if vol.data[i] == 0 {
                    continue;
                }
                let is_shell = dist[i] <= wall_thresh;
                let is_infill = match config.infill {
                    HollowInfill::None => false,
                    HollowInfill::Grid3D => {
                        (x % infill_period == 0 && y % infill_period == 0)
                            || (y % infill_period == 0 && z % infill_period == 0)
                            || (x % infill_period == 0 && z % infill_period == 0)
                    }
                };
                if !is_shell && !is_infill {
                    vol.data[i] = 0;
                    continue;
                }

                // Step 4: Subtract drain holes.
                if !config.drain_holes.is_empty() {
                    let pt = vol.voxel_center(x, y, z);
                    if config.drain_holes.iter().any(|h| h.contains(pt)) {
                        vol.data[i] = 0;
                    }
                }
            }
        }
    }

    let hollowed_vol = vol.solid_volume_mm3();
    let saved_pct = if orig_vol > 1e-6 {
        ((orig_vol - hollowed_vol) / orig_vol * 100.0).clamp(0.0, 100.0)
    } else {
        0.0
    };

    let report = HollowReport {
        original_volume_mm3: orig_vol,
        hollowed_volume_mm3: hollowed_vol,
        resin_saved_percent: saved_pct,
        grid_dims: (nx, ny, nz),
    };

    (vol, report)
}

fn ray_z_triangle(px: f64, py: f64, tri: &Triangle) -> Option<f64> {
    let ax = tri.v0.x;
    let ay = tri.v0.y;
    let bx = tri.v1.x;
    let by = tri.v1.y;
    let cx = tri.v2.x;
    let cy = tri.v2.y;

    let denom = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
    if denom.abs() < 1e-12 {
        return None;
    }
    let w0 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / denom;
    let w1 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) / denom;
    let w2 = 1.0 - w0 - w1;
    if w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0 {
        Some(w0 * tri.v0.z + w1 * tri.v1.z + w2 * tri.v2.z)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hollow_box_reduces_volume_and_cuts_drain_hole() {
        let cube = Mesh::primitive_box("big_cube", 20.0, 20.0, 20.0);
        let cfg = HollowConfig {
            enabled: true,
            wall_thickness_mm: 2.0,
            voxel_size_mm: 0.5,
            infill: HollowInfill::None,
            infill_spacing_mm: 6.0,
            drain_holes: vec![DrainHole::vertical(0.0, 0.0, -1.0, 5.0, 2.5)],
        };
        let (vol, rep) = hollow_mesh_to_voxels(&cube, &cfg);
        assert!(rep.resin_saved_percent > 35.0);
        // Center of box should be hollow.
        assert!(!vol.sample_solid_at(0.0, 0.0, 10.0));
        // Drain hole at bottom center (0, 0, 1.0) should be open.
        assert!(!vol.sample_solid_at(0.0, 0.0, 1.0));
        // Solid wall near corner should be solid.
        assert!(vol.sample_solid_at(9.0, 9.0, 10.0));
    }
}
