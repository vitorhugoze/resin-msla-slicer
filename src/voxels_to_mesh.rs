//! Voxel-to-surface-mesh extractor for Resin MSLA / DLP:
//! converts a hollowed `VoxelVolume` (including drain holes and internal
//! lattice infill) back into a watertight `Mesh` for STL export or preview.

use crate::hollowing::VoxelVolume;
use crate::math::Vec3;
use crate::mesh::{Mesh, Triangle};

/// Extracts all exposed boundary faces of solid voxels in `vol` into a `Mesh`.
/// Every exposed voxel face is emitted as 2 outward-wound triangles.
pub fn extract_voxel_surface_mesh(name: &str, vol: &VoxelVolume) -> Mesh {
    let mut tris = Vec::new();
    let s = vol.voxel_size;
    let nx = vol.nx;
    let ny = vol.ny;
    let nz = vol.nz;

    let is_solid = |x: isize, y: isize, z: isize| -> bool {
        if x < 0
            || y < 0
            || z < 0
            || x >= nx as isize
            || y >= ny as isize
            || z >= nz as isize
        {
            return false;
        }
        vol.get(x as usize, y as usize, z as usize) != 0
    };

    for z in 0..nz {
        let z0 = vol.origin.z + (z as f64) * s;
        let z1 = z0 + s;
        for y in 0..ny {
            let y0 = vol.origin.y + (y as f64) * s;
            let y1 = y0 + s;
            for x in 0..nx {
                if vol.get(x, y, z) == 0 {
                    continue;
                }
                let x0 = vol.origin.x + (x as f64) * s;
                let x1 = x0 + s;

                let xi = x as isize;
                let yi = y as isize;
                let zi = z as isize;

                // -X face
                if !is_solid(xi - 1, yi, zi) {
                    let p0 = Vec3::new(x0, y0, z0);
                    let p1 = Vec3::new(x0, y0, z1);
                    let p2 = Vec3::new(x0, y1, z1);
                    let p3 = Vec3::new(x0, y1, z0);
                    tris.push(Triangle::new(p0, p2, p1));
                    tris.push(Triangle::new(p0, p3, p2));
                }
                // +X face
                if !is_solid(xi + 1, yi, zi) {
                    let p0 = Vec3::new(x1, y0, z0);
                    let p1 = Vec3::new(x1, y1, z0);
                    let p2 = Vec3::new(x1, y1, z1);
                    let p3 = Vec3::new(x1, y0, z1);
                    tris.push(Triangle::new(p0, p1, p2));
                    tris.push(Triangle::new(p0, p2, p3));
                }
                // -Y face
                if !is_solid(xi, yi - 1, zi) {
                    let p0 = Vec3::new(x0, y0, z0);
                    let p1 = Vec3::new(x1, y0, z0);
                    let p2 = Vec3::new(x1, y0, z1);
                    let p3 = Vec3::new(x0, y0, z1);
                    tris.push(Triangle::new(p0, p1, p2));
                    tris.push(Triangle::new(p0, p2, p3));
                }
                // +Y face
                if !is_solid(xi, yi + 1, zi) {
                    let p0 = Vec3::new(x0, y1, z0);
                    let p1 = Vec3::new(x0, y1, z1);
                    let p2 = Vec3::new(x1, y1, z1);
                    let p3 = Vec3::new(x1, y1, z0);
                    tris.push(Triangle::new(p0, p1, p2));
                    tris.push(Triangle::new(p0, p2, p3));
                }
                // -Z face
                if !is_solid(xi, yi, zi - 1) {
                    let p0 = Vec3::new(x0, y0, z0);
                    let p1 = Vec3::new(x0, y1, z0);
                    let p2 = Vec3::new(x1, y1, z0);
                    let p3 = Vec3::new(x1, y0, z0);
                    tris.push(Triangle::new(p0, p1, p2));
                    tris.push(Triangle::new(p0, p2, p3));
                }
                // +Z face
                if !is_solid(xi, yi, zi + 1) {
                    let p0 = Vec3::new(x0, y0, z1);
                    let p1 = Vec3::new(x1, y0, z1);
                    let p2 = Vec3::new(x1, y1, z1);
                    let p3 = Vec3::new(x0, y1, z1);
                    tris.push(Triangle::new(p0, p1, p2));
                    tris.push(Triangle::new(p0, p2, p3));
                }
            }
        }
    }

    Mesh::new(name, tris)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hollowing::{hollow_mesh_to_voxels, HollowConfig};

    #[test]
    fn extract_hollowed_voxel_mesh_is_watertight() {
        let cube = Mesh::primitive_box("cube", 12.0, 12.0, 12.0);
        let cfg = HollowConfig {
            enabled: true,
            wall_thickness_mm: 2.0,
            voxel_size_mm: 1.0,
            ..Default::default()
        };
        let (vol, _) = hollow_mesh_to_voxels(&cube, &cfg);
        let mut extracted = extract_voxel_surface_mesh("hollow_cube", &vol);
        assert!(!extracted.is_empty());
        let rep = extracted.clean_and_validate(1e-4);
        assert!(rep.is_watertight);
    }
}
