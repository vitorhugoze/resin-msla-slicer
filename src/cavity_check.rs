//! Hollow cavity connectivity and drainage verification for Resin MSLA / DLP:
//! 3D flood-fill on `VoxelVolume` to verify that internal hollow cavities are
//! connected to at least one drain hole or exterior opening.

use crate::hollowing::VoxelVolume;
use std::collections::VecDeque;

/// Result of checking 3D cavity connectivity inside a hollowed `VoxelVolume`.
#[derive(Debug, Clone, Default)]
pub struct CavityConnectivityReport {
    pub total_empty_voxels: usize,
    pub exterior_connected_voxels: usize,
    pub trapped_cavity_voxels: usize,
    pub trapped_cavity_count: usize,
    pub is_fully_drained: bool,
}

/// Performs a 6-connected 3D BFS flood-fill starting from the bounding box exterior
/// of `vol` to identify any enclosed hollow cavities that lack a drain path.
pub fn check_cavity_drainage(vol: &VoxelVolume) -> CavityConnectivityReport {
    let nx = vol.nx;
    let ny = vol.ny;
    let nz = vol.nz;
    let total = nx * ny * nz;
    if total == 0 {
        return CavityConnectivityReport::default();
    }

    let mut visited = vec![false; total];
    let mut queue = VecDeque::new();

    // Seed flood-fill from all empty boundary voxels on the 6 faces of the grid.
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                let on_boundary =
                    x == 0 || y == 0 || z == 0 || x == nx - 1 || y == ny - 1 || z == nz - 1;
                if on_boundary && vol.get(x, y, z) == 0 {
                    let idx = vol.idx(x, y, z);
                    if !visited[idx] {
                        visited[idx] = true;
                        queue.push_back((x, y, z));
                    }
                }
            }
        }
    }

    let mut exterior_empty = 0usize;
    while let Some((x, y, z)) = queue.pop_front() {
        exterior_empty += 1;
        let neighbors = [
            (x.wrapping_sub(1), y, z, x > 0),
            (x + 1, y, z, x + 1 < nx),
            (x, y.wrapping_sub(1), z, y > 0),
            (x, y + 1, z, y + 1 < ny),
            (x, y, z.wrapping_sub(1), z > 0),
            (x, y, z + 1, z + 1 < nz),
        ];
        for (nx_i, ny_i, nz_i, valid) in neighbors {
            if !valid {
                continue;
            }
            if vol.get(nx_i, ny_i, nz_i) == 0 {
                let n_idx = vol.idx(nx_i, ny_i, nz_i);
                if !visited[n_idx] {
                    visited[n_idx] = true;
                    queue.push_back((nx_i, ny_i, nz_i));
                }
            }
        }
    }

    // Count remaining unvisited empty voxels (trapped interior pockets).
    let mut trapped_voxels = 0usize;
    let mut trapped_components = 0usize;

    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                let idx = vol.idx(x, y, z);
                if vol.get(x, y, z) == 0 && !visited[idx] {
                    trapped_components += 1;
                    visited[idx] = true;
                    queue.push_back((x, y, z));
                    while let Some((cx, cy, cz)) = queue.pop_front() {
                        trapped_voxels += 1;
                        let neighbors = [
                            (cx.wrapping_sub(1), cy, cz, cx > 0),
                            (cx + 1, cy, cz, cx + 1 < nx),
                            (cx, cy.wrapping_sub(1), cz, cy > 0),
                            (cx, cy + 1, cz, cy + 1 < ny),
                            (cx, cy, cz.wrapping_sub(1), cz > 0),
                            (cx, cy, cz + 1, cz + 1 < nz),
                        ];
                        for (nx_i, ny_i, nz_i, valid) in neighbors {
                            if !valid {
                                continue;
                            }
                            if vol.get(nx_i, ny_i, nz_i) == 0 {
                                let n_idx = vol.idx(nx_i, ny_i, nz_i);
                                if !visited[n_idx] {
                                    visited[n_idx] = true;
                                    queue.push_back((nx_i, ny_i, nz_i));
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    CavityConnectivityReport {
        total_empty_voxels: exterior_empty + trapped_voxels,
        exterior_connected_voxels: exterior_empty,
        trapped_cavity_voxels: trapped_voxels,
        trapped_cavity_count: trapped_components,
        is_fully_drained: trapped_voxels == 0,
    }
}

/// Computes the total internal volume (mm^3) of trapped cavities.
pub fn trapped_cavity_volume_mm3(vol: &VoxelVolume, report: &CavityConnectivityReport) -> f64 {
    (report.trapped_cavity_voxels as f64) * vol.voxel_size.powi(3)
}

/// Computes the drained empty volume (mm^3) connected to the exterior.
pub fn drained_empty_volume_mm3(vol: &VoxelVolume, report: &CavityConnectivityReport) -> f64 {
    (report.exterior_connected_voxels as f64) * vol.voxel_size.powi(3)
}

/// Formats a human-readable summary of cavity drainage verification.
pub fn format_cavity_summary(vol: &VoxelVolume, report: &CavityConnectivityReport) -> String {
    format!(
        "Drained: {} | Trapped pockets: {} ({:.2} mm^3) | Exterior empty: {:.2} mm^3",
        report.is_fully_drained,
        report.trapped_cavity_count,
        trapped_cavity_volume_mm3(vol, report),
        drained_empty_volume_mm3(vol, report)
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hollowing::{hollow_mesh_to_voxels, DrainHole, HollowConfig};
    use crate::mesh::Mesh;

    #[test]
    fn sealed_hollow_box_has_trapped_cavity_and_drain_hole_opens_it() {
        let cube = Mesh::primitive_box("cube", 16.0, 16.0, 16.0);

        let sealed_cfg = HollowConfig {
            enabled: true,
            wall_thickness_mm: 2.0,
            voxel_size_mm: 0.8,
            ..Default::default()
        };
        let (sealed_vol, _) = hollow_mesh_to_voxels(&cube, &sealed_cfg);
        let sealed_rep = check_cavity_drainage(&sealed_vol);
        assert!(!sealed_rep.is_fully_drained);
        assert_eq!(sealed_rep.trapped_cavity_count, 1);
        assert!(trapped_cavity_volume_mm3(&sealed_vol, &sealed_rep) > 0.0);

        let drained_cfg = HollowConfig {
            enabled: true,
            wall_thickness_mm: 2.0,
            voxel_size_mm: 0.8,
            drain_holes: vec![DrainHole::vertical(0.0, 0.0, -1.0, 5.0, 2.5)],
            ..Default::default()
        };
        let (drained_vol, _) = hollow_mesh_to_voxels(&cube, &drained_cfg);
        let drained_rep = check_cavity_drainage(&drained_vol);
        assert!(drained_rep.is_fully_drained);
        assert_eq!(drained_rep.trapped_cavity_count, 0);
        assert!(drained_empty_volume_mm3(&drained_vol, &drained_rep) > 0.0);
        let summary = format_cavity_summary(&drained_vol, &drained_rep);
        assert!(summary.contains("Drained: true"));
    }
}
