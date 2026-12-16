//! Multi-part LCD build-plate layout and 2D shelf bin packing for Resin MSLA / DLP.

use crate::math::{convex_hull_2d, Aabb2, Mat4, Vec2};
use crate::mesh::{Mesh, Triangle};

/// LCD screen physical dimensions in millimeters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScreenBounds {
    pub width_mm: f64,
    pub depth_mm: f64,
    pub max_z_mm: f64,
}

impl Default for ScreenBounds {
    fn default() -> Self {
        Self {
            width_mm: 218.88,
            depth_mm: 122.904,
            max_z_mm: 220.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct LayoutPlacement {
    pub part_index: usize,
    pub name: String,
    pub center_xy: Vec2,
    pub z_rotation_deg: f64,
    pub footprint: Aabb2,
}

#[derive(Debug, Clone)]
pub struct LayoutConfig {
    pub part_gap_mm: f64,
    pub screen_margin_mm: f64,
    pub allow_90_deg_rotation: bool,
}

impl Default for LayoutConfig {
    fn default() -> Self {
        Self {
            part_gap_mm: 3.0,
            screen_margin_mm: 4.0,
            allow_90_deg_rotation: true,
        }
    }
}

#[derive(Debug, Clone)]
pub struct LayoutResult {
    pub placements: Vec<LayoutPlacement>,
    pub unplaced_indices: Vec<usize>,
    pub screen_utilization: f64,
}

/// Computes the 2D XY convex hull of a mesh.
pub fn mesh_footprint_hull(mesh: &Mesh) -> Vec<Vec2> {
    let mut pts = Vec::with_capacity(mesh.triangles.len() * 3);
    for t in &mesh.triangles {
        pts.push(t.v0.xy());
        pts.push(t.v1.xy());
        pts.push(t.v2.xy());
    }
    convex_hull_2d(&pts)
}

/// Packs multiple parts onto the LCD screen area using Best-Fit Decreasing Height shelf packing.
pub fn layout_parts_on_screen(
    meshes: &[Mesh],
    screen: &ScreenBounds,
    config: &LayoutConfig,
) -> LayoutResult {
    if meshes.is_empty() {
        return LayoutResult {
            placements: Vec::new(),
            unplaced_indices: Vec::new(),
            screen_utilization: 0.0,
        };
    }

    let margin = config.screen_margin_mm.max(0.0);
    let gap = config.part_gap_mm.max(0.0);
    let usable_w = (screen.width_mm - 2.0 * margin).max(1.0);
    let usable_d = (screen.depth_mm - 2.0 * margin).max(1.0);

    struct Item {
        idx: usize,
        name: String,
        rot_deg: f64,
        w: f64,
        d: f64,
    }

    let mut items: Vec<Item> = meshes
        .iter()
        .enumerate()
        .map(|(idx, m)| {
            let hull = mesh_footprint_hull(m);
            let b0 = Aabb2::from_points(&hull);
            let mut w = b0.width();
            let mut d = b0.height();
            let mut rot = 0.0;

            if config.allow_90_deg_rotation {
                let hull_90: Vec<Vec2> = hull
                    .iter()
                    .map(|p| p.rotate(std::f64::consts::FRAC_PI_2))
                    .collect();
                let b90 = Aabb2::from_points(&hull_90);
                // Prefer wider-than-tall orientation to pack neatly on horizontal shelves.
                if b90.height() < d && b90.width() <= usable_w && b90.height() <= usable_d {
                    w = b90.width();
                    d = b90.height();
                    rot = 90.0;
                }
            }

            Item {
                idx,
                name: m.name.clone(),
                rot_deg: rot,
                w,
                d,
            }
        })
        .collect();

    items.sort_by(|a, b| {
        b.d.partial_cmp(&a.d)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| b.w.partial_cmp(&a.w).unwrap_or(std::cmp::Ordering::Equal))
    });

    struct Shelf {
        y: f64,
        h: f64,
        x_cursor: f64,
    }

    let mut shelves: Vec<Shelf> = Vec::new();
    let mut placements = Vec::new();
    let mut unplaced_indices = Vec::new();
    let mut used_area = 0.0;

    for it in items {
        if it.w > usable_w || it.d > usable_d {
            unplaced_indices.push(it.idx);
            continue;
        }

        let mut chosen: Option<Vec2> = None;
        for sh in &mut shelves {
            if it.d <= sh.h + 1e-6 && sh.x_cursor + it.w <= usable_w + 1e-6 {
                let cx = margin + sh.x_cursor + it.w * 0.5;
                let cy = margin + sh.y + it.d * 0.5;
                sh.x_cursor += it.w + gap;
                chosen = Some(Vec2::new(cx, cy));
                break;
            }
        }

        if chosen.is_none() {
            let next_y = shelves.last().map(|s| s.y + s.h + gap).unwrap_or(0.0);
            if next_y + it.d <= usable_d + 1e-6 {
                let cx = margin + it.w * 0.5;
                let cy = margin + next_y + it.d * 0.5;
                shelves.push(Shelf {
                    y: next_y,
                    h: it.d,
                    x_cursor: it.w + gap,
                });
                chosen = Some(Vec2::new(cx, cy));
            }
        }

        match chosen {
            Some(c) => {
                used_area += it.w * it.d;
                let half = Vec2::new(it.w * 0.5, it.d * 0.5);
                placements.push(LayoutPlacement {
                    part_index: it.idx,
                    name: it.name,
                    center_xy: c,
                    z_rotation_deg: it.rot_deg,
                    footprint: Aabb2::new(c - half, c + half),
                });
            }
            None => unplaced_indices.push(it.idx),
        }
    }

    LayoutResult {
        placements,
        unplaced_indices,
        screen_utilization: (used_area / (usable_w * usable_d)).clamp(0.0, 1.0),
    }
}

/// Combines laid-out meshes into a single build-plate `Mesh` seated at `z_elevation`.
pub fn merge_laid_out_meshes(
    meshes: &[Mesh],
    layout: &LayoutResult,
    z_elevation: f64,
) -> Mesh {
    let mut tris: Vec<Triangle> = Vec::new();
    for p in &layout.placements {
        if let Some(m) = meshes.get(p.part_index) {
            let mut copy = m.clone();
            copy.transform(&Mat4::rotation_z(p.z_rotation_deg.to_radians()));
            copy.place_on_plate(p.center_xy.x, p.center_xy.y, z_elevation);
            tris.extend(copy.triangles);
        }
    }
    Mesh::new("plate_layout", tris)
}

/// Checks for overlapping placement footprints.
pub fn has_layout_overlaps(placements: &[LayoutPlacement]) -> bool {
    for i in 0..placements.len() {
        for j in (i + 1)..placements.len() {
            if placements[i].footprint.intersects(&placements[j].footprint) {
                return true;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pack_multiple_parts_on_lcd_screen() {
        let screen = ScreenBounds::default();
        let parts = vec![
            Mesh::primitive_box("a", 30.0, 20.0, 10.0),
            Mesh::primitive_box("b", 40.0, 25.0, 12.0),
            Mesh::primitive_box("c", 25.0, 25.0, 15.0),
        ];
        let res = layout_parts_on_screen(&parts, &screen, &LayoutConfig::default());
        assert_eq!(res.placements.len(), 3);
        assert!(res.unplaced_indices.is_empty());
        assert!(!has_layout_overlaps(&res.placements));
    }
}
