//! MSLA / DLP island detection, overhang analysis, skate-beveled raft,
//! tapered support pillars with conical tips, and diagonal cross-bracing.

use crate::math::{polygon_centroid, Aabb2, Vec2, EPSILON};
use crate::mesh::{Mesh, Triangle};
use crate::slicer::{Contour, PolygonWithHoles, SliceLayer};

/// Support pillar thickness preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SupportWeight {
    Light,
    Medium,
    Heavy,
}

impl Default for SupportWeight {
    fn default() -> Self {
        Self::Medium
    }
}

/// Configuration for MSLA resin support generation.
#[derive(Debug, Clone)]
pub struct ResinSupportConfig {
    pub enabled: bool,
    pub weight: SupportWeight,
    /// Elevation of the part above the build plate (mm) to make room for raft + pillars.
    pub z_lift_mm: f64,
    /// Overhang angle threshold from horizontal (degrees).
    pub overhang_angle_deg: f64,
    /// Grid pitch for overhang support pillars (mm).
    pub pillar_spacing_mm: f64,
    /// Pillar shaft radius (mm).
    pub shaft_radius_mm: f64,
    /// Contact tip radius where pillar meets the part (mm).
    pub tip_radius_mm: f64,
    /// Conical tip length (mm).
    pub tip_length_mm: f64,
    /// Generate a beveled skate raft on the build plate.
    pub raft_enabled: bool,
    pub raft_thickness_mm: f64,
    pub raft_margin_mm: f64,
    /// Connect adjacent pillars with diagonal X-braces when height exceeds `brace_min_height_mm`.
    pub bracing_enabled: bool,
    pub brace_radius_mm: f64,
    pub brace_min_height_mm: f64,
}

impl ResinSupportConfig {
    pub fn from_weight(weight: SupportWeight) -> Self {
        match weight {
            SupportWeight::Light => Self {
                weight,
                shaft_radius_mm: 0.45,
                tip_radius_mm: 0.15,
                tip_length_mm: 1.2,
                pillar_spacing_mm: 3.5,
                ..Default::default()
            },
            SupportWeight::Medium => Self::default(),
            SupportWeight::Heavy => Self {
                weight,
                shaft_radius_mm: 0.90,
                tip_radius_mm: 0.35,
                tip_length_mm: 2.0,
                pillar_spacing_mm: 5.0,
                ..Default::default()
            },
        }
    }
}

impl Default for ResinSupportConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            weight: SupportWeight::Medium,
            z_lift_mm: 4.0,
            overhang_angle_deg: 42.0,
            pillar_spacing_mm: 4.0,
            shaft_radius_mm: 0.65,
            tip_radius_mm: 0.25,
            tip_length_mm: 1.5,
            raft_enabled: true,
            raft_thickness_mm: 0.8,
            raft_margin_mm: 3.0,
            bracing_enabled: true,
            brace_radius_mm: 0.30,
            brace_min_height_mm: 5.0,
        }
    }
}

/// An unsupported island detected on a sliced layer.
#[derive(Debug, Clone)]
pub struct DetectedIsland {
    pub layer_index: usize,
    pub z_mm: f64,
    pub centroid: Vec2,
    pub area_mm2: f64,
}

/// A single vertical support pillar with optional conical tip.
#[derive(Debug, Clone)]
pub struct SupportPillar {
    pub xy: Vec2,
    pub z_bottom: f64,
    pub z_top: f64,
    pub shaft_radius: f64,
    pub tip_radius: f64,
    pub tip_length: f64,
}

/// A diagonal bracing strut between two 3D points.
#[derive(Debug, Clone)]
pub struct SupportBrace {
    pub a_xy: Vec2,
    pub a_z: f64,
    pub b_xy: Vec2,
    pub b_z: f64,
    pub radius: f64,
}

/// Complete MSLA support system (raft footprint, pillars, braces, and detected islands).
#[derive(Debug, Clone, Default)]
pub struct ResinSupportPlan {
    pub raft_bounds: Option<Aabb2>,
    pub raft_thickness_mm: f64,
    pub pillars: Vec<SupportPillar>,
    pub braces: Vec<SupportBrace>,
    pub islands: Vec<DetectedIsland>,
}

impl ResinSupportPlan {
    /// Slices all support elements at `z_mm` into 2D `PolygonWithHoles` ready for rasterization.
    pub fn slice_at_z(&self, z_mm: f64) -> Vec<PolygonWithHoles> {
        let mut regions = Vec::new();

        // 1. Skate-beveled raft (slightly smaller at bottom or tapered at top).
        if let Some(rb) = self.raft_bounds {
            if z_mm >= 0.0 && z_mm <= self.raft_thickness_mm + EPSILON {
                let taper = if z_mm > self.raft_thickness_mm * 0.5 {
                    let t = (z_mm - self.raft_thickness_mm * 0.5)
                        / (self.raft_thickness_mm * 0.5).max(0.05);
                    t * 0.4
                } else {
                    0.0
                };
                let min_x = rb.min.x + taper;
                let max_x = rb.max.x - taper;
                let min_y = rb.min.y + taper;
                let max_y = rb.max.y - taper;
                if max_x > min_x && max_y > min_y {
                    let outer = Contour::from_points(
                        vec![
                            Vec2::new(min_x, min_y),
                            Vec2::new(max_x, min_y),
                            Vec2::new(max_x, max_y),
                            Vec2::new(min_x, max_y),
                        ],
                        false,
                    );
                    regions.push(PolygonWithHoles {
                        outer,
                        holes: Vec::new(),
                    });
                }
            }
        }

        // 2. Pillars (shaft + tapered tip).
        for p in &self.pillars {
            if z_mm < p.z_bottom - EPSILON || z_mm > p.z_top + EPSILON {
                continue;
            }
            let r = if z_mm >= p.z_top - p.tip_length {
                let tip_t = ((z_mm - (p.z_top - p.tip_length)) / p.tip_length.max(0.05))
                    .clamp(0.0, 1.0);
                p.shaft_radius + (p.tip_radius - p.shaft_radius) * tip_t
            } else {
                p.shaft_radius
            };
            if r > 0.05 {
                regions.push(circle_region(p.xy, r, 14));
            }
        }

        // 3. Diagonal cross-bracing struts.
        for b in &self.braces {
            let z_lo = b.a_z.min(b.b_z);
            let z_hi = b.a_z.max(b.b_z);
            if z_mm < z_lo - EPSILON || z_mm > z_hi + EPSILON {
                continue;
            }
            let dz = b.b_z - b.a_z;
            if dz.abs() < EPSILON {
                continue;
            }
            let t = ((z_mm - b.a_z) / dz).clamp(0.0, 1.0);
            let xy = b.a_xy.lerp(b.b_xy, t);
            regions.push(circle_region(xy, b.radius, 10));
        }

        regions
    }
}

fn circle_region(center: Vec2, radius: f64, segs: usize) -> PolygonWithHoles {
    let mut pts = Vec::with_capacity(segs);
    for i in 0..segs {
        let a = (i as f64) * std::f64::consts::TAU / (segs as f64);
        pts.push(Vec2::new(
            center.x + radius * a.cos(),
            center.y + radius * a.sin(),
        ));
    }
    PolygonWithHoles {
        outer: Contour::from_points(pts, false),
        holes: Vec::new(),
    }
}

/// Scans consecutive sliced layers to detect unsupported islands (regions in
/// layer `i` that have zero point-overlap with layer `i - 1`).
pub fn detect_islands(layers: &[SliceLayer]) -> Vec<DetectedIsland> {
    let mut islands = Vec::new();
    for i in 1..layers.len() {
        let prev = &layers[i - 1];
        let curr = &layers[i];
        for reg in &curr.regions {
            let centroid = polygon_centroid(&reg.outer.points);
            let mut supported = prev.regions.iter().any(|pr| pr.contains_point(centroid));
            if !supported {
                // Also check sample vertices of the outer contour.
                let step = (reg.outer.points.len() / 8).max(1);
                for pt in reg.outer.points.iter().step_by(step) {
                    if prev.regions.iter().any(|pr| pr.contains_point(*pt)) {
                        supported = true;
                        break;
                    }
                }
            }
            if !supported {
                islands.push(DetectedIsland {
                    layer_index: curr.index,
                    z_mm: curr.z_mm,
                    centroid,
                    area_mm2: reg.net_area_mm2(),
                });
            }
        }
    }
    islands
}

/// Generates a complete MSLA support plan from the mesh, overhang faces, and detected islands.
pub fn generate_resin_supports(
    mesh: &Mesh,
    layers: &[SliceLayer],
    config: &ResinSupportConfig,
) -> ResinSupportPlan {
    if !config.enabled || mesh.is_empty() {
        return ResinSupportPlan::default();
    }

    let islands = detect_islands(layers);
    let threshold_nz = -(config.overhang_angle_deg.clamp(1.0, 89.0).to_radians().sin());
    let overhang_tris: Vec<&Triangle> = mesh
        .triangles
        .iter()
        .filter(|t| t.normal.z < threshold_nz && t.min_z() > 0.1)
        .collect();

    let mut pillars: Vec<SupportPillar> = Vec::new();
    let z_base = if config.raft_enabled {
        config.raft_thickness_mm * 0.5
    } else {
        0.0
    };

    // Place pillars at every detected island centroid.
    for isl in &islands {
        if !pillars
            .iter()
            .any(|p| p.xy.distance(isl.centroid) < config.shaft_radius_mm * 1.5)
        {
            pillars.push(SupportPillar {
                xy: isl.centroid,
                z_bottom: z_base,
                z_top: isl.z_mm + 0.1,
                shaft_radius: config.shaft_radius_mm,
                tip_radius: config.tip_radius_mm,
                tip_length: config.tip_length_mm,
            });
        }
    }

    // Place grid pillars under overhanging triangles.
    if !overhang_tris.is_empty() {
        let mut ov_bounds = Aabb2::empty();
        for t in &overhang_tris {
            ov_bounds.expand_point(t.v0.xy());
            ov_bounds.expand_point(t.v1.xy());
            ov_bounds.expand_point(t.v2.xy());
        }
        let step = config.pillar_spacing_mm.max(1.0);
        let mut x = ov_bounds.min.x + step * 0.5;
        while x <= ov_bounds.max.x {
            let mut y = ov_bounds.min.y + step * 0.5;
            while y <= ov_bounds.max.y {
                let pt = Vec2::new(x, y);
                if let Some(hit_z) = lowest_overhang_z(pt, &overhang_tris) {
                    if hit_z > z_base + 0.5
                        && !pillars.iter().any(|p| p.xy.distance(pt) < step * 0.55)
                    {
                        pillars.push(SupportPillar {
                            xy: pt,
                            z_bottom: z_base,
                            z_top: hit_z + 0.08,
                            shaft_radius: config.shaft_radius_mm,
                            tip_radius: config.tip_radius_mm,
                            tip_length: config.tip_length_mm,
                        });
                    }
                }
                y += step;
            }
            x += step;
        }
    }

    // Generate diagonal X-bracing between nearby tall pillars.
    let mut braces = Vec::new();
    if config.bracing_enabled && pillars.len() >= 2 {
        let max_brace_dist = config.pillar_spacing_mm * 1.65;
        for i in 0..pillars.len() {
            for j in (i + 1)..pillars.len() {
                let d = pillars[i].xy.distance(pillars[j].xy);
                if d > 0.5 && d <= max_brace_dist {
                    let h = (pillars[i].z_top - pillars[i].z_bottom)
                        .min(pillars[j].z_top - pillars[j].z_bottom);
                    if h >= config.brace_min_height_mm {
                        let z0 = pillars[i].z_bottom + h * 0.2;
                        let z1 = pillars[i].z_bottom + h * 0.75;
                        braces.push(SupportBrace {
                            a_xy: pillars[i].xy,
                            a_z: z0,
                            b_xy: pillars[j].xy,
                            b_z: z1,
                            radius: config.brace_radius_mm,
                        });
                        braces.push(SupportBrace {
                            a_xy: pillars[i].xy,
                            a_z: z1,
                            b_xy: pillars[j].xy,
                            b_z: z0,
                            radius: config.brace_radius_mm,
                        });
                    }
                }
            }
        }
    }

    // Compute raft bounding box enclosing mesh XY footprint and all pillars.
    let raft_bounds = if config.raft_enabled {
        let mut rb = mesh.bounds().xy();
        for p in &pillars {
            rb.expand_point(p.xy);
        }
        let m = config.raft_margin_mm;
        Some(Aabb2::new(
            Vec2::new(rb.min.x - m, rb.min.y - m),
            Vec2::new(rb.max.x + m, rb.max.y + m),
        ))
    } else {
        None
    };

    ResinSupportPlan {
        raft_bounds,
        raft_thickness_mm: config.raft_thickness_mm,
        pillars,
        braces,
        islands,
    }
}

fn lowest_overhang_z(p: Vec2, tris: &[&Triangle]) -> Option<f64> {
    let mut best = f64::INFINITY;
    for t in tris {
        let ax = t.v0.x;
        let ay = t.v0.y;
        let bx = t.v1.x;
        let by = t.v1.y;
        let cx = t.v2.x;
        let cy = t.v2.y;
        let denom = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
        if denom.abs() < 1e-12 {
            continue;
        }
        let w0 = ((by - cy) * (p.x - cx) + (cx - bx) * (p.y - cy)) / denom;
        let w1 = ((cy - ay) * (p.x - cx) + (ax - cx) * (p.y - cy)) / denom;
        let w2 = 1.0 - w0 - w1;
        if w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0 {
            let z = w0 * t.v0.z + w1 * t.v1.z + w2 * t.v2.z;
            if z < best {
                best = z;
            }
        }
    }
    if best.is_finite() {
        Some(best)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Mat4;
    use crate::slicer::{compute_slice_z_levels, slice_plane_indexed, SliceParams, TriangleZIndex};

    #[test]
    fn arch_generates_pillars_raft_and_bracing() {
        let mut arch = Mesh::primitive_arch("arch");
        arch.transform(&Mat4::translation(crate::math::Vec3::new(0.0, 0.0, 4.0)));
        let z_idx = TriangleZIndex::build(&arch, 16);
        let zs = compute_slice_z_levels(&arch, 0.5);
        let layers: Vec<SliceLayer> = zs
            .iter()
            .enumerate()
            .map(|(i, &z)| slice_plane_indexed(i, z, &arch, &z_idx, &SliceParams::default()))
            .collect();

        let cfg = ResinSupportConfig::default();
        let plan = generate_resin_supports(&arch, &layers, &cfg);
        assert!(!plan.pillars.is_empty());
        assert!(plan.raft_bounds.is_some());
        assert!(!plan.braces.is_empty());

        let raft_slice = plan.slice_at_z(0.2);
        assert_eq!(raft_slice.len(), 1);
    }
}
