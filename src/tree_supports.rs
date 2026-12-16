//! Branching tree-support generator for Resin MSLA / DLP:
//! clusters nearby overhang contact points into shared vertical trunks with
//! angled Y-branches, reducing raft clutter and material usage.

use crate::math::{Vec2, EPSILON};
use crate::slicer::{Contour, PolygonWithHoles};
use crate::supports::DetectedIsland;

/// A single angled branch segment from `(base_xy, base_z)` to `(tip_xy, tip_z)`.
#[derive(Debug, Clone)]
pub struct TreeBranch {
    pub base_xy: Vec2,
    pub base_z: f64,
    pub tip_xy: Vec2,
    pub tip_z: f64,
    pub base_radius: f64,
    pub tip_radius: f64,
}

/// A vertical trunk supporting one or more angled branches.
#[derive(Debug, Clone)]
pub struct TreeTrunk {
    pub xy: Vec2,
    pub z_bottom: f64,
    pub z_top: f64,
    pub radius: f64,
    pub branches: Vec<TreeBranch>,
}

/// Configuration for branching tree supports.
#[derive(Debug, Clone)]
pub struct TreeSupportConfig {
    pub cluster_radius_mm: f64,
    pub trunk_radius_mm: f64,
    pub branch_base_radius_mm: f64,
    pub branch_tip_radius_mm: f64,
    pub max_branch_angle_deg: f64,
}

impl Default for TreeSupportConfig {
    fn default() -> Self {
        Self {
            cluster_radius_mm: 8.0,
            trunk_radius_mm: 0.9,
            branch_base_radius_mm: 0.55,
            branch_tip_radius_mm: 0.22,
            max_branch_angle_deg: 45.0,
        }
    }
}

/// Clusters overhang/island target points `(xy, z_mm)` into shared vertical trunks
/// with angled branches reaching each target.
pub fn build_tree_supports(
    targets: &[(Vec2, f64)],
    z_bottom: f64,
    config: &TreeSupportConfig,
) -> Vec<TreeTrunk> {
    if targets.is_empty() {
        return Vec::new();
    }

    let mut clusters: Vec<Vec<(Vec2, f64)>> = Vec::new();
    for &(pt, z) in targets {
        let mut placed = false;
        for cl in &mut clusters {
            let centroid = cluster_centroid(cl);
            if centroid.distance(pt) <= config.cluster_radius_mm {
                cl.push((pt, z));
                placed = true;
                break;
            }
        }
        if !placed {
            clusters.push(vec![(pt, z)]);
        }
    }

    let tan_max = config.max_branch_angle_deg.clamp(10.0, 75.0).to_radians().tan();
    let mut trunks = Vec::with_capacity(clusters.len());

    for cl in clusters {
        let trunk_xy = cluster_centroid(&cl);
        let mut min_target_z = f64::INFINITY;
        for &(_, z) in &cl {
            min_target_z = min_target_z.min(z);
        }

        // Choose trunk top height below the lowest branch target so branches angle upward <= max_branch_angle.
        let max_horiz: f64 = cl
            .iter()
            .map(|&(p, _)| p.distance(trunk_xy))
            .fold(0.0, f64::max);
        let needed_dz = (max_horiz / tan_max.max(0.2)).max(1.5);
        let trunk_top = (min_target_z - needed_dz).max(z_bottom + 0.5);

        let branches = cl
            .into_iter()
            .map(|(tip_xy, tip_z)| TreeBranch {
                base_xy: trunk_xy,
                base_z: trunk_top,
                tip_xy,
                tip_z,
                base_radius: config.branch_base_radius_mm,
                tip_radius: config.branch_tip_radius_mm,
            })
            .collect();

        trunks.push(TreeTrunk {
            xy: trunk_xy,
            z_bottom,
            z_top: trunk_top,
            radius: config.trunk_radius_mm,
            branches,
        });
    }

    trunks
}

/// Converts `DetectedIsland`s into tree support targets.
pub fn targets_from_islands(islands: &[DetectedIsland]) -> Vec<(Vec2, f64)> {
    islands.iter().map(|i| (i.centroid, i.z_mm)).collect()
}

/// Slices all trunks and angled branches at `z_mm` into 2D `PolygonWithHoles`.
pub fn slice_tree_supports_at_z(trunks: &[TreeTrunk], z_mm: f64) -> Vec<PolygonWithHoles> {
    let mut out = Vec::new();
    for tr in trunks {
        if z_mm >= tr.z_bottom - EPSILON && z_mm <= tr.z_top + EPSILON {
            out.push(circle_poly(tr.xy, tr.radius, 14));
        }
        for br in &tr.branches {
            if z_mm < br.base_z - EPSILON || z_mm > br.tip_z + EPSILON {
                continue;
            }
            let span = (br.tip_z - br.base_z).max(EPSILON);
            let t = ((z_mm - br.base_z) / span).clamp(0.0, 1.0);
            let xy = br.base_xy.lerp(br.tip_xy, t);
            let r = br.base_radius + (br.tip_radius - br.base_radius) * t;
            if r > 0.05 {
                out.push(circle_poly(xy, r, 12));
            }
        }
    }
    out
}

fn cluster_centroid(pts: &[(Vec2, f64)]) -> Vec2 {
    let mut sum = Vec2::zero();
    for &(p, _) in pts {
        sum += p;
    }
    sum / (pts.len().max(1) as f64)
}

fn circle_poly(center: Vec2, radius: f64, segs: usize) -> PolygonWithHoles {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tree_supports_cluster_nearby_targets_into_single_trunk() {
        let targets = vec![
            (Vec2::new(10.0, 10.0), 12.0),
            (Vec2::new(13.0, 11.0), 13.0),
            (Vec2::new(11.0, 13.0), 12.5),
            (Vec2::new(50.0, 50.0), 15.0),
        ];
        let trunks = build_tree_supports(&targets, 0.5, &TreeSupportConfig::default());
        assert_eq!(trunks.len(), 2);
        assert_eq!(trunks[0].branches.len(), 3);
        assert_eq!(trunks[1].branches.len(), 1);

        let slice_low = slice_tree_supports_at_z(&trunks, 2.0);
        assert_eq!(slice_low.len(), 2);

        let slice_high = slice_tree_supports_at_z(&trunks, 11.5);
        assert!(slice_high.len() >= 3);
    }
}
