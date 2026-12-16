//! Z-plane slicing, Z-binned triangle spatial index, segment stitching,
//! and outer/hole contour hierarchy for Resin MSLA / DLP printing.

use crate::math::{
    point_in_polygon, polygon_area, polygon_signed_area, Aabb2, Segment2, Vec2, EPSILON,
    STITCH_EPSILON,
};
use crate::mesh::{Mesh, Triangle};
use std::collections::HashMap;

#[derive(Debug, Clone)]
pub struct SliceParams {
    /// Layer thickness in mm (typical MSLA: 0.025 - 0.05 mm).
    pub layer_thickness_mm: f64,
    /// Segment stitching tolerance in mm.
    pub stitch_tolerance_mm: f64,
}

impl Default for SliceParams {
    fn default() -> Self {
        Self {
            layer_thickness_mm: 0.05,
            stitch_tolerance_mm: STITCH_EPSILON,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Contour {
    pub points: Vec<Vec2>,
    pub is_hole: bool,
    pub bounds: Aabb2,
    pub area_mm2: f64,
}

impl Contour {
    pub fn from_points(mut points: Vec<Vec2>, is_hole: bool) -> Self {
        let signed = polygon_signed_area(&points);
        if (!is_hole && signed < 0.0) || (is_hole && signed > 0.0) {
            points.reverse();
        }
        let bounds = Aabb2::from_points(&points);
        let area_mm2 = signed.abs();
        Self {
            points,
            is_hole,
            bounds,
            area_mm2,
        }
    }
}

#[derive(Debug, Clone)]
pub struct PolygonWithHoles {
    pub outer: Contour,
    pub holes: Vec<Contour>,
}

impl PolygonWithHoles {
    pub fn net_area_mm2(&self) -> f64 {
        let h_area: f64 = self.holes.iter().map(|h| h.area_mm2).sum();
        (self.outer.area_mm2 - h_area).max(0.0)
    }

    pub fn contains_point(&self, p: Vec2) -> bool {
        if !self.outer.bounds.contains_point(p) || !point_in_polygon(p, &self.outer.points) {
            return false;
        }
        !self
            .holes
            .iter()
            .any(|h| h.bounds.contains_point(p) && point_in_polygon(p, &h.points))
    }
}

#[derive(Debug, Clone)]
pub struct SliceLayer {
    pub index: usize,
    pub z_mm: f64,
    pub regions: Vec<PolygonWithHoles>,
}

impl SliceLayer {
    pub fn total_area_mm2(&self) -> f64 {
        self.regions.iter().map(|r| r.net_area_mm2()).sum()
    }
}

/// Computes uniform Z-slice heights covering `[mesh.min_z, mesh.max_z]`.
pub fn compute_slice_z_levels(mesh: &Mesh, layer_thickness_mm: f64) -> Vec<f64> {
    let b = mesh.bounds();
    if b.is_empty() || b.max.z - b.min.z < EPSILON {
        return Vec::new();
    }
    let dt = layer_thickness_mm.max(0.005);
    let mut zs = Vec::new();
    let mut z = b.min.z + dt * 0.5;
    while z < b.max.z - EPSILON {
        zs.push(z);
        z += dt;
    }
    zs
}

pub struct TriangleZIndex {
    z_min: f64,
    bin_h: f64,
    bins: Vec<Vec<usize>>,
}

impl TriangleZIndex {
    pub fn build(mesh: &Mesh, num_bins: usize) -> Self {
        let b = mesh.bounds();
        let num_bins = num_bins.max(1);
        let span = (b.max.z - b.min.z).max(1e-3);
        let bin_h = span / (num_bins as f64);
        let mut bins = vec![Vec::new(); num_bins];

        for (i, t) in mesh.triangles.iter().enumerate() {
            let b0 = (((t.min_z() - b.min.z) / bin_h).floor() as isize)
                .clamp(0, (num_bins - 1) as isize) as usize;
            let b1 = (((t.max_z() - b.min.z) / bin_h).floor() as isize)
                .clamp(0, (num_bins - 1) as isize) as usize;
            for bin in &mut bins[b0..=b1] {
                bin.push(i);
            }
        }
        Self {
            z_min: b.min.z,
            bin_h,
            bins,
        }
    }

    pub fn query(&self, z_mm: f64) -> &[usize] {
        let idx = (((z_mm - self.z_min) / self.bin_h).floor() as isize)
            .clamp(0, (self.bins.len() - 1) as isize) as usize;
        &self.bins[idx]
    }
}

pub fn slice_plane_indexed(
    index: usize,
    z_mm: f64,
    mesh: &Mesh,
    z_index: &TriangleZIndex,
    params: &SliceParams,
) -> SliceLayer {
    let mut segs = Vec::new();
    for &ti in z_index.query(z_mm) {
        let tri = &mesh.triangles[ti];
        if tri.min_z() <= z_mm + EPSILON && tri.max_z() >= z_mm - EPSILON {
            if let Some(s) = intersect_triangle_plane(tri, z_mm) {
                if s.length() > 1e-7 {
                    segs.push(s);
                }
            }
        }
    }
    let loops = stitch_segments(&segs, params.stitch_tolerance_mm);
    let valid_loops: Vec<Vec<Vec2>> = loops
        .into_iter()
        .filter(|lp| lp.len() >= 3 && polygon_area(lp) > 1e-6)
        .collect();
    let regions = build_contour_hierarchy(valid_loops);
    SliceLayer {
        index,
        z_mm,
        regions,
    }
}

pub fn intersect_triangle_plane(tri: &Triangle, z_mm: f64) -> Option<Segment2> {
    let v = [tri.v0, tri.v1, tri.v2];
    let mut dz = [v[0].z - z_mm, v[1].z - z_mm, v[2].z - z_mm];
    for d in &mut dz {
        if d.abs() < EPSILON {
            *d = EPSILON;
        }
    }

    let mut pts = [Vec2::zero(); 2];
    let mut count = 0usize;
    for i in 0..3 {
        let j = (i + 1) % 3;
        if (dz[i] < 0.0 && dz[j] > 0.0) || (dz[i] > 0.0 && dz[j] < 0.0) {
            let t = dz[i] / (dz[i] - dz[j]);
            if count < 2 {
                pts[count] = v[i].lerp(v[j], t).xy();
                count += 1;
            }
        }
    }

    if count == 2 {
        let dir = pts[1] - pts[0];
        let n_xy = Vec2::new(tri.normal.x, tri.normal.y);
        if dir.perp_cw().dot(n_xy) < 0.0 {
            Some(Segment2::new(pts[1], pts[0]))
        } else {
            Some(Segment2::new(pts[0], pts[1]))
        }
    } else {
        None
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct GKey(i64, i64);

impl GKey {
    fn from_pt(p: Vec2, inv_tol: f64) -> Self {
        Self((p.x * inv_tol).round() as i64, (p.y * inv_tol).round() as i64)
    }
}

pub fn stitch_segments(segments: &[Segment2], tol: f64) -> Vec<Vec<Vec2>> {
    if segments.is_empty() {
        return Vec::new();
    }
    let tol = tol.max(1e-6);
    let inv_tol = 1.0 / tol;
    let mut adj: HashMap<GKey, Vec<(usize, bool)>> = HashMap::with_capacity(segments.len() * 2);
    for (idx, s) in segments.iter().enumerate() {
        adj.entry(GKey::from_pt(s.a, inv_tol))
            .or_default()
            .push((idx, true));
        adj.entry(GKey::from_pt(s.b, inv_tol))
            .or_default()
            .push((idx, false));
    }

    let mut used = vec![false; segments.len()];
    let mut loops = Vec::new();

    for start_idx in 0..segments.len() {
        if used[start_idx] {
            continue;
        }
        used[start_idx] = true;
        let first = segments[start_idx];
        let start_pt = first.a;
        let mut chain = vec![first.a, first.b];
        let mut cur = first.b;
        let mut closed = false;

        loop {
            if chain.len() >= 3 && cur.distance(start_pt) <= tol * 1.5 {
                closed = true;
                break;
            }
            let key = GKey::from_pt(cur, inv_tol);
            let mut best: Option<(usize, bool, f64)> = None;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(list) = adj.get(&GKey(key.0 + dx, key.1 + dy)) {
                        for &(si, is_start) in list {
                            if used[si] {
                                continue;
                            }
                            let pt = if is_start {
                                segments[si].a
                            } else {
                                segments[si].b
                            };
                            let d = cur.distance(pt);
                            if d <= tol * 2.0 && best.is_none_or(|(_, _, bd)| d < bd) {
                                best = Some((si, is_start, d));
                            }
                        }
                    }
                }
            }
            match best {
                Some((si, is_start, _)) => {
                    used[si] = true;
                    let next = if is_start {
                        segments[si].b
                    } else {
                        segments[si].a
                    };
                    chain.push(next);
                    cur = next;
                }
                None => break,
            }
        }

        if closed {
            if let Some(&last) = chain.last() {
                if last.distance(chain[0]) <= tol * 1.5 {
                    chain.pop();
                }
            }
            if chain.len() >= 3 {
                loops.push(chain);
            }
        }
    }

    loops
}

pub fn build_contour_hierarchy(loops: Vec<Vec<Vec2>>) -> Vec<PolygonWithHoles> {
    if loops.is_empty() {
        return Vec::new();
    }
    struct Meta {
        pts: Vec<Vec2>,
        area: f64,
        bounds: Aabb2,
        parent: Option<usize>,
        depth: usize,
    }
    let mut metas: Vec<Meta> = loops
        .into_iter()
        .map(|pts| {
            let area = polygon_area(&pts);
            let bounds = Aabb2::from_points(&pts);
            Meta {
                pts,
                area,
                bounds,
                parent: None,
                depth: 0,
            }
        })
        .collect();

    metas.sort_by(|a, b| {
        b.area
            .partial_cmp(&a.area)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    for i in 0..metas.len() {
        let probe = metas[i].pts[0];
        for j in (0..i).rev() {
            if metas[j].bounds.contains_point(probe) && point_in_polygon(probe, &metas[j].pts) {
                metas[i].parent = Some(j);
                metas[i].depth = metas[j].depth + 1;
                break;
            }
        }
    }

    let mut regions = Vec::new();
    let mut outer_map: HashMap<usize, usize> = HashMap::new();
    for (i, m) in metas.iter().enumerate() {
        if m.depth % 2 == 0 {
            outer_map.insert(i, regions.len());
            regions.push(PolygonWithHoles {
                outer: Contour::from_points(m.pts.clone(), false),
                holes: Vec::new(),
            });
        }
    }
    for m in &metas {
        if m.depth % 2 == 1 {
            if let Some(p) = m.parent {
                if let Some(&ri) = outer_map.get(&p) {
                    regions[ri]
                        .holes
                        .push(Contour::from_points(m.pts.clone(), true));
                }
            }
        }
    }
    regions
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slice_box_produces_accurate_area() {
        let cube = Mesh::primitive_box("cube", 12.0, 8.0, 4.0);
        let z_idx = TriangleZIndex::build(&cube, 16);
        let layer = slice_plane_indexed(0, 2.0, &cube, &z_idx, &SliceParams::default());
        assert_eq!(layer.regions.len(), 1);
        assert!((layer.total_area_mm2() - 96.0).abs() < 1e-3);
    }
}
