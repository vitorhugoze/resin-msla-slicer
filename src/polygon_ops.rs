//! 2D polygon offsetting for XY dimensional compensation (shrinkage / cure-bleed
//! offset), self-intersection cleanup, sliver filtering, and grayscale mask
//! morphological operations for Resin MSLA / DLP.

use crate::math::{
    point_in_polygon, polygon_area, polygon_signed_area, Aabb2, Segment2, Vec2, EPSILON,
};
use crate::slicer::{build_contour_hierarchy, Contour, PolygonWithHoles};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JoinStyle {
    Miter { max_miter_ratio: u32 },
    Bevel,
}

impl Default for JoinStyle {
    fn default() -> Self {
        Self::Miter { max_miter_ratio: 3 }
    }
}

fn line_intersect(p1: Vec2, p2: Vec2, p3: Vec2, p4: Vec2) -> Option<Vec2> {
    let r = p2 - p1;
    let s = p4 - p3;
    let denom = r.cross(s);
    if denom.abs() < 1e-12 {
        return None;
    }
    let t = (p3 - p1).cross(s) / denom;
    Some(p1 + r * t)
}

fn seg_intersect(s1: Segment2, s2: Segment2) -> Option<(Vec2, f64, f64)> {
    let r = s1.b - s1.a;
    let s = s2.b - s2.a;
    let rxs = r.cross(s);
    if rxs.abs() < 1e-12 {
        return None;
    }
    let qp = s2.a - s1.a;
    let t = qp.cross(s) / rxs;
    let u = qp.cross(r) / rxs;
    if (-1e-9..=1.0 + 1e-9).contains(&t) && (-1e-9..=1.0 + 1e-9).contains(&u) {
        let tc = t.clamp(0.0, 1.0);
        let uc = u.clamp(0.0, 1.0);
        Some((s1.a + r * tc, tc, uc))
    } else {
        None
    }
}

/// Offsets a closed contour by `delta` mm (positive expands CCW outer, negative shrinks CCW outer).
pub fn offset_contour(contour: &Contour, delta: f64, join: JoinStyle) -> Vec<Vec<Vec2>> {
    if delta.abs() < EPSILON || contour.points.len() < 3 {
        return vec![contour.points.clone()];
    }

    let pts = &contour.points;
    let n = pts.len();
    let mut raw = Vec::with_capacity(n * 2);
    let max_miter = match join {
        JoinStyle::Miter { max_miter_ratio } => (max_miter_ratio as f64).max(1.0),
        JoinStyle::Bevel => 1.0,
    };

    for i in 0..n {
        let prev = pts[(i + n - 1) % n];
        let curr = pts[i];
        let next = pts[(i + 1) % n];
        let d1 = (curr - prev).normalized();
        let d2 = (next - curr).normalized();
        if d1.length_sq() < EPSILON || d2.length_sq() < EPSILON {
            continue;
        }
        let n1 = d1.perp_cw();
        let n2 = d2.perp_cw();

        if let Some(m) = line_intersect(prev + n1 * delta, curr + n1 * delta, curr + n2 * delta, next + n2 * delta) {
            if m.distance(curr) <= delta.abs() * max_miter {
                raw.push(m);
            } else {
                raw.push(curr + n1 * delta);
                raw.push(curr + n2 * delta);
            }
        } else {
            raw.push(curr + n1 * delta);
        }
    }

    let mut deduped: Vec<Vec2> = Vec::with_capacity(raw.len());
    for &p in &raw {
        if deduped.last().is_none_or(|q| q.distance(p) > 1e-5) {
            deduped.push(p);
        }
    }
    if deduped.len() >= 3 && deduped[0].distance(*deduped.last().unwrap()) < 1e-5 {
        deduped.pop();
    }
    if deduped.len() < 3 {
        return Vec::new();
    }

    let orig_sign = polygon_signed_area(pts).signum();
    let new_area = polygon_signed_area(&deduped);
    if new_area.abs() < 1e-6 || (orig_sign != 0.0 && new_area.signum() != orig_sign) {
        return Vec::new();
    }

    if delta < 0.0 {
        if !point_in_polygon(deduped[0], pts) {
            return Vec::new();
        }
        if deduped.len() == pts.len() {
            let mut flipped = 0usize;
            for i in 0..deduped.len() {
                let e0 = pts[(i + 1) % pts.len()] - pts[i];
                let e1 = deduped[(i + 1) % deduped.len()] - deduped[i];
                if e0.dot(e1) < 0.0 {
                    flipped += 1;
                }
            }
            if flipped > deduped.len() / 2 {
                return Vec::new();
            }
        }
    }

    resolve_self_intersections(&deduped, orig_sign)
}

/// Offsets a `PolygonWithHoles` by `delta` mm for XY dimensional compensation.
pub fn offset_region(
    region: &PolygonWithHoles,
    delta: f64,
    join: JoinStyle,
) -> Vec<PolygonWithHoles> {
    if delta.abs() < EPSILON {
        return vec![region.clone()];
    }
    let outers = offset_contour(&region.outer, delta, join);
    if outers.is_empty() {
        return Vec::new();
    }
    let mut all_loops = outers;
    for hole in &region.holes {
        all_loops.extend(offset_contour(hole, delta, join));
    }
    build_contour_hierarchy(all_loops)
}

/// Applies XY dimensional compensation across all regions in a slice.
pub fn apply_xy_compensation(
    regions: &[PolygonWithHoles],
    xy_offset_mm: f64,
) -> Vec<PolygonWithHoles> {
    if xy_offset_mm.abs() < EPSILON {
        return regions.to_vec();
    }
    let join = JoinStyle::default();
    regions
        .iter()
        .flat_map(|r| offset_region(r, xy_offset_mm, join))
        .collect()
}

fn resolve_self_intersections(pts: &[Vec2], expected_sign: f64) -> Vec<Vec<Vec2>> {
    let n = pts.len();
    if n < 3 {
        return Vec::new();
    }
    let mut has_hit = false;
    for i in 0..n {
        let s1 = Segment2::new(pts[i], pts[(i + 1) % n]);
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            if seg_intersect(s1, Segment2::new(pts[j], pts[(j + 1) % n])).is_some() {
                has_hit = true;
                break;
            }
        }
        if has_hit {
            break;
        }
    }
    if !has_hit {
        return vec![pts.to_vec()];
    }

    let mut splits: Vec<Vec<(f64, Vec2)>> = vec![Vec::new(); n];
    for i in 0..n {
        let s1 = Segment2::new(pts[i], pts[(i + 1) % n]);
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let s2 = Segment2::new(pts[j], pts[(j + 1) % n]);
            if let Some((pt, t, u)) = seg_intersect(s1, s2) {
                if t > 1e-6 && t < 1.0 - 1e-6 {
                    splits[i].push((t, pt));
                }
                if u > 1e-6 && u < 1.0 - 1e-6 {
                    splits[j].push((u, pt));
                }
            }
        }
    }

    let mut expanded = Vec::with_capacity(n * 2);
    for i in 0..n {
        expanded.push(pts[i]);
        splits[i].sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        for &(_, pt) in &splits[i] {
            if expanded.last().is_none_or(|p| p.distance(pt) > 1e-6) {
                expanded.push(pt);
            }
        }
    }

    let mut loops = Vec::new();
    let mut stack: Vec<Vec2> = Vec::new();
    for p in expanded {
        if let Some(pos) = stack.iter().position(|q| q.distance(p) < 1e-5) {
            let cyc: Vec<Vec2> = stack.drain(pos..).collect();
            if cyc.len() >= 3 {
                let a = polygon_signed_area(&cyc);
                if a.abs() > 1e-5 && (expected_sign == 0.0 || a.signum() == expected_sign) {
                    loops.push(cyc);
                }
            }
            stack.push(p);
        } else {
            stack.push(p);
        }
    }
    if stack.len() >= 3 {
        let a = polygon_signed_area(&stack);
        if a.abs() > 1e-5 && (expected_sign == 0.0 || a.signum() == expected_sign) {
            loops.push(stack);
        }
    }
    loops
}

/// Filters out sliver polygons smaller than `min_area_mm2`.
pub fn filter_slivers(regions: Vec<PolygonWithHoles>, min_area_mm2: f64) -> Vec<PolygonWithHoles> {
    regions
        .into_iter()
        .filter_map(|mut r| {
            if polygon_area(&r.outer.points) < min_area_mm2 {
                return None;
            }
            r.holes.retain(|h| polygon_area(&h.points) >= min_area_mm2);
            Some(r)
        })
        .collect()
}

/// Computes the combined 2D bounding box of a slice's regions.
pub fn regions_bounds(regions: &[PolygonWithHoles]) -> Aabb2 {
    let mut b = Aabb2::empty();
    for r in regions {
        b.expand_box(&r.outer.bounds);
    }
    b
}

/// Applies 4-connected morphological dilation of `radius` pixels to an 8-bit image.
pub fn dilate_grayscale(src: &[u8], w: usize, h: usize, radius: usize) -> Vec<u8> {
    if radius == 0 || w < 3 || h < 3 {
        return src.to_vec();
    }
    let mut cur = src.to_vec();
    let mut next = vec![0u8; w * h];
    for _ in 0..radius {
        next.copy_from_slice(&cur);
        for y in 1..(h - 1) {
            let row = y * w;
            for x in 1..(w - 1) {
                let m = cur[row + x]
                    .max(cur[row + x - 1])
                    .max(cur[row + x + 1])
                    .max(cur[row - w + x])
                    .max(cur[row + w + x]);
                next[row + x] = m;
            }
        }
        std::mem::swap(&mut cur, &mut next);
    }
    cur
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn xy_compensation_shrinks_and_expands_square() {
        let outer = Contour::from_points(
            vec![
                Vec2::new(-5.0, -5.0),
                Vec2::new(5.0, -5.0),
                Vec2::new(5.0, 5.0),
                Vec2::new(-5.0, 5.0),
            ],
            false,
        );
        let reg = PolygonWithHoles {
            outer,
            holes: Vec::new(),
        };
        let shrunk = apply_xy_compensation(&[reg.clone()], -1.0);
        assert_eq!(shrunk.len(), 1);
        assert!((shrunk[0].net_area_mm2() - 64.0).abs() < 1e-6);

        let expanded = apply_xy_compensation(&[reg], 1.0);
        assert_eq!(expanded.len(), 1);
        assert!((expanded[0].net_area_mm2() - 144.0).abs() < 1e-6);
    }

    #[test]
    fn dilation_expands_single_lit_pixel() {
        let mut img = vec![0u8; 25];
        img[12] = 255;
        let d = dilate_grayscale(&img, 5, 5, 1);
        assert_eq!(d.iter().filter(|&&v| v == 255).count(), 5);
    }
}
