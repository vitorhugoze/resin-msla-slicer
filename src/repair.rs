//! Mesh repair utilities for Resin MSLA / DLP:
//! connected-component shell splitting and consistent triangle winding repair.

use crate::math::Vec3;
use crate::mesh::{Mesh, Triangle};
use std::collections::{HashMap, VecDeque};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct EdgeKey(i64, i64, i64, i64, i64, i64);

fn quantize_pt(v: Vec3, inv_tol: f64) -> (i64, i64, i64) {
    (
        (v.x * inv_tol).round() as i64,
        (v.y * inv_tol).round() as i64,
        (v.z * inv_tol).round() as i64,
    )
}

fn make_edge_key(a: Vec3, b: Vec3, inv_tol: f64) -> EdgeKey {
    let qa = quantize_pt(a, inv_tol);
    let qb = quantize_pt(b, inv_tol);
    if qa <= qb {
        EdgeKey(qa.0, qa.1, qa.2, qb.0, qb.1, qb.2)
    } else {
        EdgeKey(qb.0, qb.1, qb.2, qa.0, qa.1, qa.2)
    }
}

/// Splits a multi-body mesh into separate connected triangle shells.
pub fn split_connected_shells(mesh: &Mesh, weld_tol_mm: f64) -> Vec<Mesh> {
    let n = mesh.triangles.len();
    if n == 0 {
        return Vec::new();
    }
    let inv_tol = 1.0 / weld_tol_mm.max(1e-6);

    let mut edge_to_tris: HashMap<EdgeKey, Vec<usize>> = HashMap::with_capacity(n * 2);
    for (idx, tri) in mesh.triangles.iter().enumerate() {
        for (a, b) in [(tri.v0, tri.v1), (tri.v1, tri.v2), (tri.v2, tri.v0)] {
            edge_to_tris
                .entry(make_edge_key(a, b, inv_tol))
                .or_default()
                .push(idx);
        }
    }

    let mut visited = vec![false; n];
    let mut shells = Vec::new();

    for start in 0..n {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        let mut q = VecDeque::new();
        q.push_back(start);
        let mut tris = Vec::new();

        while let Some(u) = q.pop_front() {
            let tri = mesh.triangles[u];
            tris.push(tri);
            for (a, b) in [(tri.v0, tri.v1), (tri.v1, tri.v2), (tri.v2, tri.v0)] {
                if let Some(nbs) = edge_to_tris.get(&make_edge_key(a, b, inv_tol)) {
                    for &v in nbs {
                        if !visited[v] {
                            visited[v] = true;
                            q.push_back(v);
                        }
                    }
                }
            }
        }

        shells.push(Mesh::new(
            format!("{}_part_{}", mesh.name, shells.len() + 1),
            tris,
        ));
    }

    shells
}

/// Repairs inconsistent triangle winding across shared manifold edges and
/// ensures positive signed volume per closed shell.
pub fn repair_triangle_winding(mesh: &mut Mesh, weld_tol_mm: f64) -> usize {
    let n = mesh.triangles.len();
    if n == 0 {
        return 0;
    }
    let inv_tol = 1.0 / weld_tol_mm.max(1e-6);

    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut edge_to_tris: HashMap<EdgeKey, Vec<usize>> = HashMap::with_capacity(n * 2);
    for (idx, tri) in mesh.triangles.iter().enumerate() {
        for (a, b) in [(tri.v0, tri.v1), (tri.v1, tri.v2), (tri.v2, tri.v0)] {
            edge_to_tris
                .entry(make_edge_key(a, b, inv_tol))
                .or_default()
                .push(idx);
        }
    }
    for list in edge_to_tris.values() {
        if list.len() == 2 {
            adj[list[0]].push(list[1]);
            adj[list[1]].push(list[0]);
        }
    }

    let mut visited = vec![false; n];
    let mut flipped = 0usize;

    for start in 0..n {
        if visited[start] {
            continue;
        }
        visited[start] = true;
        let mut q = VecDeque::new();
        q.push_back(start);
        let mut comp = vec![start];

        while let Some(u) = q.pop_front() {
            let tu = mesh.triangles[u];
            let eu = [
                (quantize_pt(tu.v0, inv_tol), quantize_pt(tu.v1, inv_tol)),
                (quantize_pt(tu.v1, inv_tol), quantize_pt(tu.v2, inv_tol)),
                (quantize_pt(tu.v2, inv_tol), quantize_pt(tu.v0, inv_tol)),
            ];

            for &v in &adj[u] {
                if visited[v] {
                    continue;
                }
                visited[v] = true;
                comp.push(v);

                let tv = mesh.triangles[v];
                let ev = [
                    (quantize_pt(tv.v0, inv_tol), quantize_pt(tv.v1, inv_tol)),
                    (quantize_pt(tv.v1, inv_tol), quantize_pt(tv.v2, inv_tol)),
                    (quantize_pt(tv.v2, inv_tol), quantize_pt(tv.v0, inv_tol)),
                ];
                if eu.iter().any(|e| ev.contains(e)) {
                    let t = &mut mesh.triangles[v];
                    std::mem::swap(&mut t.v1, &mut t.v2);
                    t.normal = (t.v1 - t.v0).cross(t.v2 - t.v0).normalized();
                    flipped += 1;
                }
                q.push_back(v);
            }
        }

        let vol: f64 = comp
            .iter()
            .map(|&i| mesh.triangles[i].signed_volume_contrib())
            .sum();
        if vol < 0.0 {
            for &i in &comp {
                let t = &mut mesh.triangles[i];
                std::mem::swap(&mut t.v1, &mut t.v2);
                t.normal = (t.v1 - t.v0).cross(t.v2 - t.v0).normalized();
                flipped += 1;
            }
        }
    }

    mesh.recompute_bounds();
    flipped
}

/// Flips a single triangle's orientation (useful in tests).
pub fn flip_triangle(t: &Triangle) -> Triangle {
    Triangle::new(t.v0, t.v2, t.v1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Mat4;

    #[test]
    fn split_and_repair_two_boxes() {
        let mut b1 = Mesh::primitive_box("b1", 10.0, 10.0, 10.0);
        b1.triangles[0] = flip_triangle(&b1.triangles[0]);
        let mut b2 = Mesh::primitive_box("b2", 8.0, 8.0, 8.0);
        b2.transform(&Mat4::translation(Vec3::new(30.0, 0.0, 0.0)));

        let mut tris = b1.triangles;
        tris.extend(b2.triangles);
        let mut combined = Mesh::new("combo", tris);

        let fixed = repair_triangle_winding(&mut combined, 1e-4);
        assert!(fixed >= 1);
        let shells = split_connected_shells(&combined, 1e-4);
        assert_eq!(shells.len(), 2);
    }
}
