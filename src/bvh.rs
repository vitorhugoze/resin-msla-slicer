//! 3D Bounding Volume Hierarchy (BVH) over mesh triangles for fast
//! raycasting, voxelization acceleration, and Z-range queries.

use crate::math::{Aabb3, Vec2, Vec3, EPSILON};
use crate::mesh::{Mesh, Triangle};

#[derive(Debug, Clone)]
enum BvhNode {
    Leaf {
        bounds: Aabb3,
        start: usize,
        count: usize,
    },
    Internal {
        bounds: Aabb3,
        left: usize,
        right: usize,
    },
}

#[derive(Debug, Clone)]
pub struct TriangleBvh {
    nodes: Vec<BvhNode>,
    tri_indices: Vec<usize>,
}

impl TriangleBvh {
    pub fn build(mesh: &Mesh) -> Self {
        let n = mesh.triangles.len();
        let mut tri_indices: Vec<usize> = (0..n).collect();
        let mut nodes = Vec::with_capacity(n * 2);

        if n > 0 {
            let tri_data: Vec<(Aabb3, Vec3)> = mesh
                .triangles
                .iter()
                .map(|t| {
                    let mut b = Aabb3::empty();
                    b.expand_point(t.v0);
                    b.expand_point(t.v1);
                    b.expand_point(t.v2);
                    let c = (t.v0 + t.v1 + t.v2) / 3.0;
                    (b, c)
                })
                .collect();
            build_node(&tri_data, &mut tri_indices, 0, n, &mut nodes);
        }

        Self { nodes, tri_indices }
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    pub fn raycast_all(&self, mesh: &Mesh, origin: Vec3, dir: Vec3) -> Vec<(f64, usize)> {
        let mut hits = Vec::new();
        if self.nodes.is_empty() {
            return hits;
        }
        let inv_dir = Vec3::new(
            if dir.x.abs() > 1e-12 { 1.0 / dir.x } else { f64::INFINITY },
            if dir.y.abs() > 1e-12 { 1.0 / dir.y } else { f64::INFINITY },
            if dir.z.abs() > 1e-12 { 1.0 / dir.z } else { f64::INFINITY },
        );

        let mut stack = vec![0usize];
        while let Some(idx) = stack.pop() {
            match &self.nodes[idx] {
                BvhNode::Leaf {
                    bounds,
                    start,
                    count,
                } => {
                    if !ray_intersects_aabb(origin, inv_dir, bounds) {
                        continue;
                    }
                    for &ti in &self.tri_indices[*start..(*start + *count)] {
                        if let Some(t) = moller_trumbore(&mesh.triangles[ti], origin, dir) {
                            if t >= 0.0 {
                                hits.push((t, ti));
                            }
                        }
                    }
                }
                BvhNode::Internal {
                    bounds,
                    left,
                    right,
                } => {
                    if ray_intersects_aabb(origin, inv_dir, bounds) {
                        stack.push(*left);
                        stack.push(*right);
                    }
                }
            }
        }
        hits.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        hits
    }

    pub fn vertical_hits(&self, mesh: &Mesh, p: Vec2) -> Vec<(f64, usize)> {
        let z_min = mesh.bounds().min.z - 1.0;
        let origin = Vec3::new(p.x, p.y, z_min);
        let mut hits = self.raycast_all(mesh, origin, Vec3::unit_z());
        for (t, _) in &mut hits {
            *t += z_min;
        }
        hits
    }

    pub fn query_z(&self, z_mm: f64) -> Vec<usize> {
        let mut out = Vec::new();
        if self.nodes.is_empty() {
            return out;
        }
        let mut stack = vec![0usize];
        while let Some(idx) = stack.pop() {
            match &self.nodes[idx] {
                BvhNode::Leaf {
                    bounds,
                    start,
                    count,
                } => {
                    if z_mm >= bounds.min.z - EPSILON && z_mm <= bounds.max.z + EPSILON {
                        out.extend_from_slice(&self.tri_indices[*start..(*start + *count)]);
                    }
                }
                BvhNode::Internal {
                    bounds,
                    left,
                    right,
                } => {
                    if z_mm >= bounds.min.z - EPSILON && z_mm <= bounds.max.z + EPSILON {
                        stack.push(*left);
                        stack.push(*right);
                    }
                }
            }
        }
        out
    }
}

fn build_node(
    tri_data: &[(Aabb3, Vec3)],
    tri_indices: &mut [usize],
    start: usize,
    end: usize,
    nodes: &mut Vec<BvhNode>,
) -> usize {
    let mut bounds = Aabb3::empty();
    let mut c_bounds = Aabb3::empty();
    for &idx in &tri_indices[start..end] {
        bounds.expand_box(&tri_data[idx].0);
        c_bounds.expand_point(tri_data[idx].1);
    }

    let count = end - start;
    let node_idx = nodes.len();
    if count <= 8 {
        nodes.push(BvhNode::Leaf {
            bounds,
            start,
            count,
        });
        return node_idx;
    }

    let sz = c_bounds.size();
    let axis = if sz.x >= sz.y && sz.x >= sz.z {
        0
    } else if sz.y >= sz.z {
        1
    } else {
        2
    };

    let mid = start + count / 2;
    tri_indices[start..end].sort_by(|&a, &b| {
        let ca = match axis {
            0 => tri_data[a].1.x,
            1 => tri_data[a].1.y,
            _ => tri_data[a].1.z,
        };
        let cb = match axis {
            0 => tri_data[b].1.x,
            1 => tri_data[b].1.y,
            _ => tri_data[b].1.z,
        };
        ca.partial_cmp(&cb).unwrap_or(std::cmp::Ordering::Equal)
    });

    nodes.push(BvhNode::Leaf {
        bounds,
        start,
        count: 0,
    });
    let left = build_node(tri_data, tri_indices, start, mid, nodes);
    let right = build_node(tri_data, tri_indices, mid, end, nodes);
    nodes[node_idx] = BvhNode::Internal {
        bounds,
        left,
        right,
    };
    node_idx
}

#[inline]
fn ray_intersects_aabb(origin: Vec3, inv_dir: Vec3, bounds: &Aabb3) -> bool {
    let tx1 = (bounds.min.x - origin.x) * inv_dir.x;
    let tx2 = (bounds.max.x - origin.x) * inv_dir.x;
    let mut tmin = tx1.min(tx2);
    let mut tmax = tx1.max(tx2);

    let ty1 = (bounds.min.y - origin.y) * inv_dir.y;
    let ty2 = (bounds.max.y - origin.y) * inv_dir.y;
    tmin = tmin.max(ty1.min(ty2));
    tmax = tmax.min(ty1.max(ty2));

    let tz1 = (bounds.min.z - origin.z) * inv_dir.z;
    let tz2 = (bounds.max.z - origin.z) * inv_dir.z;
    tmin = tmin.max(tz1.min(tz2));
    tmax = tmax.min(tz1.max(tz2));

    tmax >= tmin.max(0.0)
}

pub fn moller_trumbore(tri: &Triangle, origin: Vec3, dir: Vec3) -> Option<f64> {
    let e1 = tri.v1 - tri.v0;
    let e2 = tri.v2 - tri.v0;
    let pvec = dir.cross(e2);
    let det = e1.dot(pvec);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = origin - tri.v0;
    let u = tvec.dot(pvec) * inv_det;
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let qvec = tvec.cross(e1);
    let v = dir.dot(qvec) * inv_det;
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let t = e2.dot(qvec) * inv_det;
    if t >= 0.0 {
        Some(t)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bvh_vertical_hits_on_box() {
        let b = Mesh::primitive_box("box", 10.0, 10.0, 12.0);
        let bvh = TriangleBvh::build(&b);
        let hits = bvh.vertical_hits(&b, Vec2::new(1.0, 2.0));
        assert_eq!(hits.len(), 2);
        assert!((hits[0].0 - 0.0).abs() < 1e-5);
        assert!((hits[1].0 - 12.0).abs() < 1e-5);
    }
}
