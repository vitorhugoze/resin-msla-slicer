//! 3D triangle mesh representation, Binary/ASCII STL and Wavefront OBJ I/O,
//! mesh validation, auto-orientation heuristics, and procedural test geometry
//! for Resin MSLA / DLP slicing.

use crate::math::{Aabb3, Mat4, Vec3, EPSILON};
use std::collections::HashMap;
use std::fmt;
use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Read, Write};
use std::path::Path;

#[derive(Debug, Clone)]
pub enum MeshError {
    Io(String),
    InvalidFormat(String),
    EmptyMesh,
}

impl fmt::Display for MeshError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(msg) => write!(f, "I/O error: {msg}"),
            Self::InvalidFormat(msg) => write!(f, "Invalid mesh format: {msg}"),
            Self::EmptyMesh => write!(f, "Mesh contains no triangles"),
        }
    }
}

impl std::error::Error for MeshError {}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Triangle {
    pub v0: Vec3,
    pub v1: Vec3,
    pub v2: Vec3,
    pub normal: Vec3,
}

impl Triangle {
    pub fn new(v0: Vec3, v1: Vec3, v2: Vec3) -> Self {
        let normal = (v1 - v0).cross(v2 - v0).normalized();
        Self { v0, v1, v2, normal }
    }

    pub fn with_normal(v0: Vec3, v1: Vec3, v2: Vec3, normal: Vec3) -> Self {
        let n = if normal.length_sq() > EPSILON * EPSILON {
            normal.normalized()
        } else {
            (v1 - v0).cross(v2 - v0).normalized()
        };
        Self {
            v0,
            v1,
            v2,
            normal: n,
        }
    }

    #[inline]
    pub fn area(&self) -> f64 {
        (self.v1 - self.v0).cross(self.v2 - self.v0).length() * 0.5
    }

    #[inline]
    pub fn min_z(&self) -> f64 {
        self.v0.z.min(self.v1.z).min(self.v2.z)
    }

    #[inline]
    pub fn max_z(&self) -> f64 {
        self.v0.z.max(self.v1.z).max(self.v2.z)
    }

    pub fn is_degenerate(&self) -> bool {
        let finite = self.v0.x.is_finite()
            && self.v0.y.is_finite()
            && self.v0.z.is_finite()
            && self.v1.x.is_finite()
            && self.v1.y.is_finite()
            && self.v1.z.is_finite()
            && self.v2.x.is_finite()
            && self.v2.y.is_finite()
            && self.v2.z.is_finite();
        !finite || self.area() < 1e-10
    }

    #[inline]
    pub fn signed_volume_contrib(&self) -> f64 {
        self.v0.dot(self.v1.cross(self.v2)) / 6.0
    }

    #[inline]
    pub fn vertices(&self) -> [Vec3; 3] {
        [self.v0, self.v1, self.v2]
    }
}

#[derive(Debug, Clone, Default)]
pub struct MeshReport {
    pub triangle_count: usize,
    pub unique_vertices: usize,
    pub degenerate_removed: usize,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub is_watertight: bool,
    pub surface_area_mm2: f64,
    pub volume_mm3: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct QVert(i64, i64, i64);

impl QVert {
    fn from_vec3(v: Vec3, inv_tol: f64) -> Self {
        Self(
            (v.x * inv_tol).round() as i64,
            (v.y * inv_tol).round() as i64,
            (v.z * inv_tol).round() as i64,
        )
    }
}

#[derive(Debug, Clone)]
pub struct Mesh {
    pub name: String,
    pub triangles: Vec<Triangle>,
    bounds: Aabb3,
}

impl Mesh {
    pub fn new(name: impl Into<String>, triangles: Vec<Triangle>) -> Self {
        let mut m = Self {
            name: name.into(),
            triangles,
            bounds: Aabb3::empty(),
        };
        m.recompute_bounds();
        m
    }

    pub fn recompute_bounds(&mut self) {
        let mut b = Aabb3::empty();
        for t in &self.triangles {
            b.expand_point(t.v0);
            b.expand_point(t.v1);
            b.expand_point(t.v2);
        }
        self.bounds = b;
    }

    #[inline]
    pub fn bounds(&self) -> Aabb3 {
        self.bounds
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.triangles.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    pub fn transform(&mut self, mat: &Mat4) {
        for tri in &mut self.triangles {
            tri.v0 = mat.transform_point(tri.v0);
            tri.v1 = mat.transform_point(tri.v1);
            tri.v2 = mat.transform_point(tri.v2);
            tri.normal = (tri.v1 - tri.v0).cross(tri.v2 - tri.v0).normalized();
        }
        self.recompute_bounds();
    }

    pub fn place_on_plate(&mut self, center_x: f64, center_y: f64, z_elevation: f64) {
        if self.is_empty() {
            return;
        }
        let c = self.bounds.center();
        let delta = Vec3::new(
            center_x - c.x,
            center_y - c.y,
            z_elevation - self.bounds.min.z,
        );
        self.transform(&Mat4::translation(delta));
    }

    pub fn clean_and_validate(&mut self, weld_tol: f64) -> MeshReport {
        let initial = self.triangles.len();
        self.triangles.retain(|t| !t.is_degenerate());
        let degenerate_removed = initial - self.triangles.len();

        let inv_tol = if weld_tol > 1e-9 {
            1.0 / weld_tol
        } else {
            1e6
        };
        let mut map: HashMap<QVert, usize> = HashMap::new();
        let mut unique = Vec::new();
        let mut indexed = Vec::with_capacity(self.triangles.len());

        let mut intern = |v: Vec3| -> usize {
            let q = QVert::from_vec3(v, inv_tol);
            if let Some(&id) = map.get(&q) {
                id
            } else {
                let id = unique.len();
                unique.push(v);
                map.insert(q, id);
                id
            }
        };

        for tri in &self.triangles {
            let a = intern(tri.v0);
            let b = intern(tri.v1);
            let c = intern(tri.v2);
            if a != b && b != c && c != a {
                indexed.push([a, b, c]);
            }
        }

        let mut edges: HashMap<(usize, usize), usize> = HashMap::new();
        for &[a, b, c] in &indexed {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                let k = if u < v { (u, v) } else { (v, u) };
                *edges.entry(k).or_insert(0) += 1;
            }
        }

        let mut boundary_edges = 0;
        let mut non_manifold_edges = 0;
        for &cnt in edges.values() {
            if cnt == 1 {
                boundary_edges += 1;
            } else if cnt > 2 {
                non_manifold_edges += 1;
            }
        }

        let mut area = 0.0;
        let mut vol = 0.0;
        for tri in &self.triangles {
            area += tri.area();
            vol += tri.signed_volume_contrib();
        }
        self.recompute_bounds();

        MeshReport {
            triangle_count: self.triangles.len(),
            unique_vertices: unique.len(),
            degenerate_removed,
            boundary_edges,
            non_manifold_edges,
            is_watertight: boundary_edges == 0 && non_manifold_edges == 0 && !self.is_empty(),
            surface_area_mm2: area,
            volume_mm3: vol.abs(),
        }
    }

    pub fn load_from_file(path: &Path) -> Result<Self, MeshError> {
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(|s| s.to_ascii_lowercase())
            .unwrap_or_default();
        let name = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("model")
            .to_string();

        let mut file = File::open(path).map_err(|e| MeshError::Io(e.to_string()))?;
        let mut bytes = Vec::new();
        file.read_to_end(&mut bytes)
            .map_err(|e| MeshError::Io(e.to_string()))?;

        if ext == "obj" {
            Self::from_obj_bytes(&name, &bytes)
        } else {
            Self::from_stl_bytes(&name, &bytes)
        }
    }

    pub fn from_stl_bytes(name: &str, bytes: &[u8]) -> Result<Self, MeshError> {
        if bytes.len() < 15 {
            return Err(MeshError::InvalidFormat("STL too short".into()));
        }
        let binary_match = if bytes.len() >= 84 {
            let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
            84usize.saturating_add(count.saturating_mul(50)) == bytes.len()
        } else {
            false
        };
        let is_solid = bytes
            .get(..5)
            .map(|b| b.eq_ignore_ascii_case(b"solid"))
            .unwrap_or(false);
        if is_solid && !binary_match {
            Self::parse_ascii_stl(name, bytes)
        } else {
            Self::parse_binary_stl(name, bytes)
        }
    }

    fn parse_binary_stl(name: &str, bytes: &[u8]) -> Result<Self, MeshError> {
        if bytes.len() < 84 {
            return Err(MeshError::InvalidFormat("Truncated binary STL".into()));
        }
        let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        let expected = 84usize
            .checked_add(
                count
                    .checked_mul(50)
                    .ok_or_else(|| MeshError::InvalidFormat("STL size overflow".into()))?,
            )
            .ok_or_else(|| MeshError::InvalidFormat("STL size overflow".into()))?;
        if bytes.len() < expected {
            return Err(MeshError::InvalidFormat("Binary STL truncated".into()));
        }

        let mut tris = Vec::with_capacity(count);
        for i in 0..count {
            let off = 84 + i * 50;
            let rf = |p: usize| -> f64 {
                f32::from_le_bytes([bytes[p], bytes[p + 1], bytes[p + 2], bytes[p + 3]]) as f64
            };
            let n = Vec3::new(rf(off), rf(off + 4), rf(off + 8));
            let v0 = Vec3::new(rf(off + 12), rf(off + 16), rf(off + 20));
            let v1 = Vec3::new(rf(off + 24), rf(off + 28), rf(off + 32));
            let v2 = Vec3::new(rf(off + 36), rf(off + 40), rf(off + 44));
            tris.push(Triangle::with_normal(v0, v1, v2, n));
        }
        if tris.is_empty() {
            return Err(MeshError::EmptyMesh);
        }
        Ok(Self::new(name, tris))
    }

    fn parse_ascii_stl(name: &str, bytes: &[u8]) -> Result<Self, MeshError> {
        let reader = BufReader::new(bytes);
        let mut tris = Vec::new();
        let mut normal = Vec3::zero();
        let mut verts = [Vec3::zero(); 3];
        let mut idx = 0usize;

        for line_res in reader.lines() {
            let line = line_res.map_err(|e| MeshError::Io(e.to_string()))?;
            let mut parts = line.trim().split_whitespace();
            match parts.next() {
                Some("facet") => {
                    if parts.next() == Some("normal") {
                        normal = Vec3::new(
                            parse_f64(parts.next())?,
                            parse_f64(parts.next())?,
                            parse_f64(parts.next())?,
                        );
                    }
                    idx = 0;
                }
                Some("vertex") => {
                    if idx < 3 {
                        verts[idx] = Vec3::new(
                            parse_f64(parts.next())?,
                            parse_f64(parts.next())?,
                            parse_f64(parts.next())?,
                        );
                        idx += 1;
                    }
                }
                Some("endfacet") => {
                    if idx == 3 {
                        tris.push(Triangle::with_normal(verts[0], verts[1], verts[2], normal));
                    }
                    idx = 0;
                }
                _ => {}
            }
        }
        if tris.is_empty() {
            return Err(MeshError::EmptyMesh);
        }
        Ok(Self::new(name, tris))
    }

    pub fn from_obj_bytes(name: &str, bytes: &[u8]) -> Result<Self, MeshError> {
        let reader = BufReader::new(bytes);
        let mut verts = Vec::new();
        let mut tris = Vec::new();

        for line_res in reader.lines() {
            let line = line_res.map_err(|e| MeshError::Io(e.to_string()))?;
            let trimmed = line.trim();
            if trimmed.is_empty() || trimmed.starts_with('#') {
                continue;
            }
            let mut parts = trimmed.split_whitespace();
            match parts.next() {
                Some("v") => {
                    verts.push(Vec3::new(
                        parse_f64(parts.next())?,
                        parse_f64(parts.next())?,
                        parse_f64(parts.next())?,
                    ));
                }
                Some("f") => {
                    let mut idxs = Vec::new();
                    for tok in parts {
                        let s = tok.split('/').next().unwrap_or("");
                        if let Ok(raw) = s.parse::<isize>() {
                            let resolved = if raw > 0 {
                                (raw - 1) as usize
                            } else if raw < 0 {
                                verts.len().saturating_sub((-raw) as usize)
                            } else {
                                continue;
                            };
                            if resolved < verts.len() {
                                idxs.push(resolved);
                            }
                        }
                    }
                    if idxs.len() >= 3 {
                        let v0 = verts[idxs[0]];
                        for k in 1..(idxs.len() - 1) {
                            tris.push(Triangle::new(v0, verts[idxs[k]], verts[idxs[k + 1]]));
                        }
                    }
                }
                _ => {}
            }
        }
        if tris.is_empty() {
            return Err(MeshError::EmptyMesh);
        }
        Ok(Self::new(name, tris))
    }

    pub fn write_binary_stl(&self, path: &Path) -> Result<(), MeshError> {
        let file = File::create(path).map_err(|e| MeshError::Io(e.to_string()))?;
        let mut w = BufWriter::new(file);
        let mut header = [0u8; 80];
        let tag = b"resin-msla-slicer binary STL";
        header[..tag.len()].copy_from_slice(tag);
        w.write_all(&header).map_err(|e| MeshError::Io(e.to_string()))?;
        w.write_all(&(self.triangles.len() as u32).to_le_bytes())
            .map_err(|e| MeshError::Io(e.to_string()))?;
        for t in &self.triangles {
            let vals = [
                t.normal.x, t.normal.y, t.normal.z, t.v0.x, t.v0.y, t.v0.z, t.v1.x, t.v1.y,
                t.v1.z, t.v2.x, t.v2.y, t.v2.z,
            ];
            for v in vals {
                w.write_all(&(v as f32).to_le_bytes())
                    .map_err(|e| MeshError::Io(e.to_string()))?;
            }
            w.write_all(&0u16.to_le_bytes())
                .map_err(|e| MeshError::Io(e.to_string()))?;
        }
        w.flush().map_err(|e| MeshError::Io(e.to_string()))
    }

    /// Generates an axis-aligned box seated at Z = 0.
    pub fn primitive_box(name: &str, width: f64, depth: f64, height: f64) -> Self {
        let hx = width * 0.5;
        let hy = depth * 0.5;
        let p = [
            Vec3::new(-hx, -hy, 0.0),
            Vec3::new(hx, -hy, 0.0),
            Vec3::new(hx, hy, 0.0),
            Vec3::new(-hx, hy, 0.0),
            Vec3::new(-hx, -hy, height),
            Vec3::new(hx, -hy, height),
            Vec3::new(hx, hy, height),
            Vec3::new(-hx, hy, height),
        ];
        Self::new(
            name,
            vec![
                Triangle::new(p[0], p[2], p[1]),
                Triangle::new(p[0], p[3], p[2]),
                Triangle::new(p[4], p[5], p[6]),
                Triangle::new(p[4], p[6], p[7]),
                Triangle::new(p[0], p[1], p[5]),
                Triangle::new(p[0], p[5], p[4]),
                Triangle::new(p[2], p[3], p[7]),
                Triangle::new(p[2], p[7], p[6]),
                Triangle::new(p[3], p[0], p[4]),
                Triangle::new(p[3], p[4], p[7]),
                Triangle::new(p[1], p[2], p[6]),
                Triangle::new(p[1], p[6], p[5]),
            ],
        )
    }

    /// Generates a closed UV sphere seated at Z = 0.
    pub fn primitive_sphere(name: &str, radius: f64, rings: usize, sectors: usize) -> Self {
        let rings = rings.max(6);
        let sectors = sectors.max(8);
        let mut tris = Vec::new();
        let south_pole = Vec3::new(0.0, 0.0, 0.0);
        let north_pole = Vec3::new(0.0, 0.0, 2.0 * radius);

        let ring_pt = |r: usize, s: usize| -> Vec3 {
            let th = (r as f64) * std::f64::consts::PI / (rings as f64);
            let ph = (s % sectors) as f64 * std::f64::consts::TAU / (sectors as f64);
            Vec3::new(
                radius * th.sin() * ph.cos(),
                radius * th.sin() * ph.sin(),
                radius + radius * (-th.cos()),
            )
        };

        // Bottom cap around south pole (r = 0..1)
        for s in 0..sectors {
            let p1 = ring_pt(1, s);
            let p2 = ring_pt(1, s + 1);
            tris.push(Triangle::new(south_pole, p2, p1));
        }

        // Middle bands
        for r in 1..(rings - 1) {
            for s in 0..sectors {
                let p00 = ring_pt(r, s);
                let p01 = ring_pt(r, s + 1);
                let p10 = ring_pt(r + 1, s);
                let p11 = ring_pt(r + 1, s + 1);
                tris.push(Triangle::new(p00, p01, p11));
                tris.push(Triangle::new(p00, p11, p10));
            }
        }

        // Top cap around north pole (r = rings-1..rings)
        for s in 0..sectors {
            let p1 = ring_pt(rings - 1, s);
            let p2 = ring_pt(rings - 1, s + 1);
            tris.push(Triangle::new(north_pole, p1, p2));
        }

        Self::new(name, tris)
    }

    /// Generates a bridge/arch mesh with an elevated horizontal overhang for
    /// testing MSLA island detection and support pillar generation.
    pub fn primitive_arch(name: &str) -> Self {
        let mut left = Self::primitive_box("left", 6.0, 10.0, 12.0);
        left.transform(&Mat4::translation(Vec3::new(-10.0, 0.0, 0.0)));
        let mut right = Self::primitive_box("right", 6.0, 10.0, 12.0);
        right.transform(&Mat4::translation(Vec3::new(10.0, 0.0, 0.0)));
        let mut top = Self::primitive_box("top", 26.0, 10.0, 4.0);
        top.transform(&Mat4::translation(Vec3::new(0.0, 0.0, 12.0)));

        let mut tris = left.triangles;
        tris.extend(right.triangles);
        tris.extend(top.triangles);
        Self::new(name, tris)
    }
}

/// Evaluates canonical tilt angles (e.g. 0, 30, 45 degrees) to minimize
/// Z build height and downward-facing overhang area.
pub fn auto_orient_mesh(mesh: &mut Mesh, overhang_deg: f64) -> (f64, f64) {
    let candidates: [(f64, f64); 7] = [
        (0.0, 0.0),
        (30.0, 0.0),
        (45.0, 0.0),
        (0.0, 30.0),
        (0.0, 45.0),
        (90.0, 0.0),
        (0.0, 90.0),
    ];
    let threshold_nz = -(overhang_deg.clamp(1.0, 89.0).to_radians().sin());
    let mut best = (0.0, 0.0);
    let mut best_score = f64::INFINITY;
    let mut best_mat = Mat4::identity();

    for &(rx, ry) in &candidates {
        let mat = Mat4::rotation_y(ry.to_radians()).mul_mat(&Mat4::rotation_x(rx.to_radians()));
        let mut copy = mesh.clone();
        copy.transform(&mat);
        copy.place_on_plate(0.0, 0.0, 0.0);
        let overhang_area: f64 = copy
            .triangles
            .iter()
            .filter(|t| t.normal.z < threshold_nz && t.min_z() > 0.05)
            .map(|t| t.area())
            .sum();
        let h = copy.bounds().size().z;
        let score = overhang_area * 1.5 + h * 3.0;
        if score < best_score {
            best_score = score;
            best = (rx, ry);
            best_mat = mat;
        }
    }

    mesh.transform(&best_mat);
    best
}

fn parse_f64(tok: Option<&str>) -> Result<f64, MeshError> {
    let s = tok.ok_or_else(|| MeshError::InvalidFormat("Missing float".into()))?;
    s.parse::<f64>()
        .map_err(|e| MeshError::InvalidFormat(format!("Invalid float '{s}': {e}")))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_and_sphere_watertight() {
        let mut b = Mesh::primitive_box("box", 10.0, 10.0, 10.0);
        let rep = b.clean_and_validate(1e-4);
        assert!(rep.is_watertight);
        assert!((rep.volume_mm3 - 1000.0).abs() < 1e-5);

        let mut s = Mesh::primitive_sphere("sphere", 8.0, 16, 24);
        let srep = s.clean_and_validate(1e-4);
        assert!(srep.is_watertight);
        assert!(srep.volume_mm3 > 1800.0);
    }

    #[test]
    fn stl_round_trip_preserves_triangles() {
        let arch = Mesh::primitive_arch("arch");
        let tmp = std::env::temp_dir().join("resin_msla_arch_test.stl");
        arch.write_binary_stl(&tmp).expect("write STL");
        let loaded = Mesh::load_from_file(&tmp).expect("read STL");
        let _ = std::fs::remove_file(&tmp);
        assert_eq!(loaded.len(), arch.len());
    }
}
