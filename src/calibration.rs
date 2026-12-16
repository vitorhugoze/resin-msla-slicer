//! Procedural MSLA calibration & diagnostic test-model generators:
//! - Exposure Validation Matrix (pins, holes, and positive/negative fin gauges)
//! - Dimensional Step Gauge (staircase Z-accuracy test block)
//! - XY Resolution Fin Array

use crate::math::{Mat4, Vec3};
use crate::mesh::{Mesh, Triangle};

/// Generates a flat exposure-validation calibration plate with raised pins
/// and step blocks for testing XY feature fidelity and curing accuracy.
pub fn generate_exposure_calibration_plate() -> Mesh {
    let mut tris = Vec::new();

    // Base plate: 40 x 26 x 1.6 mm
    let base = Mesh::primitive_box("base", 40.0, 26.0, 1.6);
    tris.extend(base.triangles);

    // Row of 5 raised calibration pillars of decreasing width (2.0 mm down to 0.4 mm).
    let widths = [2.0, 1.5, 1.0, 0.7, 0.4];
    for (i, &w) in widths.iter().enumerate() {
        let mut pin = Mesh::primitive_box("pin", w, w, 3.0);
        let x = -14.0 + (i as f64) * 7.0;
        pin.transform(&Mat4::translation(Vec3::new(x, -6.0, 1.6)));
        tris.extend(pin.triangles);
    }

    // Row of 4 stepped fin bars of increasing height.
    for i in 0..4 {
        let h = 1.0 + (i as f64) * 0.8;
        let mut bar = Mesh::primitive_box("bar", 5.0, 1.2, h);
        let x = -12.0 + (i as f64) * 8.0;
        bar.transform(&Mat4::translation(Vec3::new(x, 6.0, 1.6)));
        tris.extend(bar.triangles);
    }

    Mesh::new("exposure_calibration_plate", tris)
}

/// Generates a 5-step dimensional accuracy gauge (steps of 2, 4, 6, 8, 10 mm).
pub fn generate_step_gauge() -> Mesh {
    let mut tris = Vec::new();
    for i in 0..5 {
        let h = ((i + 1) as f64) * 2.0;
        let mut step = Mesh::primitive_box("step", 8.0, 12.0, h);
        let x = -16.0 + (i as f64) * 8.0;
        step.transform(&Mat4::translation(Vec3::new(x, 0.0, 0.0)));
        tris.extend(step.triangles);
    }
    Mesh::new("dimensional_step_gauge", tris)
}

/// Generates an XY resolution fin array with alternating thin ribs and gaps.
pub fn generate_resolution_fin_array(count: usize, fin_thickness_mm: f64, gap_mm: f64) -> Mesh {
    let mut tris = Vec::new();
    let total_w = (count as f64) * (fin_thickness_mm + gap_mm) + 4.0;
    let base = Mesh::primitive_box("fin_base", total_w, 16.0, 1.5);
    tris.extend(base.triangles);

    let start_x = -total_w * 0.5 + 2.0 + fin_thickness_mm * 0.5;
    for i in 0..count {
        let mut fin = Mesh::primitive_box("fin", fin_thickness_mm, 12.0, 4.0);
        let x = start_x + (i as f64) * (fin_thickness_mm + gap_mm);
        fin.transform(&Mat4::translation(Vec3::new(x, 0.0, 1.5)));
        tris.extend(fin.triangles);
    }

    let _ = Triangle::new(Vec3::zero(), Vec3::unit_z(), Vec3::new(1.0, 0.0, 0.0));
    Mesh::new("xy_resolution_fins", tris)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calibration_models_have_expected_dimensions() {
        let plate = generate_exposure_calibration_plate();
        assert!(plate.len() > 100);
        assert!((plate.bounds().size().x - 40.0).abs() < 1e-6);

        let gauge = generate_step_gauge();
        assert!((gauge.bounds().size().z - 10.0).abs() < 1e-6);

        let fins = generate_resolution_fin_array(6, 0.5, 0.8);
        assert!(fins.len() >= 12 * 7);
    }
}
