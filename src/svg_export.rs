//! SVG layer & support-plan inspector and JSON print summary exporter
//! for Resin MSLA / DLP slicing.

use crate::math::Aabb2;
use crate::printer::{PrintEstimate, PrinterProfile, ResinProfile};
use crate::slicer::SliceLayer;
use crate::supports::ResinSupportPlan;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

/// Writes a color-coded SVG diagram of a single `SliceLayer` together with
/// any support cross-sections and detected island markers at that height.
pub fn write_layer_inspector_svg(
    path: &Path,
    layer: &SliceLayer,
    support_plan: &ResinSupportPlan,
    printer: &PrinterProfile,
) -> io::Result<()> {
    let sup_regs = support_plan.slice_at_z(layer.z_mm);
    let mut bounds = Aabb2::new(
        crate::math::Vec2::zero(),
        crate::math::Vec2::new(printer.screen_width_mm, printer.screen_depth_mm),
    );
    for r in &layer.regions {
        bounds.expand_box(&r.outer.bounds);
    }

    let file = File::create(path)?;
    let mut w = BufWriter::new(file);

    writeln!(
        w,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {:.2} {:.2}\" width=\"960\" height=\"540\" style=\"background:#0f172a\">",
        printer.screen_width_mm, printer.screen_depth_mm
    )?;
    writeln!(
        w,
        "  <title>MSLA Layer {} (Z = {:.3} mm)</title>",
        layer.index, layer.z_mm
    )?;

    // LCD screen boundary
    writeln!(
        w,
        "  <rect x=\"0\" y=\"0\" width=\"{:.2}\" height=\"{:.2}\" fill=\"none\" stroke=\"#334155\" stroke-width=\"0.6\"/>",
        printer.screen_width_mm, printer.screen_depth_mm
    )?;

    // Support cross-sections (amber)
    for reg in &sup_regs {
        let pts_str = format_svg_points(&reg.outer.points);
        writeln!(
            w,
            "  <polygon points=\"{pts_str}\" fill=\"#f59e0b\" fill-opacity=\"0.45\" stroke=\"#fbbf24\" stroke-width=\"0.15\"/>"
        )?;
    }

    // Part regions (cyan fill, even-odd holes)
    for reg in &layer.regions {
        let mut d = format_svg_path_loop(&reg.outer.points);
        for hole in &reg.holes {
            d.push(' ');
            d.push_str(&format_svg_path_loop(&hole.points));
        }
        writeln!(
            w,
            "  <path d=\"{d}\" fill=\"#38bdf8\" fill-opacity=\"0.75\" fill-rule=\"evenodd\" stroke=\"#e0f2fe\" stroke-width=\"0.2\"/>"
        )?;
    }

    // Highlight islands on this layer
    for isl in &support_plan.islands {
        if isl.layer_index == layer.index {
            writeln!(
                w,
                "  <circle cx=\"{:.3}\" cy=\"{:.3}\" r=\"1.2\" fill=\"none\" stroke=\"#ef4444\" stroke-width=\"0.35\"/>",
                isl.centroid.x, isl.centroid.y
            )?;
        }
    }

    writeln!(w, "</svg>")?;
    w.flush()
}

fn format_svg_points(pts: &[crate::math::Vec2]) -> String {
    let mut s = String::with_capacity(pts.len() * 16);
    for (i, p) in pts.iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        s.push_str(&format!("{:.3},{:.3}", p.x, p.y));
    }
    s
}

fn format_svg_path_loop(pts: &[crate::math::Vec2]) -> String {
    if pts.is_empty() {
        return String::new();
    }
    let mut s = format!("M {:.3} {:.3}", pts[0].x, pts[0].y);
    for p in &pts[1..] {
        s.push_str(&format!(" L {:.3} {:.3}", p.x, p.y));
    }
    s.push_str(" Z");
    s
}

/// Writes a JSON print job summary report.
pub fn write_resin_report_json(
    path: &Path,
    part_name: &str,
    printer: &PrinterProfile,
    resin: &ResinProfile,
    estimate: &PrintEstimate,
    support_plan: &ResinSupportPlan,
) -> io::Result<()> {
    let file = File::create(path)?;
    let mut w = BufWriter::new(file);

    writeln!(w, "{{")?;
    writeln!(w, "  \"part_name\": \"{}\",", escape_json(part_name))?;
    writeln!(w, "  \"printer_id\": \"{}\",", escape_json(&printer.id))?;
    writeln!(w, "  \"printer_name\": \"{}\",", escape_json(&printer.name))?;
    writeln!(w, "  \"resolution_px\": [{}, {}],", printer.width_px, printer.height_px)?;
    writeln!(w, "  \"resin_id\": \"{}\",", escape_json(&resin.id))?;
    writeln!(w, "  \"resin_name\": \"{}\",", escape_json(&resin.name))?;
    writeln!(w, "  \"layer_count\": {},", estimate.layer_count)?;
    writeln!(w, "  \"total_exposure_s\": {:.2},", estimate.total_exposure_s)?;
    writeln!(w, "  \"total_motion_s\": {:.2},", estimate.total_motion_s)?;
    writeln!(w, "  \"total_time_s\": {:.2},", estimate.total_time_s)?;
    writeln!(w, "  \"resin_volume_ml\": {:.3},", estimate.resin_volume_ml)?;
    writeln!(w, "  \"resin_mass_g\": {:.3},", estimate.resin_mass_g)?;
    writeln!(w, "  \"detected_islands\": {},", support_plan.islands.len())?;
    writeln!(w, "  \"support_pillars\": {},", support_plan.pillars.len())?;
    writeln!(w, "  \"support_braces\": {}", support_plan.braces.len())?;
    writeln!(w, "}}")?;
    w.flush()
}

fn escape_json(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec2;
    use crate::slicer::{Contour, PolygonWithHoles};

    #[test]
    fn svg_and_json_exporters_write_valid_output() {
        let layer = SliceLayer {
            index: 0,
            z_mm: 0.05,
            regions: vec![PolygonWithHoles {
                outer: Contour::from_points(
                    vec![
                        Vec2::new(10.0, 10.0),
                        Vec2::new(30.0, 10.0),
                        Vec2::new(30.0, 30.0),
                        Vec2::new(10.0, 30.0),
                    ],
                    false,
                ),
                holes: Vec::new(),
            }],
        };
        let printer = PrinterProfile::generic_4k();
        let resin = ResinProfile::standard_gray();
        let plan = ResinSupportPlan::default();
        let est = PrintEstimate::default();

        let svg_path = std::env::temp_dir().join("resin_msla_inspector.svg");
        write_layer_inspector_svg(&svg_path, &layer, &plan, &printer).expect("write SVG");
        let svg = std::fs::read_to_string(&svg_path).expect("read SVG");
        let _ = std::fs::remove_file(&svg_path);
        assert!(svg.contains("<svg"));
        assert!(svg.contains("<path"));

        let json_path = std::env::temp_dir().join("resin_msla_report.json");
        write_resin_report_json(&json_path, "test", &printer, &resin, &est, &plan)
            .expect("write JSON");
        let json = std::fs::read_to_string(&json_path).expect("read JSON");
        let _ = std::fs::remove_file(&json_path);
        assert!(json.contains("\"printer_id\": \"4K\""));
    }
}
