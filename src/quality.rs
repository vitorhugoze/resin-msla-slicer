//! Layer-by-layer raster exposure coverage & island summary diagnostics
//! for Resin MSLA / DLP slicing.

use crate::printer::PrinterProfile;
use crate::rasterizer::RleLayer;
use crate::supports::ResinSupportPlan;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

#[derive(Debug, Clone, Default)]
pub struct LayerCoverageMetric {
    pub layer_index: usize,
    pub lit_pixels: u64,
    pub exposed_area_mm2: f64,
    pub screen_coverage_pct: f64,
    pub rle_runs: usize,
}

#[derive(Debug, Clone, Default)]
pub struct PrintCoverageReport {
    pub layers: Vec<LayerCoverageMetric>,
    pub peak_area_mm2: f64,
    pub peak_layer_index: usize,
    pub detected_islands: usize,
    pub total_pillars: usize,
    pub total_braces: usize,
}

pub fn analyze_raster_coverage(
    layers: &[RleLayer],
    printer: &PrinterProfile,
    support_plan: &ResinSupportPlan,
) -> PrintCoverageReport {
    let px_w = printer.pixel_pitch_x_mm();
    let px_h = printer.pixel_pitch_y_mm();
    let total_screen_px = (printer.width_px as f64) * (printer.height_px as f64);

    let mut report = PrintCoverageReport {
        detected_islands: support_plan.islands.len(),
        total_pillars: support_plan.pillars.len(),
        total_braces: support_plan.braces.len(),
        ..Default::default()
    };

    for (idx, layer) in layers.iter().enumerate() {
        let area = layer.exposed_area_mm2(px_w, px_h);
        let pct = if total_screen_px > 0.0 {
            (layer.lit_pixels as f64) / total_screen_px * 100.0
        } else {
            0.0
        };
        if area > report.peak_area_mm2 {
            report.peak_area_mm2 = area;
            report.peak_layer_index = idx;
        }
        report.layers.push(LayerCoverageMetric {
            layer_index: idx,
            lit_pixels: layer.lit_pixels,
            exposed_area_mm2: area,
            screen_coverage_pct: pct,
            rle_runs: layer.run_count(),
        });
    }

    report
}

pub fn write_coverage_csv(path: &Path, report: &PrintCoverageReport) -> io::Result<()> {
    let file = File::create(path)?;
    let mut w = BufWriter::new(file);
    writeln!(w, "layer,lit_pixels,exposed_area_mm2,coverage_pct,rle_runs")?;
    for m in &report.layers {
        writeln!(
            w,
            "{},{},{:.3},{:.4},{}",
            m.layer_index, m.lit_pixels, m.exposed_area_mm2, m.screen_coverage_pct, m.rle_runs
        )?;
    }
    w.flush()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coverage_report_tracks_peak_area_and_writes_csv() {
        let printer = PrinterProfile::generic_4k();
        let l0 = RleLayer::encode(printer.width_px, printer.height_px, &vec![0; 100]);
        let l1 = RleLayer::encode(printer.width_px, printer.height_px, &vec![255; 200]);
        let plan = ResinSupportPlan::default();

        let rep = analyze_raster_coverage(&[l0, l1], &printer, &plan);
        assert_eq!(rep.peak_layer_index, 1);
        assert!(rep.peak_area_mm2 > 0.0);

        let csv_path = std::env::temp_dir().join("resin_coverage_test.csv");
        write_coverage_csv(&csv_path, &rep).expect("write CSV");
        let txt = std::fs::read_to_string(&csv_path).expect("read CSV");
        let _ = std::fs::remove_file(&csv_path);
        assert!(txt.contains("layer,lit_pixels,exposed_area_mm2"));
    }
}
