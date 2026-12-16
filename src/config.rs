//! Key-value configuration loader and serializer for Resin MSLA / DLP jobs.

use crate::hollowing::{HollowConfig, HollowInfill};
use crate::printer::{PrinterProfile, ResinProfile};
use crate::rasterizer::RasterConfig;
use crate::slicer::SliceParams;
use crate::supports::{ResinSupportConfig, SupportWeight};
use std::collections::HashMap;
use std::fs;
use std::path::Path;

/// Parses a `key = value` configuration file to customize slice, hollow,
/// raster, and support settings.
pub fn load_resin_config(
    path: &Path,
    printer: &mut PrinterProfile,
    resin: &mut ResinProfile,
    slice_params: &mut SliceParams,
    raster_config: &mut RasterConfig,
    hollow_config: &mut HollowConfig,
    support_config: &mut ResinSupportConfig,
) -> Result<(), String> {
    let text = fs::read_to_string(path).map_err(|e| e.to_string())?;
    let mut map = HashMap::new();
    for (idx, raw) in text.lines().enumerate() {
        let line = raw.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let Some((k, v)) = line.split_once('=') else {
            return Err(format!("Line {}: expected 'key = value'", idx + 1));
        };
        map.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
    }

    if let Some(v) = map.get("layer_thickness_mm") {
        slice_params.layer_thickness_mm = v.parse().map_err(|_| "invalid layer_thickness_mm")?;
    }
    if let Some(v) = map.get("normal_exposure_s") {
        resin.normal_exposure_s = v.parse().map_err(|_| "invalid normal_exposure_s")?;
    }
    if let Some(v) = map.get("bottom_exposure_s") {
        resin.bottom_exposure_s = v.parse().map_err(|_| "invalid bottom_exposure_s")?;
    }
    if let Some(v) = map.get("bottom_layer_count") {
        resin.bottom_layer_count = v.parse().map_err(|_| "invalid bottom_layer_count")?;
    }
    if let Some(v) = map.get("ssaa_level") {
        raster_config.ssaa_level = v.parse().map_err(|_| "invalid ssaa_level")?;
    }
    if let Some(v) = map.get("mirror_x") {
        raster_config.mirror_x = v.parse().map_err(|_| "invalid mirror_x")?;
    }
    if let Some(v) = map.get("bottom_erosion_px") {
        raster_config.bottom_erosion_px = v.parse().map_err(|_| "invalid bottom_erosion_px")?;
    }
    if let Some(v) = map.get("hollow_enabled") {
        hollow_config.enabled = v.parse().map_err(|_| "invalid hollow_enabled")?;
    }
    if let Some(v) = map.get("wall_thickness_mm") {
        hollow_config.wall_thickness_mm = v.parse().map_err(|_| "invalid wall_thickness_mm")?;
    }
    if let Some(v) = map.get("hollow_infill") {
        hollow_config.infill = match v.to_ascii_lowercase().as_str() {
            "none" => HollowInfill::None,
            "grid" | "grid3d" => HollowInfill::Grid3D,
            _ => return Err(format!("unknown hollow_infill: {v}")),
        };
    }
    if let Some(v) = map.get("supports_enabled") {
        support_config.enabled = v.parse().map_err(|_| "invalid supports_enabled")?;
    }
    if let Some(v) = map.get("support_weight") {
        let w = match v.to_ascii_lowercase().as_str() {
            "light" => SupportWeight::Light,
            "medium" => SupportWeight::Medium,
            "heavy" => SupportWeight::Heavy,
            _ => return Err(format!("unknown support_weight: {v}")),
        };
        *support_config = ResinSupportConfig::from_weight(w);
    }
    if let Some(v) = map.get("printer_id") {
        if let Some(p) = PrinterProfile::find_by_id(v) {
            *printer = p;
        }
    }

    Ok(())
}

/// Serializes the active resin job parameters to a `key = value` configuration file.
pub fn save_resin_config(
    path: &Path,
    printer: &PrinterProfile,
    resin: &ResinProfile,
    slice_params: &SliceParams,
    raster_config: &RasterConfig,
    hollow_config: &HollowConfig,
    support_config: &ResinSupportConfig,
) -> std::io::Result<()> {
    let infill_str = match hollow_config.infill {
        HollowInfill::None => "none",
        HollowInfill::Grid3D => "grid3d",
    };
    let weight_str = match support_config.weight {
        SupportWeight::Light => "light",
        SupportWeight::Medium => "medium",
        SupportWeight::Heavy => "heavy",
    };

    let content = format!(
        "# Resin MSLA Slicer Job Configuration\n\
printer_id = {}\n\
layer_thickness_mm = {:.4}\n\
normal_exposure_s = {:.2}\n\
bottom_exposure_s = {:.2}\n\
bottom_layer_count = {}\n\
ssaa_level = {}\n\
mirror_x = {}\n\
bottom_erosion_px = {}\n\
hollow_enabled = {}\n\
wall_thickness_mm = {:.2}\n\
hollow_infill = {}\n\
supports_enabled = {}\n\
support_weight = {}\n",
        printer.id,
        slice_params.layer_thickness_mm,
        resin.normal_exposure_s,
        resin.bottom_exposure_s,
        resin.bottom_layer_count,
        raster_config.ssaa_level,
        raster_config.mirror_x,
        raster_config.bottom_erosion_px,
        hollow_config.enabled,
        hollow_config.wall_thickness_mm,
        infill_str,
        support_config.enabled,
        weight_str
    );

    fs::write(path, content)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_save_and_load_round_trip() {
        let mut printer = PrinterProfile::generic_4k();
        let mut resin = ResinProfile::standard_gray();
        let mut slice_p = SliceParams::default();
        let mut raster = printer.to_raster_config(4);
        let mut hollow = HollowConfig::default();
        let mut support = ResinSupportConfig::default();

        let path = std::env::temp_dir().join("resin_msla_cfg_test.cfg");
        save_resin_config(&path, &printer, &resin, &slice_p, &raster, &hollow, &support)
            .expect("save cfg");

        raster.ssaa_level = 1;
        slice_p.layer_thickness_mm = 0.1;
        load_resin_config(
            &path,
            &mut printer,
            &mut resin,
            &mut slice_p,
            &mut raster,
            &mut hollow,
            &mut support,
        )
        .expect("load cfg");
        let _ = std::fs::remove_file(&path);

        assert_eq!(raster.ssaa_level, 4);
        assert!((slice_p.layer_thickness_mm - 0.05).abs() < 1e-6);
    }
}
