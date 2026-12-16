//! LCD MSLA/DLP printer profiles, resin material presets, and print-time /
//! resin-consumption estimation.

use crate::layout::ScreenBounds;
use crate::rasterizer::{RasterConfig, RleLayer};
use std::fmt;

#[derive(Debug, Clone)]
pub struct PrinterProfile {
    pub id: String,
    pub name: String,
    pub width_px: u32,
    pub height_px: u32,
    pub screen_width_mm: f64,
    pub screen_depth_mm: f64,
    pub max_z_mm: f64,
}

impl PrinterProfile {
    pub fn builtins() -> Vec<Self> {
        vec![
            Self::generic_4k(),
            Self::generic_8k(),
            Self::generic_12k(),
            Self::generic_16k(),
        ]
    }

    pub fn find_by_id(id: &str) -> Option<Self> {
        let lower = id.trim().to_ascii_lowercase();
        Self::builtins()
            .into_iter()
            .find(|p| p.id.to_ascii_lowercase() == lower)
    }

    pub fn generic_4k() -> Self {
        Self {
            id: "4K".to_string(),
            name: "Generic-MSLA-4K-Mono".to_string(),
            width_px: 3840,
            height_px: 2400,
            screen_width_mm: 134.4,
            screen_depth_mm: 84.0,
            max_z_mm: 165.0,
        }
    }

    pub fn generic_8k() -> Self {
        Self {
            id: "8K".to_string(),
            name: "Generic-MSLA-8K-Mono".to_string(),
            width_px: 7680,
            height_px: 4320,
            screen_width_mm: 218.88,
            screen_depth_mm: 122.904,
            max_z_mm: 210.0,
        }
    }

    pub fn generic_12k() -> Self {
        Self {
            id: "12K".to_string(),
            name: "Generic-MSLA-12K-Mono".to_string(),
            width_px: 11520,
            height_px: 5120,
            screen_width_mm: 218.88,
            screen_depth_mm: 122.88,
            max_z_mm: 220.0,
        }
    }

    pub fn generic_16k() -> Self {
        Self {
            id: "16K".to_string(),
            name: "Generic-MSLA-16K-Mono".to_string(),
            width_px: 15120,
            height_px: 6230,
            screen_width_mm: 211.68,
            screen_depth_mm: 118.37,
            max_z_mm: 220.0,
        }
    }

    pub fn pixel_pitch_x_mm(&self) -> f64 {
        self.screen_width_mm / (self.width_px.max(1) as f64)
    }

    pub fn pixel_pitch_y_mm(&self) -> f64 {
        self.screen_depth_mm / (self.height_px.max(1) as f64)
    }

    pub fn screen_bounds(&self) -> ScreenBounds {
        ScreenBounds {
            width_mm: self.screen_width_mm,
            depth_mm: self.screen_depth_mm,
            max_z_mm: self.max_z_mm,
        }
    }

    pub fn to_raster_config(&self, ssaa_level: u8) -> RasterConfig {
        RasterConfig {
            width_px: self.width_px,
            height_px: self.height_px,
            screen_width_mm: self.screen_width_mm,
            screen_depth_mm: self.screen_depth_mm,
            ssaa_level,
            bottom_erosion_layers: 4,
            bottom_erosion_px: 1,
            mirror_x: true,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ResinProfile {
    pub id: String,
    pub name: String,
    pub density_g_cm3: f64,
    pub normal_exposure_s: f64,
    pub bottom_exposure_s: f64,
    pub bottom_layer_count: usize,
    pub lift_distance_mm: f64,
    pub lift_speed_mm_min: f64,
    pub retract_speed_mm_min: f64,
    pub rest_before_lift_s: f64,
    pub rest_after_retract_s: f64,
}

impl ResinProfile {
    pub fn builtins() -> Vec<Self> {
        vec![
            Self::standard_gray(),
            Self::abs_like(),
            Self::tough_engineering(),
            Self::water_washable(),
        ]
    }

    pub fn find_by_id(id: &str) -> Option<Self> {
        let lower = id.trim().to_ascii_lowercase();
        Self::builtins()
            .into_iter()
            .find(|r| r.id.to_ascii_lowercase() == lower)
    }

    pub fn standard_gray() -> Self {
        Self {
            id: "standard".to_string(),
            name: "Standard Photopolymer Gray".to_string(),
            density_g_cm3: 1.12,
            normal_exposure_s: 2.3,
            bottom_exposure_s: 28.0,
            bottom_layer_count: 5,
            lift_distance_mm: 6.0,
            lift_speed_mm_min: 65.0,
            retract_speed_mm_min: 180.0,
            rest_before_lift_s: 0.5,
            rest_after_retract_s: 1.0,
        }
    }

    pub fn abs_like() -> Self {
        Self {
            id: "abs-like".to_string(),
            name: "ABS-Like High Precision".to_string(),
            density_g_cm3: 1.15,
            normal_exposure_s: 2.8,
            bottom_exposure_s: 32.0,
            bottom_layer_count: 6,
            lift_distance_mm: 7.0,
            lift_speed_mm_min: 60.0,
            retract_speed_mm_min: 150.0,
            rest_before_lift_s: 0.5,
            rest_after_retract_s: 1.0,
        }
    }

    pub fn tough_engineering() -> Self {
        Self {
            id: "tough".to_string(),
            name: "Tough Engineering Resin".to_string(),
            density_g_cm3: 1.18,
            normal_exposure_s: 3.4,
            bottom_exposure_s: 38.0,
            bottom_layer_count: 6,
            lift_distance_mm: 8.0,
            lift_speed_mm_min: 50.0,
            retract_speed_mm_min: 140.0,
            rest_before_lift_s: 0.8,
            rest_after_retract_s: 1.5,
        }
    }

    pub fn water_washable() -> Self {
        Self {
            id: "water-washable".to_string(),
            name: "Water-Washable Rapid".to_string(),
            density_g_cm3: 1.10,
            normal_exposure_s: 2.0,
            bottom_exposure_s: 25.0,
            bottom_layer_count: 4,
            lift_distance_mm: 6.0,
            lift_speed_mm_min: 70.0,
            retract_speed_mm_min: 180.0,
            rest_before_lift_s: 0.5,
            rest_after_retract_s: 0.8,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct PrintEstimate {
    pub layer_count: usize,
    pub total_exposure_s: f64,
    pub total_motion_s: f64,
    pub total_time_s: f64,
    pub resin_volume_ml: f64,
    pub resin_mass_g: f64,
}

impl fmt::Display for PrintEstimate {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let hours = (self.total_time_s / 3600.0).floor();
        let mins = ((self.total_time_s % 3600.0) / 60.0).floor();
        let secs = self.total_time_s % 60.0;
        writeln!(f, "Layers:           {}", self.layer_count)?;
        writeln!(f, "Exposure time:    {:.1} s", self.total_exposure_s)?;
        writeln!(f, "Z-motion time:    {:.1} s", self.total_motion_s)?;
        writeln!(
            f,
            "Total print time: {:.0}h {:02.0}m {:04.1}s",
            hours, mins, secs
        )?;
        writeln!(f, "Resin volume:     {:.2} mL", self.resin_volume_ml)?;
        write!(f, "Resin mass:       {:.2} g", self.resin_mass_g)
    }
}

pub fn estimate_print(
    layers: &[RleLayer],
    printer: &PrinterProfile,
    resin: &ResinProfile,
    layer_thickness_mm: f64,
) -> PrintEstimate {
    let mut exp_s = 0.0;
    let mut lit_px_total = 0u64;

    for (i, layer) in layers.iter().enumerate() {
        lit_px_total += layer.lit_pixels;
        if i < resin.bottom_layer_count {
            exp_s += resin.bottom_exposure_s;
        } else {
            exp_s += resin.normal_exposure_s;
        }
    }

    let lift_s = resin.lift_distance_mm / (resin.lift_speed_mm_min / 60.0).max(0.1);
    let retract_s = resin.lift_distance_mm / (resin.retract_speed_mm_min / 60.0).max(0.1);
    let motion_per_layer =
        lift_s + retract_s + resin.rest_before_lift_s + resin.rest_after_retract_s;
    let motion_s = (layers.len() as f64) * motion_per_layer;

    let pixel_area_mm2 = printer.pixel_pitch_x_mm() * printer.pixel_pitch_y_mm();
    let vol_mm3 = (lit_px_total as f64) * pixel_area_mm2 * layer_thickness_mm;
    let vol_ml = vol_mm3 * 1e-3;
    let mass_g = vol_ml * resin.density_g_cm3;

    PrintEstimate {
        layer_count: layers.len(),
        total_exposure_s: exp_s,
        total_motion_s: motion_s,
        total_time_s: exp_s + motion_s,
        resin_volume_ml: vol_ml,
        resin_mass_g: mass_g,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn printer_and_resin_presets_lookup() {
        assert!(PrinterProfile::find_by_id("8k").is_some());
        assert!(PrinterProfile::find_by_id("16k").is_some());
        assert!(ResinProfile::find_by_id("tough").is_some());
    }

    #[test]
    fn estimate_print_calculates_volume_and_time() {
        let printer = PrinterProfile::generic_4k();
        let resin = ResinProfile::standard_gray();
        let layer = RleLayer::encode(printer.width_px, printer.height_px, &vec![255; (printer.width_px * printer.height_px) as usize]);
        let est = estimate_print(&[layer], &printer, &resin, 0.05);
        assert!(est.total_time_s > 25.0);
        assert!(est.resin_volume_ml > 0.4);
    }
}
