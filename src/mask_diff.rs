//! Layer-to-layer and regression mask comparison utilities for Resin MSLA / DLP:
//! computes pixel-wise Intersection-over-Union (IoU), Dice coefficient,
//! symmetric difference, and color-coded grayscale diff PNGs.

use crate::codecs::encode_grayscale_png;
use crate::rasterizer::RleLayer;

/// Comparison metrics between two `RleLayer` masks of equal dimensions.
#[derive(Debug, Clone, Default)]
pub struct MaskDiffReport {
    pub width: u32,
    pub height: u32,
    pub matched_lit_pixels: u64,
    pub only_a_pixels: u64,
    pub only_b_pixels: u64,
    pub max_intensity_delta: u8,
    pub mean_abs_error: f64,
    pub iou: f64,
    pub dice: f64,
}

/// Compares two `RleLayer` masks (`a` and `b`) pixel by pixel.
/// Pixels with intensity > 0 are treated as lit for IoU / Dice metrics.
pub fn compare_rle_layers(a: &RleLayer, b: &RleLayer) -> Result<MaskDiffReport, String> {
    if a.width != b.width || a.height != b.height {
        return Err(format!(
            "Dimension mismatch: {}x{} vs {}x{}",
            a.width, a.height, b.width, b.height
        ));
    }
    let pa = a.decode();
    let pb = b.decode();
    let total = pa.len();

    let mut matched = 0u64;
    let mut only_a = 0u64;
    let mut only_b = 0u64;
    let mut max_delta = 0u8;
    let mut sum_err = 0u64;

    for i in 0..total {
        let va = pa[i];
        let vb = pb[i];
        let d = va.abs_diff(vb);
        if d > max_delta {
            max_delta = d;
        }
        sum_err += d as u64;

        match (va > 0, vb > 0) {
            (true, true) => matched += 1,
            (true, false) => only_a += 1,
            (false, true) => only_b += 1,
            (false, false) => {}
        }
    }

    let union = matched + only_a + only_b;
    let iou = if union > 0 {
        (matched as f64) / (union as f64)
    } else {
        1.0
    };
    let denom = 2 * matched + only_a + only_b;
    let dice = if denom > 0 {
        (2.0 * matched as f64) / (denom as f64)
    } else {
        1.0
    };
    let mae = if total > 0 {
        (sum_err as f64) / (total as f64)
    } else {
        0.0
    };

    Ok(MaskDiffReport {
        width: a.width,
        height: a.height,
        matched_lit_pixels: matched,
        only_a_pixels: only_a,
        only_b_pixels: only_b,
        max_intensity_delta: max_delta,
        mean_abs_error: mae,
        iou,
        dice,
    })
}

/// Renders an 8-bit grayscale difference PNG where identical pixels are `0` (black)
/// and differing pixels are amplified by `gain`.
pub fn render_mask_diff_png(a: &RleLayer, b: &RleLayer, gain: u8) -> Result<Vec<u8>, String> {
    if a.width != b.width || a.height != b.height {
        return Err("Dimension mismatch for diff PNG".into());
    }
    let pa = a.decode();
    let pb = b.decode();
    let g = gain.max(1) as u16;
    let diff: Vec<u8> = pa
        .iter()
        .zip(pb.iter())
        .map(|(&va, &vb)| ((va.abs_diff(vb) as u16) * g).min(255) as u8)
        .collect();
    Ok(encode_grayscale_png(a.width, a.height, &diff))
}

/// Computes the symmetric difference ratio between two consecutive layers `i` and `i + 1`.
pub fn consecutive_layer_change_ratio(prev: &RleLayer, next: &RleLayer) -> Result<f64, String> {
    let rep = compare_rle_layers(prev, next)?;
    let total_lit = rep.matched_lit_pixels + rep.only_a_pixels + rep.only_b_pixels;
    if total_lit == 0 {
        return Ok(0.0);
    }
    Ok(((rep.only_a_pixels + rep.only_b_pixels) as f64) / (total_lit as f64))
}

/// Generates a full-stack transition summary across consecutive layers,
/// returning `(layer_index, iou_with_previous)` pairs.
pub fn compute_stack_continuity(layers: &[RleLayer]) -> Vec<(usize, f64)> {
    let mut out = Vec::new();
    for i in 1..layers.len() {
        if let Ok(rep) = compare_rle_layers(&layers[i - 1], &layers[i]) {
            out.push((i, rep.iou));
        }
    }
    out
}

/// Finds the layer transition index with the lowest IoU (sharpest cross-section jump).
pub fn sharpest_transition_layer(layers: &[RleLayer]) -> Option<(usize, f64)> {
    let cont = compute_stack_continuity(layers);
    cont.into_iter()
        .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
}

/// Formats a `MaskDiffReport` as a JSON string for QA tooling.
pub fn format_mask_diff_json(rep: &MaskDiffReport) -> String {
    format!(
        "{{\n  \"width\": {},\n  \"height\": {},\n  \"matched_lit_pixels\": {},\n  \"only_a_pixels\": {},\n  \"only_b_pixels\": {},\n  \"max_intensity_delta\": {},\n  \"mean_abs_error\": {:.4},\n  \"iou\": {:.6},\n  \"dice\": {:.6}\n}}\n",
        rep.width,
        rep.height,
        rep.matched_lit_pixels,
        rep.only_a_pixels,
        rep.only_b_pixels,
        rep.max_intensity_delta,
        rep.mean_abs_error,
        rep.iou,
        rep.dice
    )
}

/// Counts total transitions where consecutive layer change ratio exceeds `threshold`.
pub fn count_abrupt_transitions(layers: &[RleLayer], threshold: f64) -> usize {
    let mut count = 0usize;
    for i in 1..layers.len() {
        if let Ok(r) = consecutive_layer_change_ratio(&layers[i - 1], &layers[i]) {
            if r > threshold {
                count += 1;
            }
        }
    }
    count
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identical_and_shifted_masks_compute_expected_iou() {
        let img_a = vec![255, 255, 0, 0];
        let img_b = vec![0, 255, 255, 0];
        let la = RleLayer::encode(2, 2, &img_a);
        let lb = RleLayer::encode(2, 2, &img_b);

        let same = compare_rle_layers(&la, &la).expect("compare identical");
        assert!((same.iou - 1.0).abs() < 1e-9);
        assert_eq!(same.max_intensity_delta, 0);

        let diff = compare_rle_layers(&la, &lb).expect("compare shifted");
        assert_eq!(diff.matched_lit_pixels, 1);
        assert_eq!(diff.only_a_pixels, 1);
        assert_eq!(diff.only_b_pixels, 1);
        assert!((diff.iou - (1.0 / 3.0)).abs() < 1e-9);

        let png = render_mask_diff_png(&la, &lb, 1).expect("render diff png");
        assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);

        let cont = compute_stack_continuity(&[la.clone(), lb.clone()]);
        assert_eq!(cont.len(), 1);
        assert!(sharpest_transition_layer(&[la.clone(), lb.clone()]).is_some());
        assert_eq!(count_abrupt_transitions(&[la, lb], 0.5), 1);
        let json = format_mask_diff_json(&diff);
        assert!(json.contains("\"iou\""));
        assert!(json.contains("\"dice\""));
    }

    #[test]
    fn empty_masks_have_unit_iou_and_zero_error() {
        let la = RleLayer::encode(4, 4, &[0; 16]);
        let lb = RleLayer::encode(4, 4, &[0; 16]);
        let rep = compare_rle_layers(&la, &lb).expect("compare empty");
        assert!((rep.iou - 1.0).abs() < 1e-9);
        assert!((rep.dice - 1.0).abs() < 1e-9);
        assert!((rep.mean_abs_error - 0.0).abs() < 1e-9);
        assert_eq!(consecutive_layer_change_ratio(&la, &lb).unwrap(), 0.0);
    }

    #[test]
    fn mismatched_dimensions_return_error() {
        let la = RleLayer::encode(2, 2, &[0; 4]);
        let lb = RleLayer::encode(3, 2, &[0; 6]);
        assert!(compare_rle_layers(&la, &lb).is_err());
    }
}
