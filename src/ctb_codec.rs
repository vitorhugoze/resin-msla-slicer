//! Chitubox-style `.ctb` binary MSLA slice container writer & inspector.
//! Encodes printer geometry, exposure settings, layer table, and compact
//! 7-bit run-length grayscale pixel streams.

use crate::codecs::crc32;
use crate::printer::{PrinterProfile, ResinProfile};
use crate::rasterizer::RleLayer;
use std::fs::File;
use std::io::{self, BufWriter, Read, Write};
use std::path::Path;

pub const CTB_MAGIC: u32 = 0x12FD_0086;

#[derive(Debug, Clone)]
pub struct CtbHeaderSummary {
    pub magic: u32,
    pub version: u32,
    pub width_px: u32,
    pub height_px: u32,
    pub layer_height_mm: f32,
    pub layer_count: u32,
    pub total_payload_bytes: usize,
}

/// Writes a `.ctb`-style binary slice container with CRC32-verified layer payloads.
pub fn write_ctb_file(
    path: &Path,
    layers: &[RleLayer],
    printer: &PrinterProfile,
    resin: &ResinProfile,
    layer_height_mm: f64,
) -> io::Result<()> {
    let file = File::create(path)?;
    let mut w = BufWriter::new(file);

    // 48-byte header
    w.write_all(&CTB_MAGIC.to_le_bytes())?;
    w.write_all(&4u32.to_le_bytes())?; // format version 4
    w.write_all(&(printer.screen_width_mm as f32).to_le_bytes())?;
    w.write_all(&(printer.screen_depth_mm as f32).to_le_bytes())?;
    w.write_all(&(printer.max_z_mm as f32).to_le_bytes())?;
    w.write_all(&(layer_height_mm as f32).to_le_bytes())?;
    w.write_all(&(resin.normal_exposure_s as f32).to_le_bytes())?;
    w.write_all(&(resin.bottom_exposure_s as f32).to_le_bytes())?;
    w.write_all(&(resin.bottom_layer_count as u32).to_le_bytes())?;
    w.write_all(&printer.width_px.to_le_bytes())?;
    w.write_all(&printer.height_px.to_le_bytes())?;
    w.write_all(&(layers.len() as u32).to_le_bytes())?;

    for (idx, layer) in layers.iter().enumerate() {
        let z_mm = ((idx as f64) + 0.5) * layer_height_mm;
        let exp_s = if idx < resin.bottom_layer_count {
            resin.bottom_exposure_s
        } else {
            resin.normal_exposure_s
        };
        let payload = encode_ctb_rle(&layer.runs);
        let csum = crc32(&payload);

        w.write_all(&(z_mm as f32).to_le_bytes())?;
        w.write_all(&(exp_s as f32).to_le_bytes())?;
        w.write_all(&(resin.lift_distance_mm as f32).to_le_bytes())?;
        w.write_all(&(resin.lift_speed_mm_min as f32).to_le_bytes())?;
        w.write_all(&(payload.len() as u32).to_le_bytes())?;
        w.write_all(&csum.to_le_bytes())?;
        w.write_all(&payload)?;
    }

    w.flush()
}

/// Encodes `(gray_byte, count)` runs into a compact RLE byte stream:
/// bit 7 of the intensity byte indicates a multi-pixel run (`count` follows as u16/u32);
/// intensities are quantized to 7 bits `[0..127]`.
fn encode_ctb_rle(runs: &[(u8, u32)]) -> Vec<u8> {
    let mut out = Vec::with_capacity(runs.len() * 3);
    for &(val, mut count) in runs {
        let q7 = val >> 1; // 7-bit gray level [0..127]
        while count > 0 {
            if count == 1 {
                out.push(q7);
                count = 0;
            } else {
                let chunk = count.min(u16::MAX as u32) as u16;
                out.push(q7 | 0x80);
                out.extend_from_slice(&chunk.to_le_bytes());
                count -= chunk as u32;
            }
        }
    }
    out
}

/// Reads and validates a `.ctb` binary file, verifying every layer's CRC32 checksum.
pub fn inspect_ctb_file(path: &Path) -> io::Result<CtbHeaderSummary> {
    let mut f = File::open(path)?;
    let mut hdr = [0u8; 48];
    f.read_exact(&mut hdr)?;

    let magic = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
    if magic != CTB_MAGIC {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Invalid CTB magic header",
        ));
    }
    let version = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]);
    let layer_height_mm = f32::from_le_bytes([hdr[20], hdr[21], hdr[22], hdr[23]]);
    let width_px = u32::from_le_bytes([hdr[36], hdr[37], hdr[38], hdr[39]]);
    let height_px = u32::from_le_bytes([hdr[40], hdr[41], hdr[42], hdr[43]]);
    let layer_count = u32::from_le_bytes([hdr[44], hdr[45], hdr[46], hdr[47]]);

    let mut total_payload_bytes = 0usize;
    let mut l_hdr = [0u8; 24];
    for _ in 0..layer_count {
        f.read_exact(&mut l_hdr)?;
        let len = u32::from_le_bytes([l_hdr[16], l_hdr[17], l_hdr[18], l_hdr[19]]) as usize;
        let expected_crc = u32::from_le_bytes([l_hdr[20], l_hdr[21], l_hdr[22], l_hdr[23]]);
        let mut payload = vec![0u8; len];
        f.read_exact(&mut payload)?;
        if crc32(&payload) != expected_crc {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "CTB layer CRC32 mismatch",
            ));
        }
        total_payload_bytes += len;
    }

    Ok(CtbHeaderSummary {
        magic,
        version,
        width_px,
        height_px,
        layer_height_mm,
        layer_count,
        total_payload_bytes,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ctb_write_and_verify_crc32() {
        let pixels = vec![0u8, 255, 255, 128, 0, 0, 0];
        let layer = RleLayer::encode(7, 1, &pixels);
        let printer = PrinterProfile::generic_4k();
        let resin = ResinProfile::standard_gray();
        let path = std::env::temp_dir().join("resin_msla_test.ctb");

        write_ctb_file(&path, &[layer], &printer, &resin, 0.05).expect("write CTB");
        let summary = inspect_ctb_file(&path).expect("inspect CTB");
        let _ = std::fs::remove_file(&path);

        assert_eq!(summary.magic, CTB_MAGIC);
        assert_eq!(summary.layer_count, 1);
        assert!(summary.total_payload_bytes > 0);
    }
}
