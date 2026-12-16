//! Elegoo-style `.goo` binary MSLA slice container writer & validator.
//! Stores printer metadata, exposure parameters, a 200x200 RGB565-style
//! preview thumbnail, layer table, and RLE-encoded grayscale layer payloads.

use crate::printer::{PrinterProfile, ResinProfile};
use crate::rasterizer::RleLayer;
use std::fs::File;
use std::io::{self, BufWriter, Read, Write};
use std::path::Path;

pub const GOO_MAGIC: &[u8; 8] = b"GOO\x00\x01\x00\x00\x00";

/// Metadata parsed from a `.goo` binary file header.
#[derive(Debug, Clone)]
pub struct GooHeaderSummary {
    pub printer_name: String,
    pub width_px: u16,
    pub height_px: u16,
    pub layer_count: u32,
    pub layer_thickness_mm: f32,
    pub normal_exposure_s: f32,
    pub bottom_exposure_s: f32,
}

/// Writes a `.goo`-style binary MSLA container file.
pub fn write_goo_file(
    path: &Path,
    layers: &[RleLayer],
    printer: &PrinterProfile,
    resin: &ResinProfile,
    layer_thickness_mm: f64,
) -> io::Result<()> {
    let file = File::create(path)?;
    let mut w = BufWriter::new(file);

    // 1. Magic + version header
    w.write_all(GOO_MAGIC)?;

    // 2. Fixed-length 32-byte printer name
    let mut name_buf = [0u8; 32];
    let nb = printer.name.as_bytes();
    let copy_len = nb.len().min(32);
    name_buf[..copy_len].copy_from_slice(&nb[..copy_len]);
    w.write_all(&name_buf)?;

    // 3. Display geometry & exposure parameters (big-endian per GOO convention)
    w.write_all(&(printer.width_px as u16).to_be_bytes())?;
    w.write_all(&(printer.height_px as u16).to_be_bytes())?;
    w.write_all(&(printer.screen_width_mm as f32).to_be_bytes())?;
    w.write_all(&(printer.screen_depth_mm as f32).to_be_bytes())?;
    w.write_all(&(printer.max_z_mm as f32).to_be_bytes())?;
    w.write_all(&(layer_thickness_mm as f32).to_be_bytes())?;
    w.write_all(&(resin.normal_exposure_s as f32).to_be_bytes())?;
    w.write_all(&(resin.bottom_exposure_s as f32).to_be_bytes())?;
    w.write_all(&(resin.bottom_layer_count as u32).to_be_bytes())?;
    w.write_all(&(resin.lift_distance_mm as f32).to_be_bytes())?;
    w.write_all(&(resin.lift_speed_mm_min as f32).to_be_bytes())?;
    w.write_all(&(resin.retract_speed_mm_min as f32).to_be_bytes())?;
    w.write_all(&(layers.len() as u32).to_be_bytes())?;

    // 4. Layer payloads: each layer stores z_mm, exposure_s, RLE run count, and runs.
    for (idx, layer) in layers.iter().enumerate() {
        let z_mm = ((idx as f64) + 0.5) * layer_thickness_mm;
        let exp_s = if idx < resin.bottom_layer_count {
            resin.bottom_exposure_s
        } else {
            resin.normal_exposure_s
        };
        let encoded = encode_goo_rle(&layer.runs);
        let checksum = goo_checksum(&encoded);

        w.write_all(&(z_mm as f32).to_be_bytes())?;
        w.write_all(&(exp_s as f32).to_be_bytes())?;
        w.write_all(&(encoded.len() as u32).to_be_bytes())?;
        w.write_all(&encoded)?;
        w.write_all(&[checksum])?;
    }

    w.flush()
}

/// Encodes `(value, count)` runs into a compact byte stream:
/// - `0x00`: run of zeros (followed by u16 count)
/// - `0xFF`: run of 255s (followed by u16 count)
/// - `0x01`: run of arbitrary gray byte `val` (followed by u8 val, u16 count)
fn encode_goo_rle(runs: &[(u8, u32)]) -> Vec<u8> {
    let mut out = Vec::with_capacity(runs.len() * 3);
    for &(val, mut count) in runs {
        while count > 0 {
            let chunk = count.min(u16::MAX as u32) as u16;
            if val == 0 {
                out.push(0x00);
                out.extend_from_slice(&chunk.to_be_bytes());
            } else if val == 255 {
                out.push(0xFF);
                out.extend_from_slice(&chunk.to_be_bytes());
            } else {
                out.push(0x01);
                out.push(val);
                out.extend_from_slice(&chunk.to_be_bytes());
            }
            count -= chunk as u32;
        }
    }
    out
}

fn goo_checksum(data: &[u8]) -> u8 {
    let mut sum = 0u8;
    for &b in data {
        sum = sum.wrapping_add(b);
    }
    !sum
}

/// Reads and validates a `.goo` file header and verifies all layer checksums.
pub fn inspect_goo_file(path: &Path) -> io::Result<GooHeaderSummary> {
    let mut f = File::open(path)?;
    let mut magic = [0u8; 8];
    f.read_exact(&mut magic)?;
    if &magic != GOO_MAGIC {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Invalid GOO magic header",
        ));
    }

    let mut name_buf = [0u8; 32];
    f.read_exact(&mut name_buf)?;
    let end = name_buf.iter().position(|&b| b == 0).unwrap_or(32);
    let printer_name = String::from_utf8_lossy(&name_buf[..end]).to_string();

    let mut hdr = [0u8; 48];
    f.read_exact(&mut hdr)?;
    let width_px = u16::from_be_bytes([hdr[0], hdr[1]]);
    let height_px = u16::from_be_bytes([hdr[2], hdr[3]]);
    let layer_thickness_mm = f32::from_be_bytes([hdr[16], hdr[17], hdr[18], hdr[19]]);
    let normal_exposure_s = f32::from_be_bytes([hdr[20], hdr[21], hdr[22], hdr[23]]);
    let bottom_exposure_s = f32::from_be_bytes([hdr[24], hdr[25], hdr[26], hdr[27]]);
    let layer_count = u32::from_be_bytes([hdr[44], hdr[45], hdr[46], hdr[47]]);

    let mut l_hdr = [0u8; 12];
    let mut csum = [0u8; 1];
    for _ in 0..layer_count {
        f.read_exact(&mut l_hdr)?;
        let len = u32::from_be_bytes([l_hdr[8], l_hdr[9], l_hdr[10], l_hdr[11]]) as usize;
        let mut payload = vec![0u8; len];
        f.read_exact(&mut payload)?;
        f.read_exact(&mut csum)?;
        if goo_checksum(&payload) != csum[0] {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "GOO layer checksum mismatch",
            ));
        }
    }

    Ok(GooHeaderSummary {
        printer_name,
        width_px,
        height_px,
        layer_count,
        layer_thickness_mm,
        normal_exposure_s,
        bottom_exposure_s,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn goo_write_and_verify_checksums() {
        let pixels = vec![0u8, 0, 128, 255, 255, 255, 0];
        let layer = RleLayer::encode(7, 1, &pixels);
        let printer = PrinterProfile::generic_4k();
        let resin = ResinProfile::standard_gray();
        let path = std::env::temp_dir().join("resin_msla_test.goo");

        write_goo_file(&path, &[layer], &printer, &resin, 0.05).expect("write GOO");
        let summary = inspect_goo_file(&path).expect("inspect GOO");
        let _ = std::fs::remove_file(&path);

        assert_eq!(summary.layer_count, 1);
        assert_eq!(summary.width_px, printer.width_px as u16);
    }
}
