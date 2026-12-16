//! Pure-Rust binary codecs and archive writers for Resin MSLA / DLP:
//! - CRC32 (IEEE 802.3) and Adler32 checksums
//! - Zlib stored-block DEFLATE stream
//! - PNG 8-bit grayscale image encoder
//! - SL1-style ZIP archive writer (config.ini + PNG slice stack)
//! - Compact Binary MSLA Container (.msla) writer & inspector

use crate::printer::{PrintEstimate, PrinterProfile, ResinProfile};
use crate::rasterizer::RleLayer;
use std::fs::File;
use std::io::{self, BufWriter, Read, Write};
use std::path::Path;

/// Output container format for the resin slicer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResinOutputFormat {
    /// ZIP archive containing `config.ini` and 8-bit grayscale PNG slice images (SL1-style).
    Sl1Zip,
    /// Compact binary RLE container (`.msla`).
    BinaryMsla,
    /// Directory of individual PNG slice images.
    PngStack,
}

/// Computes standard IEEE 802.3 CRC32.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

/// Computes Adler-32 checksum for Zlib streams.
pub fn adler32(data: &[u8]) -> u32 {
    const MOD_ADLER: u32 = 65521;
    let mut a = 1u32;
    let mut b = 0u32;
    for &byte in data {
        a = (a + byte as u32) % MOD_ADLER;
        b = (b + a) % MOD_ADLER;
    }
    (b << 16) | a
}

/// Wraps raw uncompressed bytes in a valid Zlib stream using DEFLATE stored blocks.
pub fn zlib_wrap_stored(raw: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(raw.len() + 64);
    // Zlib header: CMF = 0x78 (deflate, 32K window), FLG = 0x01 (FCHECK makes (0x7801 % 31 == 0)).
    out.push(0x78);
    out.push(0x01);

    let max_block = 65535usize;
    let mut offset = 0usize;

    if raw.is_empty() {
        out.push(0x01); // BFINAL=1, BTYPE=00
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&(!0u16).to_le_bytes());
    } else {
        while offset < raw.len() {
            let remaining = raw.len() - offset;
            let block_len = remaining.min(max_block);
            let is_final = offset + block_len >= raw.len();
            out.push(if is_final { 0x01 } else { 0x00 });
            let len16 = block_len as u16;
            out.extend_from_slice(&len16.to_le_bytes());
            out.extend_from_slice(&(!len16).to_le_bytes());
            out.extend_from_slice(&raw[offset..(offset + block_len)]);
            offset += block_len;
        }
    }

    let adler = adler32(raw);
    out.extend_from_slice(&adler.to_be_bytes());
    out
}

/// Encodes an 8-bit grayscale image `(width x height)` into valid PNG bytes.
pub fn encode_grayscale_png(width: u32, height: u32, pixels: &[u8]) -> Vec<u8> {
    let w = width as usize;
    let h = height as usize;
    let mut scanlines = Vec::with_capacity((w + 1) * h);
    for y in 0..h {
        scanlines.push(0u8); // Filter type 0 (None)
        let row_start = y * w;
        let row_end = (row_start + w).min(pixels.len());
        if row_start < pixels.len() {
            scanlines.extend_from_slice(&pixels[row_start..row_end]);
            if row_end - row_start < w {
                scanlines.resize(scanlines.len() + (w - (row_end - row_start)), 0);
            }
        } else {
            scanlines.resize(scanlines.len() + w, 0);
        }
    }

    let compressed = zlib_wrap_stored(&scanlines);

    let mut png = Vec::with_capacity(compressed.len() + 64);
    // PNG signature
    png.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]);

    // IHDR chunk
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.push(8); // bit depth
    ihdr.push(0); // color type 0: grayscale
    ihdr.push(0); // compression
    ihdr.push(0); // filter
    ihdr.push(0); // interlace
    write_png_chunk(&mut png, b"IHDR", &ihdr);

    // IDAT chunk
    write_png_chunk(&mut png, b"IDAT", &compressed);

    // IEND chunk
    write_png_chunk(&mut png, b"IEND", &[]);

    png
}

fn write_png_chunk(out: &mut Vec<u8>, chunk_type: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(chunk_type);
    out.extend_from_slice(data);
    let mut crc_input = Vec::with_capacity(4 + data.len());
    crc_input.extend_from_slice(chunk_type);
    crc_input.extend_from_slice(data);
    let c = crc32(&crc_input);
    out.extend_from_slice(&c.to_be_bytes());
}

/// Writes an SL1-style ZIP archive containing `config.ini` and PNG slice images.
pub fn write_sl1_zip_archive(
    path: &Path,
    layers: &[RleLayer],
    printer: &PrinterProfile,
    resin: &ResinProfile,
    layer_thickness_mm: f64,
    estimate: &PrintEstimate,
) -> io::Result<()> {
    let mut entries: Vec<(String, Vec<u8>)> = Vec::with_capacity(layers.len() + 1);

    let config_ini = format!(
        "[printer]\n\
name = {}\n\
display_width_px = {}\n\
display_height_px = {}\n\
display_width_mm = {:.3}\n\
display_depth_mm = {:.3}\n\
layer_height_mm = {:.4}\n\
[resin]\n\
name = {}\n\
exposure_s = {:.2}\n\
bottom_exposure_s = {:.2}\n\
bottom_layers = {}\n\
lift_distance_mm = {:.2}\n\
lift_speed_mm_min = {:.1}\n\
retract_speed_mm_min = {:.1}\n\
[summary]\n\
num_layers = {}\n\
estimated_time_s = {:.1}\n\
estimated_resin_ml = {:.2}\n",
        printer.name,
        printer.width_px,
        printer.height_px,
        printer.screen_width_mm,
        printer.screen_depth_mm,
        layer_thickness_mm,
        resin.name,
        resin.normal_exposure_s,
        resin.bottom_exposure_s,
        resin.bottom_layer_count,
        resin.lift_distance_mm,
        resin.lift_speed_mm_min,
        resin.retract_speed_mm_min,
        layers.len(),
        estimate.total_time_s,
        estimate.resin_volume_ml
    );
    entries.push(("config.ini".to_string(), config_ini.into_bytes()));

    for (idx, layer) in layers.iter().enumerate() {
        let pixels = layer.decode();
        let png = encode_grayscale_png(layer.width, layer.height, &pixels);
        entries.push((format!("slices/layer_{idx:05}.png"), png));
    }

    write_zip_stored(path, &entries)
}

/// Writes a valid uncompressed (Store) ZIP archive from `(filename, bytes)` pairs.
pub fn write_zip_stored(path: &Path, entries: &[(String, Vec<u8>)]) -> io::Result<()> {
    let file = File::create(path)?;
    let mut w = BufWriter::new(file);

    struct CentralEntry {
        name: Vec<u8>,
        crc: u32,
        size: u32,
        offset: u32,
    }

    let mut central = Vec::with_capacity(entries.len());
    let mut offset = 0u32;

    for (name, data) in entries {
        let name_bytes = name.as_bytes();
        let crc = crc32(data);
        let size = data.len() as u32;

        // Local file header (30 bytes + filename).
        w.write_all(&0x0403_4b50u32.to_le_bytes())?;
        w.write_all(&20u16.to_le_bytes())?; // version needed
        w.write_all(&0u16.to_le_bytes())?; // flags
        w.write_all(&0u16.to_le_bytes())?; // compression: 0 = store
        w.write_all(&0u16.to_le_bytes())?; // mod time
        w.write_all(&0u16.to_le_bytes())?; // mod date
        w.write_all(&crc.to_le_bytes())?;
        w.write_all(&size.to_le_bytes())?;
        w.write_all(&size.to_le_bytes())?;
        w.write_all(&(name_bytes.len() as u16).to_le_bytes())?;
        w.write_all(&0u16.to_le_bytes())?; // extra len
        w.write_all(name_bytes)?;
        w.write_all(data)?;

        central.push(CentralEntry {
            name: name_bytes.to_vec(),
            crc,
            size,
            offset,
        });

        offset = offset.saturating_add(30 + name_bytes.len() as u32 + size);
    }

    let central_start = offset;
    let mut central_size = 0u32;

    for ce in &central {
        w.write_all(&0x0201_4b50u32.to_le_bytes())?;
        w.write_all(&20u16.to_le_bytes())?; // version made by
        w.write_all(&20u16.to_le_bytes())?; // version needed
        w.write_all(&0u16.to_le_bytes())?; // flags
        w.write_all(&0u16.to_le_bytes())?; // store
        w.write_all(&0u16.to_le_bytes())?; // mod time
        w.write_all(&0u16.to_le_bytes())?; // mod date
        w.write_all(&ce.crc.to_le_bytes())?;
        w.write_all(&ce.size.to_le_bytes())?;
        w.write_all(&ce.size.to_le_bytes())?;
        w.write_all(&(ce.name.len() as u16).to_le_bytes())?;
        w.write_all(&0u16.to_le_bytes())?; // extra
        w.write_all(&0u16.to_le_bytes())?; // comment
        w.write_all(&0u16.to_le_bytes())?; // disk start
        w.write_all(&0u16.to_le_bytes())?; // internal attrs
        w.write_all(&0u32.to_le_bytes())?; // external attrs
        w.write_all(&ce.offset.to_le_bytes())?;
        w.write_all(&ce.name)?;
        central_size += 46 + ce.name.len() as u32;
    }

    // End of central directory (22 bytes).
    w.write_all(&0x0605_4b50u32.to_le_bytes())?;
    w.write_all(&0u16.to_le_bytes())?;
    w.write_all(&0u16.to_le_bytes())?;
    w.write_all(&(central.len() as u16).to_le_bytes())?;
    w.write_all(&(central.len() as u16).to_le_bytes())?;
    w.write_all(&central_size.to_le_bytes())?;
    w.write_all(&central_start.to_le_bytes())?;
    w.write_all(&0u16.to_le_bytes())?; // comment len
    w.flush()
}

/// Writes individual PNG slice images into `dir_path`.
pub fn write_png_stack(dir_path: &Path, layers: &[RleLayer]) -> io::Result<()> {
    std::fs::create_dir_all(dir_path)?;
    for (idx, layer) in layers.iter().enumerate() {
        let pixels = layer.decode();
        let png = encode_grayscale_png(layer.width, layer.height, &pixels);
        let p = dir_path.join(format!("layer_{idx:05}.png"));
        std::fs::write(p, png)?;
    }
    Ok(())
}

pub const MSLA_MAGIC: &[u8; 8] = b"MSLA0001";

/// Writes a compact RLE-encoded binary MSLA container (`.msla`).
pub fn write_binary_msla(
    path: &Path,
    layers: &[RleLayer],
    printer: &PrinterProfile,
    resin: &ResinProfile,
    layer_thickness_mm: f64,
) -> io::Result<()> {
    let file = File::create(path)?;
    let mut w = BufWriter::new(file);

    w.write_all(MSLA_MAGIC)?;
    w.write_all(&printer.width_px.to_le_bytes())?;
    w.write_all(&printer.height_px.to_le_bytes())?;
    w.write_all(&(printer.screen_width_mm as f32).to_le_bytes())?;
    w.write_all(&(printer.screen_depth_mm as f32).to_le_bytes())?;
    w.write_all(&(layer_thickness_mm as f32).to_le_bytes())?;
    w.write_all(&(resin.normal_exposure_s as f32).to_le_bytes())?;
    w.write_all(&(resin.bottom_exposure_s as f32).to_le_bytes())?;
    w.write_all(&(resin.bottom_layer_count as u32).to_le_bytes())?;
    w.write_all(&(layers.len() as u32).to_le_bytes())?;

    for (idx, layer) in layers.iter().enumerate() {
        let z_mm = ((idx as f64) + 0.5) * layer_thickness_mm;
        w.write_all(&(z_mm as f32).to_le_bytes())?;
        w.write_all(&layer.lit_pixels.to_le_bytes())?;
        w.write_all(&(layer.runs.len() as u32).to_le_bytes())?;
        for &(val, count) in &layer.runs {
            w.write_all(&[val])?;
            w.write_all(&count.to_le_bytes())?;
        }
    }

    w.flush()
}

#[derive(Debug, Clone)]
pub struct MslaSummary {
    pub width_px: u32,
    pub height_px: u32,
    pub layer_thickness_mm: f64,
    pub layer_count: usize,
    pub total_lit_pixels: u64,
}

/// Reads and validates a `.msla` binary container.
pub fn inspect_binary_msla(path: &Path) -> io::Result<MslaSummary> {
    let mut file = File::open(path)?;
    let mut magic = [0u8; 8];
    file.read_exact(&mut magic)?;
    if &magic != MSLA_MAGIC {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Invalid MSLA magic header",
        ));
    }

    let mut hdr = [0u8; 36];
    file.read_exact(&mut hdr)?;
    let width_px = u32::from_le_bytes([hdr[0], hdr[1], hdr[2], hdr[3]]);
    let height_px = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]);
    let layer_thickness_mm = f32::from_le_bytes([hdr[16], hdr[17], hdr[18], hdr[19]]) as f64;
    let layer_count = u32::from_le_bytes([hdr[32], hdr[33], hdr[34], hdr[35]]) as usize;

    let mut total_lit_pixels = 0u64;
    let mut l_hdr = [0u8; 16];
    let mut run_buf = [0u8; 5];

    for _ in 0..layer_count {
        file.read_exact(&mut l_hdr)?;
        let lit = u64::from_le_bytes([
            l_hdr[4], l_hdr[5], l_hdr[6], l_hdr[7], l_hdr[8], l_hdr[9], l_hdr[10], l_hdr[11],
        ]);
        let run_count =
            u32::from_le_bytes([l_hdr[12], l_hdr[13], l_hdr[14], l_hdr[15]]) as usize;
        total_lit_pixels += lit;
        for _ in 0..run_count {
            file.read_exact(&mut run_buf)?;
        }
    }

    Ok(MslaSummary {
        width_px,
        height_px,
        layer_thickness_mm,
        layer_count,
        total_lit_pixels,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc32_matches_standard_vector() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn png_and_zip_archive_write_valid_headers() {
        let pixels = vec![0u8, 255, 255, 0];
        let png = encode_grayscale_png(2, 2, &pixels);
        assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        assert!(png.windows(4).any(|w| w == b"IHDR"));
        assert!(png.windows(4).any(|w| w == b"IEND"));

        let zip_path = std::env::temp_dir().join("resin_msla_test.sl1");
        let layer = RleLayer::encode(2, 2, &pixels);
        let printer = PrinterProfile::generic_4k();
        let resin = ResinProfile::standard_gray();
        let est = PrintEstimate::default();
        write_sl1_zip_archive(&zip_path, &[layer], &printer, &resin, 0.05, &est)
            .expect("write SL1 zip");
        let bytes = std::fs::read(&zip_path).expect("read SL1 zip");
        let _ = std::fs::remove_file(&zip_path);
        assert_eq!(&bytes[0..4], b"PK\x03\x04");
    }

    #[test]
    fn binary_msla_round_trip() {
        let layer = RleLayer::encode(10, 10, &vec![255u8; 100]);
        let printer = PrinterProfile::generic_4k();
        let resin = ResinProfile::standard_gray();
        let msla_path = std::env::temp_dir().join("resin_msla_test.msla");
        write_binary_msla(&msla_path, &[layer], &printer, &resin, 0.05).expect("write MSLA");
        let summary = inspect_binary_msla(&msla_path).expect("read MSLA");
        let _ = std::fs::remove_file(&msla_path);
        assert_eq!(summary.layer_count, 1);
        assert_eq!(summary.total_lit_pixels, 100);
    }
}
