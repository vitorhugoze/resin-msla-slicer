//! Command-line interface for `resin-slice`.

use crate::codecs::{inspect_binary_msla, ResinOutputFormat};
use crate::hollowing::{DrainHole, HollowInfill};
use crate::mesh::Mesh;
use crate::pipeline::{run_resin_pipeline, ResinJob};
use crate::printer::{PrinterProfile, ResinProfile};
use crate::supports::SupportWeight;
use std::path::PathBuf;

pub enum Command {
    Help,
    ListPresets,
    GenerateSample {
        kind: String,
        output: PathBuf,
    },
    InspectMsla {
        input: PathBuf,
    },
    Slice {
        input: PathBuf,
        output: PathBuf,
        format: ResinOutputFormat,
        printer_id: String,
        resin_id: String,
        layer_thickness_mm: f64,
        ssaa: u8,
        hollow: bool,
        wall_thickness_mm: f64,
        infill: HollowInfill,
        drain_hole: bool,
        supports: bool,
        support_weight: SupportWeight,
        auto_orient: bool,
        threads: Option<usize>,
    },
}

pub fn print_help() {
    println!(
        "\
resin-slice 0.1.0 - Resin MSLA / DLP Slicer & Raster Mask Generator

USAGE:
  resin-slice <COMMAND> [OPTIONS]

COMMANDS:
  slice <input.stl|obj> -o <output> [options]   Slice a 3D mesh for MSLA/DLP
  inspect <input.msla>                          Inspect a binary .msla slice container
  presets                                       List built-in LCD printers & resin profiles
  generate-sample <box|sphere|arch> -o <file>   Generate a sample binary STL mesh
  help                                          Show this help message

SLICE OPTIONS:
  -o, --output <path>           Output path (.sl1 zip, .msla binary, or directory for png)
  --format <sl1|msla|png>       Output format (default: sl1)
  --printer <id>                Printer preset: 4K, 8K, 12K, 16K (default: 4K)
  --resin <id>                  Resin preset: standard, abs-like, tough, water-washable
  --layer <mm>                  Layer thickness in mm (default: 0.05)
  --ssaa <1|2|4|8>              Supersampling anti-aliasing level (default: 2)
  --hollow                      Enable 3D voxel hollowing
  --wall <mm>                   Hollow shell wall thickness in mm (default: 2.0)
  --infill-grid                 Add internal 3D grid lattice inside hollowed cavity
  --drain-hole                  Add a bottom center drain hole when hollowing
  --no-supports                 Disable automatic island/overhang support generation
  --support-weight <w>          light | medium | heavy (default: medium)
  --auto-orient                 Evaluate tilt angles to minimize overhang area
  --threads <n>                 Worker thread count
"
    );
}

pub fn parse_args(args: &[String]) -> Result<Command, String> {
    if args.is_empty() {
        return Ok(Command::Help);
    }
    match args[0].as_str() {
        "help" | "-h" | "--help" => Ok(Command::Help),
        "presets" => Ok(Command::ListPresets),
        "inspect" => {
            let input = args
                .get(1)
                .ok_or_else(|| "inspect requires an .msla file path".to_string())?;
            Ok(Command::InspectMsla {
                input: PathBuf::from(input),
            })
        }
        "generate-sample" => {
            let kind = args
                .get(1)
                .ok_or_else(|| "generate-sample requires kind: box | sphere | arch".to_string())?
                .clone();
            let mut output = PathBuf::from(format!("{kind}.stl"));
            let mut i = 2;
            while i < args.len() {
                if (args[i] == "-o" || args[i] == "--output") && i + 1 < args.len() {
                    output = PathBuf::from(&args[i + 1]);
                    i += 2;
                } else {
                    return Err(format!("Unknown option: {}", args[i]));
                }
            }
            Ok(Command::GenerateSample { kind, output })
        }
        "slice" => parse_slice_args(&args[1..]),
        other => Err(format!("Unknown command '{other}'. Run 'resin-slice help'.")),
    }
}

fn parse_slice_args(args: &[String]) -> Result<Command, String> {
    if args.is_empty() {
        return Err("slice requires an input mesh path".into());
    }
    let input = PathBuf::from(&args[0]);
    let mut output: Option<PathBuf> = None;
    let mut format = ResinOutputFormat::Sl1Zip;
    let mut printer_id = "4K".to_string();
    let mut resin_id = "standard".to_string();
    let mut layer_thickness_mm = 0.05;
    let mut ssaa = 2u8;
    let mut hollow = false;
    let mut wall_thickness_mm = 2.0;
    let mut infill = HollowInfill::None;
    let mut drain_hole = false;
    let mut supports = true;
    let mut support_weight = SupportWeight::Medium;
    let mut auto_orient = false;
    let mut threads = None;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "-o" | "--output" => {
                i += 1;
                output = Some(PathBuf::from(args.get(i).ok_or("Missing --output")?));
            }
            "--format" => {
                i += 1;
                let v = args.get(i).ok_or("Missing --format")?;
                format = match v.to_ascii_lowercase().as_str() {
                    "sl1" | "zip" => ResinOutputFormat::Sl1Zip,
                    "msla" => ResinOutputFormat::BinaryMsla,
                    "png" => ResinOutputFormat::PngStack,
                    _ => return Err(format!("Unknown format: {v}")),
                };
            }
            "--printer" => {
                i += 1;
                printer_id = args.get(i).ok_or("Missing --printer")?.clone();
            }
            "--resin" => {
                i += 1;
                resin_id = args.get(i).ok_or("Missing --resin")?.clone();
            }
            "--layer" => {
                i += 1;
                layer_thickness_mm = args
                    .get(i)
                    .ok_or("Missing --layer")?
                    .parse()
                    .map_err(|_| "Invalid --layer")?;
            }
            "--ssaa" => {
                i += 1;
                ssaa = args
                    .get(i)
                    .ok_or("Missing --ssaa")?
                    .parse()
                    .map_err(|_| "Invalid --ssaa")?;
            }
            "--hollow" => hollow = true,
            "--wall" => {
                i += 1;
                wall_thickness_mm = args
                    .get(i)
                    .ok_or("Missing --wall")?
                    .parse()
                    .map_err(|_| "Invalid --wall")?;
            }
            "--infill-grid" => infill = HollowInfill::Grid3D,
            "--drain-hole" => drain_hole = true,
            "--no-supports" => supports = false,
            "--support-weight" => {
                i += 1;
                let v = args.get(i).ok_or("Missing --support-weight")?;
                support_weight = match v.to_ascii_lowercase().as_str() {
                    "light" => SupportWeight::Light,
                    "medium" => SupportWeight::Medium,
                    "heavy" => SupportWeight::Heavy,
                    _ => return Err(format!("Unknown support weight: {v}")),
                };
            }
            "--auto-orient" => auto_orient = true,
            "--threads" => {
                i += 1;
                threads = Some(
                    args.get(i)
                        .ok_or("Missing --threads")?
                        .parse()
                        .map_err(|_| "Invalid --threads")?,
                );
            }
            other => return Err(format!("Unknown option: {other}")),
        }
        i += 1;
    }

    let output = output.ok_or("slice requires -o / --output <path>")?;
    Ok(Command::Slice {
        input,
        output,
        format,
        printer_id,
        resin_id,
        layer_thickness_mm,
        ssaa,
        hollow,
        wall_thickness_mm,
        infill,
        drain_hole,
        supports,
        support_weight,
        auto_orient,
        threads,
    })
}

pub fn execute_command(cmd: Command) -> Result<(), String> {
    match cmd {
        Command::Help => {
            print_help();
            Ok(())
        }
        Command::ListPresets => {
            println!("Built-in MSLA Printers:");
            for p in PrinterProfile::builtins() {
                println!(
                    "  {:5} | {:24} | {}x{} px | {:.1}x{:.1} mm | pitch {:.1} um",
                    p.id,
                    p.name,
                    p.width_px,
                    p.height_px,
                    p.screen_width_mm,
                    p.screen_depth_mm,
                    p.pixel_pitch_x_mm() * 1000.0
                );
            }
            println!("\nBuilt-in Resin Profiles:");
            for r in ResinProfile::builtins() {
                println!(
                    "  {:15} | {:28} | exp {:.1}s | bottom {:.1}s ({}L)",
                    r.id, r.name, r.normal_exposure_s, r.bottom_exposure_s, r.bottom_layer_count
                );
            }
            Ok(())
        }
        Command::GenerateSample { kind, output } => {
            let mesh = match kind.to_ascii_lowercase().as_str() {
                "box" => Mesh::primitive_box("sample_box", 24.0, 24.0, 16.0),
                "sphere" => Mesh::primitive_sphere("sample_sphere", 12.0, 20, 32),
                "arch" => Mesh::primitive_arch("sample_arch"),
                _ => return Err(format!("Unknown sample kind '{kind}'")),
            };
            mesh.write_binary_stl(&output).map_err(|e| e.to_string())?;
            println!(
                "Wrote sample mesh '{}' ({} triangles) to {}",
                mesh.name,
                mesh.len(),
                output.display()
            );
            Ok(())
        }
        Command::InspectMsla { input } => {
            let s = inspect_binary_msla(&input).map_err(|e| e.to_string())?;
            println!("MSLA Container: {}", input.display());
            println!("  Resolution:      {}x{} px", s.width_px, s.height_px);
            println!("  Layer thickness: {:.4} mm", s.layer_thickness_mm);
            println!("  Layers:          {}", s.layer_count);
            println!("  Total lit px:    {}", s.total_lit_pixels);
            Ok(())
        }
        Command::Slice {
            input,
            output,
            format,
            printer_id,
            resin_id,
            layer_thickness_mm,
            ssaa,
            hollow,
            wall_thickness_mm,
            infill,
            drain_hole,
            supports,
            support_weight,
            auto_orient,
            threads,
        } => {
            let mut mesh = Mesh::load_from_file(&input).map_err(|e| e.to_string())?;
            let printer = PrinterProfile::find_by_id(&printer_id)
                .ok_or_else(|| format!("Unknown printer '{printer_id}'"))?;
            let resin = ResinProfile::find_by_id(&resin_id)
                .ok_or_else(|| format!("Unknown resin '{resin_id}'"))?;

            let mut job = ResinJob::default();
            job.printer = printer.clone();
            job.resin = resin;
            job.slice_params.layer_thickness_mm = layer_thickness_mm;
            job.raster_config = printer.to_raster_config(ssaa);
            job.hollow_config.enabled = hollow;
            job.hollow_config.wall_thickness_mm = wall_thickness_mm;
            job.hollow_config.infill = infill;
            if hollow && drain_hole {
                let cx = printer.screen_width_mm * 0.5;
                let cy = printer.screen_depth_mm * 0.5;
                job.hollow_config
                    .drain_holes
                    .push(DrainHole::vertical(cx, cy, 0.0, 10.0, 2.5));
            }
            job.support_config = crate::supports::ResinSupportConfig::from_weight(support_weight);
            job.support_config.enabled = supports;
            job.auto_orient = auto_orient;
            if let Some(t) = threads {
                job.num_threads = t.max(1);
            }

            let name = mesh.name.clone();
            let res = run_resin_pipeline(&mut mesh, &job);
            res.export(&output, format, &job).map_err(|e| e.to_string())?;
            println!("Sliced '{}' -> {}", name, output.display());
            println!("{}", res.estimate);
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_resin_slice_flags() {
        let args: Vec<String> = [
            "slice",
            "model.stl",
            "-o",
            "out.sl1",
            "--printer",
            "8K",
            "--hollow",
            "--wall",
            "2.5",
            "--ssaa",
            "4",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();

        let cmd = parse_args(&args).expect("should parse");
        match cmd {
            Command::Slice {
                printer_id,
                hollow,
                wall_thickness_mm,
                ssaa,
                ..
            } => {
                assert_eq!(printer_id, "8K");
                assert!(hollow);
                assert!((wall_thickness_mm - 2.5).abs() < 1e-6);
                assert_eq!(ssaa, 4);
            }
            _ => panic!("expected Slice"),
        }
    }
}
