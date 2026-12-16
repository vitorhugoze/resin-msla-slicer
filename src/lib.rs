//! Resin MSLA / DLP Base Geometric Slicer, Voxel Hollower, Support Generator,
//! and High-Resolution Raster Encoder.

pub mod anti_aliasing;
pub mod bvh;
pub mod calibration;
pub mod cavity_check;
pub mod cli;
pub mod codecs;
pub mod config;
pub mod ctb_codec;
pub mod exposure_map;
pub mod goo_codec;
pub mod hollowing;
pub mod layout;
pub mod mask_diff;
pub mod math;
pub mod mesh;
pub mod pipeline;
pub mod polygon_ops;
pub mod preview;
pub mod printer;
pub mod quality;
pub mod rasterizer;
pub mod repair;
pub mod slicer;
pub mod supports;
pub mod svg_export;
pub mod tree_supports;
pub mod uv_grid;
pub mod voxels_to_mesh;
