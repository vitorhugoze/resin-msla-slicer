# resin-msla-slicer

A zero-dependency, multi-threaded base slicer for **Resin MSLA / DLP** 3D printing, written in pure Rust.

## Features

- **Mesh I/O & Validation**: Binary/ASCII STL and Wavefront OBJ import/export, vertex welding, watertightness checks, and automatic tilt orientation.
- **Z-Plane Slicing & Build-Plate Layout**: Z-binned triangle spatial indexing, segment stitching, outer/hole contour hierarchy, and multi-part 2D shelf bin packing on the LCD screen.
- **3D Voxel Hollowing & Drain Holes**: Ray-parity voxelization, 3D Chamfer distance transform for uniform wall thickness, optional 3D grid internal infill, and cylindrical drain-hole subtraction.
- **MSLA Support Generation**: Layer-to-layer island detection, overhang grid placement, beveled skate raft, tapered pillars with conical contact tips (`light`, `medium`, `heavy`), and diagonal cross-bracing struts.
- **High-Resolution Rasterizer**: Multi-threaded scanline polygon rasterizer with NxN supersampling anti-aliasing (SSAA), bottom-layer elephant-foot morphological erosion, and Run-Length Encoded (RLE) layer buffers.
- **Pure-Rust Codecs & Containers**: Built-in CRC32, Adler32, Zlib stored-block DEFLATE, 8-bit grayscale PNG encoder, SL1-style ZIP archive writer, and compact `.msla` binary container.

## Build & Test

```bash
cargo build --release
cargo test
```

## CLI Usage

```bash
# Generate a sample arch STL
cargo run -- generate-sample arch -o arch.stl

# Slice to SL1-style ZIP archive with 8K profile, hollowing, and 4x SSAA
cargo run -- slice arch.stl -o arch.sl1 --printer 8K --hollow --drain-hole --ssaa 4

# Slice to compact .msla binary container and inspect it
cargo run -- slice arch.stl -o arch.msla --format msla
cargo run -- inspect arch.msla
```
