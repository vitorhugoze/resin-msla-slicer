//! Multi-threaded MSLA / DLP slicing pipeline:
//! mesh validation, auto-orientation, build-plate placement, optional voxel
//! hollowing, Z-slicing, island & support generation, and parallel rasterization.

use crate::codecs::{
    write_binary_msla, write_png_stack, write_sl1_zip_archive, ResinOutputFormat,
};
use crate::hollowing::{hollow_mesh_to_voxels, HollowConfig, HollowReport, VoxelVolume};
use crate::mesh::{auto_orient_mesh, Mesh, MeshReport};
use crate::printer::{estimate_print, PrintEstimate, PrinterProfile, ResinProfile};
use crate::rasterizer::{rasterize_layer, RasterConfig, RleLayer};
use crate::slicer::{
    compute_slice_z_levels, slice_plane_indexed, SliceLayer, SliceParams, TriangleZIndex,
};
use crate::supports::{generate_resin_supports, ResinSupportConfig, ResinSupportPlan};
use std::path::Path;
use std::thread;

#[derive(Debug, Clone)]
pub struct ResinJob {
    pub printer: PrinterProfile,
    pub resin: ResinProfile,
    pub slice_params: SliceParams,
    pub raster_config: RasterConfig,
    pub hollow_config: HollowConfig,
    pub support_config: ResinSupportConfig,
    pub auto_orient: bool,
    pub center_on_screen: bool,
    pub num_threads: usize,
}

impl Default for ResinJob {
    fn default() -> Self {
        let printer = PrinterProfile::generic_4k();
        let raster_config = printer.to_raster_config(2);
        Self {
            printer,
            resin: ResinProfile::standard_gray(),
            slice_params: SliceParams::default(),
            raster_config,
            hollow_config: HollowConfig::default(),
            support_config: ResinSupportConfig::default(),
            auto_orient: false,
            center_on_screen: true,
            num_threads: thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(4),
        }
    }
}

#[derive(Debug, Clone)]
pub struct ResinSliceResult {
    pub mesh_report: MeshReport,
    pub hollow_report: Option<HollowReport>,
    pub support_plan: ResinSupportPlan,
    pub layers: Vec<RleLayer>,
    pub estimate: PrintEstimate,
}

impl ResinSliceResult {
    pub fn export(
        &self,
        output_path: &Path,
        format: ResinOutputFormat,
        job: &ResinJob,
    ) -> std::io::Result<()> {
        match format {
            ResinOutputFormat::Sl1Zip => write_sl1_zip_archive(
                output_path,
                &self.layers,
                &job.printer,
                &job.resin,
                job.slice_params.layer_thickness_mm,
                &self.estimate,
            ),
            ResinOutputFormat::BinaryMsla => write_binary_msla(
                output_path,
                &self.layers,
                &job.printer,
                &job.resin,
                job.slice_params.layer_thickness_mm,
            ),
            ResinOutputFormat::PngStack => write_png_stack(output_path, &self.layers),
        }
    }
}

/// Runs the complete MSLA / DLP slicing pipeline.
pub fn run_resin_pipeline(mesh: &mut Mesh, job: &ResinJob) -> ResinSliceResult {
    let mesh_report = mesh.clean_and_validate(1e-4);

    if job.auto_orient {
        auto_orient_mesh(mesh, job.support_config.overhang_angle_deg);
    }

    let z_lift = if job.support_config.enabled {
        job.support_config.z_lift_mm
    } else {
        0.0
    };

    if job.center_on_screen {
        let cx = job.printer.screen_width_mm * 0.5;
        let cy = job.printer.screen_depth_mm * 0.5;
        mesh.place_on_plate(cx, cy, z_lift);
    }

    // Optional 3D voxel hollowing.
    let (voxel_mask, hollow_report): (Option<VoxelVolume>, Option<HollowReport>) =
        if job.hollow_config.enabled {
            let (vol, rep) = hollow_mesh_to_voxels(mesh, &job.hollow_config);
            (Some(vol), Some(rep))
        } else {
            (None, None)
        };

    // Slice part geometry across Z levels.
    let dt = job.slice_params.layer_thickness_mm.max(0.005);
    let max_z = mesh.bounds().max.z.max(z_lift);
    let mut z_levels = Vec::new();
    let mut z = dt * 0.5;
    while z < max_z {
        z_levels.push(z);
        z += dt;
    }
    if z_levels.is_empty() {
        z_levels = compute_slice_z_levels(mesh, dt);
    }

    let num_bins = (z_levels.len() / 2).clamp(16, 4096);
    let z_index = TriangleZIndex::build(mesh, num_bins);

    let part_slices = parallel_slice_z(mesh, &z_index, &z_levels, &job.slice_params, job.num_threads);

    // Detect islands & build support plan.
    let support_plan = generate_resin_supports(mesh, &part_slices, &job.support_config);

    // Parallel rasterization into RLE buffers.
    let layers = parallel_rasterize(
        &part_slices,
        &support_plan,
        voxel_mask.as_ref(),
        &job.raster_config,
        job.num_threads,
    );

    let estimate = estimate_print(&layers, &job.printer, &job.resin, dt);

    ResinSliceResult {
        mesh_report,
        hollow_report,
        support_plan,
        layers,
        estimate,
    }
}

fn parallel_slice_z(
    mesh: &Mesh,
    z_index: &TriangleZIndex,
    z_levels: &[f64],
    params: &SliceParams,
    num_threads: usize,
) -> Vec<SliceLayer> {
    let threads = num_threads.max(1).min(z_levels.len());
    if threads <= 1 || z_levels.len() < 16 {
        return z_levels
            .iter()
            .enumerate()
            .map(|(i, &z)| slice_plane_indexed(i, z, mesh, z_index, params))
            .collect();
    }

    let chunk_size = z_levels.len().div_ceil(threads);
    let mut chunks_out: Vec<Vec<SliceLayer>> = Vec::with_capacity(threads);

    thread::scope(|s| {
        let mut handles = Vec::with_capacity(threads);
        for (t_idx, chunk) in z_levels.chunks(chunk_size).enumerate() {
            let base = t_idx * chunk_size;
            handles.push(s.spawn(move || {
                chunk
                    .iter()
                    .enumerate()
                    .map(|(li, &z)| slice_plane_indexed(base + li, z, mesh, z_index, params))
                    .collect::<Vec<_>>()
            }));
        }
        for h in handles {
            chunks_out.push(h.join().expect("resin slice worker panicked"));
        }
    });

    chunks_out.into_iter().flatten().collect()
}

fn parallel_rasterize(
    part_slices: &[SliceLayer],
    support_plan: &ResinSupportPlan,
    voxel_mask: Option<&VoxelVolume>,
    raster_cfg: &RasterConfig,
    num_threads: usize,
) -> Vec<RleLayer> {
    let n = part_slices.len();
    let threads = num_threads.max(1).min(n.max(1));

    let process_one = |sl: &SliceLayer| -> RleLayer {
        let sup_regs = support_plan.slice_at_z(sl.z_mm);
        rasterize_layer(
            sl.index,
            sl.z_mm,
            &sl.regions,
            &sup_regs,
            voxel_mask,
            raster_cfg,
        )
    };

    if threads <= 1 || n < 8 {
        return part_slices.iter().map(process_one).collect();
    }

    let chunk_size = n.div_ceil(threads);
    let mut chunks_out: Vec<Vec<RleLayer>> = Vec::with_capacity(threads);

    thread::scope(|s| {
        let mut handles = Vec::with_capacity(threads);
        for chunk in part_slices.chunks(chunk_size) {
            handles.push(s.spawn(move || chunk.iter().map(process_one).collect::<Vec<_>>()));
        }
        for h in handles {
            chunks_out.push(h.join().expect("raster worker panicked"));
        }
    });

    chunks_out.into_iter().flatten().collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_resin_pipeline_on_arch_with_supports() {
        let mut arch = Mesh::primitive_arch("arch");
        let mut job = ResinJob::default();
        // Use a smaller raster resolution for fast unit testing.
        job.printer.width_px = 640;
        job.printer.height_px = 400;
        job.raster_config = job.printer.to_raster_config(2);
        job.slice_params.layer_thickness_mm = 0.5;
        job.support_config.enabled = true;

        let res = run_resin_pipeline(&mut arch, &job);
        assert!(res.mesh_report.triangle_count > 0);
        assert!(!res.layers.is_empty());
        assert!(!res.support_plan.pillars.is_empty());
        assert!(res.estimate.resin_volume_ml > 0.0);
    }
}
