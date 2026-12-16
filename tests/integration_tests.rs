//! End-to-end integration tests for `resin_msla_slicer`.

use resin_msla_slicer::bvh::TriangleBvh;
use resin_msla_slicer::calibration::{
    generate_exposure_calibration_plate, generate_resolution_fin_array, generate_step_gauge,
};
use resin_msla_slicer::codecs::{inspect_binary_msla, ResinOutputFormat};
use resin_msla_slicer::hollowing::{DrainHole, HollowConfig, HollowInfill};
use resin_msla_slicer::layout::{
    has_layout_overlaps, layout_parts_on_screen, merge_laid_out_meshes, LayoutConfig,
};
use resin_msla_slicer::math::{Mat4, Vec2, Vec3};
use resin_msla_slicer::mesh::Mesh;
use resin_msla_slicer::pipeline::{run_resin_pipeline, ResinJob};
use resin_msla_slicer::preview::write_thumbnail_png;
use resin_msla_slicer::printer::{PrinterProfile, ResinProfile};
use resin_msla_slicer::quality::{analyze_raster_coverage, write_coverage_csv};
use resin_msla_slicer::repair::{flip_triangle, repair_triangle_winding, split_connected_shells};
use resin_msla_slicer::supports::{ResinSupportConfig, SupportWeight};

#[test]
fn end_to_end_hollowed_sphere_with_infill_and_drain_hole() {
    let mut sphere = Mesh::primitive_sphere("sphere", 14.0, 16, 24);
    let mut job = ResinJob::default();
    job.printer.width_px = 480;
    job.printer.height_px = 300;
    job.raster_config = job.printer.to_raster_config(2);
    job.slice_params.layer_thickness_mm = 1.0;
    job.support_config.enabled = false;
    job.hollow_config = HollowConfig {
        enabled: true,
        wall_thickness_mm: 2.0,
        voxel_size_mm: 0.6,
        infill: HollowInfill::Grid3D,
        infill_spacing_mm: 5.0,
        drain_holes: vec![DrainHole::vertical(
            job.printer.screen_width_mm * 0.5,
            job.printer.screen_depth_mm * 0.5,
            0.0,
            6.0,
            2.5,
        )],
    };

    let res = run_resin_pipeline(&mut sphere, &job);
    assert!(res.mesh_report.is_watertight);
    let hrep = res.hollow_report.as_ref().expect("hollow report present");
    assert!(hrep.resin_saved_percent > 20.0);
    assert!(!res.layers.is_empty());

    let out_msla = std::env::temp_dir().join("resin_int_hollow.msla");
    res.export(&out_msla, ResinOutputFormat::BinaryMsla, &job)
        .expect("export msla");
    let info = inspect_binary_msla(&out_msla).expect("inspect msla");
    let _ = std::fs::remove_file(&out_msla);
    assert_eq!(info.layer_count, res.layers.len());
}

#[test]
fn end_to_end_sl1_zip_and_png_stack_export() {
    let mut plate = generate_exposure_calibration_plate();
    let mut job = ResinJob::default();
    job.printer = PrinterProfile::generic_4k();
    job.printer.width_px = 320;
    job.printer.height_px = 200;
    job.raster_config = job.printer.to_raster_config(2);
    job.resin = ResinProfile::abs_like();
    job.slice_params.layer_thickness_mm = 0.8;
    job.support_config.enabled = false;

    let res = run_resin_pipeline(&mut plate, &job);
    let tmp = std::env::temp_dir();

    let sl1_path = tmp.join("resin_int_cal.sl1");
    res.export(&sl1_path, ResinOutputFormat::Sl1Zip, &job)
        .expect("export sl1");
    let zip_bytes = std::fs::read(&sl1_path).expect("read sl1");
    let _ = std::fs::remove_file(&sl1_path);
    assert_eq!(&zip_bytes[0..4], b"PK\x03\x04");

    let png_dir = tmp.join("resin_int_png_stack");
    res.export(&png_dir, ResinOutputFormat::PngStack, &job)
        .expect("export png stack");
    assert!(png_dir.join("layer_00000.png").exists());
    let _ = std::fs::remove_dir_all(&png_dir);
}

#[test]
fn end_to_end_layout_supports_and_coverage_report() {
    let printer = PrinterProfile::generic_8k();
    let parts = vec![
        generate_step_gauge(),
        generate_resolution_fin_array(5, 0.6, 0.8),
        Mesh::primitive_arch("arch"),
    ];
    let layout = layout_parts_on_screen(&parts, &printer.screen_bounds(), &LayoutConfig::default());
    assert_eq!(layout.placements.len(), 3);
    assert!(!has_layout_overlaps(&layout.placements));

    let mut combined = merge_laid_out_meshes(&parts, &layout, 4.0);
    let mut job = ResinJob::default();
    job.printer = printer;
    job.printer.width_px = 384;
    job.printer.height_px = 216;
    job.raster_config = job.printer.to_raster_config(1);
    job.slice_params.layer_thickness_mm = 1.0;
    job.support_config = ResinSupportConfig::from_weight(SupportWeight::Heavy);
    job.center_on_screen = false;

    let res = run_resin_pipeline(&mut combined, &job);
    assert!(!res.support_plan.pillars.is_empty());

    let cov = analyze_raster_coverage(&res.layers, &job.printer, &res.support_plan);
    assert!(cov.peak_area_mm2 > 0.0);

    let csv_path = std::env::temp_dir().join("resin_int_cov.csv");
    write_coverage_csv(&csv_path, &cov).expect("write CSV");
    let _ = std::fs::remove_file(&csv_path);
}

#[test]
fn end_to_end_repair_bvh_and_thumbnail_rendering() {
    let mut b1 = Mesh::primitive_box("b1", 10.0, 10.0, 10.0);
    b1.triangles[0] = flip_triangle(&b1.triangles[0]);
    let mut b2 = Mesh::primitive_box("b2", 8.0, 8.0, 8.0);
    b2.transform(&Mat4::translation(Vec3::new(25.0, 0.0, 0.0)));

    let mut tris = b1.triangles;
    tris.extend(b2.triangles);
    let mut combo = Mesh::new("combo", tris);

    let fixed = repair_triangle_winding(&mut combo, 1e-4);
    assert!(fixed >= 1);
    let shells = split_connected_shells(&combo, 1e-4);
    assert_eq!(shells.len(), 2);

    let bvh = TriangleBvh::build(&shells[0]);
    let hits = bvh.vertical_hits(&shells[0], Vec2::new(1.3, 2.1));
    assert_eq!(hits.len(), 2);

    let thumb_path = std::env::temp_dir().join("resin_int_thumb.png");
    write_thumbnail_png(&thumb_path, &shells[0], 96, 96).expect("write thumbnail");
    let png = std::fs::read(&thumb_path).expect("read thumbnail");
    let _ = std::fs::remove_file(&thumb_path);
    assert_eq!(&png[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
}

#[test]
fn multi_threaded_and_single_threaded_raster_match() {
    let mut box_st = Mesh::primitive_box("box", 14.0, 14.0, 6.0);
    let mut box_mt = box_st.clone();

    let mut job_st = ResinJob::default();
    job_st.printer.width_px = 320;
    job_st.printer.height_px = 200;
    job_st.raster_config = job_st.printer.to_raster_config(2);
    job_st.slice_params.layer_thickness_mm = 0.5;
    job_st.support_config.enabled = false;
    job_st.num_threads = 1;

    let mut job_mt = job_st.clone();
    job_mt.num_threads = 4;

    let r_st = run_resin_pipeline(&mut box_st, &job_st);
    let r_mt = run_resin_pipeline(&mut box_mt, &job_mt);

    assert_eq!(r_st.layers.len(), r_mt.layers.len());
    for (a, b) in r_st.layers.iter().zip(r_mt.layers.iter()) {
        assert_eq!(a.lit_pixels, b.lit_pixels);
    }
}

#[test]
fn end_to_end_goo_ctb_tree_supports_and_uv_grid() {
    use resin_msla_slicer::ctb_codec::{inspect_ctb_file, write_ctb_file, CTB_MAGIC};
    use resin_msla_slicer::exposure_map::compute_mask_histogram;
    use resin_msla_slicer::goo_codec::{inspect_goo_file, write_goo_file};
    use resin_msla_slicer::tree_supports::{
        build_tree_supports, slice_tree_supports_at_z, TreeSupportConfig,
    };
    use resin_msla_slicer::uv_grid::{generate_checkerboard_mask, UniformityGrid};

    let printer = PrinterProfile::generic_4k();
    let resin = ResinProfile::standard_gray();
    let cb = generate_checkerboard_mask(128, 128, 16);
    let grid = UniformityGrid::radial_compensation(4, 4, 0.15);
    let mod_layer = grid.apply_to_layer(&cb);
    let hist = compute_mask_histogram(&mod_layer);
    assert!(hist.total_pixels == 128 * 128);

    let tmp = std::env::temp_dir();
    let goo_path = tmp.join("resin_int_test.goo");
    write_goo_file(&goo_path, &[mod_layer.clone()], &printer, &resin, 0.05).expect("write GOO");
    let goo_sum = inspect_goo_file(&goo_path).expect("inspect GOO");
    let _ = std::fs::remove_file(&goo_path);
    assert_eq!(goo_sum.layer_count, 1);

    let ctb_path = tmp.join("resin_int_test.ctb");
    write_ctb_file(&ctb_path, &[mod_layer], &printer, &resin, 0.05).expect("write CTB");
    let ctb_sum = inspect_ctb_file(&ctb_path).expect("inspect CTB");
    let _ = std::fs::remove_file(&ctb_path);
    assert_eq!(ctb_sum.magic, CTB_MAGIC);

    let targets = vec![
        (Vec2::new(20.0, 20.0), 10.0),
        (Vec2::new(22.0, 21.0), 11.0),
    ];
    let trunks = build_tree_supports(&targets, 0.5, &TreeSupportConfig::default());
    assert_eq!(trunks.len(), 1);
    let slice = slice_tree_supports_at_z(&trunks, 2.0);
    assert_eq!(slice.len(), 1);
}
