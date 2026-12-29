//! The generic conformance suite (mfcad_kernel::conformance) run against SolidcoreKernel, one
//! test per case.

use mfcad_kernel::{conformance, ICadKernel};
use mfcad_solidcore::SolidcoreKernel;

fn kernel() -> Box<dyn ICadKernel> {
    SolidcoreKernel::register();
    mfcad_kernel::registry::create("solidcore").expect("solidcore kernel")
}

fn case(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases().into_iter().find(|(n, _)| *n == name).expect("a case of that name");
    f(k.as_ref());
}

macro_rules! cases {
    ($($n:ident),* $(,)?) => { $( #[test] fn $n() { case(stringify!($n)); } )* };
}

cases!(
    primitive_volumes_and_areas,
    boolean_volumes,
    boolean_many_tools,
    fillet_box_edge_volume,
    chamfer_box_edge_volume,
    box_columns,
    cylinder_columns,
    adjacency_invariants,
    placement_semantics,
    inputs_survive,
    native_bytes_round_trip,
    indices_survive_native_bytes,
    edge_pieces,
    face_surfaces,
    faces_and_sewing,
    normal_at_edge,
    step_round_trip,
    extrude_and_revolve,
    eval_on_handles,
    classify_and_bbox,
    tessellation,
    lineage_blend_boolean,
    errors_are_neutral,
    lineage_primitives_and_transforms,
    lineage_boolean_vertices_and_sections,
    lineage_blend_generated,
    lineage_sweeps,
    lineage_construction_and_then,
    check_levels,
);

// step 5: solidcore-ffi ops (mfcad_kernel::conformance::step5)
cases!(
    step5_shell_box,
    step5_offset_solid_box,
    step5_sheet_offset_and_thicken,
    step5_draft_box_sides,
    step5_chamfer_sided,
    step5_fillet_variable_constant,
    step5_lineage,
);
const STEP5_CASES: usize = 7;

#[test]
fn every_case_has_a_test() {
    assert_eq!(conformance::cases().len(), 29 + STEP5_CASES);
}

#[test]
fn handles_cross_threads() {
    let k: std::sync::Arc<dyn ICadKernel> = std::sync::Arc::from(kernel());
    let b = k.make_box([10.0, 10.0, 10.0], &mfcad_kernel::Placement::IDENTITY).unwrap().shape;
    let hs: Vec<_> = (0..4)
        .map(|i| {
            let (k, b) = (k.clone(), b.clone());
            std::thread::spawn(move || {
                let t = k.make_cylinder(1.0, 30.0, &mfcad_kernel::Placement::translation([2.0 + i as f64, 5.0, -5.0])).unwrap().shape;
                let r = k.boolean(mfcad_kernel::BoolOp::Cut, &b, &[t]).unwrap();
                (k.face_columns(&b).unwrap().count, k.mass_properties(&r.shape).unwrap().volume)
            })
        })
        .collect();
    for h in hs {
        let (n, v) = h.join().unwrap();
        assert_eq!(n, 6);
        assert!((v - (1000.0 - 10.0 * std::f64::consts::PI)).abs() < 1e-6);
    }
}

// ================================================================== step 3b: mesh import,
// intersections, hidden lines (mfcad_kernel::conformance::cases_3b)

fn case_3b(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_3b().into_iter().find(|(n, _)| *n == name).expect("a step-3b case of that name");
    f(k.as_ref());
}

macro_rules! cases_3b {
    ($($n:ident),* $(,)?) => { mod step_3b { $( #[test] fn $n() { super::case_3b(stringify!($n)); } )* } };
}

cases_3b!(mesh_import, clip_curve_and_distances, face_intersections, hidden_lines);

#[test]
fn every_3b_case_has_a_test() {
    assert_eq!(conformance::cases_3b().len(), 4);
}

// ================================================================== step 3a: flat development
// (mfcad_kernel::conformance::cases_3a)

fn case_3a(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_3a().into_iter().find(|(n, _)| *n == name).expect("a step-3a case of that name");
    f(k.as_ref());
}

macro_rules! cases_3a {
    ($($n:ident),* $(,)?) => { mod step_3a { $( #[test] fn $n() { super::case_3a(stringify!($n)); } )* } };
}

cases_3a!(flat_frames, flat_writing, flat_developing, flat_offset_bands);

#[test]
fn every_3a_case_has_a_test() {
    assert_eq!(conformance::cases_3a().len(), 4);
}

// ================================================================== step 4: the remaining geometry
// (mfcad_kernel::conformance::cases_4)

fn case_4(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_4().into_iter().find(|(n, _)| *n == name).expect("a step-4 case of that name");
    f(k.as_ref());
}

macro_rules! cases_4 {
    ($($n:ident),* $(,)?) => { mod step_4 { $( #[test] fn $n() { super::case_4(stringify!($n)); } )* } };
}

cases_4!(
    step4_curve_fitting,
    step4_offset_and_crossings,
    step4_project_curves,
    step4_extrude_revolve_profiles,
    step4_sweeps,
    step4_screw_and_thread,
    step4_lofts,
    step4_surfaces,
    step4_section_and_splits,
    step4_step_assembly,
);

#[test]
fn every_4_case_has_a_test() {
    assert_eq!(conformance::cases_4().len(), 10);
}

// ================================================================== step 6b-rest
// (mfcad_kernel::conformance::cases_6r)

fn case_6r(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_6r().into_iter().find(|(n, _)| *n == name).expect("a step-6b-rest case of that name");
    f(k.as_ref());
}

macro_rules! cases_6r {
    ($($n:ident),* $(,)?) => { mod step_6r { $( #[test] fn $n() { super::case_6r(stringify!($n)); } )* } };
}

cases_6r!(
    step6r_tangent_arcs,
    step6r_tangent_lines,
    step6r_lofts,
    step6r_sweep_sections,
    step6r_extrude_face,
    step6r_extrude_until,
    step6r_shell_outward,
    step6r_fill_through,
    step6r_step_tree,
    step6r_silhouettes,
);

#[test]
fn every_6r_case_has_a_test() {
    assert_eq!(conformance::cases_6r().len(), 10);
}

// ================================================================== step 6b-curves: curves with their
// native parameter (mfcad_kernel::conformance::cases_6b_curves)

fn case_6b_curves(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_6b_curves().into_iter().find(|(n, _)| *n == name).expect("a step-6b-curves case of that name");
    f(k.as_ref());
}

macro_rules! cases_6b_curves {
    ($($n:ident),* $(,)?) => { mod step_6b_curves { $( #[test] fn $n() { super::case_6b_curves(stringify!($n)); } )* } };
}

cases_6b_curves!(
    c6_make_info_eval,
    c6_lengths_and_params,
    c6_nearest_and_distance,
    c6_reverse_and_transform,
    c6_convert_join_pieces,
    c6_intersections_sections_overlaps,
    c6_frames_and_deflection,
    c6_recognise_subset_merge,
    c6_chains_hull_fit_normal,
    c6_clip_and_centroid,
);

#[test]
fn every_6b_curves_case_has_a_test() {
    assert_eq!(conformance::cases_6b_curves().len(), 10);
}
