//! The step 6c-geom conformance cases (mfcad_kernel::conformance::step6c_geom) run against
//! SolidcoreKernel, one test per case.

use mfcad_kernel::{conformance, ICadKernel};
use mfcad_solidcore::SolidcoreKernel;

fn kernel() -> Box<dyn ICadKernel> {
    SolidcoreKernel::register();
    mfcad_kernel::registry::create("solidcore").expect("solidcore kernel")
}

fn case(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_6c_geom().into_iter().find(|(n, _)| *n == name).expect("a case of that name");
    f(k.as_ref());
}

macro_rules! cases {
    ($($n:ident),* $(,)?) => { $( #[test] fn $n() { case(stringify!($n)); } )* };
}

cases!(
    step6cg_unify_same_domain,
    step6cg_faces_boolean,
    step6cg_overlap_groups,
    step6cg_split_sheet_by,
    step6cg_split_solid_by_sheet,
    step6cg_primitive_order,
    step6cg_convexity,
    step6cg_ruled_between,
    step6cg_bezier_surface,
    step6cg_corner_blend_2d,
    step6cg_face_on_surface,
    step6cg_face_uv_boundary,
    step6cg_project_curves_from,
    step6cg_curve_split_params,
    step6cg_unify_curves,
    step6cg_corner_blend_2d_smooth_vertex,
    step6cg_unify_joins_arcs,
);

#[test]
fn every_6c_geom_case_has_a_test() {
    assert_eq!(conformance::cases_6c_geom().len(), 17);
}
