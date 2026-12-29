//! The step 6b-faces conformance cases (mfcad_kernel::conformance::step6b_faces) run against
//! SolidcoreKernel, one test per case.

use mfcad_kernel::{conformance, ICadKernel};
use mfcad_solidcore::SolidcoreKernel;

fn kernel() -> Box<dyn ICadKernel> {
    SolidcoreKernel::register();
    mfcad_kernel::registry::create("solidcore").expect("solidcore kernel")
}

fn case(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_6b_faces().into_iter().find(|(n, _)| *n == name).expect("a case of that name");
    f(k.as_ref());
}

macro_rules! cases {
    ($($n:ident),* $(,)?) => { $( #[test] fn $n() { case(stringify!($n)); } )* };
}

cases!(
    step6bf_check_valid,
    step6bf_tangent_chain,
    step6bf_surface_eval_and_params,
    step6bf_face_surface_and_bounds,
    step6bf_surface_info,
    step6bf_points_on_face,
    step6bf_normals_and_rays,
    step6bf_thicken_sheet,
    step6bf_transform_and_widths,
    step6bf_boolean_checked,
    step6bf_split_sheet_plane,
    step6bf_planar_boolean,
    step6bf_closest_points,
    step6bf_fill_boundary,
    step6bf_tangent_chain_smooth_pick,
);

#[test]
fn every_6b_faces_case_has_a_test() {
    assert_eq!(conformance::cases_6b_faces().len(), 15);
}
