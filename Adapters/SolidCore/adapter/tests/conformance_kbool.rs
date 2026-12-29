//! The parity (kbool) conformance cases (mfcad_kernel::conformance::kbool) run against
//! SolidcoreKernel, one test per case.

use mfcad_kernel::{conformance, ICadKernel};
use mfcad_solidcore::SolidcoreKernel;

fn kernel() -> Box<dyn ICadKernel> {
    SolidcoreKernel::register();
    mfcad_kernel::registry::create("solidcore").expect("solidcore kernel")
}

fn case(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_kbool().into_iter().find(|(n, _)| *n == name).expect("a case of that name");
    f(k.as_ref());
}

macro_rules! cases {
    ($($n:ident),* $(,)?) => { $( #[test] fn $n() { case(stringify!($n)); } )* };
}

cases!(kbool_notch_wall_on_a_boss_seam, kbool_cut_tangent_to_two_walls, kbool_extrude_a_short_arc_far_out, kbool_fuse_unmerged, kbool_face_keeps_edge_curves, kbool_face_turned_over_keeps_its_topology);

#[test]
fn every_kbool_case_has_a_test() {
    assert_eq!(conformance::cases_kbool().len(), 6);
}
