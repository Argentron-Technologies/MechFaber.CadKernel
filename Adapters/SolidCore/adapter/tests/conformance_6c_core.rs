//! The step 6c-core conformance cases (mfcad_kernel::conformance::step6c_core) run against
//! SolidcoreKernel, one test per case.

use mfcad_kernel::{conformance, ICadKernel};
use mfcad_solidcore::SolidcoreKernel;

fn kernel() -> Box<dyn ICadKernel> {
    SolidcoreKernel::register();
    mfcad_kernel::registry::create("solidcore").expect("solidcore kernel")
}

fn case(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_6c_core().into_iter().find(|(n, _)| *n == name).expect("a case of that name");
    f(k.as_ref());
}

macro_rules! cases {
    ($($n:ident),* $(,)?) => { $( #[test] fn $n() { case(stringify!($n)); } )* };
}

cases!(
    step6c_planar_face_toward,
    step6c_offset_wire_closed,
    step6c_offset_wire_open,
    step6c_offset_wire_consumed,
    step6c_oriented_bbox,
    step6c_span_bboxes,
    step6c_recognition_and_exact_pieces,
);

#[test]
fn every_6c_core_case_has_a_test() {
    assert_eq!(conformance::cases_6c_core().len(), 7);
}
