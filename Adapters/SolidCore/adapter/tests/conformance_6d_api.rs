//! The step 6d-api conformance cases (mfcad_kernel::conformance::step6d_api) run against
//! SolidcoreKernel, one test per case.

use mfcad_kernel::{conformance, ICadKernel};
use mfcad_solidcore::SolidcoreKernel;

fn kernel() -> Box<dyn ICadKernel> {
    SolidcoreKernel::register();
    mfcad_kernel::registry::create("solidcore").expect("solidcore kernel")
}

fn case(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_6d_api().into_iter().find(|(n, _)| *n == name).expect("a case of that name");
    f(k.as_ref());
}

macro_rules! cases {
    ($($n:ident),* $(,)?) => { $( #[test] fn $n() { case(stringify!($n)); } )* };
}

cases!(
    step6da_extrude_walls_clockwise,
    step6da_extrude_walls_counter_clockwise,
    step6da_extrude_walls_open,
    step6da_hidden_lines_silhouette_ends,
);

#[test]
fn every_6d_api_case_has_a_test() {
    assert_eq!(conformance::cases_6d_api().len(), 4);
}
