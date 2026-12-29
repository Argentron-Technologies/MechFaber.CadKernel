//! Parity group uv's conformance cases (mfcad_kernel::conformance::uv) run against SolidcoreKernel,
//! one test per case.

use mfcad_kernel::{conformance, ICadKernel};
use mfcad_solidcore::SolidcoreKernel;

fn kernel() -> Box<dyn ICadKernel> {
    SolidcoreKernel::register();
    mfcad_kernel::registry::create("solidcore").expect("solidcore kernel")
}

fn case(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_uv().into_iter().find(|(n, _)| *n == name).expect("a case of that name");
    f(k.as_ref());
}

macro_rules! cases {
    ($($n:ident),* $(,)?) => { $( #[test] fn $n() { case(stringify!($n)); } )* };
}

cases!(uv_geodesic_margin);

#[test]
fn every_uv_case_has_a_test() {
    assert_eq!(conformance::cases_uv().len(), 1);
}
