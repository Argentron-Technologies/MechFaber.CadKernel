//! Parity group fork's conformance cases (mfcad_kernel::conformance::fork) run against SolidcoreKernel,
//! one test per case.

use mfcad_kernel::{conformance, ICadKernel};
use mfcad_solidcore::SolidcoreKernel;

fn kernel() -> Box<dyn ICadKernel> {
    SolidcoreKernel::register();
    mfcad_kernel::registry::create("solidcore").expect("solidcore kernel")
}

fn case(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_fork().into_iter().find(|(n, _)| *n == name).expect("a case of that name");
    f(k.as_ref());
}

macro_rules! cases {
    ($($n:ident),* $(,)?) => { $( #[test] fn $n() { case(stringify!($n)); } )* };
}

cases!(fork_plane_fit_normal);

#[test]
fn every_fork_case_has_a_test() {
    assert_eq!(conformance::cases_fork().len(), 1);
}
