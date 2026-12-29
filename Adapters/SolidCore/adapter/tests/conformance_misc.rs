//! Adapter-fix group misc conformance cases (mfcad_kernel::conformance::misc) run against
//! SolidcoreKernel, one test per case.

use mfcad_kernel::{conformance, ICadKernel};
use mfcad_solidcore::SolidcoreKernel;

fn kernel() -> Box<dyn ICadKernel> {
    SolidcoreKernel::register();
    mfcad_kernel::registry::create("solidcore").expect("solidcore kernel")
}

fn case(name: &str) {
    let k = kernel();
    let (_, f) = conformance::cases_misc().into_iter().find(|(n, _)| *n == name).expect("a case of that name");
    f(k.as_ref());
}

macro_rules! cases {
    ($($n:ident),* $(,)?) => { $( #[test] fn $n() { case(stringify!($n)); } )* };
}

cases!(misc_turn_over_sheet);

/// A turned body's native bytes are its own bytes with the placement after them, so nothing is
/// rounded and no blend has to be proved again where it lies; reading gives it back in place.
#[test]
fn native_bytes_keep_the_placement() {
    let k = SolidcoreKernel::new().unwrap();
    let block = k.make_box([10.0, 20.0, 30.0], &mfcad_kernel::Placement::IDENTITY).unwrap().shape;
    let s = k.fillet(&block, &[0, 1, 2], 2.0).unwrap().shape;
    let (c, n) = (0.7_f64.cos(), 0.7_f64.sin());
    let p = mfcad_kernel::Placement::from_rows([c, -n, 0.0, 5.0, n, c, 0.0, -7.0, 0.0, 0.0, 1.0, 11.0, 0.0, 0.0, 0.0, 1.0]);
    let turned = s.moved(&p);
    let payload = |s| mfcad_kernel::NativeBytes::payload_for(&k.native_encode(s).unwrap(), "solidcore").unwrap();
    let (own, placed) = (payload(&s), payload(&turned));
    assert_eq!(placed[..own.len()], own[..]);
    assert_eq!(placed.len(), own.len() + 16 * 8 + 8);
    let back = k.native_decode(&placed).unwrap();
    assert_eq!(back.placement().m, p.m);
    let (a, b) = (k.face_columns(&turned).unwrap().centroid, k.face_columns(&back).unwrap().centroid);
    assert!(a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-9));
    // a placement cut short, or one that is no rigid motion, is refused
    assert!(k.native_decode(&placed[placed.len() - 40..]).is_err());
    let mut bent = placed.clone();
    let at = own.len();
    bent[at..at + 8].copy_from_slice(&3.0_f64.to_le_bytes());
    assert!(k.native_decode(&bent).is_err());
}

#[test]
fn every_misc_case_has_a_test() {
    assert_eq!(conformance::cases_misc().len(), 1);
}
