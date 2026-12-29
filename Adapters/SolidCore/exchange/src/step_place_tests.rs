//! The placements `step_place` resolves for build123d (OCCT/XCAF) assemblies in tests/data: the
//! world position of each solid item's own origin, as OCCT reads the files.

use crate::step_place::{instances, is_identity, solid_items, Mat4, IDENTITY};
use solidcore_step::p21;

fn exchange(file: &str) -> p21::Exchange {
    let path = format!("{}/tests/data/{file}", env!("CARGO_MANIFEST_DIR"));
    p21::parse(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// A point through a row-vector matrix.
fn apply(m: &Mat4, p: [f64; 3]) -> [f64; 3] {
    let mut q = [0.0; 3];
    for (j, v) in q.iter_mut().enumerate() {
        *v = p[0] * m[0][j] + p[1] * m[1][j] + p[2] * m[2][j] + m[3][j];
    }
    q
}

fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|k| (a[k] - b[k]).abs() < 1e-9)
}

#[test]
fn a_placed_product_moves_by_its_usage() {
    let items = solid_items(&exchange("placed_box.step"));
    assert_eq!(items.len(), 1);
    assert_eq!(items[0].product.as_deref(), Some("pad"));
    assert_eq!(items[0].placements.len(), 1);
    assert!(near(apply(&items[0].placements[0], [-10.0, -10.0, -3.0]), [-5.0, -3.0, -21.0]));
}

#[test]
fn a_rotation_is_kept() {
    let items = solid_items(&exchange("rotated.step"));
    let m = &items[0].placements[0];
    // 120 degrees about (1, 1, 1): x -> y -> z -> x, then (10, -5, 3)
    assert!(near(apply(m, [0.0; 3]), [10.0, -5.0, 3.0]));
    assert!(near(apply(m, [1.0, 0.0, 0.0]), [10.0, -4.0, 3.0]));
    assert!(near(apply(m, [0.0, 1.0, 0.0]), [10.0, -5.0, 4.0]));
    assert!(near(apply(m, [0.0, 0.0, 1.0]), [11.0, -5.0, 3.0]));
}

#[test]
fn a_nested_assembly_composes_its_placements() {
    let items = solid_items(&exchange("nested.step"));
    let names: Vec<_> = items.iter().map(|i| i.product.clone().unwrap_or_default()).collect();
    assert_eq!(names, ["cube", "pin", "base"]);
    // cube's corner at its product origin: (100, 0, 0) in sub, sub turned 90 degrees about z at z = 50
    assert!(near(apply(&items[0].placements[0], [0.0; 3]), [0.0, 100.0, 50.0]));
    // pin's axis: (0, 20, 0) in sub
    assert!(near(apply(&items[1].placements[0], [0.0; 3]), [-20.0, 0.0, 50.0]));
    assert!(near(apply(&items[2].placements[0], [0.0; 3]), [0.0; 3]));
}

#[test]
fn an_instanced_product_has_a_placement_per_use() {
    let items = solid_items(&exchange("instanced.step"));
    assert_eq!(items.len(), 1);
    let p = &items[0].placements;
    assert_eq!(p.len(), 3);
    assert!(is_identity(&p[0]));
    assert!(near(apply(&p[1], [8.0, 6.0, 4.0]), [24.0, 8.0, 4.0]));
    assert!(near(apply(&p[2], [8.0, 6.0, 4.0]), [8.0, 34.0, 6.0]));
    let plan = instances(&items, &[(String::new(), items[0].item)]);
    assert_eq!(plan.len(), 1);
    assert_eq!(plan[0].0, "peg");
    assert_eq!(plan[0].1.len(), 3);
}

#[test]
fn an_unplaced_part_stays() {
    let items = solid_items(&exchange("unplaced.step"));
    assert_eq!(items.len(), 1);
    assert_eq!(items[0].placements, vec![IDENTITY]);
}

#[test]
fn a_solid_matched_to_no_item_stays_where_it_is() {
    let plan = instances(&[], &[("x".into(), 7)]);
    assert_eq!(plan, vec![("x".to_string(), vec![IDENTITY])]);
}
