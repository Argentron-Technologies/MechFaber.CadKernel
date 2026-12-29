//! The scale MechFaber's numbers were measured at: a 33-part machine. Its shim records 15 s for a
//! per-pair boolean sweep and 32 s for a per-pair gap sweep before the scene existed, "everything
//! else in the pipeline together 2.7 s" after, and 80 ms to build 33 parts' BVHs (17k triangles
//! each). The budgets asserted here are those: building under 100 ms, and an all-pairs clearance
//! well inside the 2.7 s the rest of the pipeline was allowed -- under 100 ms.

mod common;

use common::*;
use solidcore_scene::Scene;
use std::time::Instant;

#[test]
fn thirty_three_parts_all_pairs() {
    // 11 x 3 grid of ~5k-triangle parts, 1 mm apart; every radius distinct so nothing is shared
    // and every BVH is really built.
    let mut meshes = Vec::new();
    for i in 0..33 {
        let (gx, gy) = ((i % 11) as f64, (i / 11) as f64);
        let r = 10.0 - 1e-6 * i as f64;
        let c = [gx * 21.0, gy * 21.0, 0.0];
        let m = if i % 3 == 2 { cylinder([c[0], c[1], -10.0], r, 20.0, 0.0002) } else { sphere(c, r, 0.025) };
        meshes.push(m);
    }
    let triangles: usize = meshes.iter().map(Mesh::triangle_count).sum();

    let t = Instant::now();
    let mut scene = Scene::new();
    for m in &meshes {
        scene.add(&m.positions, &m.triangles, &m.tri_face, 0.03).unwrap();
    }
    let build_ms = t.elapsed().as_secs_f64() * 1e3;
    assert!((0..33).all(|i| !scene.part_info(i).unwrap().shares_geometry));

    let t = Instant::now();
    let (gaps, stats) = scene.clearances(2.0).unwrap();
    let clear_ms = t.elapsed().as_secs_f64() * 1e3;

    let t = Instant::now();
    let (wide, wide_stats) = scene.clearances(50.0).unwrap();
    let wide_ms = t.elapsed().as_secs_f64() * 1e3;

    let t = Instant::now();
    let (hits, _) = scene.overlaps(0.1).unwrap();
    let overlap_ms = t.elapsed().as_secs_f64() * 1e3;

    // Posing the whole machine and asking again: no rebuild.
    let t = Instant::now();
    for i in 0..33 {
        scene.set_placement(i, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 1e-3 * i as f64, [0.0, 0.0, 0.0]).unwrap();
    }
    let (posed, _) = scene.clearances(2.0).unwrap();
    let posed_ms = t.elapsed().as_secs_f64() * 1e3;

    eprintln!(
        "33 parts, {triangles} triangles: build {build_ms:.1} ms; clearances(2) {clear_ms:.1} ms ({} pairs of {}, {} tested); \
         clearances(50) {wide_ms:.1} ms ({} found, {} tested); overlaps(0.1) {overlap_ms:.1} ms ({} found); posed clearances {posed_ms:.1} ms ({} found)",
        gaps.len(),
        stats.pairs_total,
        stats.pairs_tested,
        wide.len(),
        wide_stats.pairs_tested,
        hits.len(),
        posed.len()
    );

    assert!(triangles > 33 * 4000 && triangles < 33 * 7000, "{triangles}");
    // Neighbours along rows (10 x 3) and columns (11 x 2) are 1 mm apart (more for the inscribed
    // mesh), diagonals 8.7 mm.
    assert_eq!(gaps.len(), 52);
    for g in &gaps {
        assert!(g.distance >= 1.0 - 1e-9 && g.distance < 1.2, "{g:?}");
    }
    assert_eq!(hits.len(), 0);
    if !cfg!(debug_assertions) {
        assert!(build_ms < 100.0, "build {build_ms} ms");
        assert!(clear_ms < 100.0, "clearances {clear_ms} ms");
        assert!(posed_ms < 100.0, "posed clearances {posed_ms} ms");
    }
}
