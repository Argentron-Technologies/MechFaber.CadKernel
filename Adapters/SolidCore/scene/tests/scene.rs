//! MechFaber's SelfTestScene and the static half of SelfTestSceneMotion, ported: the expected
//! answers are theirs.

mod common;

use common::*;
use solidcore_scene::{Rigid, Scene, SceneError};
use std::f64::consts::PI;

const UP: [f64; 3] = [0.0, 0.0, 1.0];
const O: [f64; 3] = [0.0; 3];

fn add(scene: &mut Scene, m: &Mesh) -> usize {
    scene.add(&m.positions, &m.triangles, &m.tri_face, -1.0).unwrap()
}

// ------------------------------------------------------------------ overlaps

#[test]
fn interference() {
    let mut scene = Scene::new();
    assert_eq!(add(&mut scene, &cube(O, 10.0)), 0);
    assert_eq!(add(&mut scene, &cube([5.0, 0.0, 0.0], 10.0)), 1);
    assert_eq!(add(&mut scene, &cube([500.0, 0.0, 0.0], 10.0)), 2);
    assert_eq!(scene.count(), 3);

    let part = scene.part_info(0).unwrap();
    assert_eq!(part.face_count, 6);
    assert_eq!(part.triangle_count, 12);
    let size = part.bounds_max[0] - part.bounds_min[0];
    assert!(size > 10.0 && size < 11.0, "broad-phase box is padded, a little: {size}");

    let (hits, stats) = scene.overlaps(0.0).unwrap();
    assert_eq!(hits.len(), 1);
    assert_eq!(stats.results_found, 1);
    assert_eq!(stats.pairs_total, 3);
    assert_eq!(stats.triangles, 36);
    let h = hits[0];
    assert_eq!((h.first_part, h.second_part), (0, 1));
    assert!(h.first_faces_hit > 0 && h.second_faces_hit > 0);
    assert!(h.first_face < 6, "the face index joins the part's own faces (0-based)");
    assert!(h.at[0] > 5.0 - 1e-6 && h.at[0] < 10.0 + 1e-6, "the witness is IN the overlap: {:?}", h.at);
}

/// Fewer triangles than the other part has faces: the shape of MechFaber's production crash.
#[test]
fn face_indices_belong_to_their_own_part() {
    let mut scene = Scene::new();
    let small = cube([175.0, 0.0, 0.0], 10.0);
    let boxes: Vec<Mesh> = (0..10).map(|i| cube([i as f64 * 20.0, 0.0, 0.0], 10.0)).collect();
    let many = Mesh::compound(&boxes);
    let first = add(&mut scene, &small);
    let second = add(&mut scene, &many);
    let sp = scene.part_info(first).unwrap();
    let mp = scene.part_info(second).unwrap();
    assert_eq!(sp.triangle_count, 12);
    assert_eq!(mp.face_count, 60);
    let (hits, _) = scene.overlaps(0.0).unwrap();
    assert_eq!(hits.len(), 1);
    let h = hits[0];
    assert!(h.first_face < sp.face_count);
    assert!(h.second_face < mp.face_count);
    assert!(h.at[0] > 180.0 - 1e-6 && h.at[0] < 185.0 + 1e-6, "witness in the real overlap: {:?}", h.at);
    assert!(h.second_face >= 54, "the named face belongs to the overlapping (last) box: {}", h.second_face);
}

#[test]
fn tolerance_semantics() {
    let mut scene = Scene::new();
    add(&mut scene, &cube(O, 10.0));
    add(&mut scene, &cube([10.05, 0.0, 0.0], 10.0));
    assert_eq!(scene.overlaps(0.0).unwrap().0.len(), 0, "a 0.05 gap is not an overlap");
    assert_eq!(scene.overlaps(0.2).unwrap().0.len(), 1, "but is within 0.2");
}

#[test]
fn an_empty_part_is_refused_loudly() {
    let mut scene = Scene::new();
    assert_eq!(scene.add(&[0.0; 9], &[], &[], -1.0), Err(SceneError::EmptyMesh));
    assert!(scene.add(&[0.0; 9], &[0, 1, 5], &[], -1.0).is_err(), "out-of-range index");
    assert!(scene.add(&[0.0, 0.0, f64::NAN, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0], &[0, 1, 2], &[], -1.0).is_err());
}

// --------------------------------------------------------------- broad phase

#[test]
fn broad_phase() {
    let mut scene = Scene::new();
    for i in 0..8 {
        add(&mut scene, &cube([i as f64 * 100.0, 0.0, 0.0], 10.0));
    }
    let (hits, stats) = scene.overlaps(0.0).unwrap();
    assert_eq!(hits.len(), 0);
    assert_eq!(stats.pairs_total, 28);
    assert_eq!(stats.pairs_rejected, 28);
    assert_eq!(stats.pairs_tested, 0);
    near("rejection rate", stats.rejection_rate(), 1.0, 1e-12);

    let (gaps, gs) = scene.clearances(5.0).unwrap();
    assert_eq!(gaps.len(), 0);
    assert_eq!(gs.pairs_tested, 0, "the cutoff feeds the same broad phase");

    let (near_, ns) = scene.clearances(95.0).unwrap();
    assert_eq!(near_.len(), 7);
    assert!(ns.pairs_tested > 0 && ns.pairs_tested < 28);
    for g in &near_ {
        near("every gap is the 90 mm spacing", g.distance, 90.0, 1e-9);
    }
}

// ------------------------------------------------------------------ placement

#[test]
fn placement() {
    let mut scene = Scene::new();
    add(&mut scene, &cuboid([0.0, -5.0, -5.0], [100.0, 10.0, 10.0]));
    add(&mut scene, &cuboid([-10.0, 40.0, -20.0], [20.0, 20.0, 40.0]));
    assert_eq!(scene.overlaps(0.0).unwrap().0.len(), 0, "at rest the arm clears the post");
    let rest = scene.part_info(0).unwrap();
    assert!(rest.bounds_max[0] - rest.bounds_min[0] > 90.0);

    scene.set_placement(0, O, UP, PI / 2.0, O).unwrap();
    assert_eq!(scene.refit(), 1, "one part needed a refit");
    assert_eq!(scene.refit(), 0, "and a second refits nothing");
    let swung = scene.part_info(0).unwrap();
    assert!(swung.bounds_max[1] - swung.bounds_min[1] > 90.0);
    assert!(swung.bounds_max[0] - swung.bounds_min[0] < 20.0);
    assert_eq!(scene.overlaps(0.0).unwrap().0.len(), 1, "swung into the post");

    let buried = scene.overlap_volume(0, 1, 64).unwrap();
    // Arm at 90 degrees spans x -5..5, y 0..100, z -5..5; post x -10..10, y 40..60, z -20..20.
    near("buried volume", buried.volume, 10.0 * 20.0 * 10.0, 2000.0 / 64.0 * 2.0);
    assert!(buried.is_reliable(), "{buried:?}");

    // EXACT return to rest: placement replaces rather than composes.
    scene.set_placement(0, O, UP, 0.0, O).unwrap();
    scene.refit();
    let back = scene.part_info(0).unwrap();
    assert_eq!(back.bounds_min, rest.bounds_min);
    assert_eq!(back.bounds_max, rest.bounds_max);
    assert_eq!(scene.overlaps(0.0).unwrap().0.len(), 0);

    let sweep = |scene: &mut Scene| {
        (0..=6)
            .filter(|&step| {
                scene.set_placement(0, O, UP, step as f64 * PI / 12.0, O).unwrap();
                !scene.overlaps(0.0).unwrap().0.is_empty()
            })
            .count()
    };
    let clashing = sweep(&mut scene);
    assert!(clashing > 0 && clashing < 7, "{clashing}");
    assert_eq!(sweep(&mut scene), clashing, "a repeated sweep is identical");

    scene.reset_placement(0).unwrap();
    scene.set_placement(0, O, UP, 0.0, [0.0, 45.0, 0.0]).unwrap();
    assert_eq!(scene.overlaps(0.0).unwrap().0.len(), 1, "translated into the post");
    scene.reset_placement(0).unwrap();
    assert_eq!(scene.overlaps(0.0).unwrap().0.len(), 0, "reset clears it");

    assert!(scene.set_placement(9, O, UP, 1.0, O).is_err());
    assert!(scene.set_placement(0, O, O, 1.0, O).is_err(), "zero rotation axis");
    scene.set_placement(0, O, O, 0.0, [1.0, 0.0, 0.0]).unwrap(); // a zero axis is fine without rotation
}

// ----------------------------------------------------------------- clearances

#[test]
fn clearances() {
    let mut scene = Scene::new();
    add(&mut scene, &cube(O, 10.0));
    add(&mut scene, &cube([20.0, 0.0, 0.0], 10.0));
    let (gaps, _) = scene.clearances(50.0).unwrap();
    assert_eq!(gaps.len(), 1);
    near("gap", gaps[0].distance, 10.0, 1e-9);
    near("witness on the first", gaps[0].on_first[0], 10.0, 1e-9);
    near("witness on the second", gaps[0].on_second[0], 20.0, 1e-9);
    near("direct query agrees", scene.distance(0, 1, 50.0).unwrap().distance, 10.0, 1e-9);
    let clipped = scene.distance(0, 1, 4.0).unwrap();
    near("a cutoff below the gap reports the cutoff", clipped.distance, 4.0, 1e-12);
    assert!(!clipped.found);
    assert!(scene.distance(0, 0, 10.0).is_err());
    assert!(scene.distance(0, 9, 10.0).is_err());

    let mut scene = Scene::new();
    add(&mut scene, &cube(O, 10.0));
    add(&mut scene, &cube([5.0, 0.0, 0.0], 10.0));
    let (gaps, _) = scene.clearances(5.0).unwrap();
    assert_eq!(gaps.len(), 1);
    near("overlapping parts read zero", gaps[0].distance, 0.0, 1e-12);

    // Inscribed spheres: the mesh gap is never under the true 10, and within the deflection.
    let mut scene = Scene::new();
    add(&mut scene, &sphere(O, 5.0, 0.01));
    add(&mut scene, &sphere([20.0, 0.0, 0.0], 5.0, 0.01));
    let (gaps, _) = scene.clearances(30.0).unwrap();
    assert_eq!(gaps.len(), 1);
    assert!(gaps[0].distance > 10.0 - 1e-9 && gaps[0].distance < 10.05, "{}", gaps[0].distance);
}

// ------------------------------------------------------------------- piercing

/// A pin through a plate: every pin side triangle PIERCES the plate's faces, far from any
/// edge-edge or vertex-face pair. Those fifteen terms alone measured it as ~7 mm apart.
#[test]
fn piercing_clearance() {
    let mut scene = Scene::new();
    add(&mut scene, &cuboid(O, [50.0, 50.0, 5.0]));
    add(&mut scene, &cylinder([12.0, 25.0, -17.5], 2.0, 40.0, 0.05));
    let (gaps, _) = scene.clearances(1.0).unwrap();
    assert_eq!(gaps.len(), 1);
    let g = gaps[0];
    near("reads zero", g.distance, 0.0, 1e-12);
    let off_plane = g.on_first[2].abs().min((g.on_first[2] - 5.0).abs());
    let radial = ((g.on_first[0] - 12.0).powi(2) + (g.on_first[1] - 25.0).powi(2)).sqrt();
    assert!(off_plane < 1e-9, "the witness lies on a plate face: {:?}", g.on_first);
    assert!(radial < 2.0 + 1e-9, "and on the pin: {radial}");
    let sep = ((g.on_first[0] - g.on_second[0]).powi(2) + (g.on_first[1] - g.on_second[1]).powi(2) + (g.on_first[2] - g.on_second[2]).powi(2)).sqrt();
    near("both witnesses coincide", sep, 0.0, 1e-12);
    near("distance agrees", scene.distance(0, 1, 1e6).unwrap().distance, 0.0, 1e-12);
    assert_eq!(scene.overlaps(0.0).unwrap().0.len(), 1);
}

// --------------------------------------------------------------------- posing

/// The exact (B-rep) distance between the arm box [0,100]x[-5,5]x[-5,5] turned by `angle` about Z
/// and a vertical cylinder of radius 8 on (40, 55) spanning the arm's height.
fn exact_arm_post(angle: f64) -> f64 {
    let (s, c) = angle.sin_cos();
    let (x, y) = (40.0 * c + 55.0 * s, -40.0 * s + 55.0 * c);
    let dx = (0.0 - x).max(x - 100.0).max(0.0);
    let dy = (-5.0 - y).max(y - 5.0).max(0.0);
    ((dx * dx + dy * dy).sqrt() - 8.0).max(0.0)
}

#[test]
fn posed_matches_exact() {
    let arm = cuboid([0.0, -5.0, -5.0], [100.0, 10.0, 10.0]);
    let post = cylinder([40.0, 55.0, -20.0], 8.0, 40.0, 0.01);
    let mut scene = Scene::new();
    add(&mut scene, &arm);
    add(&mut scene, &post);

    for angle in [0.2, 0.45, 0.61, 1.0] {
        scene.set_placement(0, O, UP, angle, O).unwrap();
        let exact = exact_arm_post(angle);
        let (gaps, _) = scene.clearances(1000.0).unwrap();
        assert_eq!(gaps.len(), 1);
        let g = gaps[0];
        if exact > 1e-6 {
            assert!(g.distance > exact - 1e-9, "{angle}: posed gap {} under exact {exact}", g.distance);
            assert!(g.distance < exact + 0.011, "{angle}: posed gap {} beyond the deflection of {exact}", g.distance);
        } else {
            near("an overlapping pose reads zero", g.distance, 0.0, 1e-12);
            assert_eq!(scene.overlaps(0.0).unwrap().0.len(), 1);
        }
        // The arm witness, rotated back, lies in the rest box: catches a wrong frame.
        let w = g.on_first;
        let x = w[0] * angle.cos() + w[1] * angle.sin();
        let y = -w[0] * angle.sin() + w[1] * angle.cos();
        assert!(x > -1e-9 && x < 100.0 + 1e-9 && y.abs() < 5.0 + 1e-9 && w[2].abs() < 5.0 + 1e-9, "{angle}: ({x}, {y}, {})", w[2]);
        let radial = ((g.on_second[0] - 40.0).powi(2) + (g.on_second[1] - 55.0).powi(2)).sqrt();
        assert!(radial < 8.0 + 1e-9);

        // The same part instanced with the rotation as its rest pose shares the BVH and measures
        // the same.
        let mut located = Scene::new();
        add(&mut located, &arm);
        add(&mut located, &post);
        let inst = located.add_instance(0, Rigid::about_axis(O, UP, angle, O).unwrap(), -1.0).unwrap();
        assert!(located.part_info(inst).unwrap().shares_geometry);
        near("instance measures the same", located.distance(inst, 1, 1e6).unwrap().distance, scene.distance(0, 1, 1e6).unwrap().distance, 1e-9);
    }

    // Returning to zero is exactly the rest pose, bit for bit.
    scene.reset_placement(0).unwrap();
    let rest = scene.part_info(0).unwrap();
    scene.set_placement(0, O, UP, 0.9, O).unwrap();
    scene.set_placement(0, O, UP, 0.0, O).unwrap();
    let back = scene.part_info(0).unwrap();
    assert_eq!((rest.bounds_min, rest.bounds_max), (back.bounds_min, back.bounds_max));
}

// -------------------------------------------------------------------- sharing

#[test]
fn shared_geometry() {
    // A radius no other test uses, so the process-wide cache holds nothing for it yet.
    let ball = sphere(O, 10.0 + 1e-7, 0.05);
    let block = cuboid([30.0, -10.0, -10.0], [20.0, 20.0, 20.0 + 1e-7]);

    let mut first = Scene::new();
    add(&mut first, &ball);
    add(&mut first, &block);
    assert!(!first.part_info(0).unwrap().shares_geometry, "a first scene builds its own BVH");

    let mut second = Scene::new();
    add(&mut second, &ball);
    add(&mut second, &block);
    assert!(second.part_info(0).unwrap().shares_geometry, "a second scene shares the ball's BVH");
    assert!(second.part_info(1).unwrap().shares_geometry, "and the block's");
    assert_eq!(second.part_info(0).unwrap().triangle_count, first.part_info(0).unwrap().triangle_count);
    assert_eq!(second.distance(0, 1, 1e6).unwrap().distance, first.distance(0, 1, 1e6).unwrap().distance);

    // An instance shares, and measures at its own place.
    let lifted = second.add_instance(0, Rigid::translation([0.0, 0.0, 50.0]), -1.0).unwrap();
    assert!(second.part_info(lifted).unwrap().shares_geometry);
    // Ball centre (0, 0, 50) to the block's nearest point (30, 0, 10 + 1e-7), less the radius.
    let exact = (30.0f64.powi(2) + (40.0 - 1e-7f64).powi(2)).sqrt() - (10.0 + 1e-7);
    let meshed = second.distance(lifted, 1, 1e6).unwrap().distance;
    assert!(meshed > exact - 1e-9 && meshed < exact + 0.06, "{meshed} vs {exact}");

    // A different mesh of the same shape builds anew, and the old scenes keep theirs.
    let before = first.part_info(0).unwrap().triangle_count;
    let coarse = sphere(O, 10.0 + 1e-7, 1.0);
    let mut fourth = Scene::new();
    add(&mut fourth, &coarse);
    assert!(!fourth.part_info(0).unwrap().shares_geometry);
    assert_eq!(fourth.part_info(0).unwrap().triangle_count, coarse.triangle_count());
    assert_eq!(first.part_info(0).unwrap().triangle_count, before);
    assert!(coarse.triangle_count() < before);

    // Once every scene holding a mesh is gone, the cache lets it go.
    drop(first);
    drop(second);
    let mut fifth = Scene::new();
    add(&mut fifth, &ball);
    assert!(!fifth.part_info(0).unwrap().shares_geometry);
}

// --------------------------------------------------------- moving vs stationary

#[test]
fn clearances_between_sets() {
    let mut scene = Scene::new();
    for x in [0.0, 20.0, 35.0, 500.0] {
        add(&mut scene, &cube([x, 0.0, 0.0], 10.0));
    }
    let (others, stats) = scene.clearances_between(&[0], &[], 100.0).unwrap();
    assert_eq!(stats.pairs_total, 3);
    assert_eq!(stats.pairs_rejected, 1);
    assert_eq!(others.len(), 2);
    assert!(others.iter().all(|g| g.first_part == 0));
    near("gap to b", others.iter().find(|g| g.second_part == 1).unwrap().distance, 10.0, 1e-9);
    near("gap to c", others.iter().find(|g| g.second_part == 2).unwrap().distance, 25.0, 1e-9);

    assert_eq!(scene.clearances_between(&[0], &[1, 2, 3], 100.0).unwrap().0.len(), 2);

    let (both, bs) = scene.clearances_between(&[0, 1], &[1, 2], 100.0).unwrap();
    assert_eq!(bs.pairs_total, 2, "a part in both sets is moving");
    assert_eq!(both.len(), 2);
    near("(1, 2)", both.iter().find(|g| g.first_part == 1).unwrap().distance, 5.0, 1e-9);
    let d02 = scene.distance(0, 2, 1e6).unwrap().distance;
    near("agrees with distance", both.iter().find(|g| g.first_part == 0).unwrap().distance, d02, 1e-12);

    scene.set_placement(0, O, UP, 0.0, [5.0, 0.0, 0.0]).unwrap();
    let (posed, _) = scene.clearances_between(&[0], &[1], 100.0).unwrap();
    assert_eq!(posed.len(), 1);
    near("measures at its pose", posed[0].distance, 5.0, 1e-9);
    scene.reset_placement(0).unwrap();

    assert!(scene.clearances_between(&[], &[1], 10.0).is_err());
    assert!(scene.clearances_between(&[0], &[9], 10.0).is_err());
    assert!(scene.clearances_between(&[0, 1, 2, 3], &[], 10.0).is_err());
}

// ------------------------------------------------------------- flush contact

/// Faces made flush through ROTATED placements carry rounding; contact within 1e-7 must read
/// every one of them as touching, at every angle.
#[test]
fn flush_contact_is_deterministic() {
    let (mut touching, mut total) = (0, 0);
    for deg in (0..90).step_by(9) {
        let a = f64::from(deg) * PI / 180.0;
        let pairs = [
            (cube(O, 10.0), cube([10.0, 0.0, 0.0], 10.0), O, UP),
            (cube(O, 10.0), cube([10.0, 10.0, 0.0], 10.0), O, UP),
            (cuboid(O, [20.0, 20.0, 5.0]), cuboid([3.0, 3.0, 5.0], [10.0, 10.0, 5.0]), O, [1.0, 0.0, 0.0]),
        ];
        for (first, second, origin, axis) in pairs {
            let mut scene = Scene::new();
            add(&mut scene, &first.rotated(origin, axis, a));
            add(&mut scene, &second.rotated(origin, axis, a));
            total += 1;
            touching += scene.overlaps(0.0).unwrap().0.len();
        }
        // Two instances of ONE mesh, each carrying its own transform.
        let mut scene = Scene::new();
        let base = add(&mut scene, &cube(O, 10.0));
        let pivot = [3.0, 7.0, 0.0];
        let turn = Rigid::about_axis(pivot, UP, a, O).unwrap();
        let shifted = Rigid::compose(&turn, &Rigid::translation([10.0, 0.0, 0.0]));
        scene.set_transform(base, turn).unwrap();
        let other = scene.add_instance(base, shifted, -1.0).unwrap();
        assert_eq!(other, 1);
        total += 1;
        touching += scene.overlaps(0.0).unwrap().0.len();
    }
    assert_eq!(touching, total, "every flush contact is reported, at every angle");
}
