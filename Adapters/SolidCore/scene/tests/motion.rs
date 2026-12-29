//! MechFaber's SelfTestSceneMotion sweeps and casts, ported: the expected answers are theirs.

mod common;

use common::*;
use solidcore_scene::{Motion, Scene, SweepParams, EDGE_ON_EDGE};
use std::f64::consts::PI;

const UP: [f64; 3] = [0.0, 0.0, 1.0];
const O: [f64; 3] = [0.0; 3];

fn add(scene: &mut Scene, m: &Mesh) -> usize {
    scene.add(&m.positions, &m.triangles, &m.tri_face, -1.0).unwrap()
}

fn translation(direction: [f64; 3], start: f64, end: f64, threshold: f64, tolerance: f64) -> SweepParams {
    SweepParams { axis: direction, start, end, threshold, tolerance, motion: Motion::Translate, ..SweepParams::default() }
}

fn rotation(origin: [f64; 3], axis: [f64; 3], start: f64, end: f64, threshold: f64, tolerance: f64) -> SweepParams {
    SweepParams { origin, axis, start, end, threshold, tolerance, motion: Motion::Rotate, ..SweepParams::default() }
}

// ---------------------------------------------------------------- translation

/// A 10 mm cube slides +X toward a stop at x = 30: the gap is 20 - s, so a 2 mm requirement is
/// first broken at s = 18. Planar faces mesh exactly, so every number is exact.
#[test]
fn translation_sweep() {
    let mut scene = Scene::new();
    add(&mut scene, &cube(O, 10.0));
    add(&mut scene, &cube([30.0, 0.0, 0.0], 10.0));
    add(&mut scene, &cube([0.0, 200.0, 0.0], 10.0));
    let plus_x = [1.0, 0.0, 0.0];
    let before = scene.part_info(0).unwrap();

    let run = scene.sweep(&[0], &[], &translation(plus_x, 0.0, 25.0, 2.0, 0.001)).unwrap();
    assert!(run.hit, "{run:?}");
    let first = run.first_hit_at.unwrap();
    assert!(first > 18.0 - 1e-9 && first < 18.0 + 0.0011, "{first}");
    near("the parts end up touching", run.min_distance, 0.0, 1e-12);
    assert_eq!(run.min_first_part, Some(0));
    assert_eq!(run.min_second_part, Some(1));
    assert!(run.steps < 60, "{}", run.steps);
    assert_eq!(scene.part_info(0).unwrap(), before, "the sweep leaves the placement alone");

    let stop = scene.sweep(&[0], &[], &SweepParams { stop_at_first_hit: true, ..translation(plus_x, 0.0, 25.0, 2.0, 0.001) }).unwrap();
    assert_eq!(stop.steps, 2, "stopping at the first hit takes two poses");
    near("the first hit is within tolerance of the requirement", stop.min_distance, 1.999, 1e-9);

    let clear = scene.sweep(&[0], &[], &SweepParams { refine_minimum: true, ..translation(plus_x, 0.0, 10.0, 2.0, 0.001) }).unwrap();
    assert!(!clear.hit);
    assert_eq!(clear.first_hit_at, None);
    near("closest approach", clear.min_distance, 10.0, 1e-9);
    near("at the end of the range", clear.min_at, 10.0, 1e-9);
    assert!(clear.min_distance - clear.min_lower_bound < 0.001 + 1e-12, "{clear:?}");

    let back = scene.sweep(&[0], &[], &translation(plus_x, 25.0, 0.0, 2.0, 0.001)).unwrap();
    near("a backward sweep starts in contact", back.first_hit_at.unwrap(), 25.0, 1e-12);

    scene.set_placement(0, O, UP, 0.0, [5.0, 0.0, 0.0]).unwrap();
    let posed = scene.sweep(&[0], &[], &translation(plus_x, 0.0, 25.0, 2.0, 0.001)).unwrap();
    let at = posed.first_hit_at.unwrap();
    assert!(at > 13.0 - 1e-9 && at < 13.0 + 0.0011, "from a posed start the hit comes 5 mm sooner: {at}");
    scene.reset_placement(0).unwrap();

    assert!(scene.sweep(&[0], &[], &translation(plus_x, 0.0, 1.0, 0.0, 0.0)).is_err(), "zero tolerance");
    assert!(scene.sweep(&[0], &[], &translation(O, 0.0, 1.0, 0.0, 0.01)).is_err(), "zero direction");
}

// ------------------------------------------------------------------- rotation

/// A ball on a 50 mm arm swings about Z toward a ball at 60 degrees: they touch when the chord
/// between centres is 10, at 60 degrees - 2 asin(0.1).
#[test]
fn rotation_sweep() {
    let ball = sphere(O, 5.0, 0.01);
    let mut scene = Scene::new();
    add(&mut scene, &ball.translated([50.0, 0.0, 0.0]));
    add(&mut scene, &ball.translated([50.0 * (PI / 3.0).cos(), 50.0 * (PI / 3.0).sin(), 0.0]));
    let contact = PI / 3.0 - 2.0 * 0.1f64.asin();

    let hit = scene.sweep(&[0], &[], &SweepParams { stop_at_first_hit: true, ..rotation(O, UP, 0.0, PI / 2.0, 0.0, 0.001) }).unwrap();
    assert!(hit.hit, "{hit:?}");
    let at = hit.first_hit_at.unwrap();
    // The mesh is inscribed, so meshed contact can only come LATER than exact contact.
    assert!(at > contact - 1e-4 && at < contact + 2e-3, "{at} vs {contact}");
    assert!(hit.steps < 100, "{}", hit.steps);

    let end = 40.0 * PI / 180.0;
    let exact = 2.0 * 50.0 * ((PI / 3.0 - end) / 2.0).sin() - 10.0;
    let clear = scene.sweep(&[0], &[], &SweepParams { refine_minimum: true, ..rotation(O, UP, 0.0, end, 0.0, 0.001) }).unwrap();
    assert!(!clear.hit);
    assert!(clear.min_distance > exact - 1e-9 && clear.min_distance < exact + 0.03, "{} vs {exact}", clear.min_distance);
    near("at the end of the swing", clear.min_at, end, 1e-3);
    assert!(clear.min_distance - clear.min_lower_bound < 0.001 + 1e-12);
    assert!(clear.steps < 200, "{}", clear.steps);

    // Against brute force: no sampled pose beats the certified floor, and the sweep's minimum is
    // no worse than sampling's by more than the tolerance.
    let mut brute = f64::INFINITY;
    for i in 0..=400 {
        scene.set_placement(0, O, UP, end * f64::from(i) / 400.0, O).unwrap();
        brute = brute.min(scene.distance(0, 1, 1e6).unwrap().distance);
    }
    scene.reset_placement(0).unwrap();
    assert!(brute > clear.min_lower_bound - 1e-9);
    assert!(clear.min_distance < brute + 0.001 + 1e-9);
}

// ------------------------------------------------------------ directional cast

#[test]
fn directional_cast() {
    let plus_x = [1.0, 0.0, 0.0];
    let down = [0.0, 0.0, -1.0];

    // Parallel faces 20 apart.
    let mut scene = Scene::new();
    add(&mut scene, &cube(O, 10.0));
    add(&mut scene, &cube([30.0, 3.0, 2.0], 10.0));
    let r = scene.cast(&[0], &[], plus_x, 100.0).unwrap();
    assert!(r.hit, "{r:?}");
    near("after exactly the gap", r.travel, 20.0, 1e-9);
    near("normal opposes the travel", r.normal[0], -1.0, 1e-9);
    near("contact on the struck face", r.at[0], 30.0, 1e-9);
    assert_eq!(r.stationary_part, Some(1));
    let away = scene.cast(&[0], &[], [-1.0, 0.0, 0.0], 100.0).unwrap();
    assert!(!away.hit);
    assert_eq!(away.travel, 100.0);

    // Flush: into the face is blocked at once; along and away are free.
    let mut scene = Scene::new();
    add(&mut scene, &cube(O, 10.0));
    add(&mut scene, &cube([10.0, 0.0, 0.0], 10.0));
    let into = scene.cast(&[0], &[], plus_x, 5.0).unwrap();
    assert!(into.hit);
    near("at once", into.travel, 0.0, 1e-9);
    assert!(!scene.cast(&[0], &[], [0.0, 1.0, 0.0], 5.0).unwrap().hit, "sliding along a flush face is free");
    assert!(!scene.cast(&[0], &[], [-1.0, 0.0, 0.0], 5.0).unwrap().hit, "backing off is free");

    // A pin in a bore, line to line: its side runs along the travel and cannot stop it.
    let n = segments(5.0, 0.1);
    let mut scene = Scene::new();
    add(&mut scene, &block_with_bore(15.0, -20.0, 0.0, 5.0, n));
    add(&mut scene, &cylinder_n([0.0, 0.0, -20.0], 5.0, 30.0, n));
    add(&mut scene, &cuboid([-20.0, -20.0, -35.0], [40.0, 40.0, 5.0]));
    let free = scene.cast(&[1], &[0], down, 50.0).unwrap();
    assert!(!free.hit, "a line-to-line pin slides freely in its bore: {free:?}");
    let stop = scene.cast(&[1], &[], down, 50.0).unwrap();
    assert!(stop.hit);
    near("stops on the plate after the gap", stop.travel, 10.0, 1e-9);
    assert_eq!(stop.stationary_part, Some(2));
    let crawl = scene.sweep(&[1], &[0], &SweepParams { stop_at_first_hit: true, ..translation(down, 0.0, 5.0, 0.0, 0.01) }).unwrap();
    near("while the stepping sweep calls the fit a collision at once", crawl.first_hit_at.unwrap(), 0.0, 1e-12);

    // Crossed ridges: their EDGES meet first.
    let upper = cuboid([-20.0, -5.0, -5.0], [40.0, 10.0, 10.0]).rotated(O, [1.0, 0.0, 0.0], PI / 4.0).translated([0.0, 0.0, 20.0]);
    let lower = cuboid([-5.0, -20.0, -5.0], [10.0, 40.0, 10.0]).rotated(O, [0.0, 1.0, 0.0], PI / 4.0);
    let mut scene = Scene::new();
    add(&mut scene, &upper);
    add(&mut scene, &lower);
    let r = scene.cast(&[0], &[], down, 50.0).unwrap();
    near("crossed ridges meet after the vertical gap", r.travel, 20.0 - 2.0 * 5.0 * 2.0f64.sqrt(), 1e-9);
    assert_eq!(r.feature, EDGE_ON_EDGE);
    near("where the ridges cross, x", r.at[0], 0.0, 1e-9);
    near("and y", r.at[1], 0.0, 1e-9);

    // Posed, curved and oblique: moving that far touches, stopping short does not.
    let mut scene = Scene::new();
    add(&mut scene, &sphere(O, 8.0, 0.05));
    add(&mut scene, &cuboid([20.0, -15.0, -15.0], [30.0, 30.0, 30.0]));
    let (pivot, axis, turn) = ([1.0, 2.0, 3.0], [0.3, 0.5, 0.8], 0.7);
    let skew: [f64; 3] = [1.0, 0.3, -0.2];
    let len = (skew[0] * skew[0] + skew[1] * skew[1] + skew[2] * skew[2]).sqrt();
    let along = |t: f64| [skew[0] * t / len, skew[1] * t / len, skew[2] * t / len];
    scene.set_placement(0, pivot, axis, turn, O).unwrap();
    let r = scene.cast(&[0], &[], skew, 100.0).unwrap();
    assert!(r.hit && r.travel > 1.0, "{r:?}");
    scene.set_placement(0, pivot, axis, turn, along(r.travel)).unwrap();
    assert!(scene.distance(0, 1, 1e6).unwrap().distance < 1e-6, "moved that far, the meshes touch");
    scene.set_placement(0, pivot, axis, turn, along(r.travel - 0.01)).unwrap();
    assert!(scene.distance(0, 1, 1e6).unwrap().distance > 0.005, "stopping 0.01 short, they do not");
    scene.set_placement(0, pivot, axis, turn, O).unwrap();
    let stepped = scene.sweep(&[0], &[], &SweepParams { stop_at_first_hit: true, ..translation(skew, 0.0, 100.0, 0.0, 0.001) }).unwrap();
    near("the stepping sweep agrees to its tolerance", stepped.first_hit_at.unwrap(), r.travel, 0.002);

    let mut scene = Scene::new();
    add(&mut scene, &cube(O, 10.0));
    add(&mut scene, &cube([30.0, 0.0, 0.0], 10.0));
    assert!(scene.cast(&[0], &[], O, 10.0).is_err());
    assert!(scene.cast(&[0], &[], plus_x, 0.0).is_err());
}

// --------------------------------------------------------- sweep through a fit

/// A shaft turning in a line-to-line bore, with an arm that swings into a post. By distance alone
/// the shaft collides at every angle; min_step stops the crawl and contact_volume tells the fit's
/// mesh sliver from the arm driven into the post, which it meets where 40 cos(a) - 5 = 5.
#[test]
fn sliding_fit_sweep() {
    let chord = 0.02;
    let n = segments(5.0, chord);
    let mut scene = Scene::new();
    add(&mut scene, &block_with_bore(15.0, -20.0, 0.0, 5.0, n));
    add(&mut scene, &cylinder_n([0.0, 0.0, -20.0], 5.0, 30.0, n));
    add(&mut scene, &cuboid([5.0, -5.0, 2.0], [55.0, 10.0, 8.0]));
    add(&mut scene, &cylinder([0.0, 40.0, 0.0], 5.0, 12.0, chord));
    let contact = 0.25f64.acos();

    let naive = scene.sweep(&[1, 2], &[], &SweepParams { stop_at_first_hit: true, ..rotation(O, UP, 0.0, PI / 2.0, 0.0, 0.001) }).unwrap();
    near("by distance alone the fit is a collision at once", naive.first_hit_at.unwrap(), 0.0, 1e-12);

    let judged = scene
        .sweep(&[1, 2], &[], &SweepParams { stop_at_first_hit: true, min_step: 0.01, contact_volume: 50.0, ..rotation(O, UP, 0.0, PI / 2.0, 0.0, 0.001) })
        .unwrap();
    assert!(judged.hit, "{judged:?}");
    let at = judged.first_hit_at.unwrap();
    assert!(at > contact - 1e-3, "not before the arm reaches the post: {at} vs {contact}");
    assert!(at < contact + 0.06, "and soon after: {at} vs {contact}");
    assert!(judged.contact_poses > 0);
    assert!(judged.floored_steps > 0);
    assert!(f64::from(judged.steps) < contact / 0.01 + 20.0, "{}", judged.steps);
    near("first touch is the fit, at the start", judged.first_touch_at.unwrap(), 0.0, 1e-12);
    eprintln!("sliding fit: {} poses, {:.1} ms", judged.steps, judged.elapsed_ms);
}

#[test]
fn overlap_volume_resolution() {
    // Two 10 mm cubes overlapping by 5 x 10 x 10 = 500 (planar: exact up to the grid).
    let mut scene = Scene::new();
    add(&mut scene, &cube(O, 10.0));
    add(&mut scene, &cube([5.0, 0.0, 0.0], 10.0));
    for res in [8, 32, 64] {
        let v = scene.overlap_volume(0, 1, res).unwrap();
        near("cube overlap", v.volume, 500.0, 500.0 / f64::from(res));
        assert!(v.is_reliable(), "{v:?}");
        near("bounds x", v.bounds_min[0], 5.0, 10.0 / f64::from(res));
    }
    // A sphere half sunk in a block, posed by rotation: half of 4/3 pi r^3 within ~1/res.
    let mut scene = Scene::new();
    add(&mut scene, &sphere(O, 6.0, 0.005));
    add(&mut scene, &cuboid([-20.0, -20.0, -20.0], [40.0, 40.0, 20.0]).rotated(O, [1.0, 0.0, 0.0], PI / 2.0).rotated(O, [1.0, 0.0, 0.0], -PI / 2.0));
    scene.set_placement(0, [0.0; 3], [1.0, 1.0, 1.0], 0.9, O).unwrap();
    let v = scene.overlap_volume(0, 1, 128).unwrap();
    let half = 2.0 / 3.0 * PI * 216.0;
    assert!((v.volume - half).abs() < half * 2.0 / 128.0 + 0.5, "{} vs {half}", v.volume);
    assert!(v.is_reliable(), "{v:?}");
    let apart = scene.overlap_volume(0, 1, 4);
    assert!(apart.is_ok());
    assert!(scene.overlap_volume(0, 1, 3).is_err());
    assert!(scene.overlap_volume(0, 0, 64).is_err());
}
