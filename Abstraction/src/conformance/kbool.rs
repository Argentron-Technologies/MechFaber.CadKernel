//! Parity group kbool (kernel booleans and topology) conformance cases. Kept apart so parallel additions merge cleanly;
//! `super::cases_kbool()` returns `cases()`.

use super::{close, Case};
use crate::columns::{piece_kind, EdgePieces};
use crate::kernel::{BoolOp, CheckLevel, ICadKernel};
use crate::placement::Placement;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![
        ("kbool_notch_wall_on_a_boss_seam", notch_wall_on_a_boss_seam),
        ("kbool_cut_tangent_to_two_walls", cut_tangent_to_two_walls),
        ("kbool_extrude_a_short_arc_far_out", extrude_a_short_arc_far_out),
        ("kbool_fuse_unmerged", fuse_unmerged),
        ("kbool_face_keeps_edge_curves", face_keeps_edge_curves),
        ("kbool_face_turned_over_keeps_its_topology", face_turned_over_keeps_its_topology),
    ]
}

fn push(p: &mut EdgePieces, kind: u8, d: &[f64]) {
    p.kind.push(kind);
    p.data.extend_from_slice(d);
    p.data_offsets.push(p.data.len() as u32);
}

/// A pocket whose wall has an arc running across its circle's start (+X), the arc joined as OCCT's
/// sketches have it (`Pos(10, 0) * Rectangle(20, 20) - Circle(6)`), cut through a plate; then a boss
/// tool (a box with the same circle's cylinder taken out, its seam at +X) cut from it. The kernel's
/// boolean sections the coincident cylindrical faces whatever their seams;
/// the swept arc stays one face, as OCCT has it. The result is
/// written (native bytes) and has OCCT's volume.
pub fn notch_wall_on_a_boss_seam(k: &dyn ICadKernel) {
    let mut p = EdgePieces { edge_offsets: vec![0], kind: vec![], data_offsets: vec![0], data: vec![] };
    let line = |p: &mut EdgePieces, a: [f64; 2], b: [f64; 2]| push(p, piece_kind::LINE, &[a[0], a[1], 0.0, b[0], b[1], 0.0]);
    line(&mut p, [0.0, -10.0], [20.0, -10.0]);
    line(&mut p, [20.0, -10.0], [20.0, 10.0]);
    line(&mut p, [20.0, 10.0], [0.0, 10.0]);
    line(&mut p, [0.0, 10.0], [0.0, 6.0]);
    // (0, 6) -> (6, 0) -> (0, -6): about -Z from the +Y direction, a half turn
    push(&mut p, piece_kind::ARC, &[0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 6.0, 0.0, std::f64::consts::PI]);
    line(&mut p, [0.0, -6.0], [0.0, -10.0]);
    p.edge_offsets.push(p.kind.len() as u32);
    let sheet = k.planar_face(&p).expect("planar face").shape;
    let pocket = k.extrude_face(&sheet, 0, [0.0, 0.0, 1.0], 6.0, 0.0, 0.0).expect("extrude").shape;
    let pocket = pocket.moved(&Placement::translation([0.0, 0.0, -0.5]));
    let plate = k.make_box([60.0, 60.0, 5.0], &Placement::translation([-30.0, -30.0, 0.0])).unwrap().shape;
    let part = k.boolean_checked(BoolOp::Cut, &plate, &[pocket]).expect("pocket").shape;
    let block = k.make_box([30.0, 30.0, 1.3], &Placement::translation([-15.0, -15.0, 0.0])).unwrap().shape;
    let boss = k.make_cylinder(6.0, 5.0, &Placement::translation([0.0, 0.0, -2.5])).unwrap().shape;
    let tool = k.boolean_checked(BoolOp::Cut, &block, &[boss]).expect("tool").shape;
    let r = k.boolean_checked(BoolOp::Cut, &part, &[tool]).expect("cut").shape;
    k.native_encode(&r).expect("the result has a record");
    close(k.mass_properties(&r).unwrap().volume, 15576.257, 1e-6, "volume");
}

/// A block 10 x 9 x 10 with a counterbore of radius 4.5 cut 5 deep into its top at (5, 4.5): the bore
/// is tangent to the walls y = 0 and y = 9, so the block's
/// material on either side of the bore meets along a line on each wall. The checked cut is one
/// closed manifold solid (each such line split into an edge per pair of faces across it, as
/// OCCT's boolean gives it), of volume 900 - 101.25 pi.
pub fn cut_tangent_to_two_walls(k: &dyn ICadKernel) {
    let block = k.make_box([10.0, 9.0, 10.0], &Placement::IDENTITY).unwrap().shape;
    let bore = k.make_cylinder(4.5, 10.0, &Placement::translation([5.0, 4.5, 5.0])).unwrap().shape;
    let r = k.boolean_checked(BoolOp::Cut, &block, &[bore]).expect("cut").shape;
    assert!(k.check(&r, CheckLevel::Fast).unwrap().valid, "one closed manifold solid");
    assert_eq!(k.counts(&r).unwrap().solids, 1);
    close(k.mass_properties(&r).unwrap().volume, 900.0 - 101.25 * std::f64::consts::PI, 1e-6, "volume");
}

/// A narrow corridor offset by 3: a line, an arc of radius 3 about
/// (12.650..., -60) turning 0.0026 rad (0.0078 long) tangent to it and to the next line, closed
/// through (30, -65). Its face extruded 5 is a valid solid of the face's area times 5.
pub fn extrude_a_short_arc_far_out(k: &dyn ICadKernel) {
    let c = [12.65030487959136, -60.0];
    let r = [0.9454789688538913, -0.3256831580769605];
    let sweep = 0.0026108867977130412_f64;
    let at = |t: f64| [c[0] + 3.0 * (r[0] * t.cos() - r[1] * t.sin()), c[1] + 3.0 * (r[1] * t.cos() + r[0] * t.sin())];
    let a0 = [12.042105059100763, -70.97704947423088];
    let b1 = [18.90139639432563, -50.97942772144356];
    let inside = [30.0, -65.0];
    let mut p = EdgePieces { edge_offsets: vec![0], kind: vec![], data_offsets: vec![0], data: vec![] };
    let line = |p: &mut EdgePieces, a: [f64; 2], b: [f64; 2]| push(p, piece_kind::LINE, &[a[0], a[1], 0.0, b[0], b[1], 0.0]);
    line(&mut p, a0, at(0.0));
    push(&mut p, piece_kind::ARC, &[c[0], c[1], 0.0, 0.0, 0.0, 1.0, r[0], r[1], 0.0, 3.0, 0.0, sweep]);
    line(&mut p, at(sweep), b1);
    line(&mut p, b1, inside);
    line(&mut p, inside, a0);
    p.edge_offsets.push(p.kind.len() as u32);
    let face = k.planar_face(&p).expect("planar face").shape;
    let area = k.mass_properties(&face).unwrap().area;
    let s = k.extrude_face(&face, 0, [0.0, 0.0, 1.0], 5.0, 0.0, 0.0).expect("extrude").shape;
    assert!(k.check(&s, CheckLevel::Full).unwrap().valid, "the extrusion is a valid solid");
    close(k.mass_properties(&s).unwrap().volume, 5.0 * area, 1e-9, "volume");
}

/// Two unit cubes fused face to face (build123d's test_boolean_op_leaves_splitter_faces): the checked
/// boolean merges the side faces on one plane (6 faces); `boolean_unmerged` keeps each cube's five outer
/// faces (10), the same volume 2.
pub fn fuse_unmerged(k: &dyn ICadKernel) {
    let a = k.make_box([1.0, 1.0, 1.0], &Placement::IDENTITY).unwrap().shape;
    let b = k.make_box([1.0, 1.0, 1.0], &Placement::translation([1.0, 0.0, 0.0])).unwrap().shape;
    let merged = k.boolean_checked(BoolOp::Fuse, &a, &[b.clone()]).expect("fuse").shape;
    assert_eq!(k.counts(&merged).unwrap().faces, 6);
    let kept = k.boolean_unmerged(BoolOp::Fuse, &a, &[b]).expect("unmerged fuse").shape;
    assert_eq!(k.counts(&kept).unwrap().faces, 10);
    assert!(k.check(&kept, CheckLevel::Fast).unwrap().valid, "one closed manifold solid");
    close(k.mass_properties(&kept).unwrap().volume, 2.0, 1e-9, "volume");
}

/// A unit square whose top edge is the line (0, 1) -> (1, 1), run the other way by the loop (as
/// build123d's make_face keeps a wire's reversed edge): the face keeps that edge's own curve, from
/// (0, 1) to (1, 1), facing +z; extruded 1 along +z, the far cap's copy of it runs the same way (as
/// OCCT's prism copies the profile's edges), so an axis read off either curve matches.
pub fn face_keeps_edge_curves(k: &dyn ICadKernel) {
    use crate::curves6b::{CurveDef, CurveSpan};
    let span = |a: [f64; 3], b: [f64; 3], fwd: bool| {
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        CurveSpan { curve: k.curve_make(&CurveDef::Line { o: a, d }).unwrap(), u0: 0.0, u1: n, fwd }
    };
    let lp = vec![
        span([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], true),
        span([1.0, 0.0, 0.0], [1.0, 1.0, 0.0], true),
        span([0.0, 1.0, 0.0], [1.0, 1.0, 0.0], false),
        span([0.0, 1.0, 0.0], [0.0, 0.0, 0.0], true),
    ];
    let face = k.planar_face_toward(&[lp], Some([0.0, 0.0, 1.0])).expect("face").shape;
    let fc = k.face_columns(&face).unwrap();
    assert!(fc.normal[2] > 0.999, "the face faces +z");
    let runs = |s: &crate::handle::Shape, z: f64| -> Vec<[f64; 6]> {
        let ep = k.edge_pieces(s).unwrap();
        (0..ep.kind.len())
            .filter(|&j| ep.kind[j] == piece_kind::LINE)
            .map(|j| {
                let d = &ep.data[ep.data_offsets[j] as usize..ep.data_offsets[j + 1] as usize];
                [d[0], d[1], d[2], d[3], d[4], d[5]]
            })
            .filter(|d| (d[1] - 1.0).abs() < 1e-12 && (d[4] - 1.0).abs() < 1e-12 && (d[2] - z).abs() < 1e-12 && (d[5] - z).abs() < 1e-12)
            .collect()
    };
    assert_eq!(runs(&face, 0.0), vec![[0.0, 1.0, 0.0, 1.0, 1.0, 0.0]], "the top edge keeps its curve");
    let solid = k.extrude_face(&face, 0, [0.0, 0.0, 1.0], 1.0, 0.0, 0.0).expect("extrude").shape;
    assert_eq!(runs(&solid, 1.0).len(), 1);
    let far = runs(&solid, 1.0)[0];
    assert!(far[0] < far[3], "the far copy runs as the edge does: {far:?}");
}

/// build123d's shadow outline of a helical ramp's edge-on wall (TestProjectToPlane
/// test_free_form_walls_along_the_direction_cast_no_shadow): a loop of two lines 0.0095 long and two
/// cubic B-splines (136 poles, each three quarters of the one circle of radius 9.5, 0.001 rad apart),
/// three of them used against their curves (data/kbool_shadow_outline.txt: each piece as the loop runs
/// it, and whether its curve runs that way). With each edge keeping its own curve the kernel's face
/// faces -z and is turned over to +z. The face is a sliver whose arcs partly coincide (SmFace test 34),
/// which build123d measures and drops; turned over, it is the kernel's face as made, as it is facing
/// +z (its reversed record read back untrusted, the healer deleted it and the face was refused).
pub fn face_turned_over_keeps_its_topology(k: &dyn ICadKernel) {
    use crate::curves6b::{CurveDef, CurveSpan};
    let mut lp = Vec::new();
    for line in include_str!("data/kbool_shadow_outline.txt").lines() {
        let w: Vec<&str> = line.split_whitespace().collect();
        let fwd = w[1] == "1";
        let d: Vec<f64> = w[4..].iter().map(|x| x.parse().unwrap()).collect();
        lp.push(if w[0] == "line" {
            // the curve as the edge has it: the piece as the loop runs it, turned back where it runs against it
            let (a, b) = if fwd { ([d[0], d[1], d[2]], [d[3], d[4], d[5]]) } else { ([d[3], d[4], d[5]], [d[0], d[1], d[2]]) };
            let v = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            CurveSpan { curve: k.curve_make(&CurveDef::Line { o: a, d: v }).unwrap(), u0: 0.0, u1: n, fwd }
        } else {
            let (degree, n) = (d[0] as u32, d[1] as usize);
            let mut pts: Vec<[f64; 3]> = (0..n).map(|i| [d[2 + 4 * i], d[3 + 4 * i], d[4 + 4 * i]]).collect();
            let mut flat: Vec<f64> = d[2 + 4 * n..].to_vec();
            if !fwd {
                pts.reverse();
                let (lo, hi) = (flat[0], flat[flat.len() - 1]);
                flat = flat.iter().rev().map(|t| lo + hi - t).collect();
            }
            let (mut knots, mut mults) = (Vec::new(), Vec::<u32>::new());
            for t in flat {
                if knots.last() == Some(&t) {
                    *mults.last_mut().unwrap() += 1;
                } else {
                    knots.push(t);
                    mults.push(1);
                }
            }
            let poles: Vec<f64> = pts.iter().flatten().copied().collect();
            let def = CurveDef::BSpline { degree, poles, weights: vec![], knots, mults, periodic: false, bezier: false };
            CurveSpan { curve: k.curve_make(&def).unwrap(), u0: w[2].parse().unwrap(), u1: w[3].parse().unwrap(), fwd }
        });
    }
    let face = k.planar_face_toward(&[lp], Some([0.0, 0.0, 1.0])).expect("the face").shape;
    let fc = k.face_columns(&face).unwrap();
    assert_eq!(fc.count, 1);
    assert!(fc.normal[2] > 0.999, "the face faces +z");
    assert!(k.check_valid(&face).unwrap().valid);
}
