//! Step 6b-rest conformance cases: the 2D tangency solvers, silhouettes, STEP assembly writing and
//! the sweep / extrude leftovers. Closed forms on simple arguments. Kept apart from the other cases
//! so parallel additions merge cleanly; `super::cases_6r()` lists `cases()`.

use std::f64::consts::PI;

use super::close;
use super::Case;
use crate::columns::{piece_kind, EdgePieces};
use crate::error::ErrorCode;
use crate::kernel::{ArcPick, CircleSpec, GccArg, ICadKernel, LineSpec, Qualifier};

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![
        ("step6r_tangent_arcs", tangent_arcs),
        ("step6r_tangent_lines", tangent_lines),
        ("step6r_lofts", lofts),
        ("step6r_sweep_sections", sweep_sections),
        ("step6r_extrude_face", extrude_face),
        ("step6r_extrude_until", extrude_until),
        ("step6r_shell_outward", shell_outward),
        ("step6r_fill_through", fill_through),
        ("step6r_step_tree", step_tree),
        ("step6r_silhouettes", silhouettes),
    ]
}

use super::{vol, I};
use crate::handle::Shape;
use crate::kernel::{SectionFrame, SilhouetteView, StepNodeOut, UntilStop};
use crate::placement::Placement;

fn square(z: f64, h: f64) -> EdgePieces {
    let p = [[-h, -h, z], [h, -h, z], [h, h, z], [-h, h, z]];
    let mut e = EdgePieces { edge_offsets: vec![0], kind: vec![], data_offsets: vec![0], data: vec![] };
    for i in 0..4 {
        let (a, b) = (p[i], p[(i + 1) % 4]);
        e.kind.push(piece_kind::LINE);
        e.data.extend_from_slice(&[a[0], a[1], a[2], b[0], b[1], b[2]]);
        e.data_offsets.push(e.data.len() as u32);
    }
    e.edge_offsets.push(4);
    e
}

/// The face whose centroid has the largest (or smallest) `axis` coordinate.
fn face_at(k: &dyn ICadKernel, s: &Shape, axis: usize, top: bool) -> u32 {
    let f = k.face_columns(s).unwrap();
    let c = |i: usize| f.centroid[3 * i + axis] * if top { 1.0 } else { -1.0 };
    (0..f.count).max_by(|&a, &b| c(a).total_cmp(&c(b))).unwrap() as u32
}

pub fn lofts(k: &dyn ICadKernel) {
    // two equal squares: a box; a square to a point: a pyramid (base x height / 3)
    let b = k.loft_sections(&[square(0.0, 1.0), square(3.0, 1.0)], true, true, None, None).unwrap();
    close(vol(k, &b.shape), 12.0, 1e-6, "ruled loft of two squares");
    let p = k.loft_sections(&[square(0.0, 1.0)], true, true, None, Some([0.0, 0.0, 3.0])).unwrap();
    close(vol(k, &p.shape), 4.0, 1e-6, "pyramid");
    // a square and a circle are matched (pieces paired by angle): a solid between them
    let c = k.loft_sections(&[square(0.0, 1.0), circle([0.0, 0.0, 2.0], 1.0)], false, true, None, None).unwrap();
    let v = vol(k, &c.shape);
    assert!(v > 2.0 * PI && v < 8.0, "square to circle loft volume {v}");
}

pub fn sweep_sections(k: &dyn ICadKernel) {
    let path = line([0.0, 0.0, 0.0], [0.0, 0.0, 5.0]);
    // two equal squares carried along a line: a box 2 x 2 x 5
    let r = k.sweep_sections(&[square(0.0, 1.0), square(5.0, 1.0)], &path, true, &SectionFrame::Rmf).unwrap();
    close(vol(k, &r.shape), 20.0, 1e-4, "swept box");
    // one square, a fixed binormal: translated along the path
    let r = k.sweep_sections(&[square(0.0, 1.0)], &path, true, &SectionFrame::Binormal([0.0, 0.0, 1.0])).unwrap();
    close(vol(k, &r.shape), 20.0, 1e-6, "translated square");
}

pub fn extrude_face(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let top = face_at(k, &b, 2, true);
    let r = k.extrude_face(&b, top, [0.0, 0.0, 1.0], 5.0, 0.0, 0.0).unwrap();
    close(vol(k, &r.shape), 500.0, 1e-9, "straight extrusion of a face");
    // a draft of 45 degrees over 5 narrows the 10 x 10 face to 0 x 0: refused short
    let e = k.extrude_face(&b, top, [0.0, 0.0, 1.0], 6.0, PI / 4.0, 0.0).unwrap_err();
    assert!(matches!(e.code, ErrorCode::Failed | ErrorCode::InvalidInput | ErrorCode::Empty | ErrorCode::NotSolid), "{e:?}");
    // a curved face: a hemisphere swept 2 along its axis (pi r^2 h)
    let sph = k.make_sphere(1.0, &I).unwrap().shape;
    let (_, upper) = k.split_plane(&sph, [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 10.0).unwrap().unwrap();
    let f = k.face_columns(&upper.shape).unwrap();
    let dome = (0..f.count).find(|&i| f.is_planar[i] == 0).unwrap() as u32;
    let r = k.extrude_face(&upper.shape, dome, [0.0, 0.0, 1.0], 2.0, 0.0, 0.0).unwrap();
    close(vol(k, &r.shape), 2.0 * PI, 1e-6, "a curved face swept");
}

pub fn extrude_until(k: &dyn ICadKernel) {
    // a 2 x 2 plate at z = 0 extruded up to a slab whose bottom is at z = 4
    let plate = k.planar_face(&square(0.0, 1.0)).unwrap().shape;
    let slab = k.make_box([10.0, 10.0, 1.0], &Placement::translation([-5.0, -5.0, 4.0])).unwrap().shape;
    let r = k.extrude_until(&plate, 0, [0.0, 0.0, 1.0], &[slab.clone()], UntilStop::Next, 0.0).unwrap();
    close(vol(k, &r.shape), 16.0, 1e-6, "until the next face");
    let r = k.extrude_until(&plate, 0, [0.0, 0.0, 1.0], &[slab], UntilStop::Last, 0.0).unwrap();
    close(vol(k, &r.shape), 20.0, 1e-6, "until the last face");
}

pub fn shell_outward(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let top = face_at(k, &b, 2, true);
    let r = k.shell_outward(&b, &[top], 1.0, crate::kernel::Join::Intersection).unwrap();
    // walls 1 outside, the floor 1 below, open at the top plane
    close(vol(k, &r.shape), 12.0 * 12.0 * 11.0 - 1000.0, 1e-6, "outward shell");
}

pub fn fill_through(k: &dyn ICadKernel) {
    let mut b = square(0.0, 5.0);
    b.edge_offsets = vec![0, 1, 2, 3, 4];
    let r = k.fill_through(&b, &[0.0, 0.0, 2.0]).unwrap();
    let a = k.face_columns(&r.shape).unwrap().area.iter().sum::<f64>();
    assert!(a > 100.0 && a < 130.0, "a lifted square patch: area {a}");
    let bb = k.bbox(&r.shape).unwrap();
    close(bb.max[2], 2.0, 1e-3, "through the interior point");
}

pub fn step_tree(k: &dyn ICadKernel) {
    let a = k.make_box([1.0, 2.0, 3.0], &I).unwrap().shape;
    let nodes = vec![
        StepNodeOut { name: "assembly".into(), children: vec![1, 2], ..Default::default() },
        StepNodeOut { name: "box".into(), colour: Some([1.0, 0.0, 0.0, 1.0]), bodies: vec![a.clone()], ..Default::default() },
        StepNodeOut {
            name: "moved box".into(),
            location: Placement::translation([10.0, 0.0, 0.0]),
            colour: Some([0.2, 0.4, 0.6, 0.5]),
            bodies: vec![a],
            ..Default::default()
        },
    ];
    let text = k.write_step_tree(&nodes, 0, None, "IN", "t.step", "2026-01-01T00:00:00").unwrap();
    assert!(text.contains("DRAUGHTING_PRE_DEFINED_COLOUR('red')") && text.contains("PRODUCT('moved box',"));
    let t = k.read_step_tree(&text).unwrap();
    assert_eq!(t.roots.len(), 1);
    let root = &t.products.iter().find(|(pd, _)| *pd == t.roots[0]).unwrap().1;
    assert_eq!(root.name, "assembly");
    assert_eq!(root.children.len(), 2);
    let mut found = 0;
    for (child, place) in &root.children {
        let p = &t.products.iter().find(|(pd, _)| pd == child).unwrap().1;
        assert_eq!(p.bodies.len(), 1);
        close(vol(k, &p.bodies[0].0), 6.0, 1e-6, "a box read back (inch file, mm model)");
        if p.name == "moved box" {
            close(place.translation_part()[0], 10.0, 1e-9, "the placement read back");
            let c = p.bodies[0].1.unwrap();
            close(c[3], 0.5, 1e-9, "transparency read back");
            found += 1;
        }
    }
    assert_eq!(found, 1);
}

pub fn silhouettes(k: &dyn ICadKernel) {
    let c = k.make_cylinder(5.0, 20.0, &I).unwrap().shape;
    let f = k.face_columns(&c).unwrap();
    let side = (0..f.count).find(|&i| f.is_planar[i] == 0).unwrap() as u32;
    let along_x = SilhouetteView::Parallel([1.0, 0.0, 0.0]);
    let lines = k.contour_curves(&c, side, &along_x).unwrap();
    assert_eq!(lines.edges(), 2, "a cylinder seen from the side: two generators");
    for i in 0..2 {
        let (kind, d) = lines.pieces(i)[0];
        assert_eq!(kind, piece_kind::LINE);
        close(d[0].abs() + d[3].abs(), 0.0, 1e-9, "the generators at x = 0");
        close(d[1].abs(), 5.0, 1e-9, "at y = +-5");
    }
    assert!(k.face_turns_through(&c, side, &along_x).unwrap());
    assert!(!k.face_turns_through(&c, side, &SilhouetteView::Parallel([0.0, 0.0, 1.0])).unwrap());
    let top = face_at(k, &c, 2, true);
    assert_eq!(k.contour_curves(&c, top, &along_x).unwrap().edges(), 0, "a plane has no contour");
    // a unit circle tilted 45 degrees about x, its shadow on z = 0 along z: an ellipse 2 x sqrt 2
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let tilted = edge(piece_kind::ARC, &[0.0, 0.0, 0.0, 0.0, -s, s, 1.0, 0.0, 0.0, 1.0, 0.0, 2.0 * PI]);
    let sh = k.curve_shadows(&tilted, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0], false).unwrap();
    assert_eq!(sh.edges(), 1);
    let (kind, d) = sh.pieces(0)[0];
    assert_eq!(kind, piece_kind::NURBS);
    let n = d[1] as usize;
    for i in 0..n {
        close(d[4 + 4 * i], 0.0, 1e-12, "on the plane");
    }
}

// ------------------------------------------------------------------ pieces

pub(crate) fn edge(kind: u8, data: &[f64]) -> EdgePieces {
    EdgePieces { edge_offsets: vec![0, 1], kind: vec![kind], data_offsets: vec![0, data.len() as u32], data: data.to_vec() }
}

pub(crate) fn line(a: [f64; 3], b: [f64; 3]) -> EdgePieces {
    edge(piece_kind::LINE, &[a[0], a[1], a[2], b[0], b[1], b[2]])
}

pub(crate) fn circle(c: [f64; 3], r: f64) -> EdgePieces {
    edge(piece_kind::ARC, &[c[0], c[1], c[2], 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, r, 0.0, 2.0 * PI])
}

fn curve(e: EdgePieces) -> GccArg {
    GccArg::Curve { curve: e, qualifier: Qualifier::Unqualified }
}

// ------------------------------------------------------------------ cases

pub fn tangent_arcs(k: &dyn ICadKernel) {
    // two crossing lines, radius 0.5: four corner circles, two arcs each
    let (x, y) = (line([-2.0, 0.0, 0.0], [2.0, 0.0, 0.0]), line([0.0, -2.0, 0.0], [0.0, 2.0, 0.0]));
    let both = k.tangent_arcs(&[curve(x.clone()), curve(y.clone())], &CircleSpec::Radius(0.5), [0, 1], ArcPick::Both).unwrap();
    assert_eq!(both.len(), 8);
    let short = k.tangent_arcs(&[curve(x.clone()), curve(y.clone())], &CircleSpec::Radius(0.5), [0, 1], ArcPick::Short).unwrap();
    assert_eq!(short.len(), 4);
    for a in &short {
        close(a.centre[0].abs(), 0.5, 1e-9, "corner circle centre x");
        close(a.centre[1].abs(), 0.5, 1e-9, "corner circle centre y");
        close(a.end - a.start, PI / 2.0, 1e-9, "a quarter arc between the tangencies");
    }
    // the incircle of the 3-4-5 triangle: radius 1 at (1, 1)
    let (a, b, c) = (line([0.0, 0.0, 0.0], [4.0, 0.0, 0.0]), line([0.0, 0.0, 0.0], [0.0, 3.0, 0.0]), line([4.0, 0.0, 0.0], [0.0, 3.0, 0.0]));
    let three = k.tangent_arcs(&[curve(a), curve(b), curve(c)], &CircleSpec::Free, [0, 1], ArcPick::Short).unwrap();
    assert!(three.iter().any(|s| (s.radius - 1.0).abs() < 1e-9 && (s.centre[0] - 1.0).abs() < 1e-9 && (s.centre[1] - 1.0).abs() < 1e-9), "the incircle");
    // full circles about a fixed centre tangent to a circle of radius 1 centred 3 away: radii 2 and 4
    let full = k.tangent_arcs(&[curve(circle([3.0, 0.0, 0.0], 1.0))], &CircleSpec::Centre([0.0, 0.0]), [0, 0], ArcPick::Short).unwrap();
    let mut rs: Vec<f64> = full.iter().map(|s| s.radius).collect();
    rs.sort_by(f64::total_cmp);
    assert_eq!(rs.len(), 2);
    close(rs[0], 2.0, 1e-9, "inner tangent circle");
    close(rs[1], 4.0, 1e-9, "outer tangent circle");
    // radius 1 centred on the y axis, through (0, 0) and (2, 0)? none: the bisector is x = 1
    let none = k.tangent_arcs(&[GccArg::Point([0.0, 0.0]), GccArg::Point([2.0, 0.0])], &CircleSpec::CentreOn(line([0.0, -5.0, 0.0], [0.0, 5.0, 0.0])), [0, 1], ArcPick::Short);
    assert_eq!(none.unwrap_err().code, ErrorCode::Empty, "no centre: Empty");
}

pub fn tangent_lines(k: &dyn ICadKernel) {
    // two unit circles 4 apart: two outer and two inner common tangents
    let (a, b) = (circle([0.0, 0.0, 0.0], 1.0), circle([4.0, 0.0, 0.0], 1.0));
    let lines = k.tangent_lines(&curve(a.clone()), &LineSpec::Tangent(curve(b))).unwrap();
    assert_eq!(lines.len(), 4);
    for l in &lines {
        // each touches both circles: distance from each centre to the line is 1
        let (dx, dy) = (l[2] - l[0], l[3] - l[1]);
        let n = dx.hypot(dy);
        let d0 = ((0.0 - l[0]) * dy - (0.0 - l[1]) * dx).abs() / n;
        let d1 = ((4.0 - l[0]) * dy - (0.0 - l[1]) * dx).abs() / n;
        close(d0, 1.0, 1e-9, "tangent to the first circle");
        close(d1, 1.0, 1e-9, "tangent to the second circle");
    }
    // from (2, 0) to the unit circle: tangency points at angle +-60 degrees
    let from = k.tangent_lines(&curve(a.clone()), &LineSpec::Tangent(GccArg::Point([2.0, 0.0]))).unwrap();
    assert_eq!(from.len(), 2);
    for l in &from {
        close(l[0], 0.5, 1e-9, "tangency x");
    }
    // at 90 degrees to the x axis: the vertical tangents x = +-1, down to the axis
    let at = k.tangent_lines(&curve(a), &LineSpec::Angle { origin: [0.0, -5.0], direction: [1.0, 0.0], angle: PI / 2.0 }).unwrap();
    assert_eq!(at.len(), 2);
    for l in &at {
        close(l[0].abs(), 1.0, 1e-9, "vertical tangent");
        close(l[3], -5.0, 1e-9, "down to the reference axis");
    }
}
