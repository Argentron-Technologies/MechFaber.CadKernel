//! Step 6c-core conformance cases: planar faces toward a normal, the planar wire offset with its
//! corner modes, oriented and span boxes, B-spline recognition and exact edge pieces. Closed forms
//! on squares, lines, arcs and a rational circle. Kept apart so parallel additions merge cleanly;
//! `super::cases_6c_core()` returns `cases()`.

use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};

use super::{close, Case, I};
use crate::columns::{piece_kind, EdgePieces};
use crate::curves6b::{CurveDef, CurveSpan};
use crate::kernel::ICadKernel;
use crate::placement::Placement;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![
        ("step6c_planar_face_toward", planar_face_toward),
        ("step6c_offset_wire_closed", offset_wire_closed),
        ("step6c_offset_wire_open", offset_wire_open),
        ("step6c_offset_wire_consumed", offset_wire_consumed),
        ("step6c_oriented_bbox", oriented_bbox),
        ("step6c_span_bboxes", span_bboxes),
        ("step6c_recognition_and_exact_pieces", recognition_and_exact_pieces),
    ]
}

fn line(k: &dyn ICadKernel, a: [f64; 3], b: [f64; 3]) -> CurveSpan {
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    let c = k.curve_make(&CurveDef::Line { o: a, d: [d[0] / n, d[1] / n, d[2] / n] }).unwrap();
    CurveSpan { curve: c, u0: 0.0, u1: n, fwd: true }
}

/// The square [x0, x0 + s] x [y0, y0 + s] at z = 0, counter-clockwise about +Z (or clockwise).
fn square(k: &dyn ICadKernel, x0: f64, y0: f64, s: f64, ccw: bool) -> Vec<CurveSpan> {
    let mut c = vec![[x0, y0, 0.0], [x0 + s, y0, 0.0], [x0 + s, y0 + s, 0.0], [x0, y0 + s, 0.0]];
    if !ccw {
        c.reverse();
    }
    (0..4).map(|i| line(k, c[i], c[(i + 1) % 4])).collect()
}

fn total_length(p: &EdgePieces) -> f64 {
    let mut t = 0.0;
    for e in 0..p.edges() {
        for (kind, d) in p.pieces(e) {
            t += match kind {
                piece_kind::LINE => ((d[3] - d[0]).powi(2) + (d[4] - d[1]).powi(2) + (d[5] - d[2]).powi(2)).sqrt(),
                piece_kind::ARC => d[9] * (d[11] - d[10]).abs(),
                _ => panic!("lines and arcs only"),
            };
        }
    }
    t
}

pub fn planar_face_toward(k: &dyn ICadKernel) {
    // a clockwise outer square with a counter-clockwise hole, asked to face +Z: area 100 - 4, normal +Z
    let outer = square(k, 0.0, 0.0, 10.0, false);
    let hole = square(k, 4.0, 4.0, 2.0, true);
    let r = k.planar_face_toward(&[outer.clone(), hole], Some([0.0, 0.0, 1.0])).unwrap();
    let f = k.face_columns(&r.shape).unwrap();
    assert_eq!(f.count, 1);
    close(f.area[0], 96.0, 1e-9, "the face with its hole");
    close(f.normal[2], 1.0, 1e-12, "faces +Z");
    // asked to face -Z
    let r = k.planar_face_toward(&[outer.clone()], Some([0.0, 0.0, -1.0])).unwrap();
    close(k.face_columns(&r.shape).unwrap().normal[2], -1.0, 1e-12, "faces -Z");
    // no normal: the outer loop's own winding (clockwise about +Z: faces -Z)
    let r = k.planar_face_toward(&[outer.clone()], None).unwrap();
    close(k.face_columns(&r.shape).unwrap().normal[2], -1.0, 1e-12, "its own winding");
    // edges given out of order still chain into the loop
    let shuffled = vec![outer[2].clone(), outer[0].clone(), outer[3].clone(), outer[1].clone()];
    let r = k.planar_face_toward(&[shuffled], Some([0.0, 0.0, 1.0])).unwrap();
    close(k.face_columns(&r.shape).unwrap().area[0], 100.0, 1e-9, "chained");
}

pub fn offset_wire_closed(k: &dyn ICadKernel) {
    let sq = square(k, 0.0, 0.0, 10.0, true);
    // outward, rounded: four sides of 10 and four quarter circles of radius 1
    let r = k.offset_wire_2d(&sq, [0.0, 0.0, 1.0], 1.0, true).unwrap();
    assert_eq!(r.edges(), 8);
    close(total_length(&r), 40.0 + TAU, 1e-9, "rounded outward offset");
    // outward, mitred: four sides of 12 (the winding does not matter)
    let cw = square(k, 0.0, 0.0, 10.0, false);
    let r = k.offset_wire_2d(&cw, [0.0, 0.0, 1.0], 1.0, false).unwrap();
    assert_eq!(r.edges(), 4);
    close(total_length(&r), 48.0, 1e-9, "mitred outward offset");
    // inward: trimmed at the inside corners, four sides of 8
    let r = k.offset_wire_2d(&sq, [0.0, 0.0, 1.0], -1.0, true).unwrap();
    close(total_length(&r), 32.0, 1e-9, "inward offset");
    // an inward offset past an arc's centre is refused, never patched
    let c = k.curve_make(&CurveDef::Circle { o: [0.0; 3], z: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r: 2.0 }).unwrap();
    let circle = vec![CurveSpan { curve: c, u0: 0.0, u1: TAU, fwd: true }];
    assert_eq!(k.offset_wire_2d(&circle, [0.0, 0.0, 1.0], -3.0, true).err().expect("nothing left").code,
               crate::error::ErrorCode::Empty, "past the centre");
    let r = k.offset_wire_2d(&circle, [0.0, 0.0, 1.0], 1.0, true).unwrap();
    close(total_length(&r), TAU * 3.0, 1e-9, "a circle grown by 1");
}

pub fn offset_wire_open(k: &dyn ICadKernel) {
    let l = vec![line(k, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0])];
    // round: two sides of 10 and two half circles of radius 1
    let r = k.offset_wire_2d(&l, [0.0, 0.0, 1.0], 1.0, true).unwrap();
    assert_eq!(r.edges(), 4);
    close(total_length(&r), 20.0 + TAU, 1e-9, "rounded contour");
    // straight caps: a 10 x 2 rectangle
    let r = k.offset_wire_2d(&l, [0.0, 0.0, 1.0], 1.0, false).unwrap();
    close(total_length(&r), 24.0, 1e-9, "capped contour");
    // an L: the outside corner rounded (quarter circle), the inside one trimmed
    let lw = vec![line(k, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]), line(k, [10.0, 0.0, 0.0], [10.0, 10.0, 0.0])];
    let r = k.offset_wire_2d(&lw, [0.0, 0.0, 1.0], 1.0, true).unwrap();
    close(total_length(&r), 9.0 + 9.0 + 10.0 + 10.0 + PI / 2.0 + TAU, 1e-9, "the L's contour");
    // a quarter arc of radius 5 offset by 8: nothing inside; the outer arc (radius 13) and the end caps meeting
    let c = k.curve_make(&CurveDef::Circle { o: [0.0; 3], z: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r: 5.0 }).unwrap();
    let quarter = vec![CurveSpan { curve: c, u0: 0.0, u1: PI / 2.0, fwd: true }];
    let r = k.offset_wire_2d(&quarter, [0.0, 0.0, 1.0], 8.0, true).unwrap();
    assert_eq!(r.edges(), 3, "the outer arc and two caps");
    let outer = (0..3).filter_map(|e| r.pieces(e).first().map(|(_, d)| d[9])).filter(|rad| (rad - 13.0).abs() < 1e-9).count();
    assert_eq!(outer, 1, "the outer arc");
}

/// The polygon through `pts` (closed), one line per side.
fn polygon(k: &dyn ICadKernel, pts: &[[f64; 3]]) -> Vec<CurveSpan> {
    (0..pts.len()).map(|i| line(k, pts[i], pts[(i + 1) % pts.len()])).collect()
}

/// A narrow corridor: offsets where a piece's offset is used up between its
/// neighbours' (a short side next to an inside corner) and where the offset closes over a slot.
/// Lengths as OCCT's BRepOffsetAPI_MakeOffset gives them (build123d 0.14, round corners).
pub fn offset_wire_consumed(k: &dyn ICadKernel) {
    // a short slanted side between a long top and an inside corner: its offset is consumed
    let notch = polygon(k, &[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 5.0, 0.0], [5.2, 5.0, 0.0], [5.0, 5.3, 0.0], [0.0, 5.3, 0.0]]);
    let r = k.offset_wire_2d(&notch, [0.0, 0.0, 1.0], 1.0, true).unwrap();
    close(total_length(&r), 36.664441, 1e-6, "the notch grown by 1");
    let r = k.offset_wire_2d(&notch, [0.0, 0.0, 1.0], -1.0, true).unwrap();
    close(total_length(&r), 22.381256, 1e-6, "the notch shrunk by 1");
    // a C whose slot (2 wide) closes when grown by 1.5: the outer loop alone, the pocket dropped
    let c = polygon(k, &[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 2.0, 0.0], [2.0, 2.0, 0.0], [2.0, 4.0, 0.0], [10.0, 4.0, 0.0], [10.0, 6.0, 0.0], [0.0, 6.0, 0.0]]);
    let r = k.offset_wire_2d(&c, [0.0, 0.0, 1.0], 1.5, true).unwrap();
    close(total_length(&r), 41.613961, 1e-6, "the C grown over its slot");
    let r = k.offset_wire_2d(&c, [0.0, 0.0, 1.0], 0.5, true).unwrap();
    close(total_length(&r), 50.712389, 1e-6, "the C grown by 0.5, its slot open");
    // a 10 x 10 square with corners rounded r = 1 shrunk by 1: the arcs' offsets pass their centres,
    // the sides' offsets meet there: an 8 x 8 square
    let arc = |cx: f64, cy: f64, a0: f64| {
        let cv = k.curve_make(&CurveDef::Circle { o: [cx, cy, 0.0], z: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r: 1.0 }).unwrap();
        CurveSpan { curve: cv, u0: a0, u1: a0 + PI / 2.0, fwd: true }
    };
    let rounded = vec![
        line(k, [1.0, 0.0, 0.0], [9.0, 0.0, 0.0]),
        arc(9.0, 1.0, -PI / 2.0),
        line(k, [10.0, 1.0, 0.0], [10.0, 9.0, 0.0]),
        arc(9.0, 9.0, 0.0),
        line(k, [9.0, 10.0, 0.0], [1.0, 10.0, 0.0]),
        arc(1.0, 9.0, PI / 2.0),
        line(k, [0.0, 9.0, 0.0], [0.0, 1.0, 0.0]),
        arc(1.0, 1.0, PI),
    ];
    let r = k.offset_wire_2d(&rounded, [0.0, 0.0, 1.0], -1.0, true).unwrap();
    close(total_length(&r), 32.0, 1e-9, "the rounded square shrunk by its corner radius");
}

pub fn oriented_bbox(k: &dyn ICadKernel) {
    // a 10 x 20 x 30 box turned 30 degrees about Z: the box found is the box itself
    let p = Placement::rotation([0.0; 3], [0.0, 0.0, 1.0], PI / 6.0);
    let b = k.make_box([10.0, 20.0, 30.0], &p).unwrap().shape;
    let o = k.oriented_bbox(&[b], &[]).unwrap().expect("a box");
    let mut h = o.half;
    h.sort_by(f64::total_cmp);
    close(h[0], 5.0, 1e-9, "half x");
    close(h[1], 10.0, 1e-9, "half y");
    close(h[2], 15.0, 1e-9, "half z");
    let c = [5.0 * (PI / 6.0).cos() - 10.0 * (PI / 6.0).sin(), 5.0 * (PI / 6.0).sin() + 10.0 * (PI / 6.0).cos(), 15.0];
    for i in 0..3 {
        close(o.center[i] + 1.0, c[i] + 1.0, 1e-9, "centre");
    }
    // nothing: no box
    assert!(k.oriented_bbox(&[], &[]).unwrap().is_none());
    // an ellipse turned 10 degrees: the box lies on its own axes exactly
    let t = 10f64.to_radians();
    let x = [t.cos(), t.sin(), 0.0];
    let c = k.curve_make(&CurveDef::Ellipse { o: [0.0; 3], z: [0.0, 0.0, 1.0], x, a: 2.0, b: 1.0 }).unwrap();
    let o = k.oriented_bbox(&[], &[CurveSpan { curve: c, u0: 0.0, u1: TAU, fwd: true }]).unwrap().expect("a box");
    let along = o.axes.iter().map(|a| (a[0] * x[0] + a[1] * x[1] + a[2] * x[2]).abs()).fold(0.0, f64::max);
    close(along, 1.0, 1e-12, "an axis on the major axis");
}

pub fn span_bboxes(k: &dyn ICadKernel) {
    // a quarter circle from angle 30 to 120 degrees about the origin: its top at (0, 2) inside it
    let c = k.curve_make(&CurveDef::Circle { o: [0.0; 3], z: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r: 2.0 }).unwrap();
    let s = CurveSpan { curve: c, u0: PI / 6.0, u1: 2.0 * PI / 3.0, fwd: true };
    let l = line(k, [1.0, 2.0, 3.0], [-1.0, 5.0, 4.0]);
    let b = k.span_bboxes(&[s, l]).unwrap();
    assert_eq!(b.len(), 12);
    close(b[0] + 3.0, -1.0 + 3.0, 1e-9, "arc xmin");
    close(b[1], 1.0, 1e-9, "arc ymin");
    close(b[3], 3f64.sqrt(), 1e-9, "arc xmax");
    close(b[4], 2.0, 1e-12, "arc ymax (the extreme)");
    assert_eq!(&b[6..12], &[-1.0, 2.0, 3.0, 1.0, 5.0, 4.0]);
}

pub fn recognition_and_exact_pieces(k: &dyn ICadKernel) {
    // a disc bounded by a full rational quadratic circle of radius 3 about (1, 1, 0)
    let w = FRAC_1_SQRT_2;
    let (cx, cy, r) = (1.0, 1.0, 3.0);
    let ctrl = [(1.0, 0.0, 1.0), (1.0, 1.0, w), (0.0, 1.0, 1.0), (-1.0, 1.0, w), (-1.0, 0.0, 1.0), (-1.0, -1.0, w), (0.0, -1.0, 1.0), (1.0, -1.0, w), (1.0, 0.0, 1.0)];
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    p.kind.push(piece_kind::NURBS);
    p.data.extend_from_slice(&[2.0, 9.0]);
    for (x, y, wt) in ctrl {
        p.data.extend_from_slice(&[cx + r * x, cy + r * y, 0.0, wt]);
    }
    p.data.extend_from_slice(&[0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0]);
    p.data_offsets.push(p.data.len() as u32);
    p.edge_offsets.push(1);
    let disc = k.planar_face(&p).unwrap().shape;
    close(k.face_columns(&disc).unwrap().area[0], PI * 9.0, 1e-6, "the disc");
    let rec = k.spline_recognition(&disc).unwrap();
    assert_eq!(rec.face_kind, vec![0], "a plane is not a B-spline face");
    let ec = k.edge_columns(&disc).unwrap();
    for e in 0..ec.count {
        if ec.curve_kind[e] == crate::columns::curve_kind::CIRCLE {
            assert_eq!(rec.edge_kind[e], 0, "a circle the columns name is not looked at");
            continue;
        }
        assert_eq!(rec.edge_kind[e], 2, "the rational circle");
        close(rec.edge_radius[e], 3.0, 1e-7, "its radius");
        close(rec.edge_center[3 * e], 1.0, 1e-7, "its centre");
    }
    // exact pieces: every piece an arc or a line of the circle (radius 3 arcs)
    let ex = k.edge_pieces_exact(&disc).unwrap();
    for e in 0..ex.edges() {
        for (kind, d) in ex.pieces(e) {
            assert_eq!(kind, piece_kind::ARC, "the circle as an arc");
            close(d[9], 3.0, 1e-7, "arc radius");
        }
    }
    let _ = I;
}
