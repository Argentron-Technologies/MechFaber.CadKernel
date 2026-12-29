//! Step 6b-curves conformance cases: curves with their native parameter and the queries on them
//! (curves6b.rs, kernel.rs "step 6b-curves" block). Closed forms on lines, circles, ellipses and
//! B-splines. Kept apart from the other cases so parallel additions merge cleanly; run through
//! `super::cases_6b_curves()`, which has its own count.

use std::f64::consts::{FRAC_PI_2, PI};

use super::{close, Case, I};
use crate::analysis::{ClipKeep, ClipOptions, ClipTarget};
use crate::curves6b::{CurveConversion, CurveDef, CurveSpan, FitKind, FrameKind};
use crate::handle::Curve;
use crate::kernel::ICadKernel;
use crate::placement::{Placement, Vec3};

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![
        ("c6_make_info_eval", make_info_eval),
        ("c6_lengths_and_params", lengths_and_params),
        ("c6_nearest_and_distance", nearest_and_distance),
        ("c6_reverse_and_transform", reverse_and_transform),
        ("c6_convert_join_pieces", convert_join_pieces),
        ("c6_intersections_sections_overlaps", intersections_sections_overlaps),
        ("c6_frames_and_deflection", frames_and_deflection),
        ("c6_recognise_subset_merge", recognise_subset_merge),
        ("c6_chains_hull_fit_normal", chains_hull_fit_normal),
        ("c6_clip_and_centroid", clip_and_centroid),
    ]
}

fn circle(k: &dyn ICadKernel, r: f64) -> Curve {
    k.curve_make(&CurveDef::Circle { o: [0.0; 3], z: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], r }).unwrap()
}

fn line(k: &dyn ICadKernel, a: Vec3, b: Vec3) -> (Curve, f64) {
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    (k.curve_make(&CurveDef::Line { o: a, d }).unwrap(), n)
}

fn span(c: &Curve, u0: f64, u1: f64) -> CurveSpan {
    CurveSpan { curve: c.clone(), u0, u1, fwd: true }
}

fn near(a: &[f64], b: Vec3, tol: f64, what: &str) {
    let d = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
    assert!(d <= tol, "{what}: {a:?} != {b:?}");
}

pub fn make_info_eval(k: &dyn ICadKernel) {
    let c = circle(k, 2.0);
    let i = k.curve_info(&c).unwrap();
    assert!(i.periodic);
    close(i.period, 2.0 * PI, 1e-12, "circle period");
    let d = k.curve_derivs(&c, &[FRAC_PI_2], 2).unwrap();
    near(&d[0..3], [0.0, 2.0, 0.0], 1e-12, "circle point");
    near(&d[3..6], [-2.0, 0.0, 0.0], 1e-12, "circle first derivative");
    near(&d[6..9], [0.0, -2.0, 0.0], 1e-12, "circle second derivative");
    let e = k.curve_make(&CurveDef::Ellipse { o: [1.0, 0.0, 0.0], z: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], a: 3.0, b: 1.0 }).unwrap();
    near(&k.curve_derivs(&e, &[PI], 0).unwrap(), [-2.0, 0.0, 0.0], 1e-12, "ellipse point");
    let (l, _) = line(k, [0.0; 3], [3.0, 4.0, 0.0]);
    near(&k.curve_derivs(&l, &[5.0], 0).unwrap(), [3.0, 4.0, 0.0], 1e-12, "line: the parameter is the length");
    let h = k.curve_make(&CurveDef::Helix { o: [0.0; 3], x: [1.0, 0.0, 0.0], y: [0.0; 3], z: [0.0, 0.0, 1.0], r: 1.0, angle: 0.0, dx: 1.0, dy: 0.0, t1: 2.0 * PI }).unwrap();
    near(&k.curve_derivs(&h, &[FRAC_PI_2], 0).unwrap(), [0.0, 1.0, 0.0], 1e-12, "a flat helix is a circle");
    match k.curve_info(&l).unwrap().def {
        CurveDef::Line { d, .. } => close(d[0], 0.6, 1e-12, "line direction made unit"),
        _ => panic!("a line reads back as a line"),
    }
    assert!(k.curve_make(&CurveDef::Line { o: [0.0; 3], d: [0.0; 3] }).is_err(), "a line needs a direction");
}

pub fn lengths_and_params(k: &dyn ICadKernel) {
    let c = circle(k, 2.0);
    close(k.curve_lengths(&c, 0.0, &[PI]).unwrap()[0], 2.0 * PI, 1e-12, "half circle");
    let e = k.curve_make(&CurveDef::Ellipse { o: [0.0; 3], z: [0.0, 0.0, 1.0], x: [1.0, 0.0, 0.0], a: 2.0, b: 1.0 }).unwrap();
    // complete elliptic integral: perimeter of a 2 x 1 ellipse
    close(k.curve_lengths(&e, 0.0, &[2.0 * PI]).unwrap()[0], 9.688448220547675, 1e-10, "ellipse perimeter");
    let u = k.curve_params_at_lengths(&e, 0.0, 2.0 * PI, &[9.688448220547675 / 4.0]).unwrap()[0];
    close(u, FRAC_PI_2, 1e-9, "a quarter of the length is a quarter turn");
    let ls = k.span_lengths(&[span(&c, 0.0, FRAC_PI_2), span(&e, 0.0, PI)]).unwrap();
    close(ls[0], PI, 1e-12, "quarter circle span");
    close(ls[1], 9.688448220547675 / 2.0, 1e-10, "half ellipse span");
    let p = k.span_params_at_fractions(&CurveSpan { curve: c.clone(), u0: 0.0, u1: PI, fwd: false }, &[0.25]).unwrap()[0];
    close(p, 0.75 * PI, 1e-12, "fractions run the way the span does");
}

pub fn nearest_and_distance(k: &dyn ICadKernel) {
    let c = circle(k, 2.0);
    let n = k.curve_nearest(&[span(&c, 0.0, PI)], &[0.0, 5.0, 0.0, 0.0, -5.0, 0.0], 0.0).unwrap();
    close(n[0].u, FRAC_PI_2, 1e-12, "nearest on the arc");
    close(n[0].distance, 3.0, 1e-12, "distance to the arc");
    close(n[1].distance, (4.0f64 + 25.0).sqrt(), 1e-9, "beyond the arc: its nearer end");
    let (a, la) = line(k, [0.0; 3], [10.0, 0.0, 0.0]);
    let (b, lb) = line(k, [0.0, 3.0, 0.0], [10.0, 3.0, 4.0]);
    let (d, _, _) = k.curve_distance(&[span(&a, 0.0, la)], &[span(&b, 0.0, lb)]).unwrap();
    close(d, 3.0, 1e-9, "distance between skew segments");
    let u = k.curve_project_from(&c, 0.0, 2.0 * PI, &[0.0, -3.0, 0.0], &[4.0]).unwrap()[0];
    close(u, 1.5 * PI, 1e-9, "Newton projection");
    close(k.curve_param_of(&c, &[-2.0, 0.0, 0.0]).unwrap()[0], PI, 1e-12, "angle of a point on a circle");
}

pub fn reverse_and_transform(k: &dyn ICadKernel) {
    let c = circle(k, 1.0);
    let (r, ps) = k.curve_reverse(&c, &[0.5]).unwrap();
    let a = k.curve_derivs(&c, &[0.5], 0).unwrap();
    let b = k.curve_derivs(&r, &ps, 0).unwrap();
    near(&a, [b[0], b[1], b[2]], 1e-12, "the same point on the reversed curve");
    let (t, rg) = k.curve_transform(&c, &Placement::translation([5.0, 0.0, 0.0]), [0.0, PI]).unwrap();
    near(&k.curve_derivs(&t, &[rg[0]], 0).unwrap(), [6.0, 0.0, 0.0], 1e-12, "moved circle");
    // a non-uniform scale: the arc's stretch becomes a B-spline over its own range, not the whole ellipse
    let mut m = Placement::IDENTITY;
    m.m[0] = 2.0;
    let (s, rg) = k.curve_transform(&c, &m, [0.0, FRAC_PI_2]).unwrap();
    near(&k.curve_derivs(&s, &[rg[0]], 0).unwrap(), [2.0, 0.0, 0.0], 1e-12, "scaled arc start");
    near(&k.curve_derivs(&s, &[rg[1]], 0).unwrap(), [0.0, 1.0, 0.0], 1e-12, "scaled arc end, not a full ellipse");
}

pub fn convert_join_pieces(k: &dyn ICadKernel) {
    let c = circle(k, 1.0);
    let b = k.curve_convert(&c, 0.0, PI, CurveConversion::BSpline).unwrap();
    let i = k.curve_info(&b).unwrap();
    let p = k.curve_derivs(&b, &[0.5 * (i.first + i.last)], 0).unwrap();
    close((p[0] * p[0] + p[1] * p[1]).sqrt(), 1.0, 1e-12, "an exact rational arc");
    let (l1, n1) = line(k, [0.0; 3], [1.0, 0.0, 0.0]);
    let (l2, n2) = line(k, [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]);
    let j = k.curve_join(&[span(&l1, 0.0, n1), span(&l2, 0.0, n2)]).unwrap();
    let ji = k.curve_info(&j).unwrap();
    near(&k.curve_derivs(&j, &[ji.last], 0).unwrap(), [1.0, 1.0, 0.0], 1e-12, "joined end");
    let pcs = k.curve_pieces(&[span(&c, 0.0, FRAC_PI_2), CurveSpan { curve: l1.clone(), u0: 0.0, u1: n1, fwd: false }]).unwrap();
    assert_eq!(pcs.edges(), 2);
    let back = k.curve_spans_from_pieces(&pcs, &[true, true], false).unwrap();
    close(k.span_lengths(&back).unwrap()[0], FRAC_PI_2, 1e-12, "arc pieces read back");
    // an edge running against its body's pieces: given in the body's order, read as it runs
    let turned = k.curve_spans_from_pieces(&pcs, &[false, true], true).unwrap();
    let t0 = &turned[0];
    let d = k.curve_derivs(&t0.curve, &[if t0.fwd { t0.u0 } else { t0.u1 }], 0).unwrap();
    near(&d, [0.0, 1.0, 0.0], 1e-12, "the turned arc starts at the arc's end");
    let ap = k.curve_convert(&c, 0.0, 1.0, CurveConversion::Approximate(1e-7)).unwrap();
    near(&k.curve_derivs(&ap, &[0.5], 0).unwrap(), [0.5f64.cos(), 0.5f64.sin(), 0.0], 1e-7, "approximation keeps the parameter");
}

pub fn intersections_sections_overlaps(k: &dyn ICadKernel) {
    let c = circle(k, 1.0);
    let (l, n) = line(k, [-2.0, 0.5, 0.0], [2.0, 0.5, 0.0]);
    let m = k.curve_intersections(&span(&c, 0.0, 2.0 * PI), &span(&l, 0.0, n), 1e-9, false).unwrap();
    assert_eq!(m.len(), 2, "a chord meets the circle twice");
    for x in &m {
        close(x.point[1], 0.5, 1e-9, "on the chord");
    }
    let s = k.curve_plane_section(&[span(&c, 0.0, 2.0 * PI)], [0.0; 3], [1.0, 0.0, 0.0], 1e-6).unwrap();
    assert_eq!(s.len(), 2, "the plane x = 0 cuts the circle twice");
    let (a, la) = line(k, [0.0; 3], [10.0, 0.0, 0.0]);
    let (b, lb) = line(k, [4.0, 0.0, 0.0], [20.0, 0.0, 0.0]);
    let com = k.curve_common(&[span(&a, 0.0, la)], &[span(&b, 0.0, lb)], 1e-6).unwrap();
    assert_eq!(com.overlaps.len(), 1);
    close(com.overlaps[0].1, 4.0, 1e-6, "overlap start");
    close(com.overlaps[0].2, 10.0, 1e-6, "overlap end");
    let t = k.line_circle_params([-2.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0; 3], 1.0).unwrap();
    assert_eq!(t, vec![1.0, 3.0]);
}

pub fn frames_and_deflection(k: &dyn ICadKernel) {
    let c = circle(k, 2.0);
    let f = k.curve_frames(&span(&c, 0.0, 2.0 * PI), &[0.0], FrameKind::Frenet).unwrap();
    near(&f[3..6], [0.0, 1.0, 0.0], 1e-12, "tangent");
    near(&f[6..9], [-1.0, 0.0, 0.0], 1e-12, "normal towards the centre");
    let g = k.curve_frames(&span(&c, 0.0, 2.0 * PI), &[PI], FrameKind::Corrected).unwrap();
    near(&g[6..9], [1.0, 0.0, 0.0], 1e-6, "the corrected frame turns with a circle");
    let d = k.curve_deflection(&[span(&c, 0.0, 2.0 * PI)], 0.01, false).unwrap();
    // chord sag 0.01 on r = 2: at most 2 acos(1 - 0.005) per segment
    assert!(d.len() >= (2.0 * PI / (2.0 * (1.0f64 - 0.005).acos())).ceil() as usize, "enough points");
    let (l1, n1) = line(k, [0.0; 3], [1.0, 0.0, 0.0]);
    let (l2, n2) = line(k, [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]);
    let w = k.wire_frame(&[span(&l1, 0.0, n1), span(&l2, 0.0, n2)], 1.5).unwrap();
    near(&w[0], [1.0, 0.5, 0.0], 1e-12, "wire frame point");
    near(&w[1], [0.0, 1.0, 0.0], 1e-12, "wire frame tangent");
}

pub fn recognise_subset_merge(k: &dyn ICadKernel) {
    let c = circle(k, 1.0);
    let b = k.curve_convert(&c, 0.0, FRAC_PI_2, CurveConversion::BSpline).unwrap();
    let bi = k.curve_info(&b).unwrap();
    let a = k.curve_analytic(&span(&b, bi.first, bi.last), 1e-6).unwrap().expect("an arc as a B-spline is a circle");
    assert!(matches!(k.curve_info(&a.curve).unwrap().def, CurveDef::Circle { .. }));
    close(a.u1 - a.u0, FRAC_PI_2, 1e-9, "a quarter circle");
    assert!(k.curve_analytic(&span(&c, 0.0, 1.0), 1e-6).unwrap().is_none(), "a circle is analytic already");
    assert!(k.curve_is_subset(&span(&c, 0.2, 0.4), &span(&c, 0.0, 1.0), 1e-6, None).unwrap());
    assert!(!k.curve_is_subset(&span(&c, 0.2, 1.4), &span(&c, 0.0, 1.0), 1e-6, None).unwrap());
    let (l1, _) = line(k, [0.0; 3], [1.0, 0.0, 0.0]);
    let (l2, _) = line(k, [5.0, 0.0, 0.0], [6.0, 0.0, 0.0]);
    let (code, m) = k.curve_merge(&span(&l1, 0.0, 6.0), &span(&l2, 0.0, 3.0), 1e-6, None).unwrap();
    assert_eq!(code, 4, "overlapping collinear segments merge into a new one");
    let m = m.unwrap();
    close(k.span_lengths(&[m]).unwrap()[0], 8.0, 1e-9, "merged length");
    let kept = k.curve_drop_subsets(&[span(&c, 0.0, 1.0), span(&c, 0.2, 0.4), span(&l1, 0.0, 1.0)], None, 1e-6).unwrap();
    assert_eq!(kept, vec![0, 2]);
    let all = k.curve_merge_all(&[span(&l1, 0.0, 6.0), span(&l2, 0.0, 3.0)], 1e-6).unwrap();
    assert_eq!(all.len(), 1);
}

pub fn chains_hull_fit_normal(k: &dyn ICadKernel) {
    let (a, na) = line(k, [0.0; 3], [1.0, 0.0, 0.0]);
    let (b, nb) = line(k, [1.0, 1.0, 0.0], [1.0, 0.0, 0.0]);
    let (c, nc) = line(k, [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]);
    let spans = [span(&a, 0.0, na), span(&c, 0.0, nc), span(&b, 0.0, nb)];
    let (groups, _) = k.curve_chains(&spans, 1e-6, 0).unwrap();
    assert_eq!(groups.len(), 1);
    assert_eq!(groups[0], vec![(0, false), (2, true), (1, false)]);
    let (one, branched) = k.curve_chains(&spans, 1e-6, 2).unwrap();
    assert!(!branched);
    assert_eq!(one[0].len(), 3);
    let (far, nf) = line(k, [5.0, 5.0, 0.0], [6.0, 5.0, 0.0]);
    assert!(k.curve_chains(&[span(&a, 0.0, na), span(&far, 0.0, nf)], 1e-6, 1).is_err(), "disconnected edges refuse");
    let hull = k.convex_hull_2d(&[0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.5, 0.5]).unwrap();
    assert_eq!(hull.len(), 4, "the centre is inside");
    let arc = k.curve_fit(&[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0], 0.0, FitKind::ThreePointArc).unwrap().unwrap();
    match arc {
        CurveDef::Circle { o, r, z, .. } => {
            near(&o, [0.0; 3], 1e-12, "centre");
            close(r, 1.0, 1e-12, "radius");
            close(z[2], 1.0, 1e-12, "counter-clockwise through the middle point");
        }
        _ => panic!("a circle"),
    }
    let v = k.curve_vertices(&spans_closed(k), 1e-6).unwrap();
    assert_eq!(v.len(), 12, "a closed square has four corners");
    let n = k.curve_normal(&spans_closed(k)).unwrap();
    near(&n, [0.0, 0.0, 1.0], 1e-12, "counter-clockwise square");
}

fn spans_closed(k: &dyn ICadKernel) -> Vec<CurveSpan> {
    let pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]];
    (0..4)
        .map(|i| {
            let (c, n) = line(k, pts[i], pts[(i + 1) % 4]);
            span(&c, 0.0, n)
        })
        .collect()
}

pub fn clip_and_centroid(k: &dyn ICadKernel) {
    let bx = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let (l, n) = line(k, [-5.0, 5.0, 5.0], [15.0, 5.0, 5.0]);
    let o = ClipOptions { keep: ClipKeep::Inside, meetings: true, touch_solid: true, tolerance: 1e-6 };
    let r = k.curve_clip(&[span(&l, 0.0, n)], &[ClipTarget::Solid(bx)], &o).unwrap();
    assert_eq!(r.ranges.len(), 1);
    close(r.ranges[0].1, 5.0, 1e-6, "enters at x = 0");
    close(r.ranges[0].2, 15.0, 1e-6, "leaves at x = 10");
    let c = circle(k, 2.0);
    let g = k.curve_centroid(&[span(&c, 0.0, PI)]).unwrap().unwrap();
    near(&g, [0.0, 4.0 / PI, 0.0], 1e-9, "half circle centroid 2 r / pi");
}
