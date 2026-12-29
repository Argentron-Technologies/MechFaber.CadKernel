//! Step 4 conformance cases: the remaining geometry (curve fitting, offsets, crossings,
//! projection; extrude / revolve with draft and open; sweeps, screw sweeps and threads; lofts;
//! surfaces; sections and splits; STEP assemblies). Closed forms on simple profiles. Kept apart
//! from the other cases so parallel additions merge cleanly; `super::cases()` appends `cases()`.

use std::f64::consts::PI;

use super::{close, vol, Case, I};
use crate::columns::{piece_kind, EdgePieces};
use crate::error::ErrorCode;
use crate::kernel::{ICadKernel, Interpolation, PathPiece, RailSection, SplineCurve, StepHeader, SweepFrame, SweepLaws, SweepOrientation, SweepTransition};
use crate::placement::{Placement, Vec3};

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![
        ("step4_curve_fitting", curve_fitting),
        ("step4_offset_and_crossings", offset_and_crossings),
        ("step4_project_curves", project_curves),
        ("step4_extrude_revolve_profiles", extrude_revolve_profiles),
        ("step4_sweeps", sweeps),
        ("step4_screw_and_thread", screw_and_thread),
        ("step4_lofts", lofts),
        ("step4_surfaces", surfaces),
        ("step4_section_and_splits", section_and_splits),
        ("step4_step_assembly", step_assembly),
    ]
}

// ------------------------------------------------------------------ pieces

#[derive(Default)]
struct Pieces(EdgePieces);

impl Pieces {
    fn new() -> Pieces {
        Pieces(EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() })
    }
    fn line(mut self, a: Vec3, b: Vec3) -> Pieces {
        self.0.kind.push(piece_kind::LINE);
        self.0.data.extend_from_slice(&a);
        self.0.data.extend_from_slice(&b);
        self.0.data_offsets.push(self.0.data.len() as u32);
        self
    }
    /// A full circle about +z.
    fn circle(mut self, c: Vec3, r: f64) -> Pieces {
        self.0.kind.push(piece_kind::ARC);
        self.0.data.extend_from_slice(&c);
        self.0.data.extend_from_slice(&[0.0, 0.0, 1.0, 1.0, 0.0, 0.0, r, 0.0, 2.0 * PI]);
        self.0.data_offsets.push(self.0.data.len() as u32);
        self
    }
    /// Closes the current edge (curve).
    fn edge(mut self) -> Pieces {
        self.0.edge_offsets.push(self.0.kind.len() as u32);
        self
    }
    /// A closed polygon, one edge.
    fn polygon(mut self, pts: &[Vec3]) -> Pieces {
        for i in 0..pts.len() {
            self = self.line(pts[i], pts[(i + 1) % pts.len()]);
        }
        self.edge()
    }
    /// Each side of a polygon its own edge.
    fn sides(mut self, pts: &[Vec3]) -> Pieces {
        for i in 0..pts.len() {
            self = self.line(pts[i], pts[(i + 1) % pts.len()]).edge();
        }
        self
    }
    fn done(mut self) -> EdgePieces {
        if *self.0.edge_offsets.last().unwrap() as usize != self.0.kind.len() {
            self = self.edge();
        }
        self.0
    }
}

fn square(z: f64, half: f64) -> EdgePieces {
    Pieces::new().polygon(&[[-half, -half, z], [half, -half, z], [half, half, z], [-half, half, z]]).done()
}

fn area(k: &dyn ICadKernel, s: &crate::handle::Shape) -> f64 {
    k.mass_properties(s).unwrap().area
}

/// Evaluates a clamped spline curve through the trait's own B-spline handle.
fn spline_points(k: &dyn ICadKernel, s: &SplineCurve, params: &[f64]) -> Vec<f64> {
    assert!(!s.periodic);
    let flat: Vec<f64> = s.knots.iter().zip(&s.mults).flat_map(|(k, m)| std::iter::repeat(*k).take(*m as usize)).collect();
    let c = k.bspline(s.degree, &s.poles, &s.weights, &flat).unwrap();
    k.eval_curve(&c, params).unwrap().points
}

// ------------------------------------------------------------------ cases

pub fn curve_fitting(k: &dyn ICadKernel) {
    // points on y = x^2 / 10: the interpolating cubic passes through every one at its chord parameter
    let xs = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0];
    let pts: Vec<f64> = xs.iter().flat_map(|&x| [x, x * x / 10.0, 0.0]).collect();
    let how = Interpolation { params: vec![], periodic: false, tangents: vec![], tangent_flags: vec![], scale: true, tolerance: 1e-6 };
    let s = k.interpolate_points(&pts, &how).unwrap();
    assert_eq!((s.degree, s.knots.len(), s.mults.first(), s.mults.last()), (3, 6, Some(&4), Some(&4)));
    let at = spline_points(k, &s, &s.knots);
    for (i, q) in at.chunks(3).enumerate() {
        close(q[0], pts[3 * i], 1e-9, "interpolated x");
        close(q[1], pts[3 * i + 1], 1e-9, "interpolated y");
    }
    // a given end tangent is kept in direction
    let how_t = Interpolation {
        tangents: [vec![0.0, 1.0, 0.0], vec![0.0; 12], vec![1.0, 0.0, 0.0]].concat(),
        tangent_flags: vec![true, false, false, false, false, true],
        ..how.clone()
    };
    let s = k.interpolate_points(&pts, &how_t).unwrap();
    let p = &s.poles;
    close(p[3] - p[0], 0.0, 1e-9, "start tangent along +y");
    // periodic: closed, C2, through the points
    let ring: Vec<f64> = (0..6).flat_map(|i| {
        let a = i as f64 * PI / 3.0;
        [5.0 * a.cos(), 5.0 * a.sin(), 0.0]
    }).collect();
    let s = k.interpolate_points(&ring, &Interpolation { periodic: true, ..how.clone() }).unwrap();
    assert!(s.periodic && s.poles.len() == 21, "periodic: a pole per point and one for the start tangent");
    assert!(k.interpolate_points(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0], &how).is_err(), "coincident points refused");

    // approximation: points on a line within tolerance -> one linear span
    let line: Vec<f64> = (0..11).flat_map(|i| [i as f64, 2.0 * i as f64, 0.0]).collect();
    let a = k.approximate_points(&line, 1e-6, 1, 6).unwrap();
    assert_eq!((a.degree, a.poles.len()), (1, 6), "a line is one linear span");
    // the kernel's own spline through points keeps its ends
    let sp = k.spline_through(&pts, 3, None, None).unwrap();
    assert_eq!((sp.edges(), sp.kind[0]), (1, piece_kind::NURBS));
    let d = &sp.data;
    let n = d[1] as usize;
    close(d[2], 0.0, 1e-9, "spline start");
    close(d[2 + 4 * (n - 1)], 10.0, 1e-9, "spline end");
}

pub fn offset_and_crossings(k: &dyn ICadKernel) {
    // a circle r 5 about +z offset by 1 to either side
    let c = Pieces::new().circle([0.0; 3], 5.0).done();
    let (left, n) = k.offset_curve(&c, 1.0, true, 1e-6).unwrap();
    let (right, _) = k.offset_curve(&c, 1.0, false, 1e-6).unwrap();
    close(n[2].abs(), 1.0, 1e-9, "plane normal");
    let radius = |p: &EdgePieces| {
        let (kind, d) = p.pieces(0)[0];
        match kind {
            piece_kind::ARC => d[9],
            // a circle's NURBS: its first control point is on it
            _ => (d[2] * d[2] + d[3] * d[3]).sqrt(),
        }
    };
    let mut rs = [radius(&left), radius(&right)];
    rs.sort_by(f64::total_cmp);
    close(rs[0], 4.0, 1e-9, "inner offset");
    close(rs[1], 6.0, 1e-9, "outer offset");
    // two lines crossing at (5, 5): halfway along each
    let a = Pieces::new().line([0.0, 0.0, 0.0], [10.0, 10.0, 0.0]).done();
    let b = Pieces::new().line([0.0, 10.0, 0.0], [10.0, 0.0, 0.0]).done();
    let x = k.curve_crossings(&a, &b, 1e-9).unwrap();
    assert_eq!(x.len(), 1);
    close(x[0].point[0], 5.0, 1e-9, "crossing x");
    close(x[0].point[1], 5.0, 1e-9, "crossing y");
    let far = Pieces::new().line([0.0, 20.0, 0.0], [10.0, 20.0, 0.0]).done();
    assert!(k.curve_crossings(&a, &far, 1e-9).unwrap().is_empty());
}

pub fn project_curves(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let f = k.face_columns(&b).unwrap();
    let top = (0..f.count).max_by(|&x, &y| f.centroid[3 * x + 2].total_cmp(&f.centroid[3 * y + 2])).unwrap() as u32;
    let c = Pieces::new().circle([5.0, 5.0, 20.0], 2.0).done();
    let p = k.project_curves(&b, top, &c, [0.0, 0.0, -1.0]).unwrap();
    assert!(p.edges() >= 1);
    for e in 0..p.edges() {
        for (kind, d) in p.pieces(e) {
            if kind == piece_kind::ARC {
                close(d[2], 10.0, 1e-9, "projected onto the top");
                close(d[9], 2.0, 1e-9, "projected radius");
            }
        }
    }
}

pub fn extrude_revolve_profiles(k: &dyn ICadKernel) {
    let sq = square(0.0, 5.0);
    let s = k.extrude_profile(&sq, [0.0, 0.0, 1.0], 5.0, 0.0, true).unwrap().shape;
    close(vol(k, &s), 500.0, 1e-9, "extruded square");
    // lineage of a straight extrusion: each profile piece -> the bottom edge it lies on and its wall
    let r = k.extrude_profile(&sq, [0.0, 0.0, 1.0], 5.0, 0.0, true).unwrap();
    let l = r.lineage();
    assert!(l.tracked);
    for i in 0..4 {
        let e = crate::lineage::SubRef { operand: 0, kind: crate::handle::SubKind::Edge, index: i };
        assert_eq!(l.modified_of(e).len(), 1, "piece {i} lies on one edge");
        assert_eq!(l.generated_of(e, crate::handle::SubKind::Face).len(), 1, "piece {i} sweeps one wall");
    }
    // drafted walls: a frustum, the top 10 -/+ 2 h tan a
    let a = 5f64.to_radians();
    let d = k.extrude_profile(&sq, [0.0, 0.0, 1.0], 5.0, a, true).unwrap().shape;
    let frustum = |top: f64| 5.0 / 3.0 * (100.0 + top * top + 10.0 * top);
    let v = vol(k, &d);
    let (narrow, wide) = (frustum(10.0 - 10.0 * a.tan()), frustum(10.0 + 10.0 * a.tan()));
    assert!((v - narrow).abs() < 1e-6 * narrow || (v - wide).abs() < 1e-6 * wide, "drafted volume {v}: {narrow} or {wide}");
    // open: walls only
    let o = k.extrude_profile(&sq, [0.0, 0.0, 1.0], 5.0, 0.0, false).unwrap().shape;
    assert_eq!(k.counts(&o).unwrap().solids, 0);
    close(area(k, &o), 200.0, 1e-9, "open extrusion's walls");
    // an open line revolved: a cylinder's side, 2 pi r h
    let l = Pieces::new().line([2.0, 0.0, 0.0], [2.0, 0.0, 3.0]).done();
    let r = k.revolve_profile(&l, [0.0; 3], [0.0, 0.0, 1.0], 2.0 * PI, false).unwrap().shape;
    close(area(k, &r), 12.0 * PI, 1e-6, "revolved line");
    let rect = Pieces::new().polygon(&[[2.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 0.0, 3.0], [2.0, 0.0, 3.0]]).done();
    let r = k.revolve_profile(&rect, [0.0; 3], [0.0, 0.0, 1.0], PI, true).unwrap().shape;
    close(vol(k, &r), PI * 12.0 * 3.0 / 2.0, 1e-6, "half revolve");
}

pub fn sweeps(k: &dyn ICadKernel) {
    let disc = Pieces::new().circle([0.0; 3], 1.0).done();
    let path = Pieces::new().line([0.0; 3], [0.0, 0.0, 10.0]).done();
    for frame in [SweepFrame::Follow, SweepFrame::Translate, SweepFrame::Upright([0.0, 1.0, 0.0])] {
        let s = k.sweep(&disc, &path, frame, SweepTransition::Transformed, true).unwrap().shape;
        close(vol(k, &s), 10.0 * PI, 1e-6, "swept disc");
    }
    let tube = k.sweep(&disc, &path, SweepFrame::Follow, SweepTransition::Transformed, false).unwrap().shape;
    close(area(k, &tube), 20.0 * PI, 1e-6, "open sweep: the side");
    // law sweep: the square scaled to twice its size over 10: a frustum of a pyramid
    let laws = SweepLaws { orientation: SweepOrientation::Perpendicular, twist: 0.0, end_scale: 2.0, rails: EdgePieces::default() };
    let pp = [PathPiece::Line { a: [0.0; 3], b: [0.0, 0.0, 10.0] }];
    let s = k.sweep_laws(&square(0.0, 5.0), [0.0, 0.0, 1.0], &pp, &laws).unwrap().shape;
    close(vol(k, &s), 10.0 / 3.0 * (100.0 + 400.0 + 200.0), 1e-6, "scaled law sweep");
}

pub fn screw_and_thread(k: &dyn ICadKernel) {
    // a 1 x 0.5 rectangle in the xz half plane at radii 5..6, two turns of pitch 2: Pappus,
    // 2 pi r_c A per turn (a screw motion sweeps a meridian section as a rotation does)
    let prof = Pieces::new().polygon(&[[5.0, 0.0, 0.0], [6.0, 0.0, 0.0], [6.0, 0.0, 0.5], [5.0, 0.0, 0.5]]).done();
    let s = k.screw_sweep(&prof, [0.0; 3], [0.0, 0.0, 1.0], 2.0, 2.0, 1e-5).unwrap().shape;
    close(vol(k, &s), 2.0 * 2.0 * PI * 5.5 * 0.5, 1e-4, "screw sweep volume");
    let (section, pitch) = k.thread_section("M6", false, 3.0).unwrap();
    close(pitch, 1.0, 1e-12, "M6 pitch");
    assert!(section.len() >= 6 && section.len() % 2 == 0, "a closed (radius, axial) polygon");
    let g = k.thread_groove(&section, [0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], pitch, 3.0).unwrap().shape;
    assert!(vol(k, &g) > 0.0);
    let e = k.thread_section("no such thread", false, 3.0).unwrap_err();
    assert_eq!(e.code, ErrorCode::InvalidInput);
}

pub fn lofts(k: &dyn ICadKernel) {
    let s = k.loft(&[square(0.0, 5.0), square(10.0, 5.0)], 1, true).unwrap().shape;
    close(vol(k, &s), 1000.0, 1e-9, "ruled loft of equal squares");
    let s = k.loft(&[square(0.0, 5.0), square(10.0, 10.0)], 1, true).unwrap().shape;
    close(vol(k, &s), 10.0 / 3.0 * (100.0 + 400.0 + 200.0), 1e-6, "ruled loft: a frustum");
    let open = k.loft(&[square(0.0, 5.0), square(10.0, 5.0)], 1, false).unwrap().shape;
    close(area(k, &open), 400.0, 1e-9, "uncapped loft: the sides");
    // railed: two circles joined by two straight rails: a cylinder
    let sec = |z: f64| RailSection { origin: [0.0, 0.0, z], normal: [0.0, 0.0, 1.0], curves: Pieces::new().circle([0.0, 0.0, z], 2.0).done() };
    let rails = Pieces::new().line([2.0, 0.0, 0.0], [2.0, 0.0, 6.0]).edge().line([-2.0, 0.0, 0.0], [-2.0, 0.0, 6.0]).done();
    let s = k.loft_rails(&[sec(0.0), sec(6.0)], &rails, true).unwrap().shape;
    close(vol(k, &s), 24.0 * PI, 1e-5, "railed loft: a cylinder");
}

pub fn surfaces(k: &dyn ICadKernel) {
    let a = Pieces::new().line([0.0, 0.0, 0.0], [10.0, 0.0, 0.0]).done();
    let b = Pieces::new().line([0.0, 10.0, 0.0], [10.0, 10.0, 0.0]).done();
    close(area(k, &k.ruled_surface(&a, &b).unwrap().shape), 100.0, 1e-9, "ruled square");
    let sq = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.0], [0.0, 10.0, 0.0]];
    close(area(k, &k.fill_surface(&Pieces::new().sides(&sq).done()).unwrap().shape), 100.0, 1e-6, "filled square");
    // a network of two u and two v lines over the square
    let us = Pieces::new().line(sq[0], sq[1]).edge().line(sq[3], sq[2]).done();
    let vs = Pieces::new().line(sq[0], sq[3]).edge().line(sq[1], sq[2]).done();
    close(area(k, &k.network_surface(&us, &vs).unwrap().shape), 100.0, 1e-6, "network square");
    // a flat 3 x 3 grid over 10 x 10
    let grid: Vec<f64> = (0..4).flat_map(|i| (0..4).flat_map(move |j| [10.0 / 3.0 * j as f64, 10.0 / 3.0 * i as f64, 0.0])).collect();
    close(area(k, &k.grid_surface(&grid, 4, 4, false).unwrap().shape), 100.0, 1e-6, "grid control net");
    close(area(k, &k.grid_surface(&grid, 4, 4, true).unwrap().shape), 100.0, 1e-6, "grid through points");
    let w = vec![1.0; 16];
    close(area(k, &k.rational_grid_surface(&grid, &w, 4, 4, 3, 3).unwrap().shape), 100.0, 1e-6, "rational grid");
}

pub fn section_and_splits(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let s = k.section(&b, [0.0, 0.0, 5.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap().shape;
    close(area(k, &s), 200.0, 1e-9, "section area");
    let moved = b.moved(&Placement::translation([0.0, 0.0, 100.0]));
    let e = k.section(&moved, [0.0, 0.0, 5.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap_err();
    assert_eq!(e.code, ErrorCode::Empty, "the moved box is not cut");
    let (x, y) = k.split_plane(&b, [5.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 100.0).unwrap().expect("split");
    close(vol(k, &x.shape), 3000.0, 1e-9, "one half");
    close(vol(k, &y.shape), 3000.0, 1e-9, "the other half");
    // the halves carry the box's faces: each half has 5 of them (one split face) and a fresh cut face
    let l = x.lineage();
    assert!(l.tracked, "a split is tracked");
    assert!(l.modified.len() >= 5, "{} box faces/edges continue into one half", l.modified.len());
    assert!(k.split_plane(&b, [50.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 100.0).unwrap().is_none(), "the plane misses");
    // a square sheet imprinted by a line across: two faces
    let sheet = k.planar_face(&square(0.0, 5.0)).unwrap().shape;
    let cut = Pieces::new().line([0.0, -5.0, 0.0], [0.0, 5.0, 0.0]).done();
    let r = k.split_face(&sheet, 0, &cut).unwrap().shape;
    assert_eq!(k.counts(&r).unwrap().faces, 2);
    close(area(k, &r), 100.0, 1e-9, "imprinted sheet keeps its area");
}

pub fn step_assembly(k: &dyn ICadKernel) {
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let c = k.make_cylinder(2.0, 5.0, &Placement::translation([30.0, 0.0, 0.0])).unwrap().shape;
    let header = StepHeader { file_name: "two-parts.step".into(), originating_system: "conformance".into() };
    let text = k.write_step_header(&[("block".to_string(), a), ("pin".to_string(), c)], &header).unwrap();
    assert!(text.contains("two-parts.step") && text.contains("conformance"), "the header names the file and system");
    let r = k.read_step_assembly(&text).unwrap();
    assert!(r.failures.is_empty(), "{:?}", r.failures);
    assert_eq!(r.bodies.len(), 2);
    let names: Vec<&str> = r.bodies.iter().map(|b| b.name.as_str()).collect();
    assert!(names.contains(&"block") && names.contains(&"pin"), "{names:?}");
    for b in &r.bodies {
        assert_eq!(b.instances.len(), 1, "a product no assembly uses: one instance");
        assert!(b.instances[0].is_identity() || b.instances[0].is_rigid(1e-9));
        let placed = b.shape.moved(&b.instances[0]);
        let v = vol(k, &placed);
        assert!((v - 1000.0).abs() < 1e-6 || (v - 20.0 * PI).abs() < 1e-6, "volume {v}");
    }
}
