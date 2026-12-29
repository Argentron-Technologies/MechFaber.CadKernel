//! Step 6b-faces conformance cases: the face parameterisation, face queries, tangent chains, ray
//! hits and the validity check alone. Closed forms on boxes, cylinders and a square sheet. Kept
//! apart from the other cases so parallel additions merge cleanly; `super::cases_6b_faces()`
//! returns `cases()`.

use std::f64::consts::{PI, TAU};

use super::{close, Case, I};
use crate::columns::{piece_kind, surface_kind, EdgePieces};
use crate::develop::SurfaceDef;
use crate::handle::Shape;
use crate::kernel::{CheckLevel, ICadKernel};

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![
        ("step6bf_check_valid", check_valid),
        ("step6bf_tangent_chain", tangent_chain),
        ("step6bf_surface_eval_and_params", surface_eval_and_params),
        ("step6bf_face_surface_and_bounds", face_surface_and_bounds),
        ("step6bf_surface_info", surface_info),
        ("step6bf_points_on_face", points_on_face),
        ("step6bf_normals_and_rays", normals_and_rays),
        ("step6bf_thicken_sheet", thicken_sheet),
        ("step6bf_transform_and_widths", transform_and_widths),
        ("step6bf_boolean_checked", boolean_checked),
        ("step6bf_split_sheet_plane", split_sheet_plane),
        ("step6bf_planar_boolean", planar_boolean),
        ("step6bf_closest_points", closest_points),
        ("step6bf_fill_boundary", fill_boundary),
        ("step6bf_tangent_chain_smooth_pick", tangent_chain_smooth_pick),
    ]
}

fn square_sheet(k: &dyn ICadKernel) -> Shape {
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    let c = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 10.0, 0.0], [0.0, 10.0, 0.0]];
    for i in 0..4 {
        p.kind.push(piece_kind::LINE);
        p.data.extend_from_slice(&c[i]);
        p.data.extend_from_slice(&c[(i + 1) % 4]);
        p.data_offsets.push(p.data.len() as u32);
    }
    p.edge_offsets.push(p.kind.len() as u32);
    k.planar_face(&p).unwrap().shape
}

/// The face whose centroid has the largest (or smallest) `axis` coordinate.
fn extreme_face(k: &dyn ICadKernel, s: &Shape, axis: usize, max: bool) -> u32 {
    let f = k.face_columns(s).unwrap();
    let key = |i: &usize| f.centroid[3 * i + axis] * if max { 1.0 } else { -1.0 };
    (0..f.count).max_by(|a, b| key(a).total_cmp(&key(b))).unwrap() as u32
}

fn at(v: &[f64], i: usize) -> [f64; 3] {
    [v[3 * i], v[3 * i + 1], v[3 * i + 2]]
}

fn near(a: [f64; 3], b: [f64; 3], tol: f64, what: &str) {
    let d = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
    assert!(d <= tol, "{what}: {a:?} vs {b:?}");
}

pub fn check_valid(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    assert!(k.check_valid(&b).unwrap().valid, "a box is valid");
    let s = square_sheet(k);
    assert!(k.check_valid(&s).unwrap().valid, "a sheet passes the validity check alone");
    assert!(!k.check(&s, CheckLevel::Fast).unwrap().valid, "while it is no solid");
    // sew gaps: corners 1e-6 apart (within the resolution) are closed anyway, 1 apart are no gap
    let near = s.moved(&crate::placement::Placement::translation([10.0 + 1e-6, 0.0, 0.0]));
    let g = k.sew_gap(&[s.clone(), near]).unwrap();
    close(g, 1e-6, 1e-6, "the corner gap");
    let far = s.moved(&crate::placement::Placement::translation([11.0, 0.0, 0.0]));
    assert_eq!(k.sew_gap(&[s, far]).unwrap(), 0.0, "no corners within the resolution");
}

pub fn tangent_chain(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let ec = k.edge_columns(&b).unwrap();
    let vertical = (0..ec.count).find(|&e| (ec.tangent_start[3 * e + 2]).abs() > 0.99).unwrap() as u32;
    let (alone, faces) = k.tangent_chain(&b, &[vertical], &[]).unwrap();
    assert_eq!(alone, vec![vertical], "a box edge ends at corners where three sharp edges meet");
    assert_eq!(faces.len(), 1);
    // one vertical edge rounded: a top edge beside it runs on across the round's arc to the next line
    let r = k.fillet(&b, &[vertical], 2.0).unwrap().shape;
    let ec = k.edge_columns(&r).unwrap();
    let top = (0..ec.count)
        .find(|&e| ec.curve_kind[e] == crate::columns::curve_kind::LINE && ec.mid[3 * e + 2] > 29.999 && ec.start[3 * e + 2] > 29.999)
        .unwrap();
    let adj = k.adjacency(&r).unwrap();
    let verts = k.vertex_columns(&r).unwrap();
    let (a, c) = (adj.edge_vertices.row(top)[0] as usize, adj.edge_vertices.row(top)[1] as usize);
    // pick a top line touching the round's arc
    let arc_at = |v: usize| (0..ec.count).any(|e| ec.curve_kind[e] != crate::columns::curve_kind::LINE && adj.edge_vertices.row(e).contains(&(v as u32)));
    let top = if arc_at(a) || arc_at(c) {
        top as u32
    } else {
        (0..ec.count)
            .find(|&e| {
                ec.curve_kind[e] == crate::columns::curve_kind::LINE
                    && ec.mid[3 * e + 2] > 29.999
                    && ec.start[3 * e + 2] > 29.999
                    && adj.edge_vertices.row(e).iter().any(|v| arc_at(*v as usize))
            })
            .unwrap() as u32
    };
    let _ = verts;
    let (chain, faces) = k.tangent_chain(&r, &[top], &[]).unwrap();
    assert_eq!(chain.len(), 3, "line, the round's arc, line: {chain:?}");
    assert_eq!(chain[0], top, "the pick first");
    assert_eq!(faces.len(), 3);
    for (e, f) in chain.iter().zip(&faces) {
        assert!(adj.edge_faces.row(*e as usize).contains(f), "edge {e}: its first face {f} is one of its faces");
    }
    // the picks' first faces are the caller's
    let top_face = extreme_face(k, &r, 2, true);
    let (_, faces) = k.tangent_chain(&r, &[top], &[top_face]).unwrap();
    assert!(faces.iter().all(|f| *f == top_face), "the top all along: {faces:?}");
}

/// Edge breaks along a stop: a picked smooth edge (a flat run on tangentially into a
/// round) is no spine element (ChFi3d_Builder::PerformElement adds nothing for it), so it is left
/// out and the rest of the selection is chamfered; picked alone it leaves nothing.
pub fn tangent_chain_smooth_pick(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let ec = k.edge_columns(&b).unwrap();
    let vertical = (0..ec.count).find(|&e| (ec.tangent_start[3 * e + 2]).abs() > 0.99).unwrap() as u32;
    let r = k.fillet(&b, &[vertical], 2.0).unwrap().shape;
    let ec = k.edge_columns(&r).unwrap();
    let fc = k.face_columns(&r).unwrap();
    let adj = k.adjacency(&r).unwrap();
    let on_round = |e: usize| adj.edge_faces.row(e).iter().any(|f| fc.surface_kind[*f as usize] == surface_kind::CYLINDER);
    // a vertical line between a side and the round: smooth
    let smooth = (0..ec.count)
        .find(|&e| ec.curve_kind[e] == crate::columns::curve_kind::LINE && ec.tangent_start[3 * e + 2].abs() > 0.99 && on_round(e))
        .unwrap() as u32;
    // a vertical box edge away from the round: sharp
    let sharp = (0..ec.count)
        .find(|&e| ec.curve_kind[e] == crate::columns::curve_kind::LINE && ec.tangent_start[3 * e + 2].abs() > 0.99 && !on_round(e))
        .unwrap() as u32;
    let (alone, faces) = k.tangent_chain(&r, &[smooth], &[]).unwrap();
    assert!(alone.is_empty() && faces.is_empty(), "a smooth pick alone: no spine");
    let (chain, faces) = k.tangent_chain(&r, &[smooth, sharp], &[]).unwrap();
    assert_eq!(chain, vec![sharp], "the smooth pick left out");
    assert_eq!(faces.len(), 1);
    let v0 = k.mass_properties(&r).unwrap().volume;
    let c = k.chamfer(&r, &chain, 0.5).unwrap().shape;
    close(k.mass_properties(&c).unwrap().volume, v0 - 0.125 * 30.0, 1e-6, "the sharp edge chamfered 0.5");
}

fn cylinder_def(r: f64) -> SurfaceDef {
    SurfaceDef { kind: surface_kind::CYLINDER, data: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, r], sense: true }
}

pub fn surface_eval_and_params(k: &dyn ICadKernel) {
    let d = cylinder_def(2.0);
    let e = k.surface_eval(&d, &[PI / 2.0, 3.0]).unwrap();
    near(at(&e.points, 0), [0.0, 2.0, 3.0], 1e-12, "cylinder point");
    near(at(&e.du, 0), [-2.0, 0.0, 0.0], 1e-12, "S_u");
    near(at(&e.dv, 0), [0.0, 0.0, 1.0], 1e-12, "S_v");
    near(at(&e.duu, 0), [0.0, -2.0, 0.0], 1e-12, "S_uu");
    near(at(&e.normals, 0), [0.0, 1.0, 0.0], 1e-12, "outward normal");
    close(e.k_min[0], -0.5, 1e-12, "bends away from its normal by 1/r");
    assert!(e.k_max[0].abs() < 1e-12, "straight along the axis");
    let p = k.surface_params(&d, &[0.0, 5.0, 7.0, 0.0, -5.0, 1.0], Some([PI, 3.0 * PI, 0.0, 10.0])).unwrap();
    close(p[0], PI / 2.0 + TAU, 1e-12, "u nearest the middle of the bounds");
    close(p[1], 7.0, 1e-12, "v");
    close(p[2], 3.0, 1e-12, "gap");
    close(p[3], 1.5 * PI, 1e-12, "u of the second point");
    let flipped = SurfaceDef { sense: false, ..d };
    near(at(&k.surface_eval(&flipped, &[0.0, 0.0]).unwrap().normals, 0), [-1.0, 0.0, 0.0], 1e-12, "sense turns the normal");
}

pub fn face_surface_and_bounds(k: &dyn ICadKernel) {
    let c = k.make_cylinder(2.0, 5.0, &I).unwrap().shape;
    let fc = k.face_columns(&c).unwrap();
    let side = (0..fc.count).find(|&f| fc.surface_kind[f] == surface_kind::CYLINDER).unwrap() as u32;
    let d = k.face_surface_def(&c, side, None, None).unwrap();
    assert_eq!(d.kind, surface_kind::CYLINDER);
    // its outward normal at any point is radial
    let e = k.surface_eval(&d, &[0.3, 1.0]).unwrap();
    let p = at(&e.points, 0);
    let n = at(&e.normals, 0);
    near(n, [p[0] / 2.0, p[1] / 2.0, 0.0], 1e-9, "the side's normal points out");
    let fb = k.face_uv_bounds(&c, side, &d).unwrap();
    let b = fb.bounds;
    assert!(fb.seam_u.is_some() && fb.seam_v.is_none(), "the side's seam runs along the axis");
    close(b[1] - b[0], TAU, 1e-9, "a whole turn");
    close((b[3] - b[2]).abs(), 5.0, 1e-9, "the height");
    // a plane framed at OCCT's default, its bounds the face's extent
    let bx = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let top = extreme_face(k, &bx, 2, true);
    let d = k.face_surface_def(&bx, top, None, None).unwrap();
    assert_eq!(d.kind, surface_kind::PLANE);
    let n = at(&k.surface_eval(&d, &[0.0, 0.0]).unwrap().normals, 0);
    near(n, [0.0, 0.0, 1.0], 1e-12, "the top faces up");
    let b = k.face_uv_bounds(&bx, top, &d).unwrap().bounds;
    let mut spans = [(b[1] - b[0]).abs(), (b[3] - b[2]).abs()];
    spans.sort_by(f64::total_cmp);
    close(spans[0], 10.0, 1e-9, "short side");
    close(spans[1], 20.0, 1e-9, "long side");
    let bottom = extreme_face(k, &bx, 2, false);
    let d = k.face_surface_def(&bx, bottom, Some([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]), None).unwrap();
    near(at(&k.surface_eval(&d, &[0.0, 0.0]).unwrap().normals, 0), [0.0, 0.0, -1.0], 1e-12, "the bottom faces down");
    assert!(!d.sense, "a frame about +z on a face looking down");
    near(d.data[3..6].try_into().unwrap(), [1.0, 0.0, 0.0], 1e-12, "the given x direction");
    // OCCT's frame for a given normal: gp_Ax2's default x for -z is +y... whatever it is, x is
    // perpendicular to the normal and the frame faces along it
    let d = k.face_surface_def(&bx, bottom, None, Some([0.0, 0.0, -1.0])).unwrap();
    assert!(d.sense, "framed about the given normal, the face's own");
}

pub fn surface_info(k: &dyn ICadKernel) {
    let i = k.surface_info(&cylinder_def(1.0)).unwrap();
    close(i.ranges[1] - i.ranges[0], TAU, 1e-12, "a cylinder turns once");
    assert!(i.ranges[3].is_infinite() && i.extrusion.is_none());
    assert_eq!(i.periodic, [true, false]);
    near(i.axis, [0.0, 0.0, 1.0], 1e-12, "its axis");
    // a bilinear patch whose rows are translates along +z: a surface of linear extrusion
    let mut data = vec![0.0, 2.0, 2.0, 4.0, 4.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0];
    for p in [[0.0, 0.0, 0.0], [0.0, 0.0, 4.0], [3.0, 1.0, 0.0], [3.0, 1.0, 4.0]] {
        data.extend_from_slice(&[p[0], p[1], p[2], 1.0]);
    }
    let i = k.surface_info(&SurfaceDef { kind: surface_kind::BSPLINE, data, sense: true }).unwrap();
    assert_eq!(i.ranges, [0.0, 1.0, 0.0, 1.0]);
    near(i.extrusion.expect("an extrusion"), [0.0, 0.0, 1.0], 1e-12, "along +z");
}

pub fn points_on_face(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let top = extreme_face(k, &b, 2, true);
    let pts = [5.0, 5.0, 10.0, 15.0, 5.0, 10.0, 5.0, 5.0, 10.05, 10.0, 10.0, 10.0];
    assert_eq!(k.points_on_face(&b, top, &pts, 0.0).unwrap(), vec![true, false, false, true], "on it, beside it, above it, its corner");
    assert_eq!(k.points_on_face(&b, top, &pts, 0.1).unwrap(), vec![true, false, true, true], "within 0.1");
    let d = k.face_surface_def(&b, top, None, None).unwrap();
    let bounds = k.face_uv_bounds(&b, top, &d).unwrap().bounds;
    let p = k.face_interior_point(&b, top, &d, bounds).unwrap();
    near(p, [5.0, 5.0, 10.0], 0.2, "the middle of the top");
    assert!(k.points_on_face(&b, top, &p, 0.0).unwrap()[0], "on it");
}

pub fn thicken_sheet(k: &dyn ICadKernel) {
    let s = square_sheet(k);
    let t = k.thicken_sheet(&s, 2.0, false).unwrap();
    close(super::vol(k, &t.shape), 200.0, 1e-6, "an open sheet thickens as thicken does");
    // a whole box's faces: the wall between them and their rounded offset outward
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let w = k.thicken_sheet(&b, 1.0, false).unwrap();
    let outer = 1000.0 + 6.0 * 100.0 + 12.0 * 10.0 * PI / 4.0 + 4.0 / 3.0 * PI;
    close(super::vol(k, &w.shape), outer - 1000.0, 1e-6, "the wall outside the box");
    let w = k.thicken_sheet(&b, -1.0, false).unwrap();
    close(super::vol(k, &w.shape), 1000.0 - 512.0, 1e-6, "the wall inside the box");
}

pub fn transform_and_widths(k: &dyn ICadKernel) {
    // a square sheet flattened along its normal and stretched along x: rebuilt, 20 x 10
    let s = square_sheet(k);
    let m = crate::placement::Placement { m: [2.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0] };
    let t = k.transform_faces(&s, &m).unwrap().shape;
    close(k.mass_properties(&t).unwrap().area, 200.0, 1e-9, "the stretched area");
    close(k.bbox(&t).unwrap().min[0], 1.0, 1e-9, "translated too");
    // a box face reaches its full width from an edge
    let b = k.make_box([10.0, 20.0, 30.0], &I).unwrap().shape;
    let ec = k.edge_columns(&b).unwrap();
    let adj = k.adjacency(&b).unwrap();
    let e = (0..ec.count).find(|&e| (ec.length[e] - 30.0).abs() < 1e-9).unwrap();
    let widths = k.face_widths(&b, &adj.edge_faces.row(e).iter().map(|f| [*f, e as u32]).collect::<Vec<_>>()).unwrap();
    let mut w = widths.clone();
    w.sort_by(f64::total_cmp);
    close(w[0], 10.0, 1e-9, "the narrow face");
    close(w[1], 20.0, 1e-9, "the wide face");
}

pub fn boolean_checked(k: &dyn ICadKernel) {
    use crate::kernel::BoolOp;
    // as boolean where boolean is sound
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let b = k.make_box([10.0, 10.0, 10.0], &crate::placement::Placement::translation([5.0, 5.0, 5.0])).unwrap().shape;
    let r = k.boolean_checked(BoolOp::Cut, &a, &[b.clone()]).unwrap();
    close(super::vol(k, &r.shape), 875.0, 1e-9, "the cut");
    assert!(k.check_valid(&r.shape).unwrap().valid);
    // no material stays an empty result
    let far = k.make_box([1.0, 1.0, 1.0], &crate::placement::Placement::translation([50.0, 0.0, 0.0])).unwrap().shape;
    let e = k.boolean_checked(BoolOp::Common, &a, &[far]).err().expect("empty");
    assert_eq!(e.code, crate::error::ErrorCode::Empty);
}

pub fn split_sheet_plane(k: &dyn ICadKernel) {
    // the 10 x 10 square cut by x = 3: 30 on the -x side, 70 on the +x side
    let s = square_sheet(k);
    let r = k.split_sheet_plane(&s, [3.0, 0.0, 0.0], [1.0, 0.0, 0.0], 100.0).unwrap();
    let (mut plus, mut minus) = (0.0, 0.0);
    for (p, sides) in r.pieces.iter().zip(&r.sides) {
        let fc = k.face_columns(&p.shape).unwrap();
        for (f, side) in sides.iter().enumerate() {
            if *side > 0 { plus += fc.area[f] } else { minus += fc.area[f] }
        }
    }
    close(plus, 70.0, 1e-9, "the +x side");
    close(minus, 30.0, 1e-9, "the -x side");
    // signed distances to the square (its normal +z or -z: the sign follows it)
    let n = at(&k.face_columns(&s).unwrap().normal, 0);
    let d = k.signed_distances(&s, &[5.0, 5.0, 2.0, 5.0, 5.0, -3.0, 13.0, 5.0, 4.0]).unwrap();
    close(d[0], 2.0 * n[2], 1e-9, "above");
    close(d[1], -3.0 * n[2], 1e-9, "below");
    close(d[2].abs(), 5.0, 1e-9, "beside, to the edge");
    // along an edge: the square wholly on the +x side
    let r = k.split_sheet_plane(&s, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 100.0).unwrap();
    assert!(r.sides.iter().flatten().all(|s| *s > 0), "nothing behind the plane");
}

pub fn planar_boolean(k: &dyn ICadKernel) {
    use crate::kernel::BoolOp;
    let a = square_sheet(k);
    let b = a.moved(&crate::placement::Placement::translation([5.0, 5.0, 0.0]));
    let area = |r: &[crate::lineage::OpResult]| r.iter().map(|x| k.mass_properties(&x.shape).unwrap().area).sum::<f64>();
    close(area(&k.planar_boolean(BoolOp::Common, &[a.clone()], &[b.clone()]).unwrap()), 25.0, 1e-9, "the overlap");
    close(area(&k.planar_boolean(BoolOp::Cut, &[a.clone()], &[b.clone()]).unwrap()), 75.0, 1e-9, "the cut");
    close(area(&k.planar_boolean(BoolOp::Fuse, &[a.clone()], &[b.clone()]).unwrap()), 175.0, 1e-9, "the union");
    let r = k.planar_boolean(BoolOp::Common, &[a.clone()], &[b]).unwrap();
    close(k.bbox(&r[0].shape).unwrap().max[2], 0.0, 1e-12, "back on the plane");
    let far = a.moved(&crate::placement::Placement::translation([50.0, 0.0, 0.0]));
    assert!(k.planar_boolean(BoolOp::Common, &[a.clone()], &[far]).unwrap().is_empty(), "no overlap");
    let up = a.moved(&crate::placement::Placement::translation([0.0, 0.0, 1.0]));
    assert_eq!(k.planar_boolean(BoolOp::Common, &[a], &[up]).err().unwrap().code, crate::error::ErrorCode::Unsupported);
}

pub fn closest_points(k: &dyn ICadKernel) {
    use crate::analysis::ClipTarget;
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let b = k.make_box([10.0, 10.0, 10.0], &crate::placement::Placement::translation([13.0, 0.0, 0.0])).unwrap().shape;
    let (d, pa, pb) = k.closest_points(&ClipTarget::Solid(a.clone()), &ClipTarget::Solid(b.clone())).unwrap();
    close(d, 3.0, 1e-9, "two boxes 3 apart");
    close(pa[0], 10.0, 1e-9, "on the first's side");
    close(pb[0], 13.0, 1e-9, "on the second's side");
    let c = k.make_box([2.0, 2.0, 2.0], &crate::placement::Placement::translation([4.0, 4.0, 4.0])).unwrap().shape;
    assert_eq!(k.closest_points(&ClipTarget::Solid(a.clone()), &ClipTarget::Solid(c)).unwrap().0, 0.0, "inside: 0");
    let (d, p, _) = k.closest_points(&ClipTarget::Solid(a.clone()), &ClipTarget::Point([5.0, 5.0, 20.0])).unwrap();
    close(d, 10.0, 1e-9, "a point above");
    near(p, [5.0, 5.0, 10.0], 1e-9, "its foot");
    let mut ep = crate::columns::EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..Default::default() };
    ep.kind.push(piece_kind::LINE);
    ep.data.extend_from_slice(&[-5.0, 5.0, 15.0, 15.0, 5.0, 15.0]);
    ep.data_offsets.push(ep.data.len() as u32);
    ep.edge_offsets.push(1);
    let (d, _, q) = k.closest_points(&ClipTarget::Faces(a, vec![]), &ClipTarget::Curves(ep)).unwrap();
    close(d, 5.0, 1e-9, "a line 5 above the top");
    close(q[2], 15.0, 1e-9, "the point on the line");
}

pub fn fill_boundary(k: &dyn ICadKernel) {
    // one closed circle of radius 2 in z = 0: the disc
    let mut ep = crate::columns::EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..Default::default() };
    ep.kind.push(piece_kind::ARC);
    ep.data.extend_from_slice(&[0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 2.0, 0.0, TAU]);
    ep.data_offsets.push(ep.data.len() as u32);
    ep.edge_offsets.push(1);
    let s = k.fill_boundary(&ep).unwrap().shape;
    close(k.mass_properties(&s).unwrap().area, 4.0 * PI, 1e-6, "the disc's area");
}

pub fn normals_and_rays(k: &dyn ICadKernel) {
    let c = k.make_cylinder(2.0, 5.0, &I).unwrap().shape;
    let fc = k.face_columns(&c).unwrap();
    let side = (0..fc.count).find(|&f| fc.surface_kind[f] == surface_kind::CYLINDER).unwrap() as u32;
    let n = k.face_normals_at(&c, side, &[2.0, 0.0, 1.0, 0.0, 3.0, 2.0]).unwrap();
    near(at(&n, 0), [1.0, 0.0, 0.0], 1e-9, "radial at a point on it");
    near(at(&n, 1), [0.0, 1.0, 0.0], 1e-9, "radial at the foot of a point off it");
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let h = k.ray_hits(&b, &[5.0, 5.0, -5.0, 20.0, 20.0, -5.0], &[0.0, 0.0, 2.0, 0.0, 0.0, 1.0]).unwrap();
    assert_eq!(h.offsets, vec![0, 2, 2], "two hits, then none");
    close(h.distance[0], 5.0, 1e-9, "in at the bottom");
    close(h.distance[1], 15.0, 1e-9, "out at the top");
    near(at(&h.point, 1), [5.0, 5.0, 10.0], 1e-9, "the exit point");
    let moved = b.moved(&crate::placement::Placement::translation([0.0, 0.0, 100.0]));
    let h = k.ray_hits(&moved, &[5.0, 5.0, 0.0], &[0.0, 0.0, 1.0]).unwrap();
    close(h.distance[0], 100.0, 1e-9, "a placed shape is hit where it is");
}
