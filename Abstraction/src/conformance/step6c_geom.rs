//! Step 6c-geom conformance cases: unify-same-domain, booleans of faces on several planes, splits
//! by sheets, primitive order, convexity, surfaces from curve chains, 2D corner blends, a face on
//! a surface, a face's boundary in (u, v), projection from a point and a curve's split parameters.
//! Closed forms on squares, boxes and cylinders. Kept apart from the other cases so parallel
//! additions merge cleanly; `super::cases_6c_geom()` returns `cases()`.

use std::f64::consts::PI;

use super::{close, Case, I};
use crate::analysis::ClipTarget;
use crate::columns::{piece_kind, EdgePieces};
use crate::handle::Shape;
use crate::kernel::{BoolOp, ConvexityQuery, Corner2d, FaceResult, ICadKernel};
use crate::placement::Placement;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![
        ("step6cg_unify_same_domain", unify_same_domain),
        ("step6cg_faces_boolean", faces_boolean),
        ("step6cg_overlap_groups", overlap_groups),
        ("step6cg_split_sheet_by", split_sheet_by),
        ("step6cg_split_solid_by_sheet", split_solid_by_sheet),
        ("step6cg_primitive_order", primitive_order),
        ("step6cg_convexity", convexity),
        ("step6cg_ruled_between", ruled_between),
        ("step6cg_bezier_surface", bezier_surface),
        ("step6cg_corner_blend_2d", corner_blend_2d),
        ("step6cg_face_on_surface", face_on_surface),
        ("step6cg_face_uv_boundary", face_uv_boundary),
        ("step6cg_project_curves_from", project_curves_from),
        ("step6cg_curve_split_params", curve_split_params),
        ("step6cg_unify_curves", unify_curves),
        ("step6cg_corner_blend_2d_smooth_vertex", corner_blend_2d_smooth_vertex),
        ("step6cg_unify_joins_arcs", unify_joins_arcs),
    ]
}

/// A polygon's edges (one line each, closing back to the first point).
fn polygon(pts: &[[f64; 3]]) -> EdgePieces {
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    for i in 0..pts.len() {
        p.kind.push(piece_kind::LINE);
        p.data.extend_from_slice(&pts[i]);
        p.data.extend_from_slice(&pts[(i + 1) % pts.len()]);
        p.data_offsets.push(p.data.len() as u32);
        p.edge_offsets.push(p.kind.len() as u32);
    }
    p
}

fn line(a: [f64; 3], b: [f64; 3]) -> EdgePieces {
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    p.kind.push(piece_kind::LINE);
    p.data.extend_from_slice(&a);
    p.data.extend_from_slice(&b);
    p.data_offsets.push(p.data.len() as u32);
    p.edge_offsets.push(1);
    p
}

/// The square [x, x + s] x [y, y + s] at height z as a one-face sheet facing +z.
fn square(k: &dyn ICadKernel, x: f64, y: f64, z: f64, s: f64) -> Shape {
    k.planar_face(&polygon(&[[x, y, z], [x + s, y, z], [x + s, y + s, z], [x, y + s, z]])).unwrap().shape
}

fn area(k: &dyn ICadKernel, s: &Shape) -> f64 {
    k.mass_properties(s).unwrap().area
}

fn unify_same_domain(k: &dyn ICadKernel) {
    let (a, b) = (square(k, 0.0, 0.0, 0.0, 1.0), square(k, 1.0, 0.0, 0.0, 1.0));
    let r = k.unify_same_domain(&[a, b]).unwrap().shape;
    let c = k.counts(&r).unwrap();
    assert_eq!((c.faces, c.edges), (1, 4), "two squares side by side: one face, its collinear edges joined");
    close(area(k, &r), 2.0, 1e-9, "the merged area");
    // a fused pair of boxes is one box again
    let x = k.make_box([1.0, 1.0, 1.0], &I).unwrap().shape;
    let y = k.make_box([1.0, 1.0, 1.0], &Placement::translation([1.0, 0.0, 0.0])).unwrap().shape;
    let both = k.boolean(BoolOp::Fuse, &x, &[y]).unwrap().shape;
    assert_eq!(k.counts(&k.unify_same_domain(&[both]).unwrap().shape).unwrap().faces, 6, "a box of two boxes");
}

fn faces_boolean(k: &dyn ICadKernel) {
    let a = square(k, 0.0, 0.0, 0.0, 10.0);
    let b = square(k, 5.0, 5.0, 0.0, 10.0);
    let c = square(k, 0.0, 0.0, 5.0, 10.0);
    let far = square(k, 50.0, 0.0, 0.0, 1.0);
    let r = k.faces_boolean(BoolOp::Fuse, &[a.clone(), c.clone(), far], &[b.clone()]).unwrap();
    let mut made = 0.0;
    let mut kept = Vec::new();
    for x in &r {
        match x {
            FaceResult::Made(o) => made += area(k, &o.shape),
            FaceResult::Input(i) => kept.push(*i),
        }
    }
    close(made, 175.0, 1e-9, "the two squares of one plane fused");
    kept.sort_unstable();
    assert_eq!(kept, vec![1, 2], "the square on the other plane and the one apart stay as they are");
    let cut = k.faces_boolean(BoolOp::Cut, &[a.clone(), c], &[b.clone()]).unwrap();
    let total: f64 = cut.iter().map(|x| match x {
        FaceResult::Made(o) => area(k, &o.shape),
        FaceResult::Input(_) => 100.0,
    }).sum();
    close(total, 175.0, 1e-9, "the cut square and the untouched one");
    let common = k.faces_boolean(BoolOp::Common, &[a], &[b]).unwrap();
    assert_eq!(common.len(), 1);
}

fn overlap_groups(k: &dyn ICadKernel) {
    let a = k.make_box([1.0, 1.0, 1.0], &I).unwrap().shape;
    let b = k.make_box([1.0, 1.0, 1.0], &Placement::translation([1.0, 0.0, 0.0])).unwrap().shape;
    let c = k.make_box([1.0, 1.0, 1.0], &Placement::translation([5.0, 0.0, 0.0])).unwrap().shape;
    assert_eq!(k.overlap_groups(&[a, c, b], 1e-7).unwrap(), vec![vec![0, 2], vec![1]]);
}

fn split_sheet_by(k: &dyn ICadKernel) {
    let s = square(k, 0.0, 0.0, 0.0, 10.0);
    // a wall at x = 4 facing +x, reaching right across
    let wall = k.planar_face(&polygon(&[[4.0, -1.0, -1.0], [4.0, 11.0, -1.0], [4.0, 11.0, 1.0], [4.0, -1.0, 1.0]])).unwrap().shape;
    let r = k.split_sheet_by(&s, &wall).unwrap();
    assert_eq!(r.pieces.len(), 2, "two regions");
    let mut by_side: Vec<(i8, f64)> = r.pieces.iter().zip(&r.sides).map(|(p, sd)| (sd[0], area(k, &p.shape))).collect();
    by_side.sort_by(|x, y| x.1.total_cmp(&y.1));
    let n = k.face_columns(&wall).unwrap().normal[0];
    let (small, big) = if n > 0.0 { (-1, 1) } else { (1, -1) };
    assert_eq!((by_side[0].0, by_side[1].0), (small, big), "each region on its side of the wall");
    close(by_side[0].1, 40.0, 1e-9, "the region behind");
    close(by_side[1].1, 60.0, 1e-9, "the region in front");
    // a wall that misses leaves the square whole
    let off = k.planar_face(&polygon(&[[40.0, -1.0, -1.0], [40.0, 11.0, -1.0], [40.0, 11.0, 1.0], [40.0, -1.0, 1.0]])).unwrap().shape;
    assert_eq!(k.split_sheet_by(&s, &off).unwrap().pieces.len(), 1);
}

fn split_solid_by_sheet(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let sheet = square(k, -5.0, -5.0, 4.0, 20.0);
    let r = k.split_solid_by_sheet(&b, &sheet).unwrap();
    let v = |x: &[crate::lineage::OpResult]| x.iter().map(|o| k.mass_properties(&o.shape).unwrap().volume).sum::<f64>();
    close(v(&r.front), 600.0, 1e-9, "the part above the sheet (its normal's side)");
    close(v(&r.back), 400.0, 1e-9, "the part below");
    let high = square(k, -5.0, -5.0, 40.0, 20.0);
    let r = k.split_solid_by_sheet(&b, &high).unwrap();
    assert!(r.front.is_empty() && r.back.len() == 1, "a sheet that misses: the solid whole, behind it");
    let ball = k.make_sphere(3.0, &Placement::translation([10.0, 10.0, 10.0])).unwrap().shape;
    // a one-face sphere as the sheet (build123d's face of a sphere is its body)
    assert_eq!(k.face_columns(&ball).unwrap().count, 1);
    let r = k.split_solid_by_sheet(&b, &ball).unwrap();
    close(v(&r.back), 4.5 * PI, 1e-6, "an eighth of the ball inside the closed sheet");
}

fn primitive_order(k: &dyn ICadKernel) {
    let b = k.make_box([1.0, 2.0, 3.0], &Placement::translation([5.0, 5.0, 5.0])).unwrap().shape;
    let o = k.primitive_order(&b, &I).unwrap().expect("a box");
    let fc = k.face_columns(&b).unwrap();
    let n = |f: u32| [fc.normal[3 * f as usize], fc.normal[3 * f as usize + 1], fc.normal[3 * f as usize + 2]];
    assert_eq!(o.faces.len(), 6);
    assert!(n(o.faces[0])[0] < -0.5 && n(o.faces[1])[0] > 0.5 && n(o.faces[4])[2] < -0.5 && n(o.faces[5])[2] > 0.5, "-x +x -y +y -z +z");
    assert_eq!(o.edges.len(), 12);
    assert_eq!(o.vertices.len(), 8);
    assert_eq!(o.vertices[0], [5.0, 5.0, 8.0], "the corner at x lo, y lo, z hi first");
    let c = k.make_cylinder(1.0, 2.0, &I).unwrap().shape;
    let o = k.primitive_order(&c, &I).unwrap().expect("a cylinder");
    let fc = k.face_columns(&c).unwrap();
    assert_eq!(fc.surface_kind[o.faces[0] as usize], crate::columns::surface_kind::CYLINDER, "the side first");
    assert!(fc.centroid[3 * o.faces[1] as usize + 2] > fc.centroid[3 * o.faces[2] as usize + 2], "then the top");
    let two = k.boolean(BoolOp::Fuse, &b, &[c]).unwrap().shape;
    assert!(k.primitive_order(&two, &I).unwrap().is_none(), "no primitive");
}

fn convexity(k: &dyn ICadKernel) {
    let b = k.make_box([2.0, 2.0, 2.0], &I).unwrap().shape;
    let hole = k.make_cylinder(0.5, 4.0, &Placement::translation([1.0, 1.0, -1.0])).unwrap().shape;
    let r = k.boolean(BoolOp::Cut, &b, &[hole]).unwrap().shape;
    let fc = k.face_columns(&r).unwrap();
    let cyl = (0..fc.count).find(|f| fc.surface_kind[*f] == crate::columns::surface_kind::CYLINDER).unwrap() as u32;
    let plane = (0..fc.count).find(|f| fc.surface_kind[*f] == crate::columns::surface_kind::PLANE).unwrap() as u32;
    assert_eq!(k.convexity(&r, &ConvexityQuery::Face(cyl)).unwrap(), 2, "a hole is concave");
    assert_eq!(k.convexity(&r, &ConvexityQuery::Face(plane)).unwrap(), 0, "a plane is smooth");
    let c = k.make_cylinder(1.0, 1.0, &I).unwrap().shape;
    let fc = k.face_columns(&c).unwrap();
    let side = (0..fc.count).find(|f| fc.surface_kind[*f] == crate::columns::surface_kind::CYLINDER).unwrap() as u32;
    assert_eq!(k.convexity(&c, &ConvexityQuery::Face(side)).unwrap(), 1, "a boss is convex");
    let adj = k.adjacency(&b).unwrap();
    let faces = adj.edge_faces.row(0);
    assert_eq!(k.convexity(&b, &ConvexityQuery::Edge { edge: 0, faces: [faces[0], faces[1]] }).unwrap(), 1, "a box edge is convex");
    let top = (0..6u32).find(|f| k.face_columns(&b).unwrap().normal[3 * *f as usize + 2] > 0.5).unwrap();
    assert_eq!(k.convexity(&b, &ConvexityQuery::Corner { face: top, point: [2.0, 2.0, 2.0] }).unwrap(), 1, "a box corner is convex");
}

fn ruled_between(k: &dyn ICadKernel) {
    // a chain of two lines against one line: one B-spline each side
    let mut a = line([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
    a.kind.push(piece_kind::LINE);
    a.data.extend_from_slice(&[1.0, 0.0, 0.0, 2.0, 0.0, 0.0]);
    a.data_offsets.push(a.data.len() as u32);
    a.edge_offsets[1] = 2;
    let b = line([0.0, 3.0, 0.0], [2.0, 3.0, 0.0]);
    let r = k.ruled_between(&a, &b).unwrap().shape;
    close(area(k, &r), 6.0, 1e-9, "a 2 x 3 rectangle");
}

fn bezier_surface(k: &dyn ICadKernel) {
    let pts = [0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 3.0, 0.0, 0.0, 3.0, 2.0, 0.0];
    let r = k.bezier_surface(&pts, &[1.0; 4], 2, 2).unwrap().shape;
    close(area(k, &r), 6.0, 1e-9, "a bilinear patch on a 3 x 2 rectangle");
    // degree 5 x 1 (6 x 2 points on a plane): interpolated, still the rectangle
    let mut pts = Vec::new();
    for i in 0..6 {
        for j in 0..2 {
            pts.extend_from_slice(&[i as f64, 2.0 * j as f64, 0.0]);
        }
    }
    let r = k.bezier_surface(&pts, &[1.0; 12], 6, 2).unwrap().shape;
    close(area(k, &r), 10.0, 1e-6, "a 5 x 2 rectangle");
}

fn corner_blend_2d(k: &dyn ICadKernel) {
    let s = square(k, 0.0, 0.0, 0.0, 10.0);
    let r = k.corner_blend_2d(&s, 0, &[10.0, 10.0, 0.0], &Corner2d::Fillet(2.0)).unwrap().shape;
    close(area(k, &r), 100.0 - (4.0 - PI), 1e-9, "one corner rounded");
    let r = k.corner_blend_2d(&s, 0, &[0.0, 0.0, 0.0, 10.0, 0.0, 0.0], &Corner2d::Chamfer { first: 1.0, second: 2.0, reference: None }).unwrap().shape;
    close(area(k, &r), 98.0, 1e-9, "two corners chamfered 1 x 2");
    let e = k.corner_blend_2d(&s, 0, &[0.0, 0.0, 0.0], &Corner2d::Fillet(20.0)).err().expect("too large");
    assert_eq!(e.code, crate::error::ErrorCode::InvalidInput);
}

/// A keyhole at z = 0: the circle of radius 2 about the origin in two arcs (split at (2, 0), the
/// circle's closing point, as a sketch fuse leaves it) over a stem x in [-1, 1] down to y = -5.
/// Area 10 pi / 3 + 10 - sqrt 3. Counter-clockwise about +Z.
fn keyhole(k: &dyn ICadKernel) -> Shape {
    let s3 = 3f64.sqrt();
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    let mut push = |kind: u8, d: &[f64]| {
        p.kind.push(kind);
        p.data.extend_from_slice(d);
        p.data_offsets.push(p.data.len() as u32);
        p.edge_offsets.push(p.kind.len() as u32);
    };
    push(piece_kind::LINE, &[-1.0, -5.0, 0.0, 1.0, -5.0, 0.0]);
    push(piece_kind::LINE, &[1.0, -5.0, 0.0, 1.0, -s3, 0.0]);
    push(piece_kind::ARC, &[0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 2.0, -PI / 3.0, 0.0]);
    push(piece_kind::ARC, &[0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 2.0, 0.0, 4.0 * PI / 3.0]);
    push(piece_kind::LINE, &[-1.0, -s3, 0.0, -1.0, -5.0, 0.0]);
    k.planar_face(&p).unwrap().shape
}

/// A rod's eye-to-shank blends: a 2D fillet at a vertex where two arcs of one circle
/// meet (no corner) leaves it as it is, alone or among real corners, never "too large".
fn corner_blend_2d_smooth_vertex(k: &dyn ICadKernel) {
    let s = keyhole(k);
    let a0 = 10.0 * PI / 3.0 + 10.0 - 3f64.sqrt();
    close(area(k, &s), a0, 1e-9, "the keyhole");
    let r = k.corner_blend_2d(&s, 0, &[2.0, 0.0, 0.0], &Corner2d::Fillet(0.5)).unwrap().shape;
    close(area(k, &r), a0, 1e-9, "the smooth vertex alone: nothing to round");
    let s3 = 3f64.sqrt();
    let corners = [1.0, -s3, 0.0, -1.0, -s3, 0.0];
    let only = k.corner_blend_2d(&s, 0, &corners, &Corner2d::Fillet(0.5)).unwrap().shape;
    let mut with = corners.to_vec();
    with.extend_from_slice(&[2.0, 0.0, 0.0]);
    let both = k.corner_blend_2d(&s, 0, &with, &Corner2d::Fillet(0.5)).unwrap().shape;
    assert!(area(k, &only) > a0, "the two inside corners filled");
    close(area(k, &both), area(k, &only), 1e-9, "the smooth vertex among the corners changes nothing");
}

/// A sketch fuse leaves a circle's closing vertex on the boundary; build123d's clean
/// (UnifySameDomain) joins the two arcs there into one edge.
fn unify_joins_arcs(k: &dyn ICadKernel) {
    let s = keyhole(k);
    assert_eq!(k.counts(&s).unwrap().edges, 5);
    let r = k.unify_same_domain(&[s]).unwrap().shape;
    let c = k.counts(&r).unwrap();
    assert_eq!((c.faces, c.edges, c.vertices), (1, 4, 4), "the arcs joined");
    close(area(k, &r), 10.0 * PI / 3.0 + 10.0 - 3f64.sqrt(), 1e-9, "the same face");
    // a square has nothing to join
    let q = k.unify_same_domain(&[square(k, 0.0, 0.0, 0.0, 1.0)]).unwrap().shape;
    assert_eq!(k.counts(&q).unwrap().edges, 4);
}

fn face_on_surface(k: &dyn ICadKernel) {
    let s = square(k, 0.0, 0.0, 0.0, 10.0);
    let lp = polygon(&[[2.0, 2.0, 0.0], [4.0, 2.0, 0.0], [4.0, 4.0, 0.0], [2.0, 4.0, 0.0]]);
    let (r, rev) = k.face_on_surface(&s, 0, &lp, &[0]).unwrap();
    close(area(k, &r.shape), 4.0, 1e-9, "a square on the plane");
    assert!(!rev);
    // a band round a cylinder of radius 1 between z = 0.5 and 1.5 (two circles, outer first)
    let c = k.make_cylinder(1.0, 2.0, &I).unwrap().shape;
    let fc = k.face_columns(&c).unwrap();
    let side = (0..fc.count).find(|f| fc.surface_kind[*f] == crate::columns::surface_kind::CYLINDER).unwrap() as u32;
    let mut circles = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    for z in [0.5, 1.5] {
        circles.kind.push(piece_kind::ARC);
        circles.data.extend_from_slice(&[0.0, 0.0, z, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 2.0 * PI]);
        circles.data_offsets.push(circles.data.len() as u32);
        circles.edge_offsets.push(circles.kind.len() as u32);
    }
    let (r, _) = k.face_on_surface(&c, side, &circles, &[0, 1]).unwrap();
    close(area(k, &r.shape), 2.0 * PI, 1e-6, "the band's area");
}

fn face_uv_boundary(k: &dyn ICadKernel) {
    let s = square(k, 0.0, 0.0, 0.0, 10.0);
    let def = k.face_surface_def(&s, 0, None, None).unwrap();
    let (p, counts) = k.face_uv_boundary(&s, 0, &def).unwrap();
    assert_eq!(counts, vec![4]);
    assert!(p.kind.iter().all(|x| *x == piece_kind::LINE), "straight in (u, v)");
    let total: f64 = (0..p.edges()).map(|e| {
        let d = p.pieces(e)[0].1;
        ((d[3] - d[0]).powi(2) + (d[4] - d[1]).powi(2)).sqrt()
    }).sum();
    close(total, 40.0, 1e-9, "the square's perimeter in (u, v)");
}

fn project_curves_from(k: &dyn ICadKernel) {
    let b = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let fc = k.face_columns(&b).unwrap();
    let top = (0..fc.count).find(|f| fc.normal[3 * f + 2] > 0.5).unwrap() as u32;
    let sq = polygon(&[[4.0, 4.0, 15.0], [6.0, 4.0, 15.0], [6.0, 6.0, 15.0], [4.0, 6.0, 15.0]]);
    let r = k.project_curves_from(&b, top, &sq, [5.0, 5.0, 20.0]).unwrap();
    // each projected edge a straight run (a line or a degree-n B-spline on one): its ends' distance
    let ends = |kind: u8, d: &[f64]| -> ([f64; 3], [f64; 3]) {
        if kind == piece_kind::LINE {
            return ([d[0], d[1], d[2]], [d[3], d[4], d[5]]);
        }
        let n = d[1] as usize;
        let at = |i: usize| [d[2 + 4 * i] / d[5 + 4 * i], d[3 + 4 * i] / d[5 + 4 * i], d[4 + 4 * i] / d[5 + 4 * i]];
        (at(0), at(n - 1))
    };
    let len: f64 = (0..r.edges()).flat_map(|e| r.pieces(e)).map(|(kind, d)| {
        let (a, c) = ends(kind, d);
        assert!((a[2] - 10.0).abs() < 1e-9 && (c[2] - 10.0).abs() < 1e-9, "on the top face");
        ((c[0] - a[0]).powi(2) + (c[1] - a[1]).powi(2)).sqrt()
    }).sum();
    close(len, 16.0, 1e-6, "the square twice the size on the top face");
    let away = polygon(&[[40.0, 40.0, 15.0], [41.0, 40.0, 15.0], [41.0, 41.0, 15.0]]);
    assert_eq!(k.project_curves_from(&b, top, &away, [5.0, 5.0, 20.0]).err().unwrap().code, crate::error::ErrorCode::Empty);
}

fn curve_split_params(k: &dyn ICadKernel) {
    let c = line([0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
    let u = k.curve_split_params(&c, Some([[3.0, 0.0, 0.0], [1.0, 0.0, 0.0]]), &[]).unwrap();
    assert_eq!(u.len(), 1);
    close(u[0], 0.3, 1e-9, "x = 3");
    let b = k.make_box([2.0, 2.0, 2.0], &Placement::translation([4.0, -1.0, -1.0])).unwrap().shape;
    let u = k.curve_split_params(&c, None, &[ClipTarget::Faces(b, vec![])]).unwrap();
    assert_eq!(u.len(), 2, "into and out of the box");
    close(u[0], 0.4, 1e-6, "in at x = 4");
    close(u[1], 0.6, 1e-6, "out at x = 6");
}

fn unify_curves(k: &dyn ICadKernel) {
    // a run of two collinear lines joins; at the centre of a star of four rays (two lines through one
    // point) nothing joins
    let mut run = line([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
    for (a, b) in [([1.0, 0.0, 0.0], [3.0, 0.0, 0.0]), ([3.0, 0.0, 0.0], [3.0, 1.0, 0.0])] {
        run.kind.push(piece_kind::LINE);
        run.data.extend_from_slice(&a);
        run.data.extend_from_slice(&b);
        run.data_offsets.push(run.data.len() as u32);
        run.edge_offsets.push(run.kind.len() as u32);
    }
    let r = k.unify_curves(&run, 1e-7).unwrap();
    assert_eq!(r.edges(), 2);
    assert_eq!(r.pieces(0)[0].1, &[0.0, 0.0, 0.0, 3.0, 0.0, 0.0], "the joined run, as the first edge ran");
    let mut star = line([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
    for b in [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0]] {
        star.kind.push(piece_kind::LINE);
        star.data.extend_from_slice(&[0.0, 0.0, 0.0]);
        star.data.extend_from_slice(&b);
        star.data_offsets.push(star.data.len() as u32);
        star.edge_offsets.push(star.kind.len() as u32);
    }
    assert_eq!(k.unify_curves(&star, 1e-7).unwrap().edges(), 4, "a vertex of four edges stays");
}
