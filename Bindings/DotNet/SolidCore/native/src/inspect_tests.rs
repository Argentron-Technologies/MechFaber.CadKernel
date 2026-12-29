//! Closed-form checks of the inspection queries.

use super::*;
use solidcore_ops::boolean::union_all;
use solidcore_ops::body::Body as OpsBody;
use solidcore_ops::boolean::BooleanOp;
use solidcore_ops::sweep::Curve as SCurve;
use solidcore_ops::body::{make_box, make_cone, make_cylinder, make_sphere, make_torus};
use solidcore_ops::boolean::boolean;

trait Must<T> {
    fn must(self) -> T;
}

impl<T> Must<T> for R<T> {
    fn must(self) -> T {
        match self {
            Ok(v) => v,
            Err(e) => panic!("{}: {}", e.code, e.message),
        }
    }
}

/// The adapter's queries answer with its own error type.
impl<T> Must<T> for KResult<T> {
    fn must(self) -> T {
        match self {
            Ok(v) => v,
            Err(e) => panic!("{}: {}", e.kernel_code, e.message),
        }
    }
}

use std::f64::consts::{PI, TAU};

fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}

fn wrap(b: OpsBody) -> ScBody {
    ScBody::from_shape(mfcad_solidcore::shape_of_body(b)).unwrap_or_else(|_| panic!("wrap"))
}

fn cut(a: OpsBody, b: OpsBody) -> OpsBody {
    boolean(a, b, BooleanOp::Subtract).unwrap().unwrap()
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * b.abs().max(1.0)
}

#[test]
fn face_map_of_a_box() {
    let s = wrap(make_box([0.0, 0.0, 0.0], [20.0, 10.0, 5.0]).unwrap());
    let faces = face_map(&s).must();
    assert_eq!(faces.len(), 6);
    let centre = [10.0, 5.0, 2.5];
    let mut total = 0.0;
    for (i, f) in faces.iter().enumerate() {
        assert_eq!(f.index, i as i32);
        assert_eq!(f.surface_type, SurfaceType::Plane as i32);
        total += f.area;
        // outward: the normal points from the box's centre to the face's centroid
        let out = sub(f.centroid, centre);
        let n = f.normal;
        assert!(close(norm(n), 1.0, 1e-9), "{f:?}");
        let axis = (0..3).max_by(|&a, &b| n[a].abs().total_cmp(&n[b].abs())).unwrap();
        assert!(n[axis].abs() > 1.0 - 1e-9 && n[axis] * out[axis] > 0.0, "{f:?}");
        let want = match axis {
            0 => 50.0,
            1 => 100.0,
            _ => 200.0,
        };
        assert!(close(f.area, want, 1e-7), "{f:?}");
        // the axis is the plane's normal, either way round
        assert!(dot(f.axis_direction, n).abs() > 1.0 - 1e-9);
        assert!(close((f.umax - f.umin) * (f.vmax - f.vmin), want, 1e-9), "{f:?}");
    }
    assert!(close(total, 2.0 * (200.0 + 100.0 + 50.0), 1e-7));
}

#[test]
fn face_map_of_a_cylinder() {
    let s = wrap(make_cylinder([1.0, 2.0, 3.0], 4.0, 10.0).unwrap());
    let faces = face_map(&s).must();
    let side: Vec<_> = faces.iter().filter(|f| f.surface_type == SurfaceType::Cylinder as i32).collect();
    let caps = faces.iter().filter(|f| f.surface_type == SurfaceType::Plane as i32).count();
    assert_eq!(caps, 2);
    assert!(!side.is_empty());
    let mut area = 0.0;
    for f in &side {
        assert!(close(f.radius, 4.0, 1e-12), "{f:?}");
        assert!(f.axis_direction[2].abs() > 1.0 - 1e-12, "{f:?}");
        assert!(close(f.axis_location[0], 1.0, 1e-12) && close(f.axis_location[1], 2.0, 1e-12), "{f:?}");
        // outward on a boss: away from the axis, horizontal
        assert!(f.normal[2].abs() < 1e-9);
        area += f.area;
        // OCCT parameters: angle and height along the axis
        let h = (f.vmax - f.vmin).abs();
        assert!(close(h, 10.0, 1e-9), "{f:?}");
        assert!(close(f.radius * (f.umax - f.umin) * h, f.area, 1e-6), "{f:?}");
    }
    assert!(close(area, TAU * 4.0 * 10.0, 1e-7));
}

#[test]
fn edge_and_face_edge_maps_of_a_cylinder() {
    let s = wrap(make_cylinder([0.0; 3], 3.0, 7.0).unwrap());
    let edges = edge_map(&s).must();
    let (fe, ranges) = face_edge_map(&s).must();
    let faces = face_map(&s).must();
    assert_eq!(ranges.len(), faces.len());
    let circles = edges.iter().filter(|e| e.curve_type == CurveType::Circle as i32).count();
    assert!(circles >= 2, "{edges:?}");
    for r in &ranges {
        let slice = &fe[r.edge_start as usize..(r.edge_start + r.edge_count) as usize];
        let mut seen: Vec<i32> = slice.iter().map(|e| e.index).collect();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), slice.len(), "an edge twice in one face's range");
        let sum: f64 = slice.iter().map(|e| e.length).sum();
        assert!(close(sum, r.perimeter, 1e-12));
        let f = &faces[r.face_index as usize];
        if f.surface_type == SurfaceType::Plane as i32 {
            assert!(close(r.perimeter, TAU * 3.0, 1e-7), "{r:?}");
        }
    }
}

fn plate_with_holes() -> OpsBody {
    let plate = make_box([0.0, 0.0, 0.0], [40.0, 20.0, 10.0]).unwrap();
    let through = make_cylinder([10.0, 10.0, -1.0], 3.0, 12.0).unwrap();
    let blind = make_cylinder([30.0, 10.0, 5.0], 2.0, 6.0).unwrap();
    cut(cut(plate, through), blind)
}

#[test]
fn bores_of_a_plate() {
    let s = wrap(plate_with_holes());
    let (all, scanned) = bores(&s, 0.0, 100.0, 0).must();
    assert_eq!(scanned, face_map(&s).must().len());
    let through: Vec<_> = all.iter().filter(|b| close(b.radius, 3.0, 1e-9)).collect();
    let blind: Vec<_> = all.iter().filter(|b| close(b.radius, 2.0, 1e-9)).collect();
    assert!(!through.is_empty() && !blind.is_empty(), "{all:?}");
    for b in &through {
        assert_eq!(b.is_hole, 1, "{b:?}");
        assert!(b.axis[2].abs() > 1.0 - 1e-12);
        assert!(close(b.on_axis[0], 10.0, 1e-9) && close(b.on_axis[1], 10.0, 1e-9) && close(b.on_axis[2], 5.0, 1e-9), "{b:?}");
    }
    for b in &blind {
        assert_eq!(b.is_hole, 1, "{b:?}");
        assert!(close(b.on_axis[2], 7.5, 1e-9), "{b:?}");
        assert_eq!(b.through, 0, "{b:?}");
    }
    // each hole's wall is one face closing round its axis (a seam)
    assert_eq!((through.len(), blind.len()), (1, 1), "{all:?}");
    assert_eq!((through[0].full, through[0].through), (1, 1));
    assert!(close(through[0].height, 10.0, 1e-9));
    assert_eq!(blind[0].full, 1);
    assert!(close(blind[0].height, 5.0, 1e-9));
    // the range filters before anything else
    let (small, _) = bores(&s, 0.0, 5.0, 0).must();
    assert!(small.iter().all(|b| close(b.radius, 2.0, 1e-9)));
    // a boss reads as one
    let c = wrap(make_cylinder([0.0; 3], 5.0, 8.0).unwrap());
    let (boss, _) = bores(&c, 0.0, 100.0, 0).must();
    assert!(!boss.is_empty() && boss.iter().all(|b| b.is_hole == 0 && b.through == 1), "{boss:?}");
}

#[test]
fn section_of_a_rectangle_bar() {
    let s = wrap(make_box([0.0, 0.0, 0.0], [20.0, 10.0, 50.0]).unwrap());
    let p = section_props(&s, [3.0, 4.0, 25.0], [0.0, 0.0, 1.0]).must();
    assert!(close(p.area, 200.0, 1e-12), "{p:?}");
    let (ix, iy) = (20.0 * 1000.0 / 12.0, 10.0 * 8000.0 / 12.0);
    assert!(close(p.i1, ix, 1e-10) && close(p.i2, iy, 1e-10), "{p:?}");
    assert!(close(p.polar, ix + iy, 1e-10));
    assert!(close(p.c1, 5.0, 1e-12) && close(p.c2, 10.0, 1e-12), "{p:?}");
    assert!(close(p.z1, ix / 5.0, 1e-10) && close(p.z2, iy / 10.0, 1e-10));
    assert!(close(p.centroid[0], 10.0, 1e-12) && close(p.centroid[1], 5.0, 1e-12) && close(p.centroid[2], 25.0, 1e-12));
    // a plane that misses
    assert!(section_props(&s, [0.0, 0.0, 80.0], [0.0, 0.0, 1.0]).is_err());
}

#[test]
fn section_of_a_tube_is_the_annulus() {
    let (r_out, r_in) = (10.0, 6.0);
    let s = wrap(cut(make_cylinder([0.0; 3], r_out, 30.0).unwrap(), make_cylinder([0.0, 0.0, -1.0], r_in, 32.0).unwrap()));
    let p = section_props(&s, [0.0, 0.0, 12.0], [0.0, 0.0, 1.0]).must();
    let area = PI * (r_out * r_out - r_in * r_in);
    let i = PI * (r_out.powi(4) - r_in.powi(4)) / 4.0;
    assert!(close(p.area, area, 1e-12), "{p:?} vs {area}");
    assert!(close(p.i1, i, 1e-11) && close(p.i2, i, 1e-11), "{p:?} vs {i}");
    assert!(close(p.polar, 2.0 * i, 1e-11));
    assert!(close(p.c1, r_out, 1e-12) && close(p.c2, r_out, 1e-12), "{p:?}");
    assert!(close(p.z1, i / r_out, 1e-11));
}

#[test]
fn weakest_section_of_a_stepped_shaft_is_at_the_thin_step() {
    let thick = make_cylinder([0.0; 3], 10.0, 20.0).unwrap();
    let thin = make_cylinder([0.0, 0.0, 20.0], 5.0, 20.0).unwrap();
    let s = wrap(union_all(vec![thick, thin]).unwrap());
    let (p, at) = weakest_section(&s, [0.0, 0.0, 1.0], 11).must();
    assert!(at > 20.0 && at < 40.0, "{at}");
    let z = PI * 5.0f64.powi(3) / 4.0;
    assert!(close(p.z1, z, 1e-11) && close(p.z2, z, 1e-11), "{p:?} vs {z}");
}

#[test]
fn defects_of_an_open_sheet() {
    let sq = |a: [f64; 3], b: [f64; 3]| SCurve::Line { start: a, end: b };
    let loops = [
        sq([0.0, 0.0, 0.0], [10.0, 0.0, 0.0]),
        sq([10.0, 0.0, 0.0], [10.0, 10.0, 0.0]),
        sq([10.0, 10.0, 0.0], [0.0, 10.0, 0.0]),
        sq([0.0, 10.0, 0.0], [0.0, 0.0, 0.0]),
    ];
    let s = wrap(solidcore_ops::sweep::planar_faces(&loops).unwrap());
    let (d, open, nm) = defects(&s).must();
    assert_eq!((d.len(), open, nm), (4, 4, 0), "{d:?}");
    for x in &d {
        assert_eq!(x.face_count, 1);
        assert!(x.at[2].abs() < 1e-12);
        let on_side = [x.at[0], x.at[1]].iter().any(|c| close(*c, 5.0, 1e-9));
        assert!(on_side, "{x:?}");
    }
    let b = wrap(make_box([0.0; 3], [1.0; 3]).unwrap());
    assert_eq!(defects(&b).must().0.len(), 0);
    // a sheet has no solids; a box has one
    assert_eq!(solids(&s).must().len(), 0);
    assert_eq!(solids(&b).must().len(), 1);
}

#[test]
fn solids_of_two_separate_boxes() {
    let a = make_box([0.0; 3], [1.0; 3]).unwrap();
    let b = make_box([5.0, 0.0, 0.0], [2.0, 1.0, 1.0]).unwrap();
    let both = union_all(vec![a, b]).unwrap();
    let parts = solids(&wrap(both)).must();
    assert_eq!(parts.len(), 2);
    let mut vols: Vec<f64> = parts.iter().map(|p| p.volume(1e-9).unwrap()).collect();
    vols.sort_by(f64::total_cmp);
    assert!(close(vols[0], 1.0, 1e-9) && close(vols[1], 2.0, 1e-9), "{vols:?}");
    // overlapping boxes gathered with no boolean stay two solids
    let x = make_box([0.0; 3], [2.0; 3]).unwrap();
    let y = make_box([1.0; 3], [2.0; 3]).unwrap();
    let g = solidcore_ops::stitch::gather(&[&x, &y]).unwrap();
    assert_eq!(solids(&wrap(g)).must().len(), 2);
}

#[test]
fn face_ranges_cover_every_triangle_once() {
    let s = wrap(plate_with_holes());
    let m = mesh_full(&s, 0.05).must();
    let faces = face_map(&s).must().len();
    assert_eq!(m.ranges.len(), faces);
    let tris = m.triangles.len() / 3;
    let verts = m.positions.len() / 3;
    assert_eq!(m.normals.len(), m.positions.len());
    let (mut t, mut v) = (0u32, 0u32);
    for r in &m.ranges {
        assert_eq!(r.triangle_start, t, "{r:?}");
        assert_eq!(r.vertex_start, v, "{r:?}");
        assert!(r.triangle_count > 0, "face {} has no triangles", r.face_index);
        for k in r.triangle_start..r.triangle_start + r.triangle_count {
            for &i in &m.triangles[3 * k as usize..3 * k as usize + 3] {
                assert!(i >= r.vertex_start && i < r.vertex_start + r.vertex_count);
            }
        }
        t += r.triangle_count;
        v += r.vertex_count;
    }
    assert_eq!((t as usize, v as usize), (tris, verts));
    // the ranges agree with the tessellator's own face per triangle
    let (rec, _) = s.body.to_record().unwrap();
    let (lo, hi) = s.body.bounds().unwrap();
    let tol = solidcore_tess::MeshTolerance::display(0.05);
    let (plan, _) = solidcore_tess::plan(&rec, &tol, norm(sub(hi, lo))).unwrap();
    let (orig, _) = plan.evaluate();
    assert_eq!(orig.triangles.len(), tris);
    for r in &m.ranges {
        let n = orig.tri_face.iter().filter(|&&f| f == r.face_index).count();
        assert_eq!(n as u32, r.triangle_count);
    }
    // each face's triangles are on that face: their centres lie on its surface
    let fm = face_map(&s).must();
    for r in &m.ranges {
        let f = &fm[r.face_index as usize];
        if f.surface_type != SurfaceType::Plane as i32 {
            continue;
        }
        let k = r.triangle_start as usize;
        let p = |i: u32| [m.positions[3 * i as usize], m.positions[3 * i as usize + 1], m.positions[3 * i as usize + 2]];
        let c = scale(add(add(p(m.triangles[3 * k]), p(m.triangles[3 * k + 1])), p(m.triangles[3 * k + 2])), 1.0 / 3.0);
        assert!(dot(sub(c, f.centroid), f.normal).abs() < 1e-9, "{f:?}");
    }
}

#[test]
fn rays_hit_a_box_with_outward_normals() {
    let s = wrap(make_box([0.0; 3], [10.0; 3]).unwrap());
    let origins = [[5.0, 5.0, 20.0], [-5.0, 5.0, 5.0], [5.0, 5.0, 5.0], [5.0, 5.0, 20.0], [5.0, 5.0, 10.0]];
    let dirs = [[0.0, 0.0, -2.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0]];
    let hits = rays(&s, &origins, &dirs, 1e-3, 1e4).must();
    let fm = face_map(&s).must();
    let want = [(10.0, [0.0, 0.0, 1.0]), (5.0, [-1.0, 0.0, 0.0]), (5.0, [0.0, 1.0, 0.0])];
    for (h, (d, n)) in hits.iter().zip(want) {
        assert_eq!(h.hit, 1, "{h:?}");
        assert!(close(h.distance, d, 1e-9), "{h:?}");
        for k in 0..3 {
            assert!((h.normal[k] - n[k]).abs() < 1e-9, "{h:?}");
        }
        assert!(dot(fm[h.face_index as usize].normal, n) > 1.0 - 1e-9);
    }
    assert_eq!(hits[3].hit, 0);
    // starting on the top face, the window skips it and finds the bottom
    assert_eq!(hits[4].hit, 1);
    assert!(close(hits[4].distance, 10.0, 1e-9) && hits[4].normal[2] < -1.0 + 1e-9, "{:?}", hits[4]);
    assert!(rays(&s, &[[0.0; 3]], &[[0.0; 3]], 0.0, 1.0).is_err());
}

/// The ray fire's answers are those of every face solved: the same face, distance and normal,
/// at the start on a face, through edges, corners, seams and poles, along faces, tangent, and
/// from inside a plate's holes past their walls (MechFaber's edge-distance rays).
#[test]
fn rays_answer_as_every_face_solved() {
    let mut plate = make_box([0.0, 0.0, 0.0], [36.0, 36.0, 3.0]).unwrap();
    for (x, y) in [(6.0, 6.0), (18.0, 6.0), (30.0, 6.0), (6.0, 18.0), (18.0, 18.0), (30.0, 30.0)] {
        plate = cut(plate, make_cylinder([x, y, -1.0], 1.7, 5.0).unwrap());
    }
    let plate = wrap(plate);
    let block = wrap(make_box([0.0; 3], [10.0, 6.0, 4.0]).unwrap());
    let cyl = wrap(make_cylinder([0.0; 3], 5.0, 10.0).unwrap());
    let ball = wrap(make_sphere([0.0; 3], 4.0).unwrap());
    let mut cases: Vec<(&ScBody, V, V, f64, f64)> = vec![
        (&block, [5.0, 3.0, 4.0], [0.0, 0.0, -1.0], 1e-6, 100.0),
        (&block, [5.0, 3.0, 4.0], [0.0, 0.0, 1.0], 1e-6, 100.0),
        (&block, [5.0, 3.0, 4.0], [0.0, 0.0, -1.0], 0.0, 100.0),
        (&block, [5.0, 3.0, 8.0], [0.0, 0.0, -1.0], 4.0, 100.0),
        (&block, [5.0, 3.0, 8.0], [0.0, 0.0, -1.0], 1e-3, 4.0),
        (&block, [-5.0, -5.0, 2.0], [1.0, 1.0, 0.0], 1e-6, 100.0),
        (&block, [-5.0, -5.0, -5.0], [1.0, 1.0, 1.0], 1e-6, 100.0),
        (&block, [-5.0, 3.0, 4.0], [1.0, 0.0, 0.0], 1e-6, 100.0),
        (&block, [-5.0, 0.0, 4.0], [1.0, 0.0, 0.0], 1e-6, 100.0),
        (&cyl, [-10.0, 5.0, 5.0], [1.0, 0.0, 0.0], 1e-6, 100.0),
        (&cyl, [5.0, 0.0, -5.0], [0.0, 0.0, 1.0], 1e-6, 100.0),
        (&cyl, [0.0, 0.0, 5.0], [1.0, 0.0, 0.0], 1e-6, 100.0),
        (&cyl, [0.0, 0.0, 5.0], [-1.0, 0.0, 0.0], 1e-6, 100.0),
        (&cyl, [0.0, 0.0, 5.0], [1.0, 0.0, 0.0], 5.0, 100.0),
        (&cyl, [-10.0, 0.0, 10.0], [1.0, 0.0, 0.0], 1e-6, 100.0),
        (&ball, [-10.0, 0.0, 4.0], [1.0, 0.0, 0.0], 1e-6, 100.0),
        (&ball, [0.0, 0.0, -10.0], [0.0, 0.0, 1.0], 1e-6, 100.0),
        (&plate, [6.0, 6.0, 1.5], [1.0, 0.0, 0.0], 1.7, 36.0),
        (&plate, [6.0, 6.0, 1.5], [-1.0, -1.0, 0.0], 1.8, 36.0),
        (&plate, [7.7, 6.0, 1000.0], [0.0, 0.0, -1.0], 1e-3, 2000.0),
    ];
    // the edge-distance fan from each hole's axis, and the seat rays down beside it
    for (x, y) in [(6.0, 6.0), (18.0, 18.0), (30.0, 30.0)] {
        for i in 0..16 {
            let a = TAU * f64::from(i) / 16.0;
            cases.push((&plate, [x, y, 1.5], [a.cos(), a.sin(), 0.0], 1.8, 36.0));
        }
        for i in 0..4 {
            let a = PI / 2.0 * f64::from(i);
            cases.push((&plate, [x + 2.25 * a.cos(), y + 2.25 * a.sin(), 1000.0], [0.0, 0.0, -1.0], 1e-3, 2000.0));
            cases.push((&plate, [x + 2.25 * a.cos(), y + 2.25 * a.sin(), -1000.0], [0.0, 0.0, 1.0], 1e-3, 2000.0));
        }
    }
    let mut hits = 0;
    for (b, o, d, min, max) in cases {
        let fast = rays(b, &[o], &[d], min, max).must()[0];
        let all = rays_exact(b, &[o], &[d], min, max).must()[0];
        let normal = (0..3).all(|k| (fast.normal[k] - all.normal[k]).abs() <= 1e-9);
        assert!(
            fast.hit == all.hit && fast.face_index == all.face_index && (fast.distance - all.distance).abs() <= 1e-9 && normal,
            "from {o:?} along {d:?} in ({min}, {max}]: {fast:?} against {all:?}"
        );
        hits += fast.hit;
    }
    assert!(hits > 60, "{hits}");
}

#[test]
fn visible_faces_of_a_box_from_above() {
    let s = wrap(make_box([0.0; 3], [10.0, 8.0, 6.0]).unwrap());
    let fm = face_map(&s).must();
    for threads in [1, 0] {
        let v = visible_faces(&s, [0.0, 0.0, 1.0], 6, threads).must();
        assert_eq!(v.len(), 6);
        for (x, f) in v.iter().zip(&fm) {
            assert!(x.samples > 0, "{x:?}");
            if f.normal[2] > 0.5 {
                assert!(close(x.visible, 1.0, 1e-12) && close(x.facing, 1.0, 1e-12), "top {x:?}");
            } else if f.normal[2] < -0.5 {
                assert!(x.visible == 0.0 && x.facing == 0.0, "bottom {x:?}");
            } else {
                // a wall along the view: edge-on, seen, not facing
                assert!(close(x.visible, 1.0, 1e-12) && x.facing == 0.0, "side {x:?}");
            }
        }
    }
    // a block on a plate hides the plate's top under it
    let plate = make_box([0.0; 3], [10.0, 10.0, 1.0]).unwrap();
    let block = make_box([0.0, 0.0, 5.0], [5.0, 10.0, 1.0]).unwrap();
    let g = wrap(solidcore_ops::stitch::gather(&[&plate, &block]).unwrap());
    let fm = face_map(&g).must();
    let v = visible_faces(&g, [0.0, 0.0, 1.0], 8, 0).must();
    let top = fm.iter().position(|f| f.normal[2] > 0.5 && close(f.centroid[2], 1.0, 1e-9)).unwrap();
    assert!(close(v[top].visible, 0.5, 1e-9) && close(v[top].facing, 1.0, 1e-12), "{:?}", v[top]);
}

#[test]
fn linear_props_hash_and_sameness() {
    let s = wrap(make_box([0.0; 3], [1.0, 2.0, 3.0]).unwrap());
    let l = linear_props(&s).must();
    assert!(close(l[0], 4.0 * 6.0, 1e-9));
    assert!(close(l[1], 0.5, 1e-9) && close(l[2], 1.0, 1e-9) && close(l[3], 1.5, 1e-9), "{l:?}");
    // a circle's centroid is its centre, to Richardson's O(h⁴)
    let c = wrap(make_cylinder([2.0, 3.0, 0.0], 5.0, 4.0).unwrap());
    let lc = linear_props(&c).must();
    // two circles about (2, 3) and the seam, 4 long, at radius 5 along +x
    let circles = 2.0 * TAU * 5.0;
    let x = (circles * 2.0 + 4.0 * 7.0) / (circles + 4.0);
    assert!(close(lc[0], circles + 4.0, 1e-9), "{lc:?}");
    assert!((lc[1] - x).abs() < 1e-6 && (lc[2] - 3.0).abs() < 1e-6 && (lc[3] - 2.0).abs() < 1e-6, "{lc:?} vs {x}");
    let t = wrap(make_box([0.0; 3], [1.0, 2.0, 3.0]).unwrap());
    let u = wrap(make_box([0.0; 3], [1.0, 2.0, 3.5]).unwrap());
    assert_eq!(content_hash(&s).must(), content_hash(&t).must());
    assert_ne!(content_hash(&s).must(), content_hash(&u).must());
    let mut same = false;
    unsafe {
        assert_eq!(sc_is_same(&s, &t, &mut same), 0);
        assert!(same);
        assert_eq!(sc_is_same(&s, &u, &mut same), 0);
        assert!(!same);
        assert_eq!(sc_is_same(&s, &s, &mut same), 0);
        assert!(same);
    }
}

#[test]
fn exports_round_trip() {
    let s = wrap(plate_with_holes());
    unsafe {
        let mut fm = ScFaceInfos { ptr: std::ptr::null_mut(), len: 0 };
        assert_eq!(sc_face_map(&s, &mut fm), 0);
        assert!(fm.len >= 8);
        sc_face_infos_free(fm);
        let mut b = ScBores { ptr: std::ptr::null_mut(), len: 0 };
        let mut scanned = 0u32;
        assert_eq!(sc_bores(&s, 0.0, 100.0, 0, &mut b, &mut scanned), 0);
        assert!(b.len >= 2 && scanned > 0);
        sc_bores_free(b);
        let mut out = ScSectionProps::default();
        let mut at = 0.0;
        assert_eq!(sc_weakest_section(&s, [1.0, 0.0, 0.0].as_ptr(), 9, &mut out, &mut at), 0);
        assert!(out.area > 0.0);
        let mut list = ScBodyList { ptr: std::ptr::null_mut(), len: 0 };
        assert_eq!(sc_solids(&s, &mut list), 0);
        assert_eq!(list.len, 1);
        for k in 0..list.len {
            sc_body_free(*list.ptr.add(k));
        }
        sc_body_list_free(list);
        let mut h = [0u64; 2];
        assert_eq!(sc_content_hash(&s, h.as_mut_ptr()), 0);
        assert_ne!(h, [0, 0]);
    }
}

fn mass(b: &OpsBody) -> (f64, f64) {
    let m = b.mass_properties(1e-9).unwrap();
    (m.area, m.volume)
}

#[test]
fn face_sheets_of_a_box() {
    let s = wrap(make_box([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap());
    let faces = face_sheets(&s).must();
    assert_eq!(faces.len(), 6);
    let map = face_map(&s).must();
    let mut total = 0.0;
    for (i, f) in faces.iter().enumerate() {
        let (a, _) = mass(f);
        assert!(close(a, map[i].area, 1e-12), "face {i}: {a} vs {}", map[i].area);
        assert_eq!(f.counts().unwrap(), [1, 4, 4]);
        total += a;
    }
    assert!(close(total, 2.0 * (200.0 + 600.0 + 300.0), 1e-12));
}

#[test]
fn face_sheets_of_a_plate_with_holes_sum_to_its_area() {
    let s = wrap(plate_with_holes());
    let faces = face_sheets(&s).must();
    let map = face_map(&s).must();
    assert_eq!(faces.len(), map.len());
    let total: f64 = faces.iter().map(|f| mass(f).0).sum();
    assert!(close(total, mass(&s.body).0, 1e-9), "{total} vs {}", mass(&s.body).0);
    for (i, f) in faces.iter().enumerate() {
        assert!(close(mass(f).0, map[i].area, 1e-9), "face {i}");
    }
}

#[test]
fn shell_sheets_of_a_box_and_of_a_hollow_box() {
    let b = make_box([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap();
    let s = wrap(b.copy().unwrap());
    let shells = shell_sheets(&s).must();
    assert_eq!(shells.len(), 1);
    assert_eq!(shells[0].counts().unwrap(), [6, 12, 8]);
    // a closed shell comes back as the solid it bounds
    let (a, v) = mass(&shells[0]);
    assert!(close(a, 2200.0, 1e-12) && close(v, 6000.0, 1e-12), "{a} {v}");
    let hollow = wrap(cut(b, make_box([2.0, 2.0, 2.0], [6.0, 16.0, 26.0]).unwrap()));
    let shells = shell_sheets(&hollow).must();
    assert_eq!(shells.len(), 2);
    let mut m: Vec<(f64, f64)> = shells.iter().map(mass).collect();
    m.sort_by(|a, b| a.0.total_cmp(&b.0));
    // the cavity's wall, filled (outward again), and the outer boundary without the cavity
    assert!(close(m[0].0, 2.0 * (96.0 + 156.0 + 416.0), 1e-12) && close(m[0].1, 2496.0, 1e-12), "{m:?}");
    assert!(close(m[1].0, 2200.0, 1e-12) && close(m[1].1, 6000.0, 1e-12), "{m:?}");
    for s in &shells {
        s.check_solid().unwrap();
    }
    // an open shell is a sheet: a box with its top removed
    let open = wrap(make_box([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).unwrap());
    let top = face_map(&open).must().iter().position(|f| f.normal[2] > 0.5 && f.surface_type == SurfaceType::Plane as i32).unwrap();
    let cup = wrap(solidcore_ops::trim::remove_faces(&open.body, &open.record().must().1, &[top]).unwrap());
    let shells = shell_sheets(&cup).must();
    assert_eq!(shells.len(), 1);
    assert_eq!(shells[0].counts().unwrap(), [5, 12, 8]);
    assert!(close(mass(&shells[0]).0, 2000.0, 1e-12));
}

#[test]
fn face_sheet_exports() {
    let s = wrap(plate_with_holes());
    unsafe {
        let mut list = ScBodyList { ptr: std::ptr::null_mut(), len: 0 };
        assert_eq!(sc_face_sheets(&s, &mut list), 0);
        let n = list.len;
        for k in 0..n {
            sc_body_free(*list.ptr.add(k));
        }
        sc_body_list_free(list);
        let mut one: *mut ScBody = std::ptr::null_mut();
        assert_eq!(sc_face_sheet(&s, 0, &mut one), 0);
        assert_eq!((&*one).body.counts().unwrap()[0], 1);
        sc_body_free(one);
        assert_eq!(sc_face_sheet(&s, n as u32, &mut one), 1);
        let mut list = ScBodyList { ptr: std::ptr::null_mut(), len: 0 };
        assert_eq!(sc_shell_sheets(&s, &mut list), 0);
        assert_eq!(list.len, 1);
        sc_body_free(*list.ptr);
        sc_body_list_free(list);
    }
}

#[test]
fn face_map_of_a_cone_a_sphere_and_a_torus() {
    // a frustum narrowing upward: a negative semi-angle, v the slant distance as OCCT's
    let c = wrap(make_cone([0.0; 3], 5.0, 2.0, 6.0).unwrap());
    let cone = face_map(&c).must().into_iter().find(|f| f.surface_type == SurfaceType::Cone as i32).unwrap();
    let alpha = (3.0f64 / 6.0).atan();
    assert!(close(cone.radius_minor.abs(), alpha, 1e-12) && close(cone.radius, 5.0, 1e-12), "{cone:?}");
    assert!(close(cone.vmax - cone.vmin, 6.0 / alpha.cos(), 1e-9), "{cone:?}");
    assert!(close(cone.umax - cone.umin, TAU, 1e-12), "{cone:?}");
    let s = wrap(make_sphere([1.0, 0.0, 0.0], 5.0).unwrap());
    let sphere = face_map(&s).must();
    assert_eq!(sphere.len(), 1);
    let f = sphere[0];
    assert_eq!(f.surface_type, SurfaceType::Sphere as i32);
    assert!(close(f.radius, 5.0, 1e-12) && close(f.axis_location[0], 1.0, 1e-12));
    assert!(close(f.area, 4.0 * PI * 25.0, 1e-7));
    assert!(close(f.umax - f.umin, TAU, 1e-12) && close(f.vmax - f.vmin, PI, 1e-9), "{f:?}");
    let t = wrap(make_torus([0.0; 3], 5.0, 1.0).unwrap());
    let torus = face_map(&t).must();
    assert_eq!(torus.len(), 1);
    let f = torus[0];
    assert_eq!(f.surface_type, SurfaceType::Torus as i32);
    assert!(close(f.radius, 5.0, 1e-12) && close(f.radius_minor, 1.0, 1e-12));
    assert!(close(f.area, 4.0 * PI * PI * 5.0, 1e-7));
    assert!(close(f.umax - f.umin, TAU, 1e-12) && close(f.vmax - f.vmin, TAU, 1e-12), "{f:?}");
}

