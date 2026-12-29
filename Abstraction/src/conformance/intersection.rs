//! Parity (intersection) conformance cases: faces on one surface, and curved faces meeting in curves
//! (the kernel's surface/surface intersector). Kept apart so parallel additions merge cleanly;
//! `super::cases_intersection()` returns `cases()`.

use super::{at, close, face_facing, Case, I};
use crate::columns::{piece_kind, surface_kind};
use crate::handle::Shape;
use crate::kernel::ICadKernel;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![("intersection_same_surface", same_surface), ("intersection_curved_faces", curved_faces)]
}

fn lateral(k: &dyn ICadKernel, s: &Shape, kind: u8) -> u32 {
    let fc = k.face_columns(s).unwrap();
    (0..fc.count).find(|&i| fc.surface_kind[i] == kind).unwrap() as u32
}

/// Two cylinders on one axis (one shifted along it) share their surface; a wider one, one off the
/// axis and a box face do not. The top faces of two boxes of one height are coplanar.
fn same_surface(k: &dyn ICadKernel) {
    let c = k.make_cylinder(2.0, 4.0, &I).unwrap().shape;
    let up = k.make_cylinder(2.0, 4.0, &at([0.0, 0.0, 2.0])).unwrap().shape;
    let wide = k.make_cylinder(3.0, 4.0, &I).unwrap().shape;
    let off = k.make_cylinder(2.0, 4.0, &at([1.0, 0.0, 0.0])).unwrap().shape;
    let (lc, lu) = (lateral(k, &c, surface_kind::CYLINDER), lateral(k, &up, surface_kind::CYLINDER));
    assert!(k.same_surface(&c, lc, &up, lu, 1e-6).unwrap(), "one axis, one radius");
    assert!(!k.same_surface(&c, lc, &wide, lateral(k, &wide, surface_kind::CYLINDER), 1e-6).unwrap(), "another radius");
    assert!(!k.same_surface(&c, lc, &off, lateral(k, &off, surface_kind::CYLINDER), 1e-6).unwrap(), "another axis");
    let a = k.make_box([10.0, 10.0, 10.0], &I).unwrap().shape;
    let b = k.make_box([10.0, 10.0, 10.0], &at([5.0, 5.0, 0.0])).unwrap().shape;
    let (ta, tb) = (face_facing(k, &a, [0.0, 0.0, 1.0]), face_facing(k, &b, [0.0, 0.0, 1.0]));
    assert!(k.same_surface(&a, ta, &b, tb, 1e-6).unwrap(), "coplanar box tops");
    assert!(!k.same_surface(&a, ta, &c, lc, 1e-6).unwrap(), "a plane and a cylinder");
    assert!(k.same_surface(&a, 99, &b, tb, 1e-6).is_err(), "a face past the shape's");
}

/// A sphere of radius 5 about the origin and a cylinder of radius 3 on the z axis meet in two circles
/// of radius 3 at z = +-4; a sphere of radius 2 inside the cylinder meets it nowhere.
fn curved_faces(k: &dyn ICadKernel) {
    let s = k.make_sphere(5.0, &I).unwrap().shape;
    let c = k.make_cylinder(3.0, 20.0, &at([0.0, 0.0, -10.0])).unwrap().shape;
    let (fs, fc) = (lateral(k, &s, surface_kind::SPHERE), lateral(k, &c, surface_kind::CYLINDER));
    let r = k.face_intersections(&s, fs, &c, fc, false, 1e-6).unwrap();
    assert_eq!(r.pieces.edges(), 2, "two circles: {r:?}");
    for i in 0..r.pieces.edges() {
        // each a B-spline (degree, count, x y z w per point, knots): its first point (clamped) on a circle
        let ps = r.pieces.pieces(i);
        let (kind, v) = &ps[0];
        assert_eq!(*kind, piece_kind::NURBS);
        let (x, y, z) = (v[2], v[3], v[4]);
        close((x * x + y * y).sqrt(), 3.0, 1e-5, "on the cylinder");
        close(z.abs(), 4.0, 1e-5, "at z = +-4");
    }
    let small = k.make_sphere(2.0, &I).unwrap().shape;
    let r = k.face_intersections(&small, lateral(k, &small, surface_kind::SPHERE), &c, fc, false, 1e-6).unwrap();
    assert_eq!(r.pieces.edges(), 0, "a sphere inside the cylinder: {r:?}");
}
