//! Parity group uv conformance cases: the geodesic margin of a face's boundary. Kept apart from the
//! other cases so parallel additions merge cleanly; `super::cases_uv()` returns `cases()`.

use super::{Case, I};
use crate::columns::{piece_kind, surface_kind, EdgePieces};
use crate::kernel::ICadKernel;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![("uv_geodesic_margin", geodesic_margin)]
}

/// Every point of a region's pieces (line ends, NURBS control points), on the work plane.
fn points(r: &EdgePieces, e: usize) -> Vec<[f64; 2]> {
    let mut out = Vec::new();
    for (kind, d) in r.pieces(e) {
        if kind == piece_kind::LINE {
            out.push([d[0], d[1]]);
            out.push([d[3], d[4]]);
        } else if kind == piece_kind::NURBS {
            let n = d[1] as usize;
            for i in 0..n {
                out.push([d[2 + 4 * i] / d[5 + 4 * i], d[3 + 4 * i] / d[5 + 4 * i]]);
            }
        }
    }
    out
}

fn geodesic_margin(k: &dyn ICadKernel) {
    // the side of a cylinder of radius 5 and height 10: two rims, its seam no boundary
    let c = k.make_cylinder(5.0, 10.0, &I).unwrap().shape;
    let fc = k.face_columns(&c).unwrap();
    let side = (0..fc.count).find(|f| fc.surface_kind[*f] == surface_kind::CYLINDER).unwrap() as u32;
    let def = k.face_surface_def(&c, side, None, None).unwrap();
    let r = k.geodesic_margin(&c, side, &def, [5.0, 1.0], 0.5, 1e-4).unwrap();
    assert_eq!(r.edges(), 2, "a ring along each rim, nothing about the seam");
    // geodesics square to a rim run along the axis: the rings reach 0.5 past the ends
    let ys: Vec<f64> = (0..2).flat_map(|e| points(&r, e)).map(|p| p[1]).collect();
    let (lo, hi) = (ys.iter().copied().fold(f64::INFINITY, f64::min), ys.iter().copied().fold(f64::NEG_INFINITY, f64::max));
    assert!((lo + 0.5).abs() < 1e-6 && (hi - 10.5).abs() < 1e-6, "from {lo} to {hi}");
    // shrunk, they reach 0.5 in
    let r = k.geodesic_margin(&c, side, &def, [5.0, 1.0], -0.5, 1e-4).unwrap();
    assert_eq!(r.edges(), 2);
    let inner: Vec<f64> = (0..2).flat_map(|e| points(&r, e)).map(|p| p[1]).filter(|y| (0.1..9.9).contains(y)).collect();
    assert!(inner.iter().all(|y| (y - 0.5).abs() < 1e-6 || (y - 9.5).abs() < 1e-6), "{inner:?}");
}
