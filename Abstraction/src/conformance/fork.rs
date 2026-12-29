//! Parity group fork conformance cases: the plane OCCT's BRepLib_FindSurface fits through edges.
//! Kept apart from the other cases so parallel additions merge cleanly; `super::cases_fork()`
//! returns `cases()`.

use super::close;
use super::Case;
use crate::curves6b::{CurveDef, CurveSpan};
use crate::kernel::ICadKernel;
use crate::placement::Vec3;

pub fn cases() -> Vec<(&'static str, Case)> {
    vec![("fork_plane_fit_normal", plane_fit_normal)]
}

fn line(k: &dyn ICadKernel, a: Vec3, b: Vec3) -> CurveSpan {
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    CurveSpan { curve: k.curve_make(&CurveDef::Line { o: a, d }).unwrap(), u0: 0.0, u1: n, fwd: true }
}

fn polyline(k: &dyn ICadKernel, pts: &[Vec3]) -> Vec<CurveSpan> {
    pts.windows(2).map(|w| line(k, w[0], w[1])).collect()
}

fn plane_fit_normal(k: &dyn ICadKernel) {
    // build123d 0.14 on OCCT: an open wire in XY lies on +Z whichever way it turns
    for y in [3.0, -3.0] {
        let n = k.plane_fit_normal(&polyline(k, &[[0.0; 3], [4.0, 0.0, 0.0], [4.0, y, 0.0]]), false).unwrap();
        assert_eq!(n, [0.0, 0.0, 1.0], "an open polyline in XY");
    }
    // a closed square: anticlockwise round the normal when closed, the fit's own sign when not
    let cw = polyline(k, &[[0.0; 3], [0.0, 2.0, 0.0], [2.0, 2.0, 0.0], [2.0, 0.0, 0.0], [0.0; 3]]);
    assert_eq!(k.plane_fit_normal(&cw, true).unwrap(), [0.0, 0.0, -1.0], "a clockwise square, closed");
    assert_eq!(k.plane_fit_normal(&cw, false).unwrap(), [0.0, 0.0, 1.0], "the same edges, not closed");
    // Polyline((0, 0), (4, 0), (4, -3)) on Plane(z_dir=(0.3, -0.2, -0.9)): the fit faces against the
    // plane's z (OCCT's Jacobi sign)
    let a = [0.0, 0.0, 0.0];
    let b = [-3.7947331922020555, 1.0132301846013886e-17, -1.264911064067352];
    let c = [-3.990431614118088, -2.93547632874049, -0.6778157983192541];
    let n = k.plane_fit_normal(&polyline(k, &[a, b, c]), false).unwrap();
    let l = (0.94f64).sqrt();
    for (i, w) in [-0.3 / l, 0.2 / l, 0.9 / l].iter().enumerate() {
        close(n[i], *w, 1e-12, "the tilted polyline's normal");
    }
    // points off one plane: refused
    let bent = polyline(k, &[[0.0; 3], [4.0, 0.0, 0.0], [4.0, 3.0, 1e-5], [0.0, 3.0, -1e-5]]);
    assert!(k.plane_fit_normal(&bent, false).is_err(), "edges in no one plane");
}
