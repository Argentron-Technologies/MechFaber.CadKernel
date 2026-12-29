//! Step 6b-curves types: curves with their own (native) parameterisation, as build123d's 1D API
//! reads them (`param_at`, `geom_adaptor`, `trim` on the curve's range, `geom_type`), and the
//! arguments and results of the curve queries on them. Kept in one file so the step's additions
//! merge as one block.
//!
//! Parameterisations (`CurveDef`; frames are orthonormal, `x`, `y`, `z`):
//!   Line       P(u) = o + u d                                  u in (-inf, inf), |d| = 1
//!   Circle     P(u) = o + r (cos u x + sin u y)                 period 2 pi
//!   Ellipse    P(u) = o + a cos u x + b sin u y                 period 2 pi (a >= b)
//!   Hyperbola  P(u) = o + a cosh u x + b sinh u y               u in (-inf, inf)
//!   Parabola   P(u) = o + u^2 / (4 f) x + u y                   u in (-inf, inf)
//!   BSpline    rational or not, clamped or periodic, distinct knots + multiplicities
//!   Bezier     a BSpline over [0, 1] with no inner knot
//!   Offset     P(u) = C(u) + d (C'(u) x v) / |C'(u) x v|
//!   Helix      on a cylinder (angle 0) or cone: (U, V) = t (dx, dy) on
//!              S(U, V) = o + (r + V sin a)(cos U x + sin U y) + V cos a z, t in [0, t1]

use crate::handle::Curve;
use crate::placement::Vec3;

/// A curve's definition (what `ICadKernel::curve_make` builds and `curve_def` reads back).
#[derive(Clone, Debug)]
pub enum CurveDef {
    Line { o: Vec3, d: Vec3 },
    /// `x` is made perpendicular to `z`; `y` = z x x.
    Circle { o: Vec3, z: Vec3, x: Vec3, r: f64 },
    Ellipse { o: Vec3, z: Vec3, x: Vec3, a: f64, b: f64 },
    Hyperbola { o: Vec3, z: Vec3, x: Vec3, a: f64, b: f64 },
    Parabola { o: Vec3, z: Vec3, x: Vec3, f: f64 },
    /// poles 3n, weights n or empty, distinct knots and their multiplicities; a periodic curve
    /// lists its first knot again at the end (multiplicities of the first and last agree).
    BSpline { degree: u32, poles: Vec<f64>, weights: Vec<f64>, knots: Vec<f64>, mults: Vec<u32>, periodic: bool, bezier: bool },
    Offset { basis: Curve, d: f64, v: Vec3 },
    /// `y` and `z` are kept as given (a mirrored helix turns the other way).
    Helix { o: Vec3, x: Vec3, y: Vec3, z: Vec3, r: f64, angle: f64, dx: f64, dy: f64, t1: f64 },
}

/// What `curve_def` reads besides the definition.
#[derive(Clone, Debug)]
pub struct CurveInfo {
    pub def: CurveDef,
    /// The frame's y of a conic or helix (`[0; 3]` otherwise).
    pub y: Vec3,
    pub first: f64,
    pub last: f64,
    pub periodic: bool,
    pub period: f64,
    /// Order of parametric continuity over the whole curve (99: infinitely smooth).
    pub continuity: i32,
}

/// A curve trimmed to [u0, u1] (u0 <= u1), running from u0 to u1 (`fwd`) or back.
#[derive(Clone, Debug)]
pub struct CurveSpan {
    pub curve: Curve,
    pub u0: f64,
    pub u1: f64,
    pub fwd: bool,
}

/// `curve_convert`: what to make of the stretch [u0, u1] of a curve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CurveConversion {
    /// A (possibly rational) clamped B-spline, exact where the kind allows (conics, lines,
    /// B-splines), else approximated (offsets 1e-7, helices 1e-9); its parameter need not be the
    /// curve's.
    BSpline,
    /// A B-spline's stretch [u0, u1] as a clamped B-spline with the same parameter.
    Segment,
    /// A periodic B-spline over [first, last] as a clamped non-periodic one.
    Unperiodic,
    /// A B-spline's degree raised (via its Bezier segments).
    Elevate(u32),
    /// A cubic B-spline with the curve's parameter over [u0, u1], within the tolerance.
    Approximate(f64),
}

/// `curve_frames`: which moving frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FrameKind {
    /// The Frenet frame; on a straight stretch the normal of a curving neighbour, else a
    /// conventional perpendicular.
    Frenet,
    /// The Frenet frame at the span's start carried along with minimal rotation.
    Corrected,
}

/// Where two curves meet: (u on a, v on b, point).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveMeet {
    pub u: f64,
    pub v: f64,
    pub point: Vec3,
}

/// The point of a list of spans nearest a point: (span index, parameter, distance).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpanNearest {
    pub span: u32,
    pub u: f64,
    pub distance: f64,
}

/// `curve_common`: the stretches of spans `a` lying on spans `b` (span of a, lo, hi in its
/// curve's parameter) and the isolated points where they meet.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CurveCommon {
    pub overlaps: Vec<(u32, f64, f64)>,
    pub points: Vec<f64>,
}

/// `curve_plane_section`, in the order found: a span lying in the plane (`span` = its index)
/// or a point where one crosses or touches it (`span` = -1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionItem {
    pub span: i32,
    pub point: Vec3,
}

/// `curve_clip`: the parameter stretches kept, as (span, lo, hi) in the span's curve's parameter
/// (each span's in the order it runs), and the isolated meeting points (3n; a point closer than
/// the tolerance to an earlier one is left out).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SpanClip {
    pub ranges: Vec<(u32, f64, f64)>,
    pub points: Vec<f64>,
}

/// `curve_fit`: which kind to fit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FitKind {
    Line,
    Circle,
    /// Points (start, tangent, end): the circle of the arc leaving start along the tangent and
    /// ending at end, its angle 0 at start, running counter-clockwise from there.
    TangentArc,
    /// Three points: the circle through them, its angle 0 at the first, turned so the second
    /// comes before the third counter-clockwise.
    ThreePointArc,
}
