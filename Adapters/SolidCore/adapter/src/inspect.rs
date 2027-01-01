//! Inspection and measurement queries: one crossing per query, blittable `#[repr(C)]` results.
//!
//! The specification is MechFaber's OpenCascade shim (`occt_shim.h`): each export names the shim
//! call whose semantics it keeps. Differences from the shim, all deliberate:
//! - Face and edge indices are the B-rep record's, **0-based** (`sc_record_json` order, the one
//!   every other query uses), where the shim's were 1-based `TopTools_IndexedMapOfShape` indices.
//! - Results are arrays the library allocates (`{ptr, len}`), freed with the matching
//!   `sc_*_free`, instead of caller buffers with a capacity; batched rays write into the
//!   caller's `count` entries, as the shim's did.
//! - Section properties are exact: the kernel's plane section is integrated in closed form
//!   (Green's theorem over its lines and arcs), not a 0.5 mm slab's volume.
//!
//! Surface types use OCCT's `GeomAbs_SurfaceType` numbering ([`SurfaceType`]) and curve types its
//! `GeomAbs_CurveType` numbering ([`CurveType`]), so the .NET side keeps its enums.

//!
//! Moved from MechFaber.CadKernel.SolidCore's native library (which keeps only the C exports): the results are
//! `#[repr(C)]` so a C binding passes them straight through.

use std::f64::consts::{PI, TAU};
use std::sync::atomic::{AtomicUsize, Ordering as AtomicOrdering};
use std::sync::{Arc, Mutex};

use mfcad_kernel::{ErrorCode, KResult, KernelError};
use solidcore_ops::body::Body as OpsBody;
use solidcore_ops::Order;
use solidcore_record::brep::{Brep as Rec, Curve as RCurve, Curve2, Face as RFace, Loop as RLoop, Surface as RSurface};
use solidcore_record::{Plane as RPlane, Seg2, Vec2 as RV2, Vec3 as RV3};

use crate::err::{code, ops};
use crate::ScBody;

type R<T> = KResult<T>;

/// An argument the query refuses (MechFaber.CadKernel.SolidCore's code "Argument").
fn bad(msg: &str) -> KernelError {
    code(ErrorCode::InvalidInput, "InvalidInput", msg.to_string())
}

/// A failure with the kernel code the .NET side reads ("EmptyResult" is the trait's Empty).
struct Fail;
impl Fail {
    fn new(kernel_code: &str, msg: impl Into<String>) -> KernelError {
        match kernel_code {
            "EmptyResult" => code(ErrorCode::Empty, "Empty", msg.into()),
            c => code(ErrorCode::Failed, c, msg.into()),
        }
    }
}

fn json<T: serde::Serialize + ?Sized>(v: &T) -> R<String> {
    serde_json::to_string(v).map_err(|e| code(ErrorCode::Failed, "Serialize", e.to_string()))
}

// ============================================================================ result types

/// OCCT's `GeomAbs_SurfaceType` numbering (every value listed, some never produced).
#[allow(dead_code)]
#[repr(i32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfaceType {
    Plane = 0,
    Cylinder = 1,
    Cone = 2,
    Sphere = 3,
    Torus = 4,
    Bezier = 5,
    BSpline = 6,
    Revolution = 7,
    Extrusion = 8,
    Offset = 9,
    Other = 10,
}

/// OCCT's `GeomAbs_CurveType` numbering (every value listed, some never produced).
#[allow(dead_code)]
#[repr(i32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurveType {
    Line = 0,
    Circle = 1,
    Ellipse = 2,
    Hyperbola = 3,
    Parabola = 4,
    Bezier = 5,
    BSpline = 6,
    Offset = 7,
    Other = 8,
}

/// One face of the face map (`occt_face_info`, index 0-based). 160 bytes.
///
/// `normal` is the outward unit normal at an interior point of the trimmed face (the shim's was
/// at the parameter rectangle's middle, which can lie in a hole). `umin..vmax` are the face's
/// parameter bounds in OCCT's conventions for analytic surfaces, so code written against
/// `BRepTools::UVBounds` reads them alike: a plane's coordinates along its x and y; a cylinder's
/// angle and height along its axis from `axis_location`; a cone's angle and SLANT distance
/// (axial / cos(semi-angle)); a sphere's longitude and latitude; a torus's two angles, v from
/// the outer equator. Free-form faces give their own parameter rectangle.
/// Analytic fields are zero where they do not exist: `radius` is the cylinder or sphere radius,
/// the cone's radius at `axis_location`, the torus's major radius; `radius_minor` the torus's
/// minor radius or the cone's semi-angle (radians). A sphere's `axis_direction` is zero, as the
/// shim's; a plane's axis is its surface normal (not necessarily outward).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ScFaceInfo {
    pub index: i32,
    pub surface_type: i32,
    pub area: f64,
    pub centroid: [f64; 3],
    pub normal: [f64; 3],
    pub umin: f64,
    pub umax: f64,
    pub vmin: f64,
    pub vmax: f64,
    pub radius: f64,
    pub radius_minor: f64,
    pub axis_location: [f64; 3],
    pub axis_direction: [f64; 3],
}

/// One edge (`occt_edge_info`): its index, curve type and exact length. 16 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ScEdgeInfo {
    pub index: i32,
    pub curve_type: i32,
    pub length: f64,
}

/// One face's slice of the face-edge map (`occt_face_edge_range`). 24 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ScFaceEdgeRange {
    pub face_index: i32,
    pub edge_start: i32,
    pub edge_count: i32,
    pub reserved: i32,
    pub perimeter: f64,
}

/// One cylindrical face, characterised (`occt_bore`). 80 bytes.
///
/// `height` is du·dv/2π over the face's parameter bounds (area / 2πr, the shim's), the wall's
/// depth for a wall that closes round its axis. `on_axis` is the middle of the wall's extent on
/// the axis. `is_hole`: the outward normal points toward the axis. `through`: the wall spans the
/// body's extent along its axis (within 0.51 mm, the shim's test). `full`: the wall closes round
/// the axis (a seam, or a full turn of angle); two half walls of one hole each read 0.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ScBore {
    pub face_index: i32,
    pub is_hole: i32,
    pub through: i32,
    pub full: i32,
    pub radius: f64,
    pub height: f64,
    pub axis: [f64; 3],
    pub on_axis: [f64; 3],
}

/// An edge whose face count is not 2 (`occt_topo_defect`): 1 open, 3+ non-manifold. 32 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ScTopoDefect {
    pub edge_index: i32,
    pub face_count: i32,
    pub at: [f64; 3],
}

/// Section properties at a plane (`occt_section_props_t`), about the section's centroid, plus
/// the centroid itself. i1 <= i2 are the principal second moments, c1/c2 the extreme fibre
/// distances paired with them (c1 across the weak axis), z1 = i1/c1, z2 = i2/c2. 88 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ScSectionProps {
    pub area: f64,
    pub i1: f64,
    pub i2: f64,
    pub polar: f64,
    pub c1: f64,
    pub c2: f64,
    pub z1: f64,
    pub z2: f64,
    pub centroid: [f64; 3],
}

/// One face's slice of a mesh (`occt_face_range`). 20 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ScFaceRange {
    pub face_index: u32,
    pub vertex_start: u32,
    pub vertex_count: u32,
    pub triangle_start: u32,
    pub triangle_count: u32,
}

/// One ray's nearest hit (`occt_ray_hit`). 64 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ScRayHit {
    pub distance: f64,
    pub point: [f64; 3],
    pub normal: [f64; 3],
    pub face_index: i32,
    pub hit: i32,
}

/// How much of one face is seen from a direction (`occt_face_visibility`). 24 bytes.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ScFaceVisibility {
    pub face_index: i32,
    pub samples: i32,
    pub visible: f64,
    pub facing: f64,
}

// ============================================================================ small vector math

type V = [f64; 3];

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
fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: V) -> Option<V> {
    let n = norm(a);
    (n.is_finite() && n > 1e-300).then(|| scale(a, 1.0 / n))
}

/// Two unit vectors completing `n` to a right-handed frame.
fn basis(n: V) -> (V, V) {
    let a = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let e1 = unit(sub(a, scale(n, dot(a, n)))).unwrap_or([1.0, 0.0, 0.0]);
    (e1, cross(n, e1))
}

/// A cone whose half-angle is zero (within this, in radians) is a cylinder: the kernel builds a constant-radius
/// round between two planes as such a cone, and callers (OCCT's readers among them) know it as a cylinder.
const CONE_IS_CYLINDER: f64 = 1e-12;

/// The frame and radius of a cylindrical surface: a cylinder, or a cone of zero half-angle.
fn cylinder_of(s: &RSurface) -> Option<(&solidcore_record::brep::Frame, f64)> {
    match s {
        RSurface::Cylinder { frame, radius } => Some((frame, *radius)),
        RSurface::Cone { frame, half_angle, radius_at_origin } if half_angle.abs() <= CONE_IS_CYLINDER => {
            Some((frame, *radius_at_origin))
        }
        _ => None,
    }
}

/// Origin and unit z of a record frame.
fn frame_axis(f: &solidcore_record::brep::Frame) -> (V, V) {
    (f.origin, unit(cross(f.x_axis, f.y_axis)).unwrap_or([0.0, 0.0, 1.0]))
}

// ============================================================================ the record, read once

/// The body's record and order from one `to_record` call (so both number the same B-rep), the one the
/// body keeps ([`ScBody::record`]).
fn record_of(s: &ScBody) -> R<Arc<(Rec, Order)>> {
    s.record()
}

/// Each edge of `face`'s loops once, in first-use order, with how many times the face uses it.
fn face_edges(f: &RFace) -> Vec<(usize, usize)> {
    let mut out: Vec<(usize, usize)> = Vec::new();
    for l in &f.loops {
        if let RLoop::Edges { edges } = l {
            for u in edges {
                let e = u.edge as usize;
                match out.iter_mut().find(|(x, _)| *x == e) {
                    Some((_, n)) => *n += 1,
                    None => out.push((e, 1)),
                }
            }
        }
    }
    out
}

fn surface_type(s: &RSurface) -> SurfaceType {
    if cylinder_of(s).is_some() {
        return SurfaceType::Cylinder;
    }
    match s {
        RSurface::Plane { .. } | RSurface::PlaneThrough { .. } => SurfaceType::Plane,
        RSurface::Cylinder { .. } => SurfaceType::Cylinder,
        RSurface::Cone { .. } => SurfaceType::Cone,
        // a ball patch is a rational patch the record says lies on its sphere
        RSurface::Sphere { .. } | RSurface::BallPatch { .. } => SurfaceType::Sphere,
        RSurface::Torus { .. } => SurfaceType::Torus,
        RSurface::Spline { .. } | RSurface::RationalSpline { .. } => SurfaceType::BSpline,
        RSurface::PlacedRevolution { .. } => SurfaceType::Revolution,
        // a blend or a screw sweep is held as its certified NURBS net: OCCT reads that net
        RSurface::Blend { .. } | RSurface::Sweep { .. } => SurfaceType::BSpline,
    }
}

fn curve_type(c: &RCurve) -> CurveType {
    match c {
        RCurve::Line { .. } => CurveType::Line,
        RCurve::Circle { .. } => CurveType::Circle,
        RCurve::Ellipse { .. } => CurveType::Ellipse,
        RCurve::Polyline { .. } | RCurve::Spline { .. } | RCurve::RationalSpline { .. } => CurveType::BSpline,
        RCurve::SurfaceIntersection { .. } => CurveType::Other,
    }
}

/// A plane's OCCT frame: origin, unit x, unit y (n × x), from the record's (possibly unscaled)
/// axes.
fn plane_frame(s: &RSurface) -> Option<(V, V, V, V, V)> {
    let (o, u, v) = match s {
        RSurface::Plane { origin, u_axis, v_axis } => (*origin, *u_axis, *v_axis),
        RSurface::PlaneThrough { origin, u_point, v_point } => (*origin, sub(*u_point, *origin), sub(*v_point, *origin)),
        _ => return None,
    };
    let x = unit(u)?;
    let n = unit(cross(u, v))?;
    Some((o, x, cross(n, x), u, v))
}

/// The face's parameter rectangle held to its loops: the `domain`, tightened in each parameter
/// by the hull of its pcurves' control points (a spline lies in its control points' hull).
/// Ported from SolidCraft's `frame_extent` (solidcore/crates/solidcore/src/eval/hole_stacks.rs,
/// MIT OR Apache-2.0), there for v alone.
fn tight_domain(f: &RFace) -> [[f64; 2]; 2] {
    let mut out = f.domain;
    for (k, slot) in out.iter_mut().enumerate() {
        let [d0, d1] = f.domain[k];
        let (mut lo, mut hi, mut whole) = (f64::INFINITY, f64::NEG_INFINITY, true);
        for l in &f.loops {
            let RLoop::Edges { edges } = l else { continue };
            for u in edges {
                let vals: Vec<Option<f64>> = match &*u.pcurve {
                    Curve2::Spline { points, .. } => points.iter().map(|p| Some(p[k])).collect(),
                    Curve2::RationalSpline { homogeneous, .. } => {
                        homogeneous.iter().map(|h| (h[2].is_finite() && h[2] > 0.0).then(|| h[k] / h[2])).collect()
                    }
                };
                for x in vals {
                    match x {
                        Some(x) if x.is_finite() => {
                            let x = x.clamp(d0.min(d1), d1.max(d0));
                            lo = lo.min(x);
                            hi = hi.max(x);
                        }
                        _ => whole = false,
                    }
                }
            }
        }
        if whole && lo < hi {
            *slot = [d0.max(lo), d1.min(hi)];
        }
    }
    out
}

/// The angle of (a, b) about an axis, NaN on the axis itself (a pole or an apex has none).
fn angle_of(a: f64, b: f64, scale: f64) -> f64 {
    if a.hypot(b) <= 1e-9 * scale.max(1.0) {
        f64::NAN
    } else {
        b.atan2(a)
    }
}

/// OCCT-convention (u, v) of point `p` on an analytic surface, and which of them are angles.
/// An angle is NaN where the point has none (on the axis).
fn analytic_uv(s: &RSurface, p: V) -> Option<([f64; 2], [bool; 2])> {
    let polar = |f: &solidcore_record::brep::Frame| {
        let (o, z) = frame_axis(f);
        let d = sub(p, o);
        let x = unit(f.x_axis).unwrap_or([1.0, 0.0, 0.0]);
        let y = cross(z, x);
        (d, x, y, z)
    };
    match s {
        RSurface::Cylinder { frame, radius } => {
            let (d, x, y, z) = polar(frame);
            Some(([angle_of(dot(d, x), dot(d, y), *radius), dot(d, z)], [true, false]))
        }
        RSurface::Cone { frame, half_angle, radius_at_origin } => {
            let (d, x, y, z) = polar(frame);
            Some(([angle_of(dot(d, x), dot(d, y), *radius_at_origin), dot(d, z) / half_angle.cos()], [true, false]))
        }
        RSurface::Sphere { frame, radius } => {
            let (d, x, y, z) = polar(frame);
            let r = norm(d).max(1e-300);
            Some(([angle_of(dot(d, x), dot(d, y), *radius), (dot(d, z) / r).clamp(-1.0, 1.0).asin()], [true, false]))
        }
        RSurface::BallPatch { center, radius } => {
            let d = sub(p, *center);
            Some(([angle_of(d[0], d[1], *radius), (d[2] / radius.max(1e-300)).clamp(-1.0, 1.0).asin()], [true, false]))
        }
        RSurface::Torus { frame, major_radius, .. } => {
            let (d, x, y, z) = polar(frame);
            let (a, b) = (dot(d, x), dot(d, y));
            let rho = (a * a + b * b).sqrt();
            Some(([b.atan2(a), dot(d, z).atan2(rho - major_radius)], [true, true]))
        }
        RSurface::Plane { .. } | RSurface::PlaneThrough { .. } => {
            let (o, x, y, _, _) = plane_frame(s)?;
            let d = sub(p, o);
            Some(([dot(d, x), dot(d, y)], [false, false]))
        }
        _ => None,
    }
}

/// The range of angles `a` (radians) cover: the circle less its largest gap, starting in
/// [0, 2π). `full` forces the whole turn.
fn angle_range(a: &mut [f64], full: bool) -> [f64; 2] {
    if a.is_empty() {
        return [0.0, TAU];
    }
    if full {
        return [0.0, TAU];
    }
    for x in a.iter_mut() {
        *x = x.rem_euclid(TAU);
    }
    a.sort_by(f64::total_cmp);
    let n = a.len();
    let (mut gap, mut at) = (a[0] + TAU - a[n - 1], 0usize);
    for i in 1..n {
        if a[i] - a[i - 1] > gap {
            gap = a[i] - a[i - 1];
            at = i;
        }
    }
    let start = a[at];
    [start, start + (TAU - gap)]
}

/// The face's parameter bounds in OCCT's conventions (see [`ScFaceInfo`]). `samples` are the
/// body's edge samples, needed only for an analytic face held on its NURBS form.
fn occt_uv(f: &RFace, samples: Option<&[Vec<V>]>) -> [f64; 4] {
    let flat = |d: [[f64; 2]; 2]| [d[0][0], d[0][1], d[1][0], d[1][1]];
    let analytic = !matches!(
        f.surface,
        RSurface::Spline { .. } | RSurface::RationalSpline { .. } | RSurface::PlacedRevolution { .. } | RSurface::Blend { .. } | RSurface::Sweep { .. }
    );
    if !analytic {
        return flat(f.domain);
    }
    if f.nurbs.is_none() && !matches!(f.surface, RSurface::BallPatch { .. }) {
        let d = tight_domain(f);
        return match &f.surface {
            RSurface::Cone { half_angle, .. } => {
                let c = half_angle.cos();
                let (a, b) = (d[1][0] / c, d[1][1] / c);
                [d[0][0], d[0][1], a.min(b), a.max(b)]
            }
            RSurface::Torus { tube_start, .. } => [d[0][0], d[0][1], d[1][0] + tube_start, d[1][1] + tube_start],
            RSurface::Plane { .. } | RSurface::PlaneThrough { .. } => {
                let Some((_, x, y, u, v)) = plane_frame(&f.surface) else { return flat(d) };
                let mut b = [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY];
                // the rectangle's corners, as offsets from the plane's origin, in its OCCT frame
                for (s, t) in [(d[0][0], d[1][0]), (d[0][1], d[1][0]), (d[0][0], d[1][1]), (d[0][1], d[1][1])] {
                    let q = add(scale(u, s), scale(v, t));
                    let (cu, cv) = (dot(q, x), dot(q, y));
                    b = [b[0].min(cu), b[1].max(cu), b[2].min(cv), b[3].max(cv)];
                }
                b
            }
            _ => flat(d),
        };
    }
    // An analytic face on its NURBS form: read its boundary's points in the analytic parameters.
    let Some(samples) = samples else { return flat(f.domain) };
    let uses = face_edges(f);
    let (mut us, mut vs, mut ang, mut full) = (Vec::new(), Vec::new(), [false, false], [false, false]);
    for &(e, n) in &uses {
        let mut first: Option<[f64; 2]> = None;
        let mut constant = [true, true];
        for p in samples.get(e).map(|v| v.as_slice()).unwrap_or(&[]) {
            if let Some((uv, a)) = analytic_uv(&f.surface, *p) {
                ang = a;
                if uv[1].is_finite() {
                    vs.push(uv[1]);
                }
                if !uv[0].is_finite() {
                    continue; // on the axis: no angle round it
                }
                us.push(uv[0]);
                let f0 = *first.get_or_insert(uv);
                for k in 0..2 {
                    let d = uv[k] - f0[k];
                    let d = if a[k] { (d + PI).rem_euclid(TAU) - PI } else { d };
                    if d.abs() > 1e-7 {
                        constant[k] = false;
                    }
                }
            }
        }
        // a seam (an edge the face uses twice) closes the angle that is constant along it
        if n >= 2 && first.is_some() {
            for k in 0..2 {
                full[k] |= ang[k] && constant[k];
            }
        }
    }
    if us.is_empty() {
        return flat(f.domain);
    }
    let range = |v: &mut Vec<f64>, angular: bool, full: bool| {
        if angular {
            angle_range(v, full)
        } else {
            [v.iter().copied().fold(f64::INFINITY, f64::min), v.iter().copied().fold(f64::NEG_INFINITY, f64::max)]
        }
    };
    let u = range(&mut us, ang[0], full[0]);
    let v = range(&mut vs, ang[1], full[1]);
    [u[0], u[1], v[0], v[1]]
}

/// Edge samples (33 per edge) when some face is an analytic surface held on its NURBS form.
fn samples_if_needed(s: &ScBody, rec: &Rec, order: &Order) -> R<Option<Vec<Vec<V>>>> {
    let needed = rec.faces.iter().any(|f| f.nurbs.is_some() || matches!(f.surface, RSurface::BallPatch { .. }));
    if !needed {
        return Ok(None);
    }
    let fr: Vec<f64> = (0..=32).map(|i| i as f64 / 32.0).collect();
    Ok(Some(ops("edge_samples", s.body.edge_samples(order, &fr))?))
}

/// For each of `faces`, a point inside the trimmed face and the outward unit normal there; None when no
/// sample point of the face has a normal, or the face has material on both sides (the kernel's failure
/// is refused). All faces are read in one kernel session: a session takes a copy of the whole body to put
/// back should it fail, so one a face would copy the body as many times as it has faces.
fn interior_samples(s: &ScBody, order: &Order, faces: &[usize]) -> R<Vec<Option<(V, V)>>> {
    let ids = faces
        .iter()
        .map(|&f| order.faces.get(f).copied().ok_or_else(|| Fail::new("Record", "face reference")))
        .collect::<R<Vec<_>>>()?;
    let mut out = Vec::with_capacity(ids.len());
    ops(
        "face_normal",
        solidcore_ops::session::with_body("mfcad.face_normals", &s.body, |k, b| {
            for f in ids {
                out.push(interior_sample(k, b, f)?);
            }
            Ok(())
        }),
    )?;
    Ok(out)
}

/// One face of [`interior_samples`], as the kernel's `Body::with_trimmed_face` opens it.
fn interior_sample(k: &solidcore::Kernel, b: &mut solidcore::Brep, f: solidcore::FaceId) -> solidcore::Result<Option<(V, V)>> {
    let Some(outward) = outer_use(b, f)? else { return Ok(None) };
    let mut tf = solidcore::topology::face::p4::TrimmedFace::new(k, b, f, outward)?;
    let [[u0, u1], _] = tf.uv_bounds();
    let mut found = None;
    for frac in [0.5, 0.37, 0.63, 0.21, 0.79, 0.07, 0.93] {
        let u = u0 + frac * (u1 - u0);
        let Ok(spans) = tf.v_spans(u) else { continue };
        let Some(best) = spans.iter().max_by(|a, b| (a[1] - a[0]).total_cmp(&(b[1] - b[0]))) else { continue };
        if let Ok(s) = tf.sample([u, 0.5 * (best[0] + best[1])]) {
            let n = [s.normal.x, s.normal.y, s.normal.z];
            if unit(n).is_some() {
                found = Some(([s.point.x, s.point.y, s.point.z], n));
                break;
            }
        }
    }
    k.check_cancelled("trimmed_face")?;
    Ok(found)
}

/// The use of face `f` that faces out of its material (a sheet's upward use), as solidcore-ops picks it
/// (`measure::outer_faceuse`, private there); `None` with material on both sides or without two uses.
fn outer_use(b: &solidcore::Brep, f: solidcore::FaceId) -> solidcore::Result<Option<solidcore::topology::FaceuseId>> {
    use solidcore::mass::integrator::properties::region_material;
    use solidcore::topology::face::p2::{face_side_regions, faceuses};
    let (Some(x), Some(y)) = faceuses(b, f)? else { return Ok(None) };
    let [rx, ry] = face_side_regions(b, f)?;
    let material = |r| match r {
        Some(r) => region_material(b, r),
        None => Ok(false),
    };
    Ok(match (material(rx)?, material(ry)?) {
        (true, false) => Some(y),
        (false, _) => Some(x),
        (true, true) => None,
    })
}

/// The outward normal of a face without an interior sample: at the middle of its first edge used once;
/// None for a face without one. A failed kernel query is refused, never read as "no normal".
fn normal_at_edge(body: &OpsBody, order: &Order, rec: &Rec, face: usize) -> R<Option<V>> {
    let f = rec.faces.get(face).ok_or_else(|| Fail::new("Record", "face reference"))?;
    match face_edges(f).iter().find(|(_, n)| *n == 1) {
        Some(&(e, _)) => Ok(Some(ops("face_normal", body.face_normal_at_edge(order, e, face))?.value)),
        None => Ok(None),
    }
}

// ============================================================================ 1. face map

pub fn face_map(s: &ScBody) -> R<Vec<ScFaceInfo>> {
    let kept = record_of(s)?;
    let (rec, order) = &*kept;
    let samples = samples_if_needed(s, &rec, &order)?;
    // a round the kernel keeps as its blend (its record's NURBS net) that the adapter proves a
    // torus (mfcad-solidcore `ScBody::round_tori`, in record order): reported as that torus, as
    // faber and build123d report it
    let tori = s.round_tori().map_err(|e| Fail::new("FaceMap", e.to_string()))?;
    let all: Vec<usize> = (0..rec.faces.len()).collect();
    // the kernel's `face_centroid` of each face, the body read once
    let centroids = ops("face_map", s.body.face_centroids(order, &all, 1e-7))?;
    let normals = interior_samples(s, order, &all)?;
    let mut out = Vec::with_capacity(rec.faces.len());
    for (((i, f), centroid), normal) in rec.faces.iter().enumerate().zip(centroids).zip(normals) {
        let mut info = ScFaceInfo { index: i as i32, surface_type: surface_type(&f.surface) as i32, ..Default::default() };
        // a face the kernel cannot measure is refused, never reported with NaN
        let c = ops("face_map", centroid)?;
        info.area = c.area;
        info.centroid = c.centroid;
        let n = match normal {
            Some((_, n)) => Some(n),
            None => normal_at_edge(&s.body, order, rec, i)?,
        };
        if let Some(n) = n {
            info.normal = n;
        }
        let [u0, u1, v0, v1] = occt_uv(f, samples.as_deref());
        (info.umin, info.umax, info.vmin, info.vmax) = (u0, u1, v0, v1);
        describe_surface(&f.surface, &mut info);
        if let Some(Some((centre, axis, major, minor))) = tori.get(i) {
            info.surface_type = SurfaceType::Torus as i32;
            (info.axis_location, info.axis_direction) = (*centre, *axis);
            info.radius = *major;
            info.radius_minor = *minor;
        }
        out.push(info);
    }
    Ok(out)
}

fn describe_surface(s: &RSurface, info: &mut ScFaceInfo) {
    if let Some((frame, radius)) = cylinder_of(s) {
        (info.axis_location, info.axis_direction) = frame_axis(frame);
        info.radius = radius;
        return;
    }
    match s {
        RSurface::Plane { .. } | RSurface::PlaneThrough { .. } => {
            if let Some((o, x, y, _, _)) = plane_frame(s) {
                info.axis_location = o;
                info.axis_direction = cross(x, y);
            }
        }
        RSurface::Cylinder { frame, radius } => {
            (info.axis_location, info.axis_direction) = frame_axis(frame);
            info.radius = *radius;
        }
        RSurface::Cone { frame, radius_at_origin, half_angle } => {
            (info.axis_location, info.axis_direction) = frame_axis(frame);
            info.radius = *radius_at_origin;
            info.radius_minor = *half_angle;
        }
        RSurface::Sphere { frame, radius } => {
            info.axis_location = frame.origin;
            info.radius = *radius;
        }
        RSurface::BallPatch { center, radius } => {
            info.axis_location = *center;
            info.radius = *radius;
        }
        RSurface::Torus { frame, major_radius, minor_radius, .. } => {
            (info.axis_location, info.axis_direction) = frame_axis(frame);
            info.radius = *major_radius;
            info.radius_minor = *minor_radius;
        }
        _ => {}
    }
}

// ============================================================================ 2. edge maps

fn edge_infos(s: &ScBody, rec: &Rec, order: &Order) -> R<Vec<ScEdgeInfo>> {
    rec.edges
        .iter()
        .enumerate()
        .map(|(i, e)| {
            let length = ops("edge_length", s.body.edge_length(order, i, 1e-9))?;
            Ok(ScEdgeInfo { index: i as i32, curve_type: curve_type(&e.curve) as i32, length })
        })
        .collect()
}

pub fn edge_map(s: &ScBody) -> R<Vec<ScEdgeInfo>> {
    let kept = record_of(s)?;
    let (rec, order) = &*kept;
    edge_infos(s, &rec, &order)
}

/// Per face its distinct edges (a seam once), each edge's length computed once.
pub fn face_edge_map(s: &ScBody) -> R<(Vec<ScEdgeInfo>, Vec<ScFaceEdgeRange>)> {
    let kept = record_of(s)?;
    let (rec, order) = &*kept;
    let all = edge_infos(s, &rec, &order)?;
    let (mut edges, mut ranges) = (Vec::new(), Vec::with_capacity(rec.faces.len()));
    for (fi, f) in rec.faces.iter().enumerate() {
        let start = edges.len();
        let mut perimeter = 0.0;
        for (e, _) in face_edges(f) {
            let info = *all.get(e).ok_or_else(|| bad("face uses an edge the record lacks"))?;
            perimeter += info.length;
            edges.push(info);
        }
        ranges.push(ScFaceEdgeRange {
            face_index: fi as i32,
            edge_start: start as i32,
            edge_count: (edges.len() - start) as i32,
            reserved: 0,
            perimeter,
        });
    }
    Ok((edges, ranges))
}

// ============================================================================ 3. bores

/// Cylindrical faces with a diameter in [min_d, max_d] (`occt_bores`), the first `budget` faces
/// scanned (0 = all). Returns the bores and the faces scanned.
pub fn bores(s: &ScBody, min_d: f64, max_d: f64, budget: usize) -> R<(Vec<ScBore>, usize)> {
    if !(min_d >= 0.0 && max_d > min_d) {
        return Err(bad("bores: the diameter range is inverted or negative"));
    }
    let kept = record_of(s)?;
    let (rec, order) = &*kept;
    let (lo, hi) = s.bounds()?;
    let scanned = if budget > 0 && budget < rec.faces.len() { budget } else { rec.faces.len() };
    let needs_samples = rec.faces[..scanned].iter().any(|f| f.nurbs.is_some() && cylinder_of(&f.surface).is_some());
    let samples = if needs_samples {
        let fr: Vec<f64> = (0..=32).map(|i| i as f64 / 32.0).collect();
        Some(ops("edge_samples", s.body.edge_samples(&order, &fr))?)
    } else {
        None
    };
    let mut walls = Vec::new();
    for (i, f) in rec.faces.iter().enumerate().take(scanned) {
        let Some((frame, radius)) = cylinder_of(&f.surface) else { continue };
        let d = 2.0 * radius;
        if d >= min_d && d <= max_d {
            walls.push((i, f, frame, radius));
        }
    }
    let insides = interior_samples(s, order, &walls.iter().map(|w| w.0).collect::<Vec<_>>())?;
    let mut out = Vec::with_capacity(walls.len());
    for ((i, f, frame, radius), inside) in walls.into_iter().zip(insides) {
        let (o, z) = frame_axis(frame);
        let [u0, u1, v0, v1] = occt_uv(f, samples.as_deref());
        let (du, dv) = ((u1 - u0).abs(), (v1 - v0).abs());
        let height = du * dv / TAU;
        let full = face_edges(f).iter().any(|&(_, n)| n >= 2) || du >= TAU - 1e-9;
        // The outward normal at a wall point against the radial direction there: on a hole it
        // points toward the axis.
        let is_hole = match inside {
            Some((p, n)) => {
                let w = sub(p, o);
                let radial = sub(w, scale(z, dot(w, z)));
                i32::from(norm(radial) > 1e-12 && dot(n, radial) < 0.0)
            }
            None => 0,
        };
        let on_axis = add(o, scale(z, 0.5 * (v0 + v1)));
        let extent = z[0].abs() * (hi[0] - lo[0]) + z[1].abs() * (hi[1] - lo[1]) + z[2].abs() * (hi[2] - lo[2]);
        out.push(ScBore {
            face_index: i as i32,
            is_hole,
            through: i32::from(height >= extent - 0.51),
            full: i32::from(full),
            radius,
            height,
            axis: z,
            on_axis,
        });
    }
    Ok((out, scanned))
}

// ============================================================================ 4. solids and compounds

/// The body's solids: each material region with the voids inside it, as a body of its own.
pub fn solids(s: &ScBody) -> R<Vec<OpsBody>> {
    let kept = record_of(s)?;
    let (rec, _) = &*kept;
    let regions = rec.material_regions();
    if regions.len() == 1 {
        return Ok(vec![ops("solids", s.body.copy())?]);
    }
    regions
        .iter()
        .map(|&r| {
            let part = rec.part(&[r]).map_err(|e| Fail::new("Record", format!("solids: {e}")))?;
            Ok(ops("solids", OpsBody::from_record(&part.brep, false))?.0)
        })
        .collect()
}

/// A record of its own made of `shells` of `rec` (each a list of `rec`'s oriented faces), every
/// face with its edges and vertices, all lying in the infinite region (sheets). Built small (only
/// the items used are copied) and put in canonical order, which works out each edge's uses.
fn sheet_record(rec: &Rec, shells: &[Vec<solidcore_record::brep::OrientedFace>]) -> R<Rec> {
    sub_record(rec, shells, false)
}

/// [`sheet_record`]; with `enclose`, the one shell given (closed) is the outer shell of a material
/// region: the solid it bounds.
fn sub_record(rec: &Rec, shells: &[Vec<solidcore_record::brep::OrientedFace>], enclose: bool) -> R<Rec> {
    use solidcore_record::brep::{OrientedFace, Region, Shell};
    use std::collections::HashMap;
    let mut faces: Vec<RFace> = Vec::new();
    let mut edges: Vec<solidcore_record::brep::Edge> = Vec::new();
    let mut vertices: Vec<solidcore_record::brep::Vertex> = Vec::new();
    let mut emap: HashMap<u32, u32> = HashMap::new();
    let mut vmap: HashMap<u32, u32> = HashMap::new();
    let mut vertex = |v: u32, vertices: &mut Vec<solidcore_record::brep::Vertex>| -> R<u32> {
        if let Some(&n) = vmap.get(&v) {
            return Ok(n);
        }
        let src = rec.vertices.get(v as usize).ok_or_else(|| Fail::new("Record", "vertex reference"))?;
        vertices.push(src.clone());
        let n = (vertices.len() - 1) as u32;
        vmap.insert(v, n);
        Ok(n)
    };
    let mut new_shells = Vec::with_capacity(shells.len());
    for sh in shells {
        let mut ofs = Vec::with_capacity(sh.len());
        for of in sh {
            let mut f = rec.faces.get(of.face as usize).ok_or_else(|| Fail::new("Record", "face reference"))?.clone();
            for l in &mut f.loops {
                match l {
                    RLoop::Edges { edges: uses } => {
                        for u in uses.iter_mut() {
                            let n = match emap.get(&u.edge) {
                                Some(&n) => n,
                                None => {
                                    let mut e = rec.edges.get(u.edge as usize).ok_or_else(|| Fail::new("Record", "edge reference"))?.clone();
                                    e.vertices = [vertex(e.vertices[0], &mut vertices)?, vertex(e.vertices[1], &mut vertices)?];
                                    e.uses.clear();
                                    edges.push(e);
                                    let n = (edges.len() - 1) as u32;
                                    emap.insert(u.edge, n);
                                    n
                                }
                            };
                            u.edge = n;
                        }
                    }
                    RLoop::Vertex { vertex: v } => *v = vertex(*v, &mut vertices)?,
                }
            }
            faces.push(f);
            ofs.push(OrientedFace { face: (faces.len() - 1) as u32, forward: of.forward });
        }
        new_shells.push(Shell::Faces { faces: ofs, wires: Vec::new() });
    }
    let brep = Rec {
        version: rec.version,
        tolerance: rec.tolerance,
        regions: if enclose {
            vec![Region { shells: vec![0], void: false }, Region { shells: vec![0], void: false }]
        } else {
            vec![Region { shells: (0..new_shells.len() as u32).collect(), void: false }]
        },
        shells: new_shells,
        faces,
        edges,
        vertices,
    };
    brep.canonical().map(|p| p.brep).map_err(|e| Fail::new("Record", format!("sheet: {e}")))
}

/// Each face of the body as a sheet body of its own (`TopExp` faces as shapes), in record order,
/// oriented as the body uses it (a solid's faces keep their outward normals).
pub fn face_sheets(s: &ScBody) -> R<Vec<OpsBody>> {
    let kept = record_of(s)?;
    let (rec, _) = &*kept;
    let mut side: Vec<Option<bool>> = vec![None; rec.faces.len()];
    for sh in &rec.shells {
        if let solidcore_record::brep::Shell::Faces { faces, .. } = sh {
            for of in faces {
                if let Some(x) = side.get_mut(of.face as usize) {
                    x.get_or_insert(of.forward);
                }
            }
        }
    }
    (0..rec.faces.len())
        .map(|i| {
            let of = solidcore_record::brep::OrientedFace { face: i as u32, forward: side[i].unwrap_or(true) };
            let r = sheet_record(&rec, &[vec![of]])?;
            Ok(ops("face_sheets", OpsBody::from_record(&r, false))?.0)
        })
        .collect()
}

/// How many face shells the body has and how many edge loops its faces have (OCCT's shells and wires).
/// Wire and vertex shells and loops that are one vertex are not counted.
pub fn shell_and_loop_counts(s: &ScBody) -> R<[u32; 2]> {
    let kept = record_of(s)?;
    let rec = &kept.0;
    let shells = rec.shells.iter().filter(|sh| matches!(sh, solidcore_record::brep::Shell::Faces { .. })).count();
    let loops = rec.faces.iter().flat_map(|f| &f.loops).filter(|l| matches!(l, RLoop::Edges { .. })).count();
    Ok([shells as u32, loops as u32])
}

/// Each face shell of the body as a body of its own, in record shell order (a solid with a cavity
/// has two). An open shell is a sheet. A closed shell is the solid it bounds, its faces oriented
/// out of that solid (a cavity's wall is turned inside out: the cavity filled), because the record
/// has no closed shell that bounds nothing. Wire and vertex shells are left out.
pub fn shell_sheets(s: &ScBody) -> R<Vec<OpsBody>> {
    let kept = record_of(s)?;
    let (rec, _) = &*kept;
    // the bounded region each closed shell is the outer shell of
    let mut encloses: Vec<Option<usize>> = vec![None; rec.shells.len()];
    for (r, region) in rec.regions.iter().enumerate().skip(1) {
        if let Some(&first) = region.shells.first() {
            if let Some(e) = encloses.get_mut(first as usize) {
                *e = Some(r);
            }
        }
    }
    // a solid of one shell and nothing else is the solid its shell bounds
    if let ([solidcore_record::brep::Shell::Faces { faces, .. }], [Some(region)]) = (rec.shells.as_slice(), encloses.as_slice()) {
        if !faces.is_empty() && !rec.regions[*region].void {
            return Ok(vec![ops("shell_sheets", s.body.copy())?]);
        }
    }
    rec.shells
        .iter()
        .enumerate()
        .filter_map(|(i, sh)| match sh {
            solidcore_record::brep::Shell::Faces { faces, .. } if !faces.is_empty() => Some((i, faces.clone())),
            _ => None,
        })
        .map(|(i, mut faces)| {
            let r = match encloses[i] {
                None => sheet_record(&rec, &[faces])?,
                Some(region) => {
                    if rec.regions[region].void {
                        for f in &mut faces {
                            f.forward = !f.forward;
                        }
                    }
                    sub_record(&rec, &[faces], true)?
                }
            };
            Ok(ops("shell_sheets", OpsBody::from_record(&r, false))?.0)
        })
        .collect()
}

// ============================================================================ 5. topology defects

/// Edges used by a face count other than 2 (a seam's two uses on one face count 2, as OCCT's
/// ancestor map counts them); wire edges (no face) are not listed. Returns the defects, the
/// open and the non-manifold totals.
pub fn defects(s: &ScBody) -> R<(Vec<ScTopoDefect>, u32, u32)> {
    let kept = record_of(s)?;
    let (rec, order) = &*kept;
    let (mut out, mut open, mut nonmanifold) = (Vec::new(), 0u32, 0u32);
    for (i, e) in rec.edges.iter().enumerate() {
        let n = e.uses.len();
        if n == 0 || n == 2 {
            continue;
        }
        if n == 1 {
            open += 1;
        } else {
            nonmanifold += 1;
        }
        let at = ops("topo_defects", s.body.edge_middle(&order, i))?;
        out.push(ScTopoDefect { edge_index: i as i32, face_count: n as i32, at });
    }
    Ok((out, open, nonmanifold))
}

// ============================================================================ 6. section properties

/// Area moments of a region: ∫1, ∫x, ∫y, ∫x², ∫y², ∫xy (signed by orientation).
#[derive(Clone, Copy, Debug, Default)]
struct Moments {
    a: f64,
    sx: f64,
    sy: f64,
    xx: f64,
    yy: f64,
    xy: f64,
}

impl Moments {
    fn add(&mut self, o: Moments) {
        self.a += o.a;
        self.sx += o.sx;
        self.sy += o.sy;
        self.xx += o.xx;
        self.yy += o.yy;
        self.xy += o.xy;
    }
    fn scaled(self, k: f64) -> Moments {
        Moments { a: self.a * k, sx: self.sx * k, sy: self.sy * k, xx: self.xx * k, yy: self.yy * k, xy: self.xy * k }
    }
}

/// Green's theorem integrands at a boundary point (x, y) moving by (dx, dy):
/// A = ∮x dy, ∫x = ∮x²/2 dy, ∫y = −∮y²/2 dx, ∫x² = ∮x³/3 dy, ∫y² = −∮y³/3 dx, ∫xy = ∮x²y/2 dy.
fn green_at(x: f64, y: f64, dx: f64, dy: f64) -> Moments {
    Moments {
        a: x * dy,
        sx: 0.5 * x * x * dy,
        sy: -0.5 * y * y * dx,
        xx: x * x * x * dy / 3.0,
        yy: -y * y * y * dx / 3.0,
        xy: 0.5 * x * x * y * dy,
    }
}

/// Green's line integrals along the segment p → q: cubic integrands, so 3-point Gauss is exact.
fn green_line(p: RV2, q: RV2) -> Moments {
    const T: [f64; 3] = [-0.774_596_669_241_483_4, 0.0, 0.774_596_669_241_483_4];
    const W: [f64; 3] = [5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0];
    let (dx, dy) = (q.x - p.x, q.y - p.y);
    let mut m = Moments::default();
    for k in 0..3 {
        let t = 0.5 * (T[k] + 1.0);
        m.add(green_at(p.x + t * dx, p.y + t * dy, dx, dy).scaled(0.5 * W[k]));
    }
    m
}

/// The moments of the circular sector at `c` of radius `r` from angle `t0` sweeping `s` (signed
/// by `s`), in closed form.
fn sector(c: RV2, r: f64, t0: f64, s: f64) -> Moments {
    let t1 = t0 + s;
    let a = 0.5 * r * r * s;
    let r3 = r * r * r / 3.0;
    let lx = r3 * (t1.sin() - t0.sin());
    let ly = -r3 * (t1.cos() - t0.cos());
    let r4 = r * r * r * r / 8.0;
    let s2 = 0.5 * ((2.0 * t1).sin() - (2.0 * t0).sin());
    let lxx = r4 * (s + s2);
    let lyy = r4 * (s - s2);
    let lxy = r4 * (t1.sin().powi(2) - t0.sin().powi(2));
    Moments {
        a,
        sx: c.x * a + lx,
        sy: c.y * a + ly,
        xx: c.x * c.x * a + 2.0 * c.x * lx + lxx,
        yy: c.y * c.y * a + 2.0 * c.y * ly + lyy,
        xy: c.x * c.y * a + c.x * ly + c.y * lx + lxy,
    }
}

fn arc_point(c: RV2, r: f64, t: f64) -> RV2 {
    RV2 { x: c.x + r * t.cos(), y: c.y + r * t.sin() }
}

/// Point and derivative of a Bézier of `pts` at t (de Casteljau).
fn bezier(pts: &[RV2], t: f64) -> (RV2, RV2) {
    let n = pts.len() - 1;
    let mut w: Vec<RV2> = pts.to_vec();
    let mut d = RV2::default();
    for level in (1..=n).rev() {
        if level == 1 {
            d = RV2 { x: n as f64 * (w[1].x - w[0].x), y: n as f64 * (w[1].y - w[0].y) };
        }
        for i in 0..level {
            w[i] = RV2 { x: w[i].x + t * (w[i + 1].x - w[i].x), y: w[i].y + t * (w[i + 1].y - w[i].y) };
        }
    }
    (w[0], d)
}

/// Point and derivative of a free-form segment at t in [0, 1].
fn seg_eval(s: &Seg2, t: f64) -> (RV2, RV2) {
    match s {
        Seg2::Line { a, b } => (RV2 { x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y) }, RV2 { x: b.x - a.x, y: b.y - a.y }),
        Seg2::Arc { center, radius, start, sweep } => {
            let th = start + t * sweep;
            (arc_point(*center, *radius, th), RV2 { x: -radius * th.sin() * sweep, y: radius * th.cos() * sweep })
        }
        Seg2::Cubic { p0, p1, p2, p3 } => bezier(&[*p0, *p1, *p2, *p3], t),
        Seg2::Bezier { n, p } => bezier(&p[..=(*n as usize).min(p.len() - 1)], t),
        Seg2::Conic { a, apex, b, w } => {
            let (b0, b1, b2) = ((1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t), t * t);
            let (d0, d1, d2) = (-2.0 * (1.0 - t), 2.0 - 4.0 * t, 2.0 * t);
            let den = b0 + b1 * w + b2;
            let dden = d0 + d1 * w + d2;
            let nx = b0 * a.x + b1 * w * apex.x + b2 * b.x;
            let ny = b0 * a.y + b1 * w * apex.y + b2 * b.y;
            let dnx = d0 * a.x + d1 * w * apex.x + d2 * b.x;
            let dny = d0 * a.y + d1 * w * apex.y + d2 * b.y;
            (
                RV2 { x: nx / den, y: ny / den },
                RV2 { x: (dnx * den - nx * dden) / (den * den), y: (dny * den - ny * dden) / (den * den) },
            )
        }
    }
}

/// Green's line integrals along one segment: lines and arcs in closed form, free-form segments
/// by 10-point Gauss on 16 pieces (exact for the polynomial pieces up to degree 4).
fn green_seg(s: &Seg2) -> Moments {
    match s {
        Seg2::Line { a, b } => green_line(*a, *b),
        Seg2::Arc { center, radius, start, sweep } => {
            // the arc is the sector (centre → start → arc → end → centre) less its two radii
            let p = arc_point(*center, *radius, *start);
            let q = arc_point(*center, *radius, start + sweep);
            let mut m = sector(*center, *radius, *start, *sweep);
            m.add(green_line(p, *center));
            m.add(green_line(*center, q));
            m
        }
        _ => {
            const X: [f64; 5] = [0.148_874_338_981_631_2, 0.433_395_394_129_247_2, 0.679_409_568_299_024_4, 0.865_063_366_688_984_5, 0.973_906_528_517_171_7];
            const W: [f64; 5] = [0.295_524_224_714_752_9, 0.269_266_719_309_996_3, 0.219_086_362_515_982, 0.149_451_349_150_580_6, 0.066_671_344_308_688_1];
            const PIECES: usize = 16;
            let mut m = Moments::default();
            for k in 0..PIECES {
                let (a, b) = (k as f64 / PIECES as f64, (k + 1) as f64 / PIECES as f64);
                let (mid, half) = (0.5 * (a + b), 0.5 * (b - a));
                for i in 0..5 {
                    for sign in [-1.0, 1.0] {
                        let t = mid + sign * half * X[i];
                        let (p, d) = seg_eval(s, t);
                        m.add(green_at(p.x, p.y, d.x, d.y).scaled(half * W[i]));
                    }
                }
            }
            m
        }
    }
}

/// The farthest a segment reaches along unit direction `d` (in plane coordinates relative to
/// `c`), both ways: (min, max) of (p − c)·d.
fn seg_reach(s: &Seg2, c: RV2, d: RV2) -> (f64, f64) {
    let along = |p: RV2| (p.x - c.x) * d.x + (p.y - c.y) * d.y;
    let mut pts = Vec::new();
    match s {
        Seg2::Line { a, b } => pts.extend([*a, *b]),
        Seg2::Arc { center, radius, start, sweep } => {
            pts.push(arc_point(*center, *radius, *start));
            pts.push(arc_point(*center, *radius, start + sweep));
            // the extremes along d are at angle atan2(d) and its opposite, where the sweep has them
            let base = d.y.atan2(d.x);
            let (lo, hi) = if *sweep >= 0.0 { (*start, start + sweep) } else { (start + sweep, *start) };
            for t in [base, base + PI] {
                let k = ((lo - t) / TAU).ceil();
                let tt = t + k * TAU;
                if tt <= hi {
                    pts.push(arc_point(*center, *radius, tt));
                }
            }
        }
        _ => {
            for i in 0..=256 {
                pts.push(seg_eval(s, i as f64 / 256.0).0);
            }
        }
    }
    pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(along(*p)), hi.max(along(*p))))
}

/// Exact section properties at the plane through `point` normal to `axis` (`occt_section_props`).
pub fn section_props(s: &ScBody, point: V, axis: V) -> R<ScSectionProps> {
    let n = unit(axis).ok_or_else(|| bad("section axis is a zero vector"))?;
    let (e1, e2) = basis(n);
    let rv = |v: V| RV3::new(v[0], v[1], v[2]);
    let plane = RPlane { origin: rv(point), x: rv(e1), y: rv(e2) };
    let regions = ops("section_props", solidcore_ops::prism::plane_section_regions(&s.body, &plane, 1e-7))?;
    if regions.is_empty() {
        return Err(Fail::new("EmptyResult", "section: the plane misses the body"));
    }
    let mut m = Moments::default();
    for r in &regions {
        for (k, lp) in r.loops().enumerate() {
            let mut lm = Moments::default();
            for seg in &lp.segs {
                lm.add(green_seg(seg));
            }
            // the outer loop adds material, a hole removes it, whichever way round each runs
            let want = if k == 0 { 1.0 } else { -1.0 };
            let sign = if lm.a * want >= 0.0 { 1.0 } else { -1.0 };
            m.add(lm.scaled(sign));
        }
    }
    if !(m.a.is_finite() && m.a > 0.0) {
        return Err(Fail::new("EmptyResult", "section: no area"));
    }
    let (cx, cy) = (m.sx / m.a, m.sy / m.a);
    // about the centroid: m11 bends about e1 (∫v²), m22 about e2 (∫u²), m12 the tensor's product
    let m11 = m.yy - m.a * cy * cy;
    let m22 = m.xx - m.a * cx * cx;
    let m12 = -(m.xy - m.a * cx * cy);
    let mean = 0.5 * (m11 + m22);
    let half = 0.5 * (m11 - m22);
    let spread = (half * half + m12 * m12).sqrt();
    let (i1, i2) = (mean - spread, mean + spread);
    // the weak axis (the eigenvector of i1), and the strong one across it
    let mut weak = RV2 { x: 1.0, y: 0.0 };
    if m12.abs() > 1e-12 * mean.abs().max(1.0) {
        let (vx, vy) = (m12, i1 - m11);
        let l = (vx * vx + vy * vy).sqrt();
        if l > 0.0 {
            weak = RV2 { x: vx / l, y: vy / l };
        }
    } else if m22 < m11 {
        weak = RV2 { x: 0.0, y: 1.0 };
    }
    let strong = RV2 { x: -weak.y, y: weak.x };
    let c = RV2 { x: cx, y: cy };
    let reach = |d: RV2| {
        let mut far = 0.0f64;
        for r in &regions {
            for lp in r.loops() {
                for seg in &lp.segs {
                    let (lo, hi) = seg_reach(seg, c, d);
                    far = far.max(lo.abs()).max(hi.abs());
                }
            }
        }
        far
    };
    // bending about the weak axis is resisted over the depth across it
    let (c1, c2) = (reach(strong), reach(weak));
    Ok(ScSectionProps {
        area: m.a,
        i1,
        i2,
        polar: i1 + i2,
        c1,
        c2,
        z1: if c1 > 0.0 { i1 / c1 } else { 0.0 },
        z2: if c2 > 0.0 { i2 / c2 } else { 0.0 },
        centroid: add(point, add(scale(e1, cx), scale(e2, cy))),
    })
}

/// Samples `samples` planes along `axis` over 8 %..92 % of the body's extent (the shim's
/// `sweep_fraction`, so no plane grazes an end) and returns the one of least modulus min(z1, z2)
/// with its position along the axis (`occt_weakest_section`). A plane whose section fails is
/// skipped.
pub fn weakest_section(s: &ScBody, axis: V, samples: usize) -> R<(ScSectionProps, f64)> {
    if samples < 2 {
        return Err(bad("weakest section: need at least 2 samples"));
    }
    let n = unit(axis).ok_or_else(|| bad("section axis is a zero vector"))?;
    let (lo, hi) = ops("weakest_section", s.body.bounds())?;
    let centre = scale(add(lo, hi), 0.5);
    let along_centre = dot(centre, n);
    let (mut a, mut b) = (f64::INFINITY, f64::NEG_INFINITY);
    for k in 0..8 {
        let p = [if k & 1 != 0 { hi[0] } else { lo[0] }, if k & 2 != 0 { hi[1] } else { lo[1] }, if k & 4 != 0 { hi[2] } else { lo[2] }];
        let t = dot(p, n);
        a = a.min(t);
        b = b.max(t);
    }
    let mut best: Option<(ScSectionProps, f64, f64)> = None;
    for k in 0..samples {
        let fraction = 0.08 + 0.84 * k as f64 / (samples - 1) as f64;
        let t = a + (b - a) * fraction;
        let point = add(centre, scale(n, t - along_centre));
        let Ok(p) = section_props(s, point, n) else { continue };
        let modulus = p.z1.min(p.z2);
        if best.as_ref().is_none_or(|(_, m, _)| modulus < *m) {
            best = Some((p, modulus, t));
        }
    }
    best.map(|(p, _, t)| (p, t)).ok_or_else(|| Fail::new("EmptyResult", "weakest section: no sample plane gave a section"))
}

// ============================================================================ 7. mesh with face ranges

/// The full mesh, each face's triangles contiguous: positions, normals (xyz per vertex),
/// triangles (3 indices each) and one range per record face, in face order (a face the
/// tessellator left without triangles has counts of zero). A vertex belongs to one face's range.
pub struct FullMesh {
    pub positions: Vec<f64>,
    pub normals: Vec<f64>,
    pub triangles: Vec<u32>,
    pub ranges: Vec<ScFaceRange>,
}

pub fn mesh_full(s: &ScBody, chord: f64) -> R<FullMesh> {
    let kept = record_of(s)?;
    let rec = &kept.0;
    let (lo, hi) = s.bounds()?;
    let size = norm(sub(hi, lo));
    let tol = solidcore_tess::MeshTolerance::display(chord.max(1e-4));
    let (plan, _) = solidcore_tess::plan(rec, &tol, size.max(1e-6)).map_err(|e| Fail::new("MeshFailed", e.to_string()))?;
    let (m, refused) = plan.evaluate();
    if !refused.is_empty() {
        return Err(Fail::new("MeshFailed", format!("{} face(s) could not be meshed", refused.len())));
    }
    let labels = m.tri_face.iter().copied().max().map_or(0, |x| x as usize + 1);
    let faces = rec.faces.len().max(labels);
    let mut buckets: Vec<Vec<usize>> = vec![Vec::new(); faces];
    for (t, &f) in m.tri_face.iter().enumerate() {
        buckets[f as usize].push(t);
    }
    let mut out = FullMesh { positions: Vec::new(), normals: Vec::new(), triangles: Vec::new(), ranges: Vec::with_capacity(faces) };
    let mut remap: Vec<u32> = vec![u32::MAX; m.positions.len()];
    let mut touched: Vec<usize> = Vec::new();
    let mut vcount = 0u32;
    for (f, tris) in buckets.iter().enumerate() {
        let (vstart, tstart) = (vcount, (out.triangles.len() / 3) as u32);
        for &t in tris {
            for &v in &m.triangles[t] {
                let v = v as usize;
                if remap[v] == u32::MAX {
                    remap[v] = vcount;
                    vcount += 1;
                    touched.push(v);
                    let (p, n) = (m.positions[v], m.normals.get(v).copied());
                    out.positions.extend([p.x, p.y, p.z]);
                    match n {
                        Some(n) => out.normals.extend([n.x, n.y, n.z]),
                        None => out.normals.extend([0.0; 3]),
                    }
                }
                out.triangles.push(remap[v]);
            }
        }
        for v in touched.drain(..) {
            remap[v] = u32::MAX;
        }
        out.ranges.push(ScFaceRange {
            face_index: f as u32,
            vertex_start: vstart,
            vertex_count: vcount - vstart,
            triangle_start: tstart,
            triangle_count: tris.len() as u32,
        });
    }
    Ok(out)
}

// ============================================================================ 8. batched rays

/// The nearest hit of each ray in (min, max] along its unit direction, with the outward unit
/// normal there (`occt_shape_intersect_rays`). A zero direction fails the call and names the ray.
///
/// Each ray is fired from its point at `min` by the kernel's ray fire ([`OpsBody::fire_ray`]),
/// which walks the search structure the body keeps between rays and calls, and stops at the
/// first entity met. That is the answer of [`rays_exact`] (every face the ray meets solved, the
/// nearest past `min` taken) where the first entity is a face, or a seam edge, which only its one
/// face uses: the hit is that face's, at the point on the ray. A ray whose first entity is any
/// other edge or a vertex (faces tied at one distance, which `rays_exact` names in record
/// order), whose hit lies within ten tolerances of its start (the start on the body) or of
/// `max`, or that the ray fire refuses, is answered by `rays_exact`. The normals of all hits
/// are found in one kernel session, as `rays_exact` finds each.
pub fn rays(s: &ScBody, origins: &[V], dirs: &[V], min: f64, max: f64) -> R<Vec<ScRayHit>> {
    use solidcore_ops::measure::{RayEntity, RayHit};
    if !(min.is_finite() && max.is_finite() && min >= 0.0 && max > min) {
        return Err(bad("rays: need finite 0 <= min distance < max distance"));
    }
    let units = dirs
        .iter()
        .enumerate()
        .map(|(i, d)| unit(*d).ok_or_else(|| bad(&format!("ray {i} has a zero direction"))))
        .collect::<R<Vec<_>>>()?;
    let mut out = vec![ScRayHit::default(); origins.len()];
    if origins.is_empty() {
        return Ok(out);
    }
    let rec_o = s.record()?;
    let order = &rec_o.1;
    let seams = s.seam_faces()?;
    let near = 10.0 * ops("rays", s.body.tolerance())?.max(1e-7);
    // (ray, face, point) of each hit, for the normals; the rays left to the exact answer
    let mut found: Vec<(usize, usize, V)> = Vec::new();
    let mut exact: Vec<usize> = Vec::new();
    for (i, (o, d)) in origins.iter().zip(&units).enumerate() {
        let start = add(*o, scale(*d, min));
        let first = match s.body.fire_ray(order, start, *d) {
            Ok(None) => None,
            Ok(Some(RayHit { entity: RayEntity::Face(f), distance })) => Some((f, distance)),
            Ok(Some(RayHit { entity: RayEntity::Edge(e), distance })) if seams.get(e).copied().flatten().is_some() => {
                seams[e].map(|f| (f, distance))
            }
            _ => {
                exact.push(i);
                continue;
            }
        };
        let Some((face, along)) = first else { continue };
        let t = min + along;
        if along <= near || (t - max).abs() <= near {
            exact.push(i);
            continue;
        }
        if t > max {
            continue;
        }
        let point = add(*o, scale(*d, t));
        out[i] = ScRayHit { distance: t, point, normal: [0.0; 3], face_index: face as i32, hit: 1 };
        found.push((i, face, point));
    }
    if !found.is_empty() {
        // a point where the face has no normal (on its boundary, at a pole) keeps a zero normal, as in
        // `rays_exact`; a failed query is refused
        let normals = ops("rays", s.body.probe(order, "rays", |p| {
            found.iter().map(|&(_, face, point)| p.outward_normal(face, point)).collect::<Vec<_>>()
        }))?;
        for (&(i, _, _), n) in found.iter().zip(normals) {
            if let Some(n) = n {
                out[i].normal = n;
            }
        }
    }
    if !exact.is_empty() {
        let o: Vec<V> = exact.iter().map(|&i| origins[i]).collect();
        let d: Vec<V> = exact.iter().map(|&i| units[i]).collect();
        for (&i, h) in exact.iter().zip(rays_exact(s, &o, &d, min, max)?) {
            out[i] = h;
        }
    }
    Ok(out)
}

/// [`rays`] by every face each ray meets (the kernel's `face_hits`, over the whole line through
/// the body's box), the nearest hit past `min` taken; of hits at one distance, the face first
/// in record order.
pub fn rays_exact(s: &ScBody, origins: &[V], dirs: &[V], min: f64, max: f64) -> R<Vec<ScRayHit>> {
    if !(min.is_finite() && max.is_finite() && min >= 0.0 && max > min) {
        return Err(bad("rays: need finite 0 <= min distance < max distance"));
    }
    let units = dirs
        .iter()
        .enumerate()
        .map(|(i, d)| unit(*d).ok_or_else(|| bad(&format!("ray {i} has a zero direction"))))
        .collect::<R<Vec<_>>>()?;
    let rec_o = s.record()?;
    let order = &rec_o.1;
    let mut out = Vec::with_capacity(origins.len());
    for (o, d) in origins.iter().zip(units) {
        let hits = ops("rays", s.body.face_hits_by_ray(order, *o, d))?;
        let mut hit = ScRayHit::default();
        let mut best = f64::INFINITY;
        let mut found = None;
        for h in &hits {
            let t = dot(sub(h.point, *o), d);
            if t > min && t <= max && t < best {
                best = t;
                found = Some((h.face, h.point, t));
            }
        }
        if let Some((face, point, t)) = found {
            hit.hit = 1;
            hit.distance = t;
            hit.point = point;
            hit.face_index = face as i32;
            // no normal at the point keeps it zero; a failed query is refused
            if let Some(n) = ops("rays", s.body.face_normal_at_point(order, face, point))? {
                hit.normal = n.value;
            }
        }
        out.push(hit);
    }
    Ok(out)
}

// ============================================================================ 9. visible faces

/// How much of each face is seen from infinitely far along +`dir` (`occt_shape_visible_faces`):
/// `samples` x `samples` cell centres over each face's parameter rectangle, kept inside its
/// trimmed boundary and weighted by the area element; `facing` the fraction whose outward normal
/// points toward the viewer, `visible` the fraction facing or edge-on with no face between it and
/// the viewer. Faces are spread over up to `max_threads` threads (0 = all cores), each on its own
/// copy of the body.
pub fn visible_faces(s: &ScBody, dir: V, samples: usize, max_threads: usize) -> R<Vec<ScFaceVisibility>> {
    if !(2..=256).contains(&samples) {
        return Err(bad("visible faces: samples per side must be between 2 and 256"));
    }
    let toward = unit(dir).ok_or_else(|| bad("visible faces: the view direction is a zero vector"))?;
    let order = s.record()?.1.clone();
    let faces = order.faces.len();
    let (lo, hi) = ops("visible_faces", s.body.bounds())?;
    let size = norm(sub(hi, lo)).max(1e-6);
    let tol = ops("visible_faces", s.body.tolerance())?;
    // rays leave just off the surface, so a face cannot hide itself and a wall parallel to the
    // view does not graze its own surface: small against the part, large against its tolerance
    let offset = (1e-6 * size).max(100.0 * tol).max(1e-5);
    let reach = 4.0 * size;
    const EDGE_ON: f64 = 1e-9;
    let hw = std::thread::available_parallelism().map_or(1, |n| n.get());
    let threads = (if max_threads == 0 { hw } else { max_threads }).clamp(1, faces.max(1));
    let results: Mutex<Vec<ScFaceVisibility>> = Mutex::new(vec![ScFaceVisibility::default(); faces]);
    let failure: Mutex<Option<KernelError>> = Mutex::new(None);
    let next = AtomicUsize::new(0);
    let work = |body: &OpsBody, ord: &Order| -> R<()> {
        loop {
            let f = next.fetch_add(1, AtomicOrdering::Relaxed);
            if f >= faces {
                return Ok(());
            }
            // the samples first, under the face's lock; the rays after, as queries of their own
            let pts = body
                .with_trimmed_face(ord, f, |tf| {
                    let [[u0, u1], [v0, v1]] = tf.uv_bounds();
                    let mut pts = Vec::new();
                    for i in 0..samples {
                        let u = u0 + (i as f64 + 0.5) * (u1 - u0) / samples as f64;
                        let Some(spans) = tf.v_spans(u) else { continue };
                        for j in 0..samples {
                            let v = v0 + (j as f64 + 0.5) * (v1 - v0) / samples as f64;
                            if !spans.iter().any(|sp| v >= sp[0].min(sp[1]) && v <= sp[0].max(sp[1])) {
                                continue;
                            }
                            if let Some(sm) = tf.sample([u, v]) {
                                if sm.jacobian > 0.0 && sm.jacobian.is_finite() {
                                    if let Some(n) = unit(sm.normal) {
                                        pts.push((sm.point, n, sm.jacobian));
                                    }
                                }
                            }
                        }
                    }
                    pts
                });
            // a face that cannot be sampled is refused, never counted as hidden
            let pts: Vec<(V, V, f64)> = ops("visible_faces", pts)?
                .ok_or_else(|| Fail::new("Failed", format!("visible faces: face {f} has no outer side to sample")))?;
            let mut r = ScFaceVisibility { face_index: f as i32, ..Default::default() };
            let (mut total, mut facing, mut visible) = (0.0, 0.0, 0.0);
            for (p, n, w) in pts {
                r.samples += 1;
                total += w;
                let c = dot(n, toward);
                if c > EDGE_ON {
                    facing += w;
                }
                if c < -EDGE_ON {
                    continue;
                }
                let start = add(p, scale(n, offset));
                let hits = ops("visible_faces", body.face_hits_by_ray(ord, start, toward))?;
                if !hits.iter().any(|h| h.distance > 0.5 * offset && h.distance <= reach) {
                    visible += w;
                }
            }
            if total > 0.0 {
                r.facing = facing / total;
                r.visible = visible / total;
            }
            if let Ok(mut v) = results.lock() {
                v[f] = r;
            }
        }
    };
    if threads <= 1 {
        work(&s.body, &order)?;
    } else {
        std::thread::scope(|sc| {
            for _ in 0..threads {
                sc.spawn(|| {
                    let run = || -> R<()> {
                        let (copy, ord) = ops("visible_faces", s.body.copy_with_order(&order))?;
                        work(&copy, &ord)
                    };
                    if let Err(e) = run() {
                        if let Ok(mut slot) = failure.lock() {
                            slot.get_or_insert(e);
                        }
                    }
                });
            }
        });
    }
    if let Some(e) = failure.into_inner().ok().flatten() {
        return Err(e);
    }
    results.into_inner().map_err(|_| Fail::new("Panic", "visible faces: a worker panicked"))
}

// ============================================================================ 10. small ones

/// Total edge length and the centroid of the edges' length (`occt_shape_linear_props`). Lengths
/// are the kernel's; each edge's centroid is its 128-chord polyline's, Richardson-extrapolated
/// against 64 chords (error O(h⁴)).
pub fn linear_props(s: &ScBody) -> R<[f64; 4]> {
    let kept = record_of(s)?;
    let (rec, order) = &*kept;
    const N: usize = 128;
    let fr: Vec<f64> = (0..=N).map(|i| i as f64 / N as f64).collect();
    let samples = ops("linear_props", s.body.edge_samples(&order, &fr))?;
    let (mut total, mut moment) = (0.0, [0.0; 3]);
    for (i, _) in rec.edges.iter().enumerate() {
        let len = ops("edge_length", s.body.edge_length(&order, i, 1e-9))?;
        let pts = samples.get(i).map(|v| v.as_slice()).unwrap_or(&[]);
        let centroid = |step: usize| -> Option<V> {
            let (mut l, mut c) = (0.0, [0.0; 3]);
            let mut k = 0;
            while k + step < pts.len() {
                let (a, b) = (pts[k], pts[k + step]);
                let d = norm(sub(b, a));
                l += d;
                c = add(c, scale(add(a, b), 0.5 * d));
                k += step;
            }
            (l > 0.0).then(|| scale(c, 1.0 / l))
        };
        let c = match (centroid(1), centroid(2)) {
            (Some(f), Some(g)) => sub(scale(f, 4.0 / 3.0), scale(g, 1.0 / 3.0)),
            (Some(f), None) => f,
            // a degenerate edge (no length between its samples): its middle, or the refusal
            _ => ops("edge_middle", s.body.edge_middle(&order, i))?,
        };
        total += len;
        moment = add(moment, scale(c, len));
    }
    let c = if total > 0.0 { scale(moment, 1.0 / total) } else { [0.0; 3] };
    Ok([total, c[0], c[1], c[2]])
}

/// A stable 128-bit FNV-1a hash of the body's record (its canonical JSON): equal for equal
/// records, across runs and machines.
pub fn content_hash(s: &ScBody) -> R<[u64; 2]> {
    let kept = record_of(s)?;
    let (rec, _) = &*kept;
    let text = json(&rec)?;
    let mut h: u128 = 0x6c62_272e_07bb_0142_62b8_2175_6295_c58d;
    const PRIME: u128 = 0x0000_0000_0100_0000_0000_0000_0000_013b;
    for b in text.as_bytes() {
        h ^= u128::from(*b);
        h = h.wrapping_mul(PRIME);
    }
    Ok([(h >> 64) as u64, h as u64])
}


// ============================================================================ 11. from the exports

/// One face of the body as a sheet body of its own, oriented as the body uses it.
pub fn face_sheet(s: &ScBody, face: u32) -> R<OpsBody> {
    let kept = record_of(s)?;
    let (rec, _) = &*kept;
    if face as usize >= rec.faces.len() {
        return Err(bad(&format!("face_sheet: face {face} of {}", rec.faces.len())));
    }
    let forward = rec
        .shells
        .iter()
        .find_map(|sh| match sh {
            solidcore_record::brep::Shell::Faces { faces, .. } => faces.iter().find(|f| f.face == face).map(|f| f.forward),
            _ => None,
        })
        .unwrap_or(true);
    let r = sheet_record(&rec, &[vec![solidcore_record::brep::OrientedFace { face, forward }]])?;
    Ok(ops("face_sheet", OpsBody::from_record(&r, false))?.0)
}

/// Bodies grouped into one with no boolean: overlapping solids stay separate solids.
pub fn compound(bodies: &[&ScBody]) -> R<OpsBody> {
    let refs: Vec<&OpsBody> = bodies.iter().map(|b| &b.body).collect();
    ops("compound", solidcore_ops::stitch::gather(&refs))
}

/// Whether two bodies have identical records.
pub fn is_same(a: &ScBody, b: &ScBody) -> R<bool> {
    let ra = record_of(a)?;
    let rb = record_of(b)?;
    Ok(ra.0 == rb.0)
}

/// For each record edge, its face when that face alone uses it (a seam), else `None`.
pub fn seam_faces(rec: &Rec) -> Vec<Option<usize>> {
    use solidcore_record::brep::Loop;
    let mut first: Vec<Option<usize>> = vec![None; rec.edges.len()];
    let mut shared = vec![false; rec.edges.len()];
    for (fi, f) in rec.faces.iter().enumerate() {
        for l in &f.loops {
            if let Loop::Edges { edges } = l {
                for u in edges {
                    let e = u.edge as usize;
                    match first.get(e).copied() {
                        Some(None) => first[e] = Some(fi),
                        Some(Some(g)) if g != fi => shared[e] = true,
                        _ => {}
                    }
                }
            }
        }
    }
    first.iter().zip(&shared).map(|(f, s)| if *s { None } else { *f }).collect()
}
