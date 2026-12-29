//! (Moved here from the MechFaber private kernel fork, on the public kernel API.) The edges of a sheet that lie on given lines taken as those lines (K-F-2).
//!
//! A surface made through given curves (the ruled surface between two curves) is built on its
//! natural box, so its boundary edges are the surface's isocurves: a line given as one of its
//! curves comes back a B-spline edge (of degree raised to the other curve's), where OCCT keeps
//! the edge it was given. A face sewn to it along that line then shares no line. Here each edge
//! whose ends are a given line's ends and whose curve lies on that line (every control point
//! within the point rule `1e-9 (1 + |p|)` of it: a B-spline lies in its control net's hull) takes
//! the line as its curve, run the way the edge's curve ran, and each face it bounds has its UV trim
//! curves made again from its edges' 3D curves (`ReplaceSurface` onto a copy of its own surface,
//! with `bCreateUVTrimCurves`), as `skin_flat_walls` remakes a flat wall's. Deviations: none (no
//! upstream counterpart). No recursion.

use solidcore::curve::curve::{Curve, CurveKind};
use solidcore::error::{EntityRef, Result};
use solidcore::kernel::Kernel;
use solidcore::math::{Point3, Vec3};
use solidcore::primitive::api_curves::create_line_segment;
use solidcore::topology::brep::p1 as brep_p1;
use solidcore::topology::brep::p2::{replace_surface, ArenaNotifyState, OldSurface};
use solidcore::topology::{edge, Brep, FaceId};

/// Whether `p` and `q` are one point by the path's point rule.
fn same(p: Point3, q: Point3) -> bool {
    p.distance(q) <= 1e-9 * (1.0 + p.length())
}

/// Whether the B-spline form of `c` lies on the line through `a` and `b`: every control point
/// within the point rule of it.
fn on_line(c: &Curve, a: Point3, b: Point3) -> Result<bool> {
    let CurveKind::BSpline(base) = c.kind() else {
        return Ok(false);
    };
    let Ok(d) = (b - a).unitize() else {
        return Ok(false);
    };
    let (points, _) = base.control_polygon()?;
    Ok(points.iter().all(|p| {
        let w: Vec3 = *p - a;
        (w - d * w.dot(d)).length() <= 1e-9 * (1.0 + p.length())
    }))
}

/// Each B-spline edge of `b` lying on one of the `lines` (by its ends), from end to end, taken as
/// that line (see the module); the faces whose edges changed have their UV trims made again.
/// Returns how many edges were taken.
///
/// # Errors
///
/// Those of the edge and curve queries, the lines and the surface replacement.
pub fn straight_edges_as_lines(
    k: &Kernel,
    b: &mut Brep,
    lines: &[(Point3, Point3)],
) -> Result<usize> {
    let mut changed: Vec<(solidcore::topology::EdgeId, Point3, Point3)> = Vec::new();
    for e in brep_p1::edges(b, None)? {
        let Some(c) = edge::curve(b, e)? else {
            continue;
        };
        let ivl = edge::interval(b, e)?;
        let (p, q) = (
            c.evaluate_point(k, ivl.min())?,
            c.evaluate_point(k, ivl.max())?,
        );
        for &(a, z) in lines {
            let ends = (same(p, a) && same(q, z)) || (same(p, z) && same(q, a));
            if ends && on_line(c, a, z)? {
                // run the way the edge's curve ran: from its start's point to its end's
                let (from, to) = if same(p, a) { (a, z) } else { (z, a) };
                changed.push((e, from, to));
                break;
            }
        }
    }
    if changed.is_empty() {
        return Ok(0);
    }
    let mut faces: Vec<FaceId> = Vec::new();
    for &(e, _, _) in &changed {
        for f in edge::faces(b, e, None)? {
            if !faces.contains(&f) {
                faces.push(f);
            }
        }
    }
    let mut state = ArenaNotifyState::new(b);
    let mut env = state.env(None);
    for &(e, from, to) in &changed {
        let line = Curve::from(create_line_segment(from, to)?);
        edge::replace_3d_curve(b, e, Some(line), &mut env)?;
    }
    for f in faces {
        let Some(surface) = b.face(f)?.surface.as_ref() else {
            continue;
        };
        let copy = surface.copy(k)?;
        let face_ref = (env.key_of)(EntityRef::Face(f));
        replace_surface(k, b, &mut env, f, copy, face_ref, OldSurface::Delete, true)?;
    }
    Ok(changed.len())
}
