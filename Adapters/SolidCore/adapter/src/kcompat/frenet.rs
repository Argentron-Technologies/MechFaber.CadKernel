//! (Moved here from the MechFaber private kernel fork, on the public kernel API.) The stations of a sweep that carries its profile by the path's Frenet frame
//! (OCCT's `GeomFill_Frenet`, build123d's `is_frenet=True`): tangent, principal normal and
//! binormal, from the path's first and second derivatives. Along a helix that frame is the screw
//! motion, so a profile keeps its attitude to the axis; the rotation-minimizing frame
//! ([`super::stations`]) creeps about the tangent there.
//!
//! The stations are placed on each curve of the path evenly in its parameter, as many as one per
//! two degrees of the curve's tangent turn (sampled), at least [`MIN_PER_CURVE`], the path's
//! joints included, at most [`MAX_STATIONS`] in all. Where the curvature vanishes (a line, an
//! inflection: `|D1 x D2| <= 1e-12 |D1|^3`) there is no principal normal, and the station keeps the
//! frame of the station before it, turned square to its tangent (from the first station that has
//! one, back to the path's start); a path with no curvature anywhere keeps the profile as drawn.
//! The skin through the stations is the caller's ([`solidcore::sweep::api_surfaces`]); nothing here
//! bounds its distance from the exact Frenet sweep between them. Deviations: none (no upstream
//! counterpart). No recursion.

use solidcore::curve::curve::Curve;
use solidcore::error::{Result, SolidError};
use solidcore::kernel::Kernel;
use solidcore::math::det;
use solidcore::math::{Point3, Transform, Vec3};

const OP: &str = "sweep::frenet";

/// The fewest stations on each curve of the path.
pub const MIN_PER_CURVE: usize = 16;
/// The most stations in all.
pub const MAX_STATIONS: usize = 512;
/// Samples per curve to measure its tangent turn.
const TURN_SAMPLES: usize = 64;

fn invalid(why: &'static str) -> SolidError {
    SolidError::invalid_input(OP, why)
}

/// A curve's point, unit tangent and (where its curvature does not vanish) unit binormal at `t`.
fn jet(k: &Kernel, c: &Curve, t: f64) -> Result<(Point3, Vec3, Option<Vec3>)> {
    let d = c.evaluate(k, t, 2, false, true)?;
    let (Some(&p), Some(&d1), Some(&d2)) = (d.first(), d.get(1), d.get(2)) else {
        return Err(invalid("a path curve without two derivatives"));
    };
    let speed = d1.length();
    let tangent = d1
        .unitize()
        .map_err(|_| invalid("a path curve without a tangent"))?;
    let b = d1.cross(d2);
    let binormal = if b.length() <= 1e-12 * speed * speed * speed {
        None
    } else {
        b.unitize().ok()
    };
    Ok((p, tangent, binormal))
}

/// The stations of a Frenet sweep along the curves of `path` (end to end, as a sweep's path is
/// given): for each, the affine map in [`Transform`]'s rows (the images of the axes, then the
/// translation) taking the profile drawn where the path starts, in its frame there, to the
/// station, in its frame (module docs).
///
/// # Errors
///
/// [`SolidError::InvalidInput`] for an empty path, a curve without a tangent or two derivatives;
/// those of the evaluations.
pub fn frenet_stations(k: &Kernel, path: &[Curve]) -> Result<Vec<Transform>> {
    if path.is_empty() {
        return Err(invalid("an empty path"));
    }
    // the stations' parameters, curve by curve
    let mut counts = Vec::new();
    for c in path {
        let span = c.natural_interval();
        let (a, z) = (span.min(), span.max());
        let mut turn = 0.0;
        let mut last: Option<Vec3> = None;
        for i in 0..=TURN_SAMPLES {
            let (_, t, _) = jet(k, c, a + (z - a) * i as f64 / TURN_SAMPLES as f64)?;
            if let Some(l) = last {
                turn += det::atan2(l.cross(t).length(), l.dot(t));
            }
            last = Some(t);
        }
        counts.push(((turn.to_degrees() / 2.0).ceil() as usize).max(MIN_PER_CURVE));
    }
    let total: usize = counts.iter().sum();
    let scale = if total > MAX_STATIONS {
        MAX_STATIONS as f64 / total as f64
    } else {
        1.0
    };
    let mut at: Vec<(Point3, Vec3, Option<Vec3>)> = Vec::new();
    for (j, (c, n)) in path.iter().zip(&counts).enumerate() {
        let n = ((*n as f64 * scale).floor() as usize).max(2);
        let span = c.natural_interval();
        let (a, z) = (span.min(), span.max());
        // a curve after the first starts where the one before ended: that station once
        let from = usize::from(j > 0);
        for i in from..=n {
            at.push(jet(k, c, a + (z - a) * i as f64 / n as f64)?);
        }
    }
    // the frame at each station: the Frenet frame where there is a binormal, else the one before
    // turned square to the tangent (the first one found carried back to the start)
    let first = at.iter().position(|(_, _, b)| b.is_some());
    let row = |v: Vec3, w: f64| [v.x, v.y, v.z, w];
    if first.is_none() {
        // no curvature anywhere: the profile as drawn, only moved
        let Some(&(p0, _, _)) = at.first() else {
            return Err(invalid("an empty path"));
        };
        return Ok(at
            .iter()
            .map(|(p, _, _)| Transform {
                m: [
                    row(Vec3::X, 0.0),
                    row(Vec3::Y, 0.0),
                    row(Vec3::Z, 0.0),
                    row(*p - p0, 1.0),
                ],
            })
            .collect());
    }
    let mut frames: Vec<[Vec3; 3]> = Vec::new();
    let mut held: Option<Vec3> = first.and_then(|i| at.get(i)).and_then(|(_, _, b)| *b);
    for (_, t, b) in &at {
        let binormal = match (b, held) {
            (Some(b), _) => *b,
            (None, Some(h)) => (h - *t * h.dot(*t))
                .unitize()
                .map_err(|_| invalid("a binormal along the tangent"))?,
            (None, None) => return Err(invalid("a station before any curvature")),
        };
        held = Some(binormal);
        frames.push([*t, binormal.cross(*t), binormal]);
    }
    let (Some(&(p0, _, _)), Some(&f0)) = (at.first(), frames.first()) else {
        return Err(invalid("an empty path"));
    };
    let mut out = Vec::new();
    for ((p, _, _), f) in at.iter().zip(&frames) {
        // m = F F0^T: the start frame's axes onto this station's
        let m: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z]
            .map(|e| f[0] * f0[0].dot(e) + f[1] * f0[1].dot(e) + f[2] * f0[2].dot(e));
        let [mx, my, mz] = m;
        let image = mx * p0.x + my * p0.y + mz * p0.z;
        out.push(Transform {
            m: [
                row(mx, 0.0),
                row(my, 0.0),
                row(mz, 0.0),
                row(*p - image, 1.0),
            ],
        });
    }
    Ok(out)
}
