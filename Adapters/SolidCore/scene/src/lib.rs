//! An assembly interference scene over triangle meshes.
//!
//! N parts, each given its own BVH ONCE, queried pairwise: overlaps (clash detection), clearances
//! (gaps under a cutoff), the shared volume of two parts, a continuous sweep of a rotation or
//! translation against the rest, and an exact directional cast. Ported in semantics from
//! MechFaber's MechFaber.CadKernel.OCCT scene (`shim_scene.cpp`), whose measured design decisions it keeps:
//!
//! - **The BVH is built once, at the rest pose, and never again.** A part carries a rigid
//!   transform; every query maps one part into the other's frame as it traverses (node boxes
//!   re-boxed through the relative rotation, leaf triangles transformed three vertices at a time).
//!   A pose is a matrix store. Geometry is immutable and SHARED by content: adding the same mesh
//!   again, in this scene or any other live one, reuses its BVH ([`PartInfo::shares_geometry`]).
//! - **Padded broad phase.** Each part's broad-phase box is inflated by its padding, because a
//!   tessellated box is the INSCRIBED hull and can sit inside the true envelope; an unpadded box
//!   could reject a pair that genuinely touches, and a rejected pair is never looked at again.
//! - **Cutoff-seeded traversal.** A clearance cutoff seeds the traversal's incumbent, so a pair
//!   further apart is abandoned high in the tree: a small cutoff is much faster than a large one.
//! - **Overlap volume by ray stabbing**, integrated exactly along one axis with a
//!   `resolution x resolution` grid on the other two; scanlines that cross a mesh an odd number of
//!   times are skipped and counted.
//! - **Sweeps by conservative advancement**, with Piyavskii-Shubert refinement of the minimum, a
//!   stride floor (`min_step`) and volume confirmation (`contact_volume`) for sliding fits.
//! - **Casts exact to the tessellation**, counting only CLOSING contacts.
//!
//! Everything is exact to the tessellation, not to the B-rep: mesh finer, or use a tolerance
//! larger than the chord deviation.
//!
//! # Conventions
//! - Part indices are 0-based, in the order parts were added.
//! - **Face indices are 0-based**: the `tri_face` value the mesh was added with. (MechFaber's
//!   OCCT shim reported them 1-based; a binding presenting MechFaber's API adds 1.)
//! - Triangles must be wound counter-clockwise seen from outside, and meshes closed, for
//!   [`Scene::cast`] and [`Scene::overlap_volume`]; distances and overlaps do not care.
//! - Angles are radians.

// Negated comparisons are deliberate: they reject NaN along with the out-of-range values.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

mod bvh;
mod geometry;
mod math;
mod motion;
mod predicates;
mod traverse;
mod volume;

use std::sync::Arc;

pub use math::Rigid;
pub use motion::{CastResult, Motion, SweepParams, SweepResult};
pub use predicates::{EDGE_ON_EDGE, MOVING_VERTEX, STATIONARY_VERTEX};
pub use volume::OverlapVolume;

use geometry::PartGeometry;
use math::{box_sq_distance, relative, V3};
use predicates::CONTACT;
use traverse::{traverse, DistancePolicy, OverlapPolicy};

/// Why a scene call was refused.
#[derive(Clone, Debug, PartialEq)]
pub enum SceneError {
    /// An argument is out of range or malformed; the message says which.
    InvalidArgument(String),
    /// A part was given no triangles. Refused rather than accepted as empty, because an empty
    /// part reads as "no interference", which is indistinguishable from a clean assembly.
    EmptyMesh,
}

impl std::fmt::Display for SceneError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SceneError::InvalidArgument(m) => f.write_str(m),
            SceneError::EmptyMesh => f.write_str("part has no triangles"),
        }
    }
}

impl std::error::Error for SceneError {}

fn invalid<T>(msg: impl Into<String>) -> Result<T, SceneError> {
    Err(SceneError::InvalidArgument(msg.into()))
}

/// One part, as the scene sees it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PartInfo {
    pub index: usize,
    /// One more than the largest face index of its triangles.
    pub face_count: u32,
    pub triangle_count: usize,
    /// The BVH was reused from a live part with the same mesh, not built anew.
    pub shares_geometry: bool,
    /// PADDED world bounds at the current pose.
    pub bounds_min: [f64; 3],
    pub bounds_max: [f64; 3],
}

/// Two parts whose tessellations overlap (within the query's tolerance).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Interference {
    pub first_part: usize,
    pub second_part: usize,
    /// One representative overlapping face of each part, 0-based, from the same triangle pair.
    pub first_face: u32,
    pub second_face: u32,
    /// How many faces of each part have at least one overlapping triangle: the severity signal
    /// (one face touching is a mounting surface, fourteen is a part driven through another).
    pub first_faces_hit: u32,
    pub second_faces_hit: u32,
    /// A point IN the overlap, from the triangle pair that named the faces: the crossing point for
    /// a true intersection, the middle of the gap for a tolerance-only hit. World, current pose.
    pub at: [f64; 3],
}

/// The gap between two parts and the points that realise it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Clearance {
    pub first_part: usize,
    pub second_part: usize,
    /// 0 when the tessellations touch or overlap.
    pub distance: f64,
    pub on_first: [f64; 3],
    pub on_second: [f64; 3],
}

/// The distance between two specific parts ([`Scene::distance`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DistanceResult {
    /// The cutoff itself when the parts are further apart than it (`found` false).
    pub distance: f64,
    pub found: bool,
    /// Zero when not found.
    pub on_first: [f64; 3],
    pub on_second: [f64; 3],
}

/// What a pairwise query did. Reported because the point of the broad phase is that most pairs
/// never reach the narrow phase, and "it was fast" is not verifiable without the counts.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SceneStats {
    pub parts: usize,
    /// Across the whole scene.
    pub triangles: usize,
    /// n(n-1)/2 for an all-pairs query; |moving| x |stationary| for a set query.
    pub pairs_total: usize,
    /// Thrown out by the broad phase.
    pub pairs_rejected: usize,
    /// Reached the narrow phase.
    pub pairs_tested: usize,
    pub results_found: usize,
    pub broad_ms: f64,
    pub narrow_ms: f64,
}

impl SceneStats {
    pub fn rejection_rate(&self) -> f64 {
        if self.pairs_total == 0 {
            0.0
        } else {
            self.pairs_rejected as f64 / self.pairs_total as f64
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct Part {
    pub geometry: Arc<PartGeometry>,
    shared: bool,
    /// Rest transform the part was added with (identity for a mesh added as-is).
    base: Rigid,
    /// The pose RELATIVE TO THE GEOMETRY AS ADDED. Replaced, never composed.
    placement: Rigid,
    /// placement * base: rest frame -> world.
    pub world: Rigid,
    dirty: bool,
    /// Broad-phase inflation, per side.
    pad: f64,
    /// UNPADDED world box: exact at rest, conservative once posed.
    pub lo: V3,
    pub hi: V3,
}

impl Part {
    fn refresh(&mut self) {
        self.world = Rigid::compose(&self.placement, &self.base);
        let (lo, hi) = self.geometry.world_box(&self.world);
        self.lo = lo;
        self.hi = hi;
        self.dirty = false;
    }

    /// Padded boxes within `slack` of each other.
    fn boxes_overlap(&self, other: &Part, slack: f64) -> bool {
        let reach = self.pad + other.pad + slack;
        (0..3).all(|k| !(self.lo[k] - reach > other.hi[k] || other.lo[k] - reach > self.hi[k]))
    }
}

/// Milliseconds since a start; zero where the platform has no clock (wasm32).
#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone, Copy)]
pub(crate) struct Clock(std::time::Instant);

#[cfg(not(target_arch = "wasm32"))]
impl Clock {
    pub fn start() -> Clock {
        Clock(std::time::Instant::now())
    }
    pub fn ms(&self) -> f64 {
        self.0.elapsed().as_secs_f64() * 1000.0
    }
}

#[cfg(target_arch = "wasm32")]
#[derive(Clone, Copy)]
pub(crate) struct Clock;

#[cfg(target_arch = "wasm32")]
impl Clock {
    pub fn start() -> Clock {
        Clock
    }
    pub fn ms(&self) -> f64 {
        0.0
    }
}

/// Runs `f` over `items`, in parallel where available, keeping the input order.
pub(crate) fn map_ordered<I: Sync, T: Send>(items: &[I], f: impl Fn(&I) -> T + Sync + Send) -> Vec<T> {
    #[cfg(all(feature = "parallel", not(target_arch = "wasm32")))]
    {
        use rayon::prelude::*;
        if items.len() > 1 {
            return items.par_iter().map(f).collect();
        }
    }
    items.iter().map(f).collect()
}

/// An interference scene. See the crate docs.
#[derive(Clone, Debug, Default)]
pub struct Scene {
    parts: Vec<Part>,
    total_triangles: usize,
}

impl Scene {
    pub fn new() -> Scene {
        Scene::default()
    }

    /// Adds a part from a triangle mesh and returns its index.
    ///
    /// `positions` are xyz triples, `triangles` index triples (counter-clockwise from outside),
    /// `tri_face` the 0-based face of each triangle (empty: every triangle is face 0). The scene
    /// keeps its own copy, in a BVH built here -- or shared, when a live part anywhere already
    /// holds the identical mesh.
    ///
    /// `padding` inflates the part's broad-phase box on every side. It must be at least the mesh's
    /// chord deviation, because a tessellated box is the inscribed hull and can come out under the
    /// true envelope. Negative means "unknown": 0.1% of the part's largest extent is used.
    pub fn add(&mut self, positions: &[f64], triangles: &[u32], tri_face: &[u32], padding: f64) -> Result<usize, SceneError> {
        if padding.is_nan() {
            return invalid("padding is NaN");
        }
        let (geometry, shared) = geometry::acquire(positions, triangles, tri_face)?;
        Ok(self.push(geometry, shared, Rigid::IDENTITY, padding))
    }

    /// Adds another instance of part `source`'s mesh, placed by `transform` (its rest pose in
    /// this scene), sharing `source`'s BVH. Placements of the new part are relative to that rest
    /// pose. Negative `padding` takes `source`'s.
    pub fn add_instance(&mut self, source: usize, transform: Rigid, padding: f64) -> Result<usize, SceneError> {
        let Some(src) = self.parts.get(source) else {
            return invalid("source part index is out of range");
        };
        if padding.is_nan() {
            return invalid("padding is NaN");
        }
        let pad = if padding >= 0.0 { padding } else { src.pad };
        let base = Rigid::compose(&transform, &src.base);
        let geometry = src.geometry.clone();
        Ok(self.push(geometry, true, base, pad))
    }

    fn push(&mut self, geometry: Arc<PartGeometry>, shared: bool, base: Rigid, padding: f64) -> usize {
        let mut part = Part {
            geometry,
            shared,
            base,
            placement: Rigid::IDENTITY,
            world: Rigid::IDENTITY,
            dirty: true,
            pad: 0.0,
            lo: V3::ZERO,
            hi: V3::ZERO,
        };
        part.refresh();
        part.pad = if padding >= 0.0 {
            padding
        } else {
            // Unknown deflection: a fraction of the part, never zero -- zero is the value that
            // makes the broad phase unsound.
            let s = part.hi - part.lo;
            0.001 * s.x.max(s.y).max(s.z)
        };
        self.total_triangles += part.geometry.triangle_count();
        self.parts.push(part);
        self.parts.len() - 1
    }

    pub fn count(&self) -> usize {
        self.parts.len()
    }

    pub fn triangle_count(&self) -> usize {
        self.total_triangles
    }

    fn check(&self, index: usize, what: &str) -> Result<(), SceneError> {
        if index < self.parts.len() {
            Ok(())
        } else {
            invalid(format!("{what} part index {index} is out of range ({} parts)", self.parts.len()))
        }
    }

    /// Describes one part, with its padded bounds at the current pose.
    pub fn part_info(&mut self, index: usize) -> Result<PartInfo, SceneError> {
        self.check(index, "the")?;
        let part = &mut self.parts[index];
        if part.dirty {
            part.refresh();
        }
        let p = part.pad;
        Ok(PartInfo {
            index,
            face_count: part.geometry.face_count,
            triangle_count: part.geometry.triangle_count(),
            shares_geometry: part.shared,
            bounds_min: [part.lo.x - p, part.lo.y - p, part.lo.z - p],
            bounds_max: [part.hi.x + p, part.hi.y + p, part.hi.z + p],
        })
    }

    /// Poses a part RELATIVE TO THE GEOMETRY AS ADDED, replacing any previous placement rather
    /// than composing with it: stepping a joint through a range and back lands exactly at rest.
    /// Rotation of `radians` about the axis through `origin` along `axis`, then `translation`;
    /// `axis` is ignored (and may be zero) when `radians` is 0.
    ///
    /// O(1): nothing is rebuilt. The broad-phase box is refreshed lazily, on the next query or
    /// [`Scene::refit`], from at most 32 BVH nodes; a rotated box is conservative.
    pub fn set_placement(&mut self, part: usize, origin: [f64; 3], axis: [f64; 3], radians: f64, translation: [f64; 3]) -> Result<(), SceneError> {
        self.check(part, "the")?;
        let Some(placement) = Rigid::about_axis(origin, axis, radians, translation) else {
            return invalid(if radians.is_finite() { "rotation axis is a zero vector or not finite" } else { "angle is not finite" });
        };
        self.set_transform(part, placement)
    }

    /// [`Scene::set_placement`] with the motion given directly.
    pub fn set_transform(&mut self, part: usize, placement: Rigid) -> Result<(), SceneError> {
        self.check(part, "the")?;
        let p = &mut self.parts[part];
        p.placement = placement;
        p.dirty = true;
        Ok(())
    }

    /// Returns a part to the pose it was added in.
    pub fn reset_placement(&mut self, part: usize) -> Result<(), SceneError> {
        self.set_transform(part, Rigid::IDENTITY)
    }

    /// The part's current placement (relative to its rest pose).
    pub fn placement(&self, part: usize) -> Result<Rigid, SceneError> {
        self.check(part, "the")?;
        Ok(self.parts[part].placement)
    }

    /// Refreshes every posed part's transform and box now; returns how many needed it. Optional:
    /// queries refit themselves. Nothing is rebuilt.
    pub fn refit(&mut self) -> usize {
        let mut n = 0;
        for p in &mut self.parts {
            if p.dirty {
                p.refresh();
                n += 1;
            }
        }
        n
    }

    /// The broad phase over `pairs` with `slack`, then `narrow` on each survivor (in parallel).
    /// Shared by every pairwise query so they agree about which pairs are candidates -- two
    /// hand-rolled loops drifted apart once in MechFaber, and the symptom was a clash with no
    /// clearance.
    fn run_pairs<T: Send>(&self, pairs: &[(usize, usize)], slack: f64, narrow: impl Fn(usize, usize) -> Option<T> + Sync + Send) -> (Vec<T>, SceneStats) {
        let broad = Clock::start();
        let candidates: Vec<(usize, usize)> = pairs.iter().copied().filter(|&(i, j)| self.parts[i].boxes_overlap(&self.parts[j], slack)).collect();
        let broad_ms = broad.ms();
        let narrow_clock = Clock::start();
        let found: Vec<T> = map_ordered(&candidates, |&(i, j)| narrow(i, j)).into_iter().flatten().collect();
        let stats = SceneStats {
            parts: self.parts.len(),
            triangles: self.total_triangles,
            pairs_total: pairs.len(),
            pairs_rejected: pairs.len() - candidates.len(),
            pairs_tested: candidates.len(),
            results_found: found.len(),
            broad_ms,
            narrow_ms: narrow_clock.ms(),
        };
        (found, stats)
    }

    fn all_pairs(&self) -> Vec<(usize, usize)> {
        let n = self.parts.len();
        let mut v = Vec::with_capacity(n * n.saturating_sub(1) / 2);
        for i in 0..n {
            for j in i + 1..n {
                v.push((i, j));
            }
        }
        v
    }

    /// Pairs whose tessellations overlap within `tolerance`.
    ///
    /// Tolerance 0 tests for contact within 1e-7 (flush faces count, deterministically). A
    /// POSITIVE tolerance reports near-touching as overlap, which is usually what a clash report
    /// wants. Results are in pair order (i < j).
    pub fn overlaps(&mut self, tolerance: f64) -> Result<(Vec<Interference>, SceneStats), SceneError> {
        if !(tolerance >= 0.0) || !tolerance.is_finite() {
            return invalid("tolerance must be finite and not negative");
        }
        self.refit();
        let effective = tolerance.max(CONTACT);
        let pairs = self.all_pairs();
        Ok(self.run_pairs(&pairs, tolerance, |i, j| {
            let (a, b) = (&self.parts[i], &self.parts[j]);
            let mut policy = OverlapPolicy::new(effective, &a.geometry, &b.geometry);
            traverse(&a.geometry, &b.geometry, &relative(&a.world, &b.world), &mut policy);
            policy.any.then(|| Interference {
                first_part: i,
                second_part: j,
                first_face: policy.face_a,
                second_face: policy.face_b,
                first_faces_hit: policy.faces_a,
                second_faces_hit: policy.faces_b,
                at: a.world.apply(policy.at).arr(),
            })
        }))
    }

    fn pair_distance(&self, i: usize, j: usize, seed_sq: f64) -> DistancePolicy {
        let (a, b) = (&self.parts[i], &self.parts[j]);
        let mut policy = DistancePolicy::new(seed_sq);
        traverse(&a.geometry, &b.geometry, &relative(&a.world, &b.world), &mut policy);
        policy
    }

    fn clearance_of(&self, i: usize, j: usize, max_distance: f64) -> Option<Clearance> {
        let q = self.pair_distance(i, j, max_distance * max_distance);
        // Both witnesses are in the FIRST part's rest frame; both go to world through it.
        let w = &self.parts[i].world;
        q.found.then(|| Clearance { first_part: i, second_part: j, distance: q.best_sq.sqrt(), on_first: w.apply(q.on_a).arr(), on_second: w.apply(q.on_b).arr() })
    }

    /// Minimum distance of every pair closer than `max_distance`. The cutoff is not a
    /// post-filter: it feeds the broad phase and seeds each traversal, so a small cutoff is much
    /// faster than a large one.
    pub fn clearances(&mut self, max_distance: f64) -> Result<(Vec<Clearance>, SceneStats), SceneError> {
        if !(max_distance > 0.0) {
            return invalid("max distance must be positive");
        }
        self.refit();
        let pairs = self.all_pairs();
        Ok(self.run_pairs(&pairs, max_distance, |i, j| self.clearance_of(i, j, max_distance)))
    }

    /// Resolves a moving / stationary pair of lists: moving de-duplicated; stationary the given
    /// list (empty: every other part) minus anything moving -- one part cannot be on both sides.
    pub(crate) fn split_sets(&self, moving: &[usize], stationary: &[usize]) -> Result<(Vec<usize>, Vec<usize>), SceneError> {
        if moving.is_empty() {
            return invalid("the moving set is empty");
        }
        let n = self.parts.len();
        let mut is_moving = vec![false; n];
        let mut m = Vec::new();
        for &i in moving {
            if i >= n {
                return invalid(format!("moving part index {i} is out of range ({n} parts)"));
            }
            if !is_moving[i] {
                is_moving[i] = true;
                m.push(i);
            }
        }
        let mut seen = vec![false; n];
        let mut s = Vec::new();
        let mut admit = |i: usize| {
            if !is_moving[i] && !seen[i] {
                seen[i] = true;
                s.push(i);
            }
        };
        if stationary.is_empty() {
            (0..n).for_each(&mut admit);
        } else {
            for &i in stationary {
                if i >= n {
                    return invalid(format!("stationary part index {i} is out of range ({n} parts)"));
                }
                admit(i);
            }
        }
        if s.is_empty() {
            return invalid("nothing is stationary: every listed part is also moving");
        }
        Ok((m, s))
    }

    /// Clearance between a MOVING set and a STATIONARY set in one call: every (moving,
    /// stationary) pair within `max_distance`, the moving part first. An empty `stationary` means
    /// every part not moving; a part in both lists counts as moving. `pairs_total` is
    /// |moving| x |stationary|.
    pub fn clearances_between(&mut self, moving: &[usize], stationary: &[usize], max_distance: f64) -> Result<(Vec<Clearance>, SceneStats), SceneError> {
        if !(max_distance > 0.0) {
            return invalid("max distance must be positive");
        }
        let (m, s) = self.split_sets(moving, stationary)?;
        self.refit();
        let pairs: Vec<(usize, usize)> = m.iter().flat_map(|&i| s.iter().map(move |&j| (i, j))).collect();
        Ok(self.run_pairs(&pairs, max_distance, |i, j| self.clearance_of(i, j, max_distance)))
    }

    /// Minimum distance between two specific parts, ignoring the broad phase. Reports
    /// `max_distance` (and `found` false) when they are further apart than it: the traversal
    /// stops early on purpose.
    pub fn distance(&mut self, first: usize, second: usize, max_distance: f64) -> Result<DistanceResult, SceneError> {
        if !(max_distance > 0.0) {
            return invalid("max distance must be positive");
        }
        self.check(first, "first")?;
        self.check(second, "second")?;
        if first == second {
            return invalid("a part's distance to itself is not a clearance");
        }
        self.refit();
        let q = self.pair_distance(first, second, max_distance * max_distance);
        let w = &self.parts[first].world;
        Ok(if q.found {
            DistanceResult { distance: q.best_sq.sqrt(), found: true, on_first: w.apply(q.on_a).arr(), on_second: w.apply(q.on_b).arr() }
        } else {
            DistanceResult { distance: max_distance, found: false, on_first: [0.0; 3], on_second: [0.0; 3] }
        })
    }

    /// Approximate shared volume of two parts and the box of the overlap. `resolution` (4..=1024)
    /// grids the two non-integrated axes; relative error is roughly 1/resolution, cost
    /// O(resolution^2 log T). 64 is a good default.
    pub fn overlap_volume(&mut self, first: usize, second: usize, resolution: u32) -> Result<OverlapVolume, SceneError> {
        self.check(first, "first")?;
        self.check(second, "second")?;
        if first == second {
            return invalid("a part's overlap with itself is not an interference");
        }
        if !(4..=1024).contains(&resolution) {
            return invalid("resolution must be between 4 and 1024");
        }
        self.refit();
        let (a, b) = (&self.parts[first], &self.parts[second]);
        Ok(volume::measure(&a.geometry, &a.world, a.lo, a.hi, &b.geometry, &b.world, b.lo, b.hi, resolution))
    }

    pub(crate) fn parts(&self) -> &[Part] {
        &self.parts
    }
}

/// Squared box separation, re-exported for the motion module.
#[inline]
pub(crate) fn box_gap_sq(alo: V3, ahi: V3, blo: V3, bhi: V3) -> f64 {
    box_sq_distance(alo, ahi, blo, bhi)
}
