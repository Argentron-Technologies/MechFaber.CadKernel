//! Motion queries: the continuous sweep (conservative advancement) and the exact translation cast.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::math::{relative, transform_box, Rigid, V3, INF};
use crate::traverse::{traverse, CastPolicy, DistancePolicy, Policy};
use crate::{box_gap_sq, invalid, volume, Clock, Scene, SceneError};

/// The kind of rigid motion a sweep makes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Motion {
    /// About the axis through `origin`; the range is in radians.
    #[default]
    Rotate,
    /// Along the axis; the range is in model units along the UNIT axis.
    Translate,
}

/// A continuous clearance check: one rigid motion of the moving set from `start` to `end`, on top
/// of its current pose, against the stationary set. See [`Scene::sweep`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweepParams {
    /// A point on the axis; ignored for a translation.
    pub origin: [f64; 3],
    /// Direction; need not be unit.
    pub axis: [f64; 3],
    /// Both RELATIVE TO THE CURRENT POSE; `end < start` sweeps backwards.
    pub start: f64,
    pub end: f64,
    /// Required clearance: a distance at or below it is a hit.
    pub threshold: f64,
    /// Positive: how far below the threshold a dip may go unseen.
    pub tolerance: f64,
    /// Cap on one stride, in the motion's units; 0 = none.
    pub max_step: f64,
    /// Floor on one stride; 0 = none. Bounds the walk at range / min_step poses and gives up the
    /// no-miss guarantee inside floored strides (counted in `floored_steps`).
    pub min_step: f64,
    /// Positive: a pose within the threshold is a COLLISION only when some pair shares more than this
    /// volume (32 x 32 ray grid); otherwise it is contact, counted and walked through.
    pub contact_volume: f64,
    pub motion: Motion,
    /// Evaluation budget; 0 = 100000.
    pub max_steps: u32,
    pub stop_at_first_hit: bool,
    /// Bracket the minimum distance itself to `tolerance` (Piyavskii-Shubert).
    pub refine_minimum: bool,
}

impl Default for SweepParams {
    fn default() -> SweepParams {
        SweepParams {
            origin: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            start: 0.0,
            end: 0.0,
            threshold: 0.0,
            tolerance: 0.01,
            max_step: 0.0,
            min_step: 0.0,
            contact_volume: 0.0,
            motion: Motion::Rotate,
            max_steps: 0,
            stop_at_first_hit: false,
            refine_minimum: false,
        }
    }
}

/// What a sweep found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweepResult {
    /// Smallest distance EVALUATED: an upper bound on the true minimum (infinity if none).
    pub min_distance: f64,
    /// CERTIFIED: the true minimum over the range walked is at least this. With
    /// `refine_minimum` the bracket `[min_lower_bound, min_distance]` is at most `tolerance` wide.
    pub min_lower_bound: f64,
    /// Sweep parameter at `min_distance`.
    pub min_at: f64,
    /// Witness on the moving part at `min_at`, world.
    pub on_first: [f64; 3],
    /// Witness on the stationary part.
    pub on_second: [f64; 3],
    /// First COLLISION (see `contact_volume`); first contact is within tolerance / speed before.
    pub first_hit_at: Option<f64>,
    pub elapsed_ms: f64,
    /// First pose within the threshold, collision or not.
    pub first_touch_at: Option<f64>,
    pub min_first_part: Option<usize>,
    pub min_second_part: Option<usize>,
    pub hit: bool,
    /// Poses evaluated.
    pub steps: u32,
    /// The budget ran out before `end`.
    pub truncated: bool,
    /// Pair traversals across all steps.
    pub pairs_tested: u32,
    /// Strides lengthened to `min_step`: unguaranteed.
    pub floored_steps: u32,
    /// Poses within the threshold but under `contact_volume`.
    pub contact_poses: u32,
}

/// The first closing contact of a translation ([`Scene::cast`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CastResult {
    /// Distance moved before first contact; `max_travel` when none.
    pub travel: f64,
    /// The contact point, world, on the stationary part.
    pub at: [f64; 3],
    /// Unit normal of the contact, pointing against the travel.
    pub normal: [f64; 3],
    pub elapsed_ms: f64,
    pub hit: bool,
    pub moving_part: Option<usize>,
    pub stationary_part: Option<usize>,
    /// [`crate::MOVING_VERTEX`], [`crate::STATIONARY_VERTEX`], [`crate::EDGE_ON_EDGE`]; -1 none.
    pub feature: i32,
    pub pairs_tested: u32,
}

/// The closest triangle pair last time, re-measured first at the next pose (closest-feature
/// tracking): it hands the traversal an incumbent usually within a hair of the answer.
#[derive(Clone, Copy)]
struct Feature {
    moving: usize,
    stationary: usize,
    tri_moving: usize,
    tri_fixed: usize,
}

#[derive(Clone, Copy)]
struct SetDistance {
    sq: f64,
    pair: Option<(usize, usize)>,
    on_moving: V3,
    on_fixed: V3,
}

#[derive(Clone, Copy)]
struct Sample {
    s: f64,
    d: f64,
}

struct Interval {
    floor: f64,
    a: Sample,
    b: Sample,
}

impl PartialEq for Interval {
    fn eq(&self, o: &Interval) -> bool {
        self.floor == o.floor
    }
}
impl Eq for Interval {}
impl PartialOrd for Interval {
    fn partial_cmp(&self, o: &Interval) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Interval {
    // BinaryHeap is a max-heap: invert so the LOWEST floor is on top.
    fn cmp(&self, o: &Interval) -> Ordering {
        o.floor.total_cmp(&self.floor)
    }
}

impl Scene {
    /// Minimum distance between every moving part, moved by `motion`, and every stationary part,
    /// below `bound_sq`. Pairs are visited nearest-box-first so the incumbent tightens early.
    fn set_distance(&self, moving: &[usize], stationary: &[usize], motion: &Rigid, bound_sq: f64, feature: &mut Option<Feature>, traversals: &mut u32) -> SetDistance {
        let parts = self.parts();
        let world: Vec<Rigid> = moving.iter().map(|&m| Rigid::compose(motion, &parts[m].world)).collect();
        let boxes: Vec<(V3, V3)> = moving.iter().zip(&world).map(|(&m, w)| parts[m].geometry.world_box(w)).collect();
        let mut out = SetDistance { sq: INF, pair: None, on_moving: V3::ZERO, on_fixed: V3::ZERO };
        let mut best_sq = bound_sq;

        let consider = |mi: usize, s: usize, q: &DistancePolicy, out: &mut SetDistance, best_sq: &mut f64, feature: &mut Option<Feature>| {
            if q.found && q.best_sq < *best_sq {
                *best_sq = q.best_sq;
                out.sq = q.best_sq;
                out.pair = Some((moving[mi], s));
                out.on_moving = world[mi].apply(q.on_a);
                out.on_fixed = world[mi].apply(q.on_b);
                *feature = Some(Feature { moving: moving[mi], stationary: s, tri_moving: q.tri_a, tri_fixed: q.tri_b });
            }
        };

        if let Some(f) = *feature {
            if let Some(mi) = moving.iter().position(|&m| m == f.moving) {
                let (a, b) = (&parts[f.moving], &parts[f.stationary]);
                let rel = relative(&world[mi], &b.world);
                let va = a.geometry.tris[f.tri_moving];
                let t = b.geometry.tris[f.tri_fixed];
                let vb = [rel.apply(t[0]), rel.apply(t[1]), rel.apply(t[2])];
                let mut seed = DistancePolicy::new(best_sq);
                seed.accept(f.tri_moving, f.tri_fixed, &va, &vb);
                consider(mi, f.stationary, &seed, &mut out, &mut best_sq, feature);
            }
        }

        let mut candidates: Vec<(f64, usize, usize)> = Vec::with_capacity(moving.len() * stationary.len());
        for (mi, &(lo, hi)) in boxes.iter().enumerate() {
            for &s in stationary {
                let metric = box_gap_sq(lo, hi, parts[s].lo, parts[s].hi);
                if metric < best_sq {
                    candidates.push((metric, mi, s));
                }
            }
        }
        candidates.sort_by(|x, y| x.0.total_cmp(&y.0));
        for &(metric, mi, s) in &candidates {
            if metric >= best_sq {
                break; // sorted: nothing further can beat the incumbent
            }
            let (a, b) = (&parts[moving[mi]], &parts[s]);
            *traversals += 1;
            let mut q = DistancePolicy::new(best_sq);
            traverse(&a.geometry, &b.geometry, &relative(&world[mi], &b.world), &mut q);
            consider(mi, s, &q, &mut out, &mut best_sq, feature);
            if best_sq <= 0.0 {
                break;
            }
        }
        out
    }

    /// Fastest any point of the moving set travels per unit of the sweep parameter: the Lipschitz
    /// constant of the distance. Radius from the axis for a rotation, taken at the corners of the
    /// frontier boxes (distance to a line is convex), 1 for a translation along a unit axis.
    fn motion_speed(&self, moving: &[usize], rotation: bool, origin: V3, axis: V3) -> f64 {
        if !rotation {
            return 1.0;
        }
        let mut speed = 0.0f64;
        for &m in moving {
            let part = &self.parts()[m];
            for &n in &part.geometry.frontier {
                let node = &part.geometry.tree.nodes[n as usize];
                let (lo, hi) = transform_box(&part.world, node.lo, node.hi);
                for corner in 0..8 {
                    let p = V3::new(if corner & 1 != 0 { hi.x } else { lo.x }, if corner & 2 != 0 { hi.y } else { lo.y }, if corner & 4 != 0 { hi.z } else { lo.z });
                    let from = p - origin;
                    let radial = from - axis * from.dot(axis);
                    speed = speed.max(radial.norm());
                }
            }
        }
        speed
    }

    /// Continuous clearance over a motion: the moving set rotates about (or translates along) one
    /// axis from `start` to `end`, on top of its current pose, against the stationary set (sets as
    /// for [`Scene::clearances_between`]).
    ///
    /// METHOD: conservative advancement. At each pose the set-to-set distance `d` is found exactly
    /// (to the mesh); nothing moves faster than `L` per unit parameter, so the distance cannot
    /// cross threshold -/+ tolerance within `(|d - threshold| + tolerance) / L`, and the walk takes
    /// that stride: long in free space and through a violation, short only near the threshold.
    /// `refine_minimum` then brackets the minimum to `tolerance` by splitting only intervals whose
    /// certified floor is still below the best (Piyavskii-Shubert).
    ///
    /// With threshold 0 an overlapping stretch reads 0 throughout and is crossed at tolerance / L
    /// a stride: stop at the first hit, use a positive threshold, or -- for SLIDING FITS -- set
    /// `min_step` and `contact_volume`.
    ///
    /// GUARANTEES over the range walked: no dip more than `tolerance` below the threshold is
    /// missed (outside floored strides); first contact is within tolerance / L before
    /// `first_hit_at`; the true minimum lies in `[min_lower_bound, min_distance]`. Placements are
    /// not modified.
    pub fn sweep(&mut self, moving: &[usize], stationary: &[usize], params: &SweepParams) -> Result<SweepResult, SceneError> {
        let p = params;
        if !p.start.is_finite() || !p.end.is_finite() {
            return invalid("sweep range must be finite");
        }
        if !(p.tolerance > 0.0) || !p.tolerance.is_finite() {
            return invalid("tolerance must be positive");
        }
        if !(p.threshold >= 0.0) {
            return invalid("threshold must not be negative");
        }
        if !(p.max_step >= 0.0) {
            return invalid("max step must not be negative");
        }
        if !(p.min_step >= 0.0) {
            return invalid("min step must not be negative");
        }
        if p.max_step != 0.0 && p.max_step < p.min_step {
            return invalid("max step must not be below min step");
        }
        if !(p.contact_volume >= 0.0) {
            return invalid("contact volume must not be negative");
        }
        let axis_raw = V3::from(p.axis);
        let axis_len = axis_raw.norm();
        if !(axis_len > 1e-300) || !axis_len.is_finite() || !V3::from(p.origin).is_finite() {
            return invalid("sweep axis is a zero vector or not finite");
        }
        let (m_set, s_set) = self.split_sets(moving, stationary)?;
        self.refit();
        let clock = Clock::start();

        let rotation = p.motion == Motion::Rotate;
        let axis = axis_raw * (1.0 / axis_len);
        let origin = V3::from(p.origin);
        let motion_at = |s: f64| -> Rigid {
            if s == 0.0 {
                Rigid::IDENTITY
            } else if rotation {
                Rigid::about_axis(p.origin, axis.arr(), s, [0.0; 3]).unwrap_or(Rigid::IDENTITY)
            } else {
                Rigid::translation((axis * s).arr())
            }
        };
        // Floored so a moving set on the axis steps straight to the end rather than divide by 0.
        let speed = self.motion_speed(&m_set, rotation, origin, axis).max(1.0e-12);
        let direction = if p.end >= p.start { 1.0 } else { -1.0 };
        let max_steps = if p.max_steps > 0 { p.max_steps } else { 100_000 };
        let (tolerance, threshold, min_step, contact) = (p.tolerance, p.threshold, p.min_step, p.contact_volume);

        let mut out = SweepResult {
            min_distance: INF,
            min_lower_bound: INF,
            min_at: 0.0,
            on_first: [0.0; 3],
            on_second: [0.0; 3],
            first_hit_at: None,
            elapsed_ms: 0.0,
            first_touch_at: None,
            min_first_part: None,
            min_second_part: None,
            hit: false,
            steps: 0,
            truncated: false,
            pairs_tested: 0,
            floored_steps: 0,
            contact_poses: 0,
        };
        let mut feature: Option<Feature> = None;
        let mut traversals = 0u32;
        let mut best = INF;
        // An upper bound computed in floating point, nudged so it stays above the answer.
        let widen = |bound: f64| bound * (1.0 + 1.0e-9) + 1.0e-9;

        // One pose: the set-to-set distance at s, searched below `bound` (any neighbouring sample
        // bounds it, since the distance cannot grow faster than `speed`).
        let measure = |s: f64, bound: f64, out: &mut SweepResult, feature: &mut Option<Feature>, traversals: &mut u32, best: &mut f64| -> f64 {
            let bound_sq = if bound.is_finite() { bound * bound } else { INF };
            let motion = motion_at(s);
            let mut eval = self.set_distance(&m_set, &s_set, &motion, bound_sq, feature, traversals);
            if eval.pair.is_none() && bound_sq.is_finite() {
                // Nothing under the bound can only be rounding: search unbounded, not report a hole.
                eval = self.set_distance(&m_set, &s_set, &motion, INF, feature, traversals);
            }
            out.steps += 1;
            let d = if eval.pair.is_some() { eval.sq.sqrt() } else { INF };
            if d < *best {
                *best = d;
                out.min_distance = d;
                out.min_at = s;
                out.min_first_part = eval.pair.map(|x| x.0);
                out.min_second_part = eval.pair.map(|x| x.1);
                out.on_first = eval.on_moving.arr();
                out.on_second = eval.on_fixed.arr();
            }
            d
        };

        // The largest shared volume between any moving and stationary part at s, over pairs whose
        // boxes meet; a coarse 32 x 32 grid tells a fit's mesh sliver from a part driven in.
        let pose_volume = |s: f64| -> f64 {
            let motion = motion_at(s);
            let parts = self.parts();
            let mut worst = 0.0f64;
            for &m in &m_set {
                let a = &parts[m];
                let world = Rigid::compose(&motion, &a.world);
                let (lo, hi) = a.geometry.world_box(&world);
                for &st in &s_set {
                    let b = &parts[st];
                    if box_gap_sq(lo, hi, b.lo, b.hi) > 0.0 {
                        continue;
                    }
                    let v = volume::measure(&a.geometry, &world, lo, hi, &b.geometry, &b.world, b.lo, b.hi, 32);
                    worst = worst.max(v.volume);
                }
            }
            worst
        };

        let mut samples: Vec<Sample> = Vec::new();
        let mut s = p.start;
        loop {
            let bound = match samples.last() {
                Some(last) => widen(last.d + speed * (s - last.s).abs()),
                None => INF,
            };
            let d = measure(s, bound, &mut out, &mut feature, &mut traversals, &mut best);
            samples.push(Sample { s, d });
            if d <= threshold {
                if out.first_touch_at.is_none() {
                    out.first_touch_at = Some(s);
                }
                // VOLUME CONFIRMATION: a sliding fit reads distance 0 for its whole range; with a
                // contact volume set, only a pair sharing more than it is a collision.
                let mut collision = true;
                if contact > 0.0 && pose_volume(s) <= contact {
                    collision = false;
                    out.contact_poses += 1;
                }
                if collision && !out.hit {
                    out.hit = true;
                    out.first_hit_at = Some(s);
                    if p.stop_at_first_hit {
                        break;
                    }
                }
            }
            if s == p.end {
                break;
            }
            if out.steps >= max_steps {
                out.truncated = true;
                break;
            }
            // CONSERVATIVE ADVANCEMENT: a stride nothing of interest fits inside.
            let mut h = ((d - threshold).abs() + tolerance) / speed;
            // THE FLOOR: right for an approach, ruinous for a fit that sits at the threshold.
            if min_step > 0.0 && h < min_step {
                h = min_step;
                out.floored_steps += 1;
            }
            if p.max_step > 0.0 {
                h = h.min(p.max_step);
            }
            if h >= (p.end - s).abs() {
                s = p.end;
            } else {
                s += direction * h;
            }
        }

        // Between two samples the distance falls no faster than `speed` from either end, so its
        // minimum over the interval is at least where those two slopes meet.
        let floor_of = |a: &Sample, b: &Sample| {
            let meet = (a.d + b.d - speed * (b.s - a.s).abs()) * 0.5;
            meet.min(a.d).min(b.d).max(0.0)
        };
        let mut open: BinaryHeap<Interval> = samples.windows(2).map(|w| Interval { floor: floor_of(&w[0], &w[1]), a: w[0], b: w[1] }).collect();

        if p.refine_minimum {
            while let Some(top) = open.peek() {
                if !(best > 0.0 && top.floor < best - tolerance) {
                    break;
                }
                if out.steps >= max_steps {
                    out.truncated = true;
                    break;
                }
                let Some(top) = open.pop() else { break };
                let width = (top.b.s - top.a.s).abs();
                let sign = if top.b.s >= top.a.s { 1.0 } else { -1.0 };
                // Where the two slopes meet, kept off the ends so each split makes progress.
                let offset = ((top.a.d - top.b.d + speed * width) / (2.0 * speed)).clamp(0.01 * width, 0.99 * width);
                let at = top.a.s + sign * offset;
                let bound = widen((top.a.d + speed * offset).min(top.b.d + speed * (width - offset)));
                let middle = Sample { s: at, d: measure(at, bound, &mut out, &mut feature, &mut traversals, &mut best) };
                open.push(Interval { floor: floor_of(&top.a, &middle), a: top.a, b: middle });
                open.push(Interval { floor: floor_of(&middle, &top.b), a: middle, b: top.b });
            }
        }

        // Certified: every sample is at least `best`, and every interval at least its floor.
        out.min_lower_bound = open.peek().map_or(best, |t| best.min(t.floor));
        out.pairs_tested = traversals;
        out.elapsed_ms = clock.ms();
        Ok(out)
    }

    /// EXACT directional distance: how far the moving set can translate along `direction` before
    /// it first touches the stationary set, and where. Sets as for [`Scene::clearances_between`];
    /// placements are not modified.
    ///
    /// Exact to the tessellation: two polyhedra under translation first meet vertex-to-face or
    /// edge-to-edge, so the answer is the least of vertex rays cast both ways and edge-edge
    /// crossings, over the BVHs with node boxes swept along the motion, pairs earliest-first.
    ///
    /// ONLY CLOSING CONTACTS COUNT: surfaces parallel to the motion (a pin's side in its bore)
    /// never stop it, touching or not -- and a set that already interpenetrates is not stopped by
    /// that overlap, only by the next closing contact. Closed, outward-wound meshes are assumed.
    /// `travel` is `max_travel` and `hit` false when nothing is struck; travel 0 with a hit means
    /// blocked at the start.
    pub fn cast(&mut self, moving: &[usize], stationary: &[usize], direction: [f64; 3], max_travel: f64) -> Result<CastResult, SceneError> {
        if !(max_travel > 0.0) || !max_travel.is_finite() {
            return invalid("max travel must be positive and finite");
        }
        let raw = V3::from(direction);
        let len = raw.norm();
        if !(len > 1e-300) || !len.is_finite() {
            return invalid("cast direction is a zero vector or not finite");
        }
        let travel = raw * (1.0 / len);
        let (m_set, s_set) = self.split_sets(moving, stationary)?;
        self.refit();
        let clock = Clock::start();
        let parts = self.parts();
        let mut out = CastResult {
            travel: max_travel,
            at: [0.0; 3],
            normal: [0.0; 3],
            elapsed_ms: 0.0,
            hit: false,
            moving_part: None,
            stationary_part: None,
            feature: -1,
            pairs_tested: 0,
        };
        // Broad phase: when each pair's world boxes first meet along the travel; pairs are opened
        // earliest-first, so the first contact found bounds every later pair.
        let mut candidates: Vec<(f64, usize, usize)> = Vec::new();
        for &m in &m_set {
            for &s in &s_set {
                let (a, b) = (&parts[m], &parts[s]);
                let enter = crate::predicates::sweep_entry(a.lo, a.hi, b.lo, b.hi, travel, max_travel);
                if enter < max_travel {
                    candidates.push((enter, m, s));
                }
            }
        }
        candidates.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut best = max_travel;
        for &(enter, m, s) in &candidates {
            if enter >= best {
                break;
            }
            let (a, b) = (&parts[m], &parts[s]);
            let mut policy = CastPolicy {
                direction: a.world.inverse().rotate(travel),
                direction_in_b: b.world.inverse().rotate(travel),
                best,
                at: V3::ZERO,
                normal: V3::ZERO,
                feature: -1,
                found: false,
            };
            out.pairs_tested += 1;
            traverse(&a.geometry, &b.geometry, &relative(&a.world, &b.world), &mut policy);
            if policy.found && policy.best < best {
                best = policy.best;
                out.hit = true;
                out.travel = best;
                out.moving_part = Some(m);
                out.stationary_part = Some(s);
                out.feature = policy.feature;
                // In A's start frame B never moves, so the contact point (on B) and the normal
                // map to world through A's start transform.
                out.at = a.world.apply(policy.at).arr();
                out.normal = a.world.rotate(policy.normal).arr();
                if best <= 0.0 {
                    break;
                }
            }
        }
        out.elapsed_ms = clock.ms();
        Ok(out)
    }
}

