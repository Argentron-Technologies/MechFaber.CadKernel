//! Pair traversal of two parts' BVHs, with one part mapped into the other's frame as it goes, and
//! the policies the queries run through it.

use std::collections::HashSet;

use crate::bvh::Tree;
use crate::geometry::PartGeometry;
use crate::math::{box_sq_distance, transform_box, Rigid, V3};
use crate::predicates::{sweep_entry, triangle_cast, triangle_triangle_sq, triangles_touch, CONTACT_SQ};

/// What a traversal asks of a query. Metrics are "smaller is better".
pub(crate) trait Policy {
    fn keep(&self, metric: f64) -> bool;
    fn node_metric(&self, ta: &Tree, na: usize, tb: &Tree, nb: usize, rel: &Rigid, inv: &Rigid) -> f64;
    /// Returns true when the policy has its answer and the traversal may stop.
    fn accept(&mut self, pa: usize, pb: usize, va: &[V3; 3], vb: &[V3; 3]) -> bool;
}

/// Box-box separation of a node pair, squared, measured from BOTH sides. Re-boxing B into A's
/// frame is exact for A's box and loose for B's; the reverse is the other way round. Each is a
/// lower bound, so the larger is too, and far tighter at angles where either alone grew by up to
/// sqrt(3). The second side is only paid for when the first did not settle the pair.
#[inline]
fn separation(ta: &Tree, na: usize, tb: &Tree, nb: usize, rel: &Rigid, inv: &Rigid, keep: impl Fn(f64) -> bool) -> f64 {
    let a = &ta.nodes[na];
    let b = &tb.nodes[nb];
    let (lo, hi) = transform_box(rel, b.lo, b.hi);
    let mut result = box_sq_distance(a.lo, a.hi, lo, hi);
    if !rel.identity && keep(result) {
        let (lo, hi) = transform_box(inv, a.lo, a.hi);
        result = result.max(box_sq_distance(lo, hi, b.lo, b.hi));
    }
    result
}

/// Visits the triangle pairs of two parts whose node boxes the policy keeps, in A's REST frame:
/// `rel` maps B's rest frame into it, so A's boxes and triangles are used as stored and only B's
/// are moved -- node boxes re-boxed through the relative rotation, leaf triangles transformed
/// three vertices at a time. Neither BVH is touched.
///
/// Best-first: the children of a split are pushed worst-first so the best is taken next, and an
/// entry the policy stops keeping (a distance incumbent that has since tightened) is dropped when
/// popped rather than expanded.
pub(crate) fn traverse<P: Policy>(a: &PartGeometry, b: &PartGeometry, rel: &Rigid, policy: &mut P) {
    let ta = &a.tree;
    let tb = &b.tree;
    if ta.nodes.is_empty() || tb.nodes.is_empty() {
        return;
    }
    let inv = rel.inverse();
    let root = policy.node_metric(ta, 0, tb, 0, rel, &inv);
    if !policy.keep(root) {
        return;
    }
    let mut stack: Vec<(u32, u32, f64)> = Vec::with_capacity(128);
    stack.push((0, 0, root));
    while let Some((na, nb, metric)) = stack.pop() {
        if !policy.keep(metric) {
            continue;
        }
        let node_a = ta.nodes[na as usize];
        let node_b = tb.nodes[nb as usize];
        match (node_a.is_leaf(), node_b.is_leaf()) {
            (true, true) => {
                let (a0, a1) = (node_a.first as usize, (node_a.first + node_a.count) as usize);
                for pb in node_b.first as usize..(node_b.first + node_b.count) as usize {
                    let mut vb = b.tris[pb];
                    if !rel.identity {
                        vb = [rel.apply(vb[0]), rel.apply(vb[1]), rel.apply(vb[2])];
                    }
                    for pa in a0..a1 {
                        if policy.accept(pa, pb, &a.tris[pa], &vb) {
                            return; // the policy has its answer
                        }
                    }
                }
            }
            (false, false) => {
                // Split both, and push the four child pairs worst-first. Splitting only the larger
                // node was measured 10-25% slower in MechFaber across overlap, clearance and sweep.
                let (al, ar) = (node_a.first, node_a.first + 1);
                let (bl, br) = (node_b.first, node_b.first + 1);
                let mut children = [
                    (al, bl, policy.node_metric(ta, al as usize, tb, bl as usize, rel, &inv)),
                    (al, br, policy.node_metric(ta, al as usize, tb, br as usize, rel, &inv)),
                    (ar, bl, policy.node_metric(ta, ar as usize, tb, bl as usize, rel, &inv)),
                    (ar, br, policy.node_metric(ta, ar as usize, tb, br as usize, rel, &inv)),
                ];
                children.sort_unstable_by(|x, y| y.2.total_cmp(&x.2));
                for c in children {
                    if policy.keep(c.2) {
                        stack.push(c);
                    }
                }
            }
            (leaf_a, _) => {
                let (mut first, mut second) = if !leaf_a {
                    let (l, r) = (node_a.first, node_a.first + 1);
                    (
                        (l, nb, policy.node_metric(ta, l as usize, tb, nb as usize, rel, &inv)),
                        (r, nb, policy.node_metric(ta, r as usize, tb, nb as usize, rel, &inv)),
                    )
                } else {
                    let (l, r) = (node_b.first, node_b.first + 1);
                    (
                        (na, l, policy.node_metric(ta, na as usize, tb, l as usize, rel, &inv)),
                        (na, r, policy.node_metric(ta, na as usize, tb, r as usize, rel, &inv)),
                    )
                };
                if second.2 < first.2 {
                    std::mem::swap(&mut first, &mut second);
                }
                if policy.keep(second.2) {
                    stack.push(second);
                }
                if policy.keep(first.2) {
                    stack.push(first);
                }
            }
        }
    }
}

/// Minimum distance below an incumbent. Seeding the incumbent with a cutoff is what makes a cutoff
/// cheap rather than a post-filter: node pairs further apart are dropped at the top of the tree.
pub(crate) struct DistancePolicy {
    pub best_sq: f64,
    pub on_a: V3,
    pub on_b: V3,
    pub tri_a: usize,
    pub tri_b: usize,
    pub found: bool,
}

impl DistancePolicy {
    pub fn new(seed_sq: f64) -> DistancePolicy {
        DistancePolicy { best_sq: seed_sq, on_a: V3::ZERO, on_b: V3::ZERO, tri_a: 0, tri_b: 0, found: false }
    }
}

impl Policy for DistancePolicy {
    #[inline]
    fn keep(&self, metric: f64) -> bool {
        metric < self.best_sq
    }
    #[inline]
    fn node_metric(&self, ta: &Tree, na: usize, tb: &Tree, nb: usize, rel: &Rigid, inv: &Rigid) -> f64 {
        separation(ta, na, tb, nb, rel, inv, |m| self.keep(m))
    }
    #[inline]
    fn accept(&mut self, pa: usize, pb: usize, va: &[V3; 3], vb: &[V3; 3]) -> bool {
        let (d, x, y) = triangle_triangle_sq(va, vb, self.best_sq);
        if d < self.best_sq {
            self.best_sq = d;
            self.on_a = x;
            self.on_b = y;
            self.tri_a = pa;
            self.tri_b = pb;
            self.found = true;
        }
        self.best_sq <= 0.0 // nothing beats touching
    }
}

/// Every face pair whose triangles come within a tolerance.
pub(crate) struct OverlapPolicy<'g> {
    tolerance_sq: f64,
    a: &'g PartGeometry,
    b: &'g PartGeometry,
    pairs: HashSet<u64>,
    hit_a: Vec<bool>,
    hit_b: Vec<bool>,
    pub faces_a: u32,
    pub faces_b: u32,
    pub any: bool,
    pub face_a: u32,
    pub face_b: u32,
    pub at: V3,
}

impl<'g> OverlapPolicy<'g> {
    pub fn new(tolerance: f64, a: &'g PartGeometry, b: &'g PartGeometry) -> OverlapPolicy<'g> {
        OverlapPolicy {
            tolerance_sq: tolerance * tolerance,
            a,
            b,
            pairs: HashSet::new(),
            hit_a: vec![false; a.face_count as usize],
            hit_b: vec![false; b.face_count as usize],
            faces_a: 0,
            faces_b: 0,
            any: false,
            face_a: 0,
            face_b: 0,
            at: V3::ZERO,
        }
    }
}

impl Policy for OverlapPolicy<'_> {
    #[inline]
    fn keep(&self, metric: f64) -> bool {
        metric <= self.tolerance_sq
    }
    #[inline]
    fn node_metric(&self, ta: &Tree, na: usize, tb: &Tree, nb: usize, rel: &Rigid, inv: &Rigid) -> f64 {
        separation(ta, na, tb, nb, rel, inv, |m| self.keep(m))
    }
    fn accept(&mut self, pa: usize, pb: usize, va: &[V3; 3], vb: &[V3; 3]) -> bool {
        let fa = self.a.face[pa];
        let fb = self.b.face[pb];
        // Once a face pair is known to overlap, its remaining triangle pairs cannot change it.
        let key = (u64::from(fa) << 32) | u64::from(fb);
        if self.pairs.contains(&key) {
            return false;
        }
        let at = if self.tolerance_sq <= CONTACT_SQ {
            match triangles_touch(va, vb) {
                Some(x) => x,
                None => return false,
            }
        } else {
            let (d, x, y) = triangle_triangle_sq(va, vb, self.tolerance_sq);
            if d > self.tolerance_sq {
                return false;
            }
            (x + y) * 0.5
        };
        self.pairs.insert(key);
        if !self.hit_a[fa as usize] {
            self.hit_a[fa as usize] = true;
            self.faces_a += 1;
        }
        if !self.hit_b[fb as usize] {
            self.hit_b[fb as usize] = true;
            self.faces_b += 1;
        }
        // The first pair found is the representative, with its witness taken from the triangles
        // that overlap: the face pair and the point describe the same contact by construction.
        if !self.any {
            self.any = true;
            self.face_a = fa;
            self.face_b = fb;
            self.at = at;
        }
        false // every overlapping face counts, so never stop early
    }
}

/// The first closing contact of A, translating, with B -- A's frame throughout, B mapped in.
pub(crate) struct CastPolicy {
    /// A's travel in A's frame, unit.
    pub direction: V3,
    /// The same travel in B's frame, for the second box test.
    pub direction_in_b: V3,
    pub best: f64,
    pub at: V3,
    pub normal: V3,
    pub feature: i32,
    pub found: bool,
}

impl Policy for CastPolicy {
    #[inline]
    fn keep(&self, enter: f64) -> bool {
        enter < self.best
    }
    /// When the swept node boxes first meet, from both frames; the later is still a lower bound
    /// on when the triangles inside can.
    fn node_metric(&self, ta: &Tree, na: usize, tb: &Tree, nb: usize, rel: &Rigid, inv: &Rigid) -> f64 {
        let a = &ta.nodes[na];
        let b = &tb.nodes[nb];
        let (lo, hi) = transform_box(rel, b.lo, b.hi);
        let mut enter = sweep_entry(a.lo, a.hi, lo, hi, self.direction, self.best);
        if !rel.identity && self.keep(enter) {
            let (lo, hi) = transform_box(inv, a.lo, a.hi);
            enter = enter.max(sweep_entry(lo, hi, b.lo, b.hi, self.direction_in_b, self.best));
        }
        enter
    }
    fn accept(&mut self, _: usize, _: usize, va: &[V3; 3], vb: &[V3; 3]) -> bool {
        if let Some(h) = triangle_cast(va, vb, self.direction, self.best) {
            if h.t < self.best {
                self.best = h.t;
                self.at = h.at;
                self.normal = h.normal;
                self.feature = h.feature;
                self.found = true;
            }
        }
        self.best <= 0.0 // blocked at the start: nothing is earlier
    }
}
