//! Approximate shared volume of two posed parts, by ray stabbing.
//!
//! WHY NOT A BOOLEAN: on MechFaber's 33-part machine the exact intersection volume cost 59.7 s over
//! 32 calls, 59.7 s of it ONE pathological pair. The question asked of this number -- "a bearing
//! seated in its housing, or a link swallowed by its actuator" -- separates ~0.1% of a part's
//! volume from ~8%, an 80x discrimination a mesh resolves with room to spare.

use crate::geometry::PartGeometry;
use crate::math::{Rigid, V3};
use crate::predicates::{ray_hits_box, ray_hits_triangle};

/// The shared volume of two parts ([`crate::Scene::overlap_volume`]).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OverlapVolume {
    /// 0 when the parts do not overlap.
    pub volume: f64,
    /// Box of the overlapping region; zero when the volume is 0. Grown by half a cell in the two
    /// gridded axes, since samples are cell centres and a clash box smaller than the clash is the
    /// wrong way to be wrong.
    pub bounds_min: [f64; 3],
    pub bounds_max: [f64; 3],
    /// Axis integrated exactly (0 x, 1 y, 2 z): the longest of the overlap box.
    pub axis: u32,
    /// Grid on the other two axes.
    pub resolution: u32,
    /// Area of one grid cell: the quantisation.
    pub cell_area: f64,
    /// Scanlines integrated.
    pub rays: u32,
    /// Scanlines skipped because one mesh was crossed an ODD number of times (a ray grazing an
    /// edge). A few are normal; a large fraction means a mesh is not watertight and the volume is
    /// an underestimate.
    pub rays_skipped: u32,
}

impl OverlapVolume {
    /// Fraction of scanlines skipped on a parity failure.
    pub fn skipped_fraction(&self) -> f64 {
        let all = self.rays + self.rays_skipped;
        if all == 0 {
            0.0
        } else {
            f64::from(self.rays_skipped) / f64::from(all)
        }
    }

    /// Under 5% of scanlines skipped (MechFaber's `IsReliable`).
    pub fn is_reliable(&self) -> bool {
        self.skipped_fraction() < 0.05
    }
}

/// Appends the crossings of a world ray (axis-aligned, along `axis`) with a posed part, taking the
/// ray into the part's rest frame once.
/// One crossing of a ray with a mesh: depth along the ray, which mesh (0 or 1), and whether the
/// ray goes in (true) or out of that mesh there, from the triangle's outward winding.
type Crossing = (f64, u8, bool);

fn collect(g: &PartGeometry, to_local: &Rigid, origin: V3, axis: usize, which: u8, out: &mut Vec<Crossing>, stack: &mut Vec<u32>) {
    let mut dir = V3::ZERO;
    dir[axis] = 1.0;
    let o = to_local.apply(origin);
    let d = to_local.rotate(dir);
    stack.clear();
    stack.push(0);
    while let Some(n) = stack.pop() {
        let node = &g.tree.nodes[n as usize];
        if !ray_hits_box(o, d, node.lo, node.hi, 1.0e-9) {
            continue;
        }
        if node.is_leaf() {
            for p in node.first as usize..(node.first + node.count) as usize {
                let tri = &g.tris[p];
                if let Some(t) = ray_hits_triangle(o, d, tri) {
                    let entering = (tri[1] - tri[0]).cross(tri[2] - tri[0]).dot(d) < 0.0;
                    out.push((t, which, entering));
                }
            }
        } else {
            stack.push(node.first);
            stack.push(node.first + 1);
        }
    }
}

/// Ray stabbing over the intersection of the two UNPADDED world boxes. Explicit transforms and
/// boxes, because the sweep asks at poses no part has been placed in.
#[allow(clippy::too_many_arguments)]
pub(crate) fn measure(a: &PartGeometry, a_world: &Rigid, a_lo: V3, a_hi: V3, b: &PartGeometry, b_world: &Rigid, b_lo: V3, b_hi: V3, resolution: u32) -> OverlapVolume {
    let mut out = OverlapVolume { resolution, ..OverlapVolume::default() };
    let lo = a_lo.max(b_lo);
    let hi = a_hi.min(b_hi);
    if lo.x >= hi.x || lo.y >= hi.y || lo.z >= hi.z {
        return out;
    }
    // Integrate along the LONGEST axis, leaving the smallest cross-section to be gridded.
    let mut axis = 0;
    for k in 1..3 {
        if hi[k] - lo[k] > hi[axis] - lo[axis] {
            axis = k;
        }
    }
    let u = (axis + 1) % 3;
    let v = (axis + 2) % 3;
    let res = f64::from(resolution);
    let du = (hi[u] - lo[u]) / res;
    let dv = (hi[v] - lo[v]) / res;
    let cell = du * dv;
    out.cell_area = cell;
    out.axis = axis as u32;

    // The ray must start outside BOTH PARTS, not merely before the overlap box: starting at the
    // box often starts inside one part, every scanline fails parity, and the volume comes back a
    // plausible 0.0.
    let span = a_hi[axis].max(b_hi[axis]) - a_lo[axis].min(b_lo[axis]);
    let launch = a_lo[axis].min(b_lo[axis]) - 0.01 * span - 1.0;
    let to_a = a_world.inverse();
    let to_b = b_world.inverse();

    let mut total = 0.0;
    let (mut rays, mut skipped) = (0u32, 0u32);
    let mut any = false;
    let (mut bmin, mut bmax) = (V3::ZERO, V3::ZERO);
    let mut hits: Vec<Crossing> = Vec::with_capacity(64);
    // Two crossings of one mesh at the same depth in the same direction are one crossing seen by
    // the two triangles sharing the edge (or the triangles around the vertex) the ray passes
    // through: the ray-triangle test counts edges as inside. A real in/out pair has opposite
    // directions and is kept. Without this, every scanline over a planar face's diagonal fails
    // parity and its row of the grid is lost (a 1/resolution under-read on any planar overlap).
    let merge_eps = 1.0e-9 * (span + 1.0);
    let mut stack: Vec<u32> = Vec::with_capacity(64);

    for i in 0..resolution {
        for j in 0..resolution {
            // CELL CENTRES, not grid lines: a ray on a grid line lands exactly on the shared edge
            // of box geometry, where a crossing is ambiguous and parity breaks.
            let mut origin = V3::ZERO;
            origin[axis] = launch;
            origin[u] = lo[u] + (f64::from(i) + 0.5) * du;
            origin[v] = lo[v] + (f64::from(j) + 0.5) * dv;
            hits.clear();
            collect(a, &to_a, origin, axis, 0, &mut hits, &mut stack);
            collect(b, &to_b, origin, axis, 1, &mut hits, &mut stack);
            if hits.is_empty() {
                rays += 1;
                continue;
            }
            hits.sort_unstable_by(|x, y| x.1.cmp(&y.1).then(x.0.total_cmp(&y.0)));
            hits.dedup_by(|later, kept| later.1 == kept.1 && later.2 == kept.2 && (later.0 - kept.0).abs() <= merge_eps);
            // Parity per mesh: a closed surface is crossed an even number of times.
            let odd_a = hits.iter().filter(|h| h.1 == 0).count() % 2 != 0;
            let odd_b = hits.iter().filter(|h| h.1 == 1).count() % 2 != 0;
            if odd_a || odd_b {
                skipped += 1;
                continue;
            }
            rays += 1;
            hits.sort_unstable_by(|x, y| x.0.total_cmp(&y.0));
            // One walk, two depth counters: inside both exactly where both are set.
            let mut depth = [false, false];
            let mut from = 0.0;
            let mut inside = false;
            for &(t, which, _) in &hits {
                let was = inside;
                depth[which as usize] = !depth[which as usize];
                inside = depth[0] && depth[1];
                if !was && inside {
                    from = t;
                } else if was && !inside {
                    let a0 = from.max(lo[axis] - origin[axis]);
                    let a1 = t.min(hi[axis] - origin[axis]);
                    if a1 > a0 {
                        total += a1 - a0;
                        let mut p0 = origin;
                        let mut p1 = origin;
                        p0[axis] += a0;
                        p1[axis] += a1;
                        if !any {
                            any = true;
                            bmin = p0;
                            bmax = p1;
                        } else {
                            bmin = bmin.min(p0);
                            bmax = bmax.max(p1);
                        }
                    }
                }
            }
        }
    }
    out.volume = total * cell;
    out.rays = rays;
    out.rays_skipped = skipped;
    if any {
        bmin[u] -= 0.5 * du;
        bmax[u] += 0.5 * du;
        bmin[v] -= 0.5 * dv;
        bmax[v] += 0.5 * dv;
        out.bounds_min = bmin.arr();
        out.bounds_max = bmax.arr();
    }
    out
}
