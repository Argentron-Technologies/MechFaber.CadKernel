//! The assembly interference scene (`solidcore-scene`) over the C ABI: an opaque `ScScene` holding
//! N meshed parts, each with its own BVH, queried pairwise.
//!
//! Result structs are `#[repr(C)]` and blittable, mirroring MechFaber's `occt_scene_part`,
//! `occt_interference`, `occt_clearance`, `occt_overlap_volume`, `occt_scene_stats`,
//! `occt_sweep_params`, `occt_sweep_result` and `occt_cast_result` field for field, in the same
//! order and with the same meaning, with two differences:
//! - **face indices are 0-based** (the B-rep record's face index, as everywhere in this ABI);
//!   MechFaber's were 1-based;
//! - points are `double[3]` and boxes `ScBox { min[3], max[3] }` (same layout as
//!   `occt_pnt` / `occt_bbox`).
//!
//! Function arguments follow this library's conventions: part indices `u32`, counts `usize`,
//! points `double[3]` pointers. Queries that fill a caller buffer write `min(found, capacity)`
//! results, report how many were written through `out_written`, and the true total in
//! `stats.results_found` (`stats` may be null). A scene handle may be used from any thread; calls
//! on one scene are serialised.

use std::sync::{Mutex, MutexGuard};

use solidcore_scene::{Clearance, Motion, OverlapVolume, PartInfo, Scene, SceneError, SceneStats, SweepParams};

use super::*;

/// An interference scene. Create with `sc_scene_create`, free with `sc_scene_destroy`.
pub struct ScScene {
    scene: Mutex<Scene>,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

/// One part (`occt_scene_part`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScScenePart {
    /// 0-based, assignment order.
    pub index: i32,
    pub face_count: i32,
    /// Triangles in the part's own BVH.
    pub triangle_count: i32,
    /// 1 = BVH reused from a live part with the same mesh (or an instance), not built anew.
    pub shares_geometry: i32,
    /// PADDED world bounds at the current pose.
    pub bounds: ScBox,
}

/// Two parts whose tessellations overlap (`occt_interference`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScInterference {
    pub first_part: i32,
    pub second_part: i32,
    /// Representative overlapping faces, 0-BASED, from one triangle pair.
    pub first_face: i32,
    pub second_face: i32,
    /// Faces of each part with at least one overlapping triangle.
    pub first_faces_hit: i32,
    pub second_faces_hit: i32,
    /// A point in the overlap, world.
    pub at: [f64; 3],
}

/// The gap between two parts (`occt_clearance`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScClearance {
    pub first_part: i32,
    pub second_part: i32,
    /// 0.0 when the tessellations touch or overlap.
    pub distance: f64,
    pub on_first: [f64; 3],
    pub on_second: [f64; 3],
}

/// Approximate shared volume (`occt_overlap_volume`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScOverlapVolume {
    pub volume: f64,
    /// Box of the overlapping region; zeroed when the volume is 0.
    pub bounds: ScBox,
    /// Axis integrated exactly (0 x, 1 y, 2 z).
    pub axis: i32,
    pub resolution: i32,
    pub cell_area: f64,
    pub rays: i32,
    /// Scanlines skipped on a parity failure; a large fraction means a mesh is not watertight.
    pub rays_skipped: i32,
}

/// What a pairwise query did (`occt_scene_stats`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSceneStats {
    pub parts: i32,
    pub triangles: i32,
    pub pairs_total: i32,
    pub pairs_rejected: i32,
    pub pairs_tested: i32,
    /// Total found, even when capacity truncated the list.
    pub results_found: i32,
    pub broad_ms: f64,
    pub narrow_ms: f64,
}

/// A continuous clearance check (`occt_sweep_params`); see `solidcore_scene::SweepParams`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSweepParams {
    pub origin: [f64; 3],
    pub axis: [f64; 3],
    pub start: f64,
    pub end: f64,
    pub threshold: f64,
    pub tolerance: f64,
    pub max_step: f64,
    pub min_step: f64,
    pub contact_volume: f64,
    /// 0 rotate about the axis, 1 translate along it.
    pub motion: i32,
    /// 0 = 100000.
    pub max_steps: i32,
    pub stop_at_first_hit: i32,
    pub refine_minimum: i32,
}

/// What a sweep found (`occt_sweep_result`). NaN marks "none" in `first_hit_at` /
/// `first_touch_at`, -1 in the part indices.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSweepResult {
    pub min_distance: f64,
    pub min_lower_bound: f64,
    pub min_at: f64,
    pub on_first: [f64; 3],
    pub on_second: [f64; 3],
    pub first_hit_at: f64,
    pub elapsed_ms: f64,
    pub first_touch_at: f64,
    pub min_first_part: i32,
    pub min_second_part: i32,
    pub hit: i32,
    pub steps: i32,
    pub truncated: i32,
    pub pairs_tested: i32,
    pub floored_steps: i32,
    pub contact_poses: i32,
}

/// The first closing contact of a translation (`occt_cast_result`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScCastResult {
    /// max_travel when nothing is struck.
    pub travel: f64,
    /// Contact point, world, on the stationary part.
    pub at: [f64; 3],
    /// Unit contact normal, against the travel.
    pub normal: [f64; 3],
    pub elapsed_ms: f64,
    pub hit: i32,
    /// -1 when none.
    pub moving_part: i32,
    pub stationary_part: i32,
    /// 0 moving vertex on a face, 1 face onto a stationary vertex, 2 edge on edge; -1 none.
    pub feature: i32,
    pub pairs_tested: i32,
    pub reserved: i32,
}

// The layouts the .NET side mirrors; a change here is an ABI change.
const _: () = {
    assert!(std::mem::size_of::<ScBox>() == 48);
    assert!(std::mem::size_of::<ScScenePart>() == 64);
    assert!(std::mem::size_of::<ScInterference>() == 48);
    assert!(std::mem::size_of::<ScClearance>() == 64);
    assert!(std::mem::size_of::<ScOverlapVolume>() == 80);
    assert!(std::mem::size_of::<ScSceneStats>() == 40);
    assert!(std::mem::size_of::<ScSweepParams>() == 120);
    assert!(std::mem::size_of::<ScSweepResult>() == 128);
    assert!(std::mem::size_of::<ScCastResult>() == 88);
};

fn scene_fail(e: SceneError) -> Fail {
    match e {
        SceneError::EmptyMesh => Fail::new("EmptyMesh", e.to_string()),
        SceneError::InvalidArgument(m) => Fail::new("Argument", m),
    }
}

trait OrFail<T> {
    fn or_fail(self) -> R<T>;
}

impl<T> OrFail<T> for Result<T, SceneError> {
    fn or_fail(self) -> R<T> {
        self.map_err(scene_fail)
    }
}

unsafe fn scene<'a>(p: *const ScScene) -> R<MutexGuard<'a, Scene>> {
    let s = p.as_ref().ok_or_else(|| bad("null scene handle"))?;
    Ok(s.scene.lock().unwrap_or_else(|e| e.into_inner()))
}

unsafe fn parts_list(p: *const u32, n: usize) -> R<Vec<usize>> {
    indices(p, n)
}

fn i32_of(v: usize) -> i32 {
    i32::try_from(v).unwrap_or(i32::MAX)
}

fn opt_i32(v: Option<usize>) -> i32 {
    v.map_or(-1, i32_of)
}

fn sc_box(min: [f64; 3], max: [f64; 3]) -> ScBox {
    ScBox { min, max }
}

fn stats_of(s: &SceneStats) -> ScSceneStats {
    ScSceneStats {
        parts: i32_of(s.parts),
        triangles: i32_of(s.triangles),
        pairs_total: i32_of(s.pairs_total),
        pairs_rejected: i32_of(s.pairs_rejected),
        pairs_tested: i32_of(s.pairs_tested),
        results_found: i32_of(s.results_found),
        broad_ms: s.broad_ms,
        narrow_ms: s.narrow_ms,
    }
}

fn part_of(p: &PartInfo) -> ScScenePart {
    ScScenePart {
        index: i32_of(p.index),
        face_count: p.face_count as i32,
        triangle_count: i32_of(p.triangle_count),
        shares_geometry: i32::from(p.shares_geometry),
        bounds: sc_box(p.bounds_min, p.bounds_max),
    }
}

fn clearance_of(c: &Clearance) -> ScClearance {
    ScClearance { first_part: i32_of(c.first_part), second_part: i32_of(c.second_part), distance: c.distance, on_first: c.on_first, on_second: c.on_second }
}

fn volume_of(v: &OverlapVolume) -> ScOverlapVolume {
    ScOverlapVolume {
        volume: v.volume,
        bounds: sc_box(v.bounds_min, v.bounds_max),
        axis: v.axis as i32,
        resolution: v.resolution as i32,
        cell_area: v.cell_area,
        rays: v.rays as i32,
        rays_skipped: v.rays_skipped as i32,
    }
}

/// Writes `min(items, capacity)` converted results and the count written.
unsafe fn put_results<T, C>(items: &[T], convert: impl Fn(&T) -> C, out: *mut C, capacity: usize, out_written: *mut usize) -> R<()> {
    if capacity > 0 && out.is_null() {
        return Err(bad("null result buffer with a nonzero capacity"));
    }
    let n = items.len().min(capacity);
    for (i, item) in items.iter().take(n).enumerate() {
        out.add(i).write(convert(item));
    }
    put(out_written, n)
}

unsafe fn put_stats(out: *mut ScSceneStats, s: &SceneStats) {
    if !out.is_null() {
        out.write(stats_of(s));
    }
}

fn index(i: u32) -> usize {
    i as usize
}

/// Creates an empty scene.
#[no_mangle]
pub unsafe extern "C" fn sc_scene_create(out: *mut *mut ScScene) -> i32 {
    guard(|| put(out, Box::into_raw(Box::new(ScScene { scene: Mutex::new(Scene::new()) }))))
}

/// Frees a scene (null is ignored). Geometry shared with other live scenes stays alive for them.
#[no_mangle]
pub unsafe extern "C" fn sc_scene_destroy(s: *mut ScScene) {
    if !s.is_null() {
        drop(Box::from_raw(s));
    }
}

export! {
    /// Adds a body, meshed at chord tolerance `chord` (mm) exactly as `sc_mesh` meshes it; face
    /// indices are the record's. `padding` inflates the broad-phase box per side; negative takes
    /// `chord` (the right default: a tessellated box is the inscribed hull). Writes the part index.
    /// Adding the same body (same mesh) again, here or in any live scene, shares its BVH.
    fn sc_scene_add_body(s: *const ScScene, b: *const ScBody, chord: f64, padding: f64, out_index: *mut u32) {
        let mut sc = scene(s)?;
        let bd = body(b)?;
        if !(chord > 0.0) {
            return Err(bad("chord tolerance must be positive"));
        }
        let m = kernel()?.mesh_display(bd.shape(), chord)?;
        let positions: Vec<f64> = m.positions.iter().flat_map(|p| [p.x, p.y, p.z]).collect();
        let triangles: Vec<u32> = m.triangles.iter().flat_map(|t| *t).collect();
        let pad = if padding >= 0.0 { padding } else { chord.max(1e-4) };
        let i = sc.add(&positions, &triangles, &m.tri_face, pad).or_fail()?;
        put(out_index, i as u32)
    }
}

export! {
    /// Adds a part from a raw mesh: `nv` vertices (xyz each), `nt` triangles (3 indices each,
    /// counter-clockwise from outside), `tri_face` the 0-based face per triangle (null: all 0).
    /// Negative `padding`: 0.1% of the part's largest extent.
    fn sc_scene_add_mesh(s: *const ScScene, positions: *const f64, nv: usize, triangles: *const u32, nt: usize, tri_face: *const u32, padding: f64, out_index: *mut u32) {
        let mut sc = scene(s)?;
        let pos = slice(positions, 3 * nv)?;
        let tri = slice(triangles, 3 * nt)?;
        let faces = if tri_face.is_null() { &[][..] } else { slice(tri_face, nt)? };
        let i = sc.add(pos, tri, faces, padding).or_fail()?;
        put(out_index, i as u32)
    }
}

export! {
    /// Adds another instance of part `source`'s mesh, sharing its BVH, with its rest pose moved by a
    /// rotation of `radians` about the axis through `origin` along `axis`, then `translation`
    /// (null: none). Negative `padding` takes `source`'s.
    fn sc_scene_add_instance(s: *const ScScene, source: u32, origin: *const f64, axis: *const f64, radians: f64, translation: *const f64, padding: f64, out_index: *mut u32) {
        let mut sc = scene(s)?;
        let t = solidcore_scene::Rigid::about_axis(v3(origin)?, v3(axis)?, radians, opt_v3(translation)?.unwrap_or([0.0; 3]))
            .ok_or_else(|| bad("rotation axis is a zero vector or an input is not finite"))?;
        let i = sc.add_instance(index(source), t, padding).or_fail()?;
        put(out_index, i as u32)
    }
}

export! {
    fn sc_scene_count(s: *const ScScene, out: *mut u32) {
        let sc = scene(s)?;
        put(out, sc.count() as u32)
    }
}

export! {
    /// One part, with its padded bounds at the current pose.
    fn sc_scene_part_info(s: *const ScScene, part: u32, out: *mut ScScenePart) {
        let mut sc = scene(s)?;
        let p = sc.part_info(index(part)).or_fail()?;
        put(out, part_of(&p))
    }
}

export! {
    /// Pairs whose tessellations overlap within `tolerance` (0: contact within 1e-7).
    fn sc_scene_overlaps(s: *const ScScene, tolerance: f64, out: *mut ScInterference, capacity: usize, out_written: *mut usize, stats: *mut ScSceneStats) {
        let mut sc = scene(s)?;
        let (hits, st) = sc.overlaps(tolerance).or_fail()?;
        put_results(&hits, |h| ScInterference {
            first_part: i32_of(h.first_part),
            second_part: i32_of(h.second_part),
            first_face: h.first_face as i32,
            second_face: h.second_face as i32,
            first_faces_hit: h.first_faces_hit as i32,
            second_faces_hit: h.second_faces_hit as i32,
            at: h.at,
        }, out, capacity, out_written)?;
        put_stats(stats, &st);
        Ok(())
    }
}

export! {
    /// Minimum distance of every pair closer than `max_distance` (the cutoff seeds the traversal:
    /// small is fast).
    fn sc_scene_clearances(s: *const ScScene, max_distance: f64, out: *mut ScClearance, capacity: usize, out_written: *mut usize, stats: *mut ScSceneStats) {
        let mut sc = scene(s)?;
        let (gaps, st) = sc.clearances(max_distance).or_fail()?;
        put_results(&gaps, clearance_of, out, capacity, out_written)?;
        put_stats(stats, &st);
        Ok(())
    }
}

export! {
    /// Clearance of every (moving, stationary) pair within `max_distance`, the moving part first.
    /// `stationary` may be null with count 0: every part not moving. A part in both is moving.
    fn sc_scene_clearances_between(s: *const ScScene, moving: *const u32, moving_count: usize, stationary: *const u32, stationary_count: usize, max_distance: f64, out: *mut ScClearance, capacity: usize, out_written: *mut usize, stats: *mut ScSceneStats) {
        let mut sc = scene(s)?;
        let (m, st_set) = (parts_list(moving, moving_count)?, parts_list(stationary, stationary_count)?);
        let (gaps, st) = sc.clearances_between(&m, &st_set, max_distance).or_fail()?;
        put_results(&gaps, clearance_of, out, capacity, out_written)?;
        put_stats(stats, &st);
        Ok(())
    }
}

export! {
    /// Poses a part RELATIVE TO ITS GEOMETRY AS ADDED, replacing (not composing with) the previous
    /// placement: rotation of `radians` about the axis through `origin` along `axis`, then
    /// `translation` (null: none). `axis` may be zero when `radians` is 0. O(1).
    fn sc_scene_set_placement(s: *const ScScene, part: u32, origin: *const f64, axis: *const f64, radians: f64, translation: *const f64) {
        let mut sc = scene(s)?;
        sc.set_placement(index(part), v3(origin)?, v3(axis)?, radians, opt_v3(translation)?.unwrap_or([0.0; 3])).or_fail()
    }
}

export! {
    fn sc_scene_reset_placement(s: *const ScScene, part: u32) {
        let mut sc = scene(s)?;
        sc.reset_placement(index(part)).or_fail()
    }
}

export! {
    /// Refreshes every posed part's box now and writes how many needed it (`out` may be null).
    /// Optional: queries refit themselves.
    fn sc_scene_refit(s: *const ScScene, out: *mut u32) {
        let mut sc = scene(s)?;
        let n = sc.refit() as u32;
        if !out.is_null() {
            out.write(n);
        }
        Ok(())
    }
}

export! {
    /// Approximate shared volume of two parts; `resolution` 4..=1024 (64 is a good default).
    fn sc_scene_overlap_volume(s: *const ScScene, first: u32, second: u32, resolution: u32, out: *mut ScOverlapVolume) {
        let mut sc = scene(s)?;
        let v = sc.overlap_volume(index(first), index(second), resolution).or_fail()?;
        put(out, volume_of(&v))
    }
}

export! {
    /// Minimum distance between two parts, ignoring the broad phase; `max_distance` when further
    /// apart than it. `on_first` / `on_second` (double[3]) may be null; zero when not found.
    fn sc_scene_distance(s: *const ScScene, first: u32, second: u32, max_distance: f64, out_distance: *mut f64, on_first: *mut f64, on_second: *mut f64) {
        let mut sc = scene(s)?;
        let d = sc.distance(index(first), index(second), max_distance).or_fail()?;
        put(out_distance, d.distance)?;
        if !on_first.is_null() {
            std::ptr::copy_nonoverlapping(d.on_first.as_ptr(), on_first, 3);
        }
        if !on_second.is_null() {
            std::ptr::copy_nonoverlapping(d.on_second.as_ptr(), on_second, 3);
        }
        Ok(())
    }
}

export! {
    /// Continuous clearance of a rotation or translation of the moving set against the stationary
    /// set (conservative advancement; see `solidcore_scene::Scene::sweep`). Placements unchanged.
    fn sc_scene_sweep(s: *const ScScene, moving: *const u32, moving_count: usize, stationary: *const u32, stationary_count: usize, params: *const ScSweepParams, out: *mut ScSweepResult) {
        let mut sc = scene(s)?;
        let p = params.as_ref().ok_or_else(|| bad("null sweep parameters"))?;
        let motion = match p.motion {
            0 => Motion::Rotate,
            1 => Motion::Translate,
            _ => return Err(bad("motion must be 0 (rotate) or 1 (translate)")),
        };
        if p.max_steps < 0 {
            return Err(bad("max steps must not be negative"));
        }
        let params = SweepParams {
            origin: p.origin,
            axis: p.axis,
            start: p.start,
            end: p.end,
            threshold: p.threshold,
            tolerance: p.tolerance,
            max_step: p.max_step,
            min_step: p.min_step,
            contact_volume: p.contact_volume,
            motion,
            max_steps: p.max_steps as u32,
            stop_at_first_hit: p.stop_at_first_hit != 0,
            refine_minimum: p.refine_minimum != 0,
        };
        let (m, st) = (parts_list(moving, moving_count)?, parts_list(stationary, stationary_count)?);
        let r = sc.sweep(&m, &st, &params).or_fail()?;
        put(out, ScSweepResult {
            min_distance: r.min_distance,
            min_lower_bound: r.min_lower_bound,
            min_at: r.min_at,
            on_first: r.on_first,
            on_second: r.on_second,
            first_hit_at: r.first_hit_at.unwrap_or(f64::NAN),
            elapsed_ms: r.elapsed_ms,
            first_touch_at: r.first_touch_at.unwrap_or(f64::NAN),
            min_first_part: opt_i32(r.min_first_part),
            min_second_part: opt_i32(r.min_second_part),
            hit: i32::from(r.hit),
            steps: r.steps as i32,
            truncated: i32::from(r.truncated),
            pairs_tested: r.pairs_tested as i32,
            floored_steps: r.floored_steps as i32,
            contact_poses: r.contact_poses as i32,
        })
    }
}

export! {
    /// EXACT travel of the moving set along `direction` (double[3]) before its first CLOSING
    /// contact with the stationary set, up to `max_travel`. Placements unchanged.
    fn sc_scene_cast(s: *const ScScene, moving: *const u32, moving_count: usize, stationary: *const u32, stationary_count: usize, direction: *const f64, max_travel: f64, out: *mut ScCastResult) {
        let mut sc = scene(s)?;
        let (m, st) = (parts_list(moving, moving_count)?, parts_list(stationary, stationary_count)?);
        let r = sc.cast(&m, &st, v3(direction)?, max_travel).or_fail()?;
        put(out, ScCastResult {
            travel: r.travel,
            at: r.at,
            normal: r.normal,
            elapsed_ms: r.elapsed_ms,
            hit: i32::from(r.hit),
            moving_part: opt_i32(r.moving_part),
            stationary_part: opt_i32(r.stationary_part),
            feature: r.feature,
            pairs_tested: r.pairs_tested as i32,
            reserved: 0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::{sc_box, sc_sphere};

    unsafe fn make_box(corner: [f64; 3], size: [f64; 3]) -> *mut ScBody {
        let mut b = std::ptr::null_mut();
        assert_eq!(sc_box(corner.as_ptr(), size.as_ptr(), &mut b), 0);
        b
    }

    #[test]
    fn bodies_through_the_abi() {
        unsafe {
            let mut s = std::ptr::null_mut();
            assert_eq!(sc_scene_create(&mut s), 0);
            let a = make_box([0.0; 3], [10.0; 3]);
            let b = make_box([20.0, 0.0, 0.0], [10.0; 3]);
            let c = make_box([5.0, 0.0, 0.0], [10.0; 3]);
            let mut ball = std::ptr::null_mut();
            assert_eq!(sc_sphere([2.5, 5.0, 40.0].as_ptr(), 5.0, &mut ball), 0);
            let mut idx = [0u32; 4];
            for (i, body) in [a, b, c, ball].iter().enumerate() {
                assert_eq!(sc_scene_add_body(s, *body, 0.01, -1.0, &mut idx[i]), 0);
            }
            assert_eq!(idx, [0, 1, 2, 3]);

            let mut part = ScScenePart::default();
            assert_eq!(sc_scene_part_info(s, 0, &mut part), 0);
            assert_eq!(part.face_count, 6);
            assert!(part.triangle_count >= 12);

            // 0-1 are 10 apart, 0-2 and 1-2 overlap.
            let mut gaps = [ScClearance::default(); 8];
            let (mut written, mut stats) = (0usize, ScSceneStats::default());
            assert_eq!(sc_scene_clearances(s, 11.0, gaps.as_mut_ptr(), gaps.len(), &mut written, &mut stats), 0);
            assert_eq!(written, 3);
            let g01 = gaps[..written].iter().find(|g| g.first_part == 0 && g.second_part == 1).unwrap();
            assert!((g01.distance - 10.0).abs() < 1e-9, "{}", g01.distance);

            let mut hits = [ScInterference::default(); 0];
            assert_eq!(sc_scene_overlaps(s, 0.0, hits.as_mut_ptr(), 0, &mut written, &mut stats), 0);
            assert_eq!(written, 0, "capacity truncates");
            assert_eq!(stats.results_found, 1, "but the total is reported");

            let mut v = ScOverlapVolume::default();
            assert_eq!(sc_scene_overlap_volume(s, 0, 2, 64, &mut v), 0);
            assert!((v.volume - 500.0).abs() < 10.0, "{}", v.volume);

            let mut cast = ScCastResult::default();
            let moving = [3u32];
            assert_eq!(sc_scene_cast(s, moving.as_ptr(), 1, std::ptr::null(), 0, [0.0, 0.0, -1.0].as_ptr(), 100.0, &mut cast), 0);
            assert_eq!(cast.hit, 1);
            assert!(cast.travel > 25.0 - 1e-9 && cast.travel < 25.02, "the ball drops onto the boxes: {}", cast.travel);

            let params = ScSweepParams { axis: [0.0, 0.0, -1.0], end: 40.0, threshold: 0.0, tolerance: 0.001, motion: 1, stop_at_first_hit: 1, ..ScSweepParams::default() };
            let mut sweep = ScSweepResult::default();
            assert_eq!(sc_scene_sweep(s, moving.as_ptr(), 1, std::ptr::null(), 0, &params, &mut sweep), 0);
            assert_eq!(sweep.hit, 1);
            assert!((sweep.first_hit_at - cast.travel).abs() < 0.002, "{} vs {}", sweep.first_hit_at, cast.travel);

            assert_eq!(sc_scene_set_placement(s, 3, [0.0; 3].as_ptr(), [0.0; 3].as_ptr(), 0.0, [0.0, 0.0, -cast.travel].as_ptr()), 0);
            let mut d = 1.0;
            assert_eq!(sc_scene_distance(s, 3, 0, 100.0, &mut d, std::ptr::null_mut(), std::ptr::null_mut()), 0);
            assert!(d < 1e-6, "{d}");

            assert_eq!(sc_scene_distance(s, 3, 3, 100.0, &mut d, std::ptr::null_mut(), std::ptr::null_mut()), 1, "refused");
            let mut empty = 0u32;
            assert_eq!(sc_scene_add_mesh(s, std::ptr::null(), 0, std::ptr::null(), 0, std::ptr::null(), -1.0, &mut empty), 1);

            for body in [a, b, c, ball] {
                sc_body_free(body);
            }
            sc_scene_destroy(s);
        }
    }
}
