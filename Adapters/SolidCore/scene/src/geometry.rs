//! One part's triangles and BVH, immutable once built and shared by content.

use std::collections::HashMap;
use std::hash::{Hash, Hasher};
use std::sync::{Arc, Mutex, OnceLock, Weak};

use crate::bvh::{self, Tree};
use crate::math::{transform_box, Rigid, V3, INF};
use crate::SceneError;

/// Everything about a part that does not depend on where it is: triangles in BVH leaf order, the
/// face each came from, and the tree. Safe to share across scenes and threads.
#[derive(Debug)]
pub(crate) struct PartGeometry {
    key: ContentKey,
    /// Triangles, wound outward, reordered so each leaf is a contiguous range.
    pub tris: Vec<[V3; 3]>,
    /// 0-based face per triangle (same order as `tris`).
    pub face: Vec<u32>,
    pub tree: Tree,
    pub face_count: u32,
    /// Rest-frame bounds of the triangles, exactly: the root box.
    pub lo: V3,
    pub hi: V3,
    pub frontier: Vec<u32>,
}

impl PartGeometry {
    #[inline]
    pub fn triangle_count(&self) -> usize {
        self.tris.len()
    }

    /// World-frame box of the part at transform `world`: exact at rest, conservative when posed.
    pub fn world_box(&self, world: &Rigid) -> (V3, V3) {
        if world.identity {
            return (self.lo, self.hi);
        }
        let mut lo = V3::new(INF, INF, INF);
        let mut hi = -lo;
        for &n in &self.frontier {
            let node = &self.tree.nodes[n as usize];
            let (a, b) = transform_box(world, node.lo, node.hi);
            lo = lo.min(a);
            hi = hi.max(b);
        }
        (lo, hi)
    }
}

/// A 128-bit content digest (two independent SipHash passes) plus the sizes: what decides that a
/// mesh added again is the same mesh.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct ContentKey {
    h1: u64,
    h2: u64,
    vertices: usize,
    triangles: usize,
}

fn digest(salt: u64, positions: &[f64], triangles: &[u32], tri_face: &[u32]) -> u64 {
    #[allow(deprecated)]
    let mut h = std::hash::SipHasher::new_with_keys(0x5343_454e_4520_3031 ^ salt, salt.rotate_left(17));
    positions.len().hash(&mut h);
    for p in positions {
        // Bit patterns, with -0.0 read as 0.0 so the same geometry always shares.
        let v = if *p == 0.0 { 0.0f64 } else { *p };
        v.to_bits().hash(&mut h);
    }
    triangles.hash(&mut h);
    tri_face.len().hash(&mut h);
    tri_face.hash(&mut h);
    h.finish()
}

/// Process-wide, so a second scene of the same parts reuses the first scene's BVHs. Weak on
/// purpose: the cache must not keep geometry alive after the last scene using it is gone.
fn cache() -> &'static Mutex<HashMap<ContentKey, Weak<PartGeometry>>> {
    static CACHE: OnceLock<Mutex<HashMap<ContentKey, Weak<PartGeometry>>>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(HashMap::new()))
}

/// Validates the arrays and returns shared geometry for them, building it only when no live part
/// anywhere holds the same content. The second value is true when it was shared.
pub(crate) fn acquire(positions: &[f64], triangles: &[u32], tri_face: &[u32]) -> Result<(Arc<PartGeometry>, bool), SceneError> {
    if !positions.len().is_multiple_of(3) {
        return Err(SceneError::InvalidArgument("positions must be xyz triples".into()));
    }
    if !triangles.len().is_multiple_of(3) {
        return Err(SceneError::InvalidArgument("triangles must be index triples".into()));
    }
    let nv = positions.len() / 3;
    let nt = triangles.len() / 3;
    if nt == 0 {
        // Fail LOUDLY: downstream, an empty part reads as "found nothing", which is
        // indistinguishable from a genuinely clean assembly.
        return Err(SceneError::EmptyMesh);
    }
    if !tri_face.is_empty() && tri_face.len() != nt {
        return Err(SceneError::InvalidArgument(format!("tri_face has {} entries for {} triangles", tri_face.len(), nt)));
    }
    if let Some(&bad) = triangles.iter().find(|&&i| i as usize >= nv) {
        return Err(SceneError::InvalidArgument(format!("triangle index {bad} is out of range ({nv} vertices)")));
    }
    if positions.iter().any(|v| !v.is_finite()) {
        return Err(SceneError::InvalidArgument("a vertex position is not finite".into()));
    }
    let key = ContentKey {
        h1: digest(0x9e37_79b9_7f4a_7c15, positions, triangles, tri_face),
        h2: digest(0xc2b2_ae3d_27d4_eb4f, positions, triangles, tri_face),
        vertices: nv,
        triangles: nt,
    };
    {
        let map = cache().lock().unwrap_or_else(|e| e.into_inner());
        if let Some(live) = map.get(&key).and_then(Weak::upgrade) {
            return Ok((live, true));
        }
    }
    // Built outside the lock, so parts added from several threads build in parallel; two racing on
    // the same content both build and the loser's copy simply goes unused.
    let built = Arc::new(build(key, positions, triangles, tri_face));
    let mut map = cache().lock().unwrap_or_else(|e| e.into_inner());
    map.retain(|_, w| w.strong_count() > 0);
    map.insert(key, Arc::downgrade(&built));
    Ok((built, false))
}

fn build(key: ContentKey, positions: &[f64], triangles: &[u32], tri_face: &[u32]) -> PartGeometry {
    let vertex = |i: u32| {
        let i = i as usize * 3;
        V3::new(positions[i], positions[i + 1], positions[i + 2])
    };
    let source: Vec<[V3; 3]> = triangles.chunks_exact(3).map(|t| [vertex(t[0]), vertex(t[1]), vertex(t[2])]).collect();
    let boxes: Vec<(V3, V3)> = source.iter().map(|t| (t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2]))).collect();
    let (tree, order) = bvh::build(&boxes);
    let tris: Vec<[V3; 3]> = order.iter().map(|&i| source[i as usize]).collect();
    let face: Vec<u32> = order.iter().map(|&i| tri_face.get(i as usize).copied().unwrap_or(0)).collect();
    let face_count = face.iter().copied().max().map_or(0, |m| m + 1);
    let root = tree.nodes[0];
    let frontier = tree.frontier();
    PartGeometry { key, tris, face, tree, face_count, lo: root.lo, hi: root.hi, frontier }
}

impl PartialEq for PartGeometry {
    fn eq(&self, other: &PartGeometry) -> bool {
        self.key == other.key
    }
}
