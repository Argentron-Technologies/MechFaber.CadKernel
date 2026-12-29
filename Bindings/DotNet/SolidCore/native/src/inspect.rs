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
//! The queries themselves are the adapter's (`mfcad_solidcore::inspect`); this file is their C
//! exports and the arrays they return.

use super::*;

pub use mfcad_solidcore::inspect::*;

type V = [f64; 3];

macro_rules! array_type {
    ($(#[$m:meta])* $name:ident, $item:ty, $free:ident) => {
        $(#[$m])*
        #[repr(C)]
        pub struct $name {
            pub ptr: *mut $item,
            pub len: usize,
        }

        #[no_mangle]
        pub unsafe extern "C" fn $free(d: $name) {
            unleak(d.ptr, d.len);
        }

        impl $name {
            unsafe fn put(out: *mut $name, v: Vec<$item>) -> R<()> {
                let (ptr, len) = leak(v);
                put(out, $name { ptr, len })
            }
        }
    };
}

array_type!(ScFaceInfos, ScFaceInfo, sc_face_infos_free);
array_type!(ScEdgeInfos, ScEdgeInfo, sc_edge_infos_free);
array_type!(ScFaceEdgeRanges, ScFaceEdgeRange, sc_face_edge_ranges_free);
array_type!(ScBores, ScBore, sc_bores_free);
array_type!(ScTopoDefects, ScTopoDefect, sc_topo_defects_free);
array_type!(ScFaceRanges, ScFaceRange, sc_face_ranges_free);
array_type!(ScFaceVisibilities, ScFaceVisibility, sc_face_visibilities_free);

// ============================================================================ exports

export! {
    /// The face map (`occt_face_map`): one [`ScFaceInfo`] per record face, index 0-based.
    fn sc_face_map(b: *const ScBody, out: *mut ScFaceInfos) {
        ScFaceInfos::put(out, face_map(body(b)?)?)
    }
}

export! {
    /// Writes the numbers of face shells and of edge loops (OCCT's shells and wires) to `out` (u32[2]).
    fn sc_shell_and_loop_counts(b: *const ScBody, out: *mut u32) {
        let c = shell_and_loop_counts(body(b)?)?;
        std::ptr::copy_nonoverlapping(c.as_ptr(), out, 2);
        Ok(())
    }
}

export! {
    /// The edge map (`occt_edge_map`): one [`ScEdgeInfo`] per record edge.
    fn sc_edge_map(b: *const ScBody, out: *mut ScEdgeInfos) {
        ScEdgeInfos::put(out, edge_map(body(b)?)?)
    }
}

export! {
    /// The face-edge map (`occt_face_edge_map`): each face's distinct edges (a seam once) in
    /// `edges`, one range per face in `ranges`. An edge two faces share appears in both, with
    /// its record index.
    fn sc_face_edge_map(b: *const ScBody, edges: *mut ScEdgeInfos, ranges: *mut ScFaceEdgeRanges) {
        let (e, r) = face_edge_map(body(b)?)?;
        ScEdgeInfos::put(edges, e)?;
        ScFaceEdgeRanges::put(ranges, r)
    }
}

export! {
    /// Cylindrical faces with diameter in [min_d, max_d] (`occt_bores`). `budget` caps the faces
    /// scanned (0 = all); `scanned` (may be null) gets how many were.
    fn sc_bores(b: *const ScBody, min_d: f64, max_d: f64, budget: u32, out: *mut ScBores, scanned: *mut u32) {
        let (v, n) = bores(body(b)?, min_d, max_d, budget as usize)?;
        if !scanned.is_null() {
            *scanned = n as u32;
        }
        ScBores::put(out, v)
    }
}

export! {
    /// The body's solids as separate bodies: each material region with its cavities. A sheet
    /// body has none (an empty list).
    fn sc_solids(b: *const ScBody, out: *mut ScBodyList) {
        put_shape_list(out, solids(body(b)?)?.into_iter().map(mfcad_solidcore::shape_of_body).collect())
    }
}

export! {
    /// The body's faces as separate sheet bodies, one per record face in record order (face i of
    /// the list is face i of every query), each oriented as the body uses it.
    fn sc_face_sheets(b: *const ScBody, out: *mut ScBodyList) {
        put_shape_list(out, face_sheets(body(b)?)?.into_iter().map(mfcad_solidcore::shape_of_body).collect())
    }
}

export! {
    /// One face of the body as a sheet body of its own, oriented as the body uses it.
    fn sc_face_sheet(b: *const ScBody, face: u32, out: *mut *mut ScBody) {
        put_shape(out, mfcad_solidcore::shape_of_body(face_sheet(body(b)?, face)?))
    }
}

export! {
    /// The body's face shells as separate sheet bodies, in record shell order (a solid with a
    /// cavity has two: its outer boundary and the cavity's wall).
    fn sc_shell_sheets(b: *const ScBody, out: *mut ScBodyList) {
        put_shape_list(out, shell_sheets(body(b)?)?.into_iter().map(mfcad_solidcore::shape_of_body).collect())
    }
}

export! {
    /// Bodies grouped into one with no boolean (`occt_make_compound`): overlapping solids stay
    /// separate solids.
    fn sc_compound(items: *const *const ScBody, n: usize, out: *mut *mut ScBody) {
        let bs = bodies(items, n)?;
        let inner: Vec<&mfcad_solidcore::ScBody> = bs.iter().map(|b| &***b).collect();
        put_shape(out, mfcad_solidcore::shape_of_body(compound(&inner)?))
    }
}

export! {
    /// Edges whose face count is not 2 (`occt_topology_defects`); `open` and `nonmanifold` (may
    /// be null) get the totals.
    fn sc_topology_defects(b: *const ScBody, out: *mut ScTopoDefects, open: *mut u32, nonmanifold: *mut u32) {
        let (v, o, nm) = defects(body(b)?)?;
        if !open.is_null() {
            *open = o;
        }
        if !nonmanifold.is_null() {
            *nonmanifold = nm;
        }
        ScTopoDefects::put(out, v)
    }
}

export! {
    /// Exact section properties at the plane through `point` (double[3]) normal to `axis`
    /// (`occt_section_props`). Fails with "EmptyResult" when the plane misses the body.
    fn sc_section_props(b: *const ScBody, point: *const f64, axis: *const f64, out: *mut ScSectionProps) {
        put(out, section_props(body(b)?, v3(point)?, v3(axis)?)?)
    }
}

export! {
    /// The weakest of `samples` sections along `axis` (`occt_weakest_section`); `position` (may
    /// be null) gets its place along the unit axis (a dot product with it).
    fn sc_weakest_section(b: *const ScBody, axis: *const f64, samples: u32, out: *mut ScSectionProps, position: *mut f64) {
        let (p, t) = weakest_section(body(b)?, v3(axis)?, samples as usize)?;
        if !position.is_null() {
            *position = t;
        }
        put(out, p)
    }
}

export! {
    /// The mesh at chord tolerance `chord` with per-vertex normals, each face's triangles and
    /// vertices contiguous, and one [`ScFaceRange`] per record face (`occt_mesh_face_ranges`):
    /// a picked triangle's face is the range holding it.
    fn sc_mesh_full(b: *const ScBody, chord: f64, positions: *mut ScDoubles, normals: *mut ScDoubles, triangles: *mut ScUInts, ranges: *mut ScFaceRanges) {
        let m = mesh_full(body(b)?, chord)?;
        put_doubles(positions, m.positions)?;
        put_doubles(normals, m.normals)?;
        let (ptr, len) = leak(m.triangles);
        put(triangles, ScUInts { ptr, len })?;
        ScFaceRanges::put(ranges, m.ranges)
    }
}

export! {
    /// A mesh for analysis (FEM), not display (solidcore's mesh path): vertices shared between
    /// faces, triangles, the record face of each triangle, and `shortfalls` = JSON [{"isEdge",
    /// "index", "smallestAngle", "deviation", "reason"}] naming what the kernel left short of the
    /// options. `size` (longest side, mm) and `min_angle` (degrees) null: the kernel's own.
    fn sc_mesh_analysis(b: *const ScBody, chord: f64, size: *const f64, min_angle: *const f64, positions: *mut ScDoubles, triangles: *mut ScUInts, tri_faces: *mut ScUInts, shortfalls: *mut *mut c_char) {
        let options = mfcad_kernel::AnalysisMeshOptions { chord, size: size.as_ref().copied(), min_angle: min_angle.as_ref().copied() };
        let m = kernel()?.mesh_analysis_record(body(b)?.shape(), &options)?;
        let short: Vec<_> = m.shortfalls.iter().map(|s| serde_json::json!({
            "isEdge": s.is_edge, "index": s.index, "smallestAngle": s.smallest_angle, "deviation": s.deviation, "reason": s.reason,
        })).collect();
        put_doubles(positions, m.positions)?;
        let (ptr, len) = leak(m.triangles);
        put(triangles, ScUInts { ptr, len })?;
        let (ptr, len) = leak(m.tri_face);
        put(tri_faces, ScUInts { ptr, len })?;
        put_string(shortfalls, &serde_json::Value::Array(short).to_string())
    }
}

export! {
    /// `count` rays (origins and directions, double[3] each) against the exact B-rep, the nearest
    /// hit of each in (min, max] written to `out[i]` (`occt_shape_intersect_rays`).
    fn sc_intersect_rays(b: *const ScBody, origins: *const f64, directions: *const f64, count: usize, min: f64, max: f64, out: *mut ScRayHit) {
        let o: Vec<V> = slice(origins, 3 * count)?.chunks(3).map(|p| [p[0], p[1], p[2]]).collect();
        let d: Vec<V> = slice(directions, 3 * count)?.chunks(3).map(|p| [p[0], p[1], p[2]]).collect();
        if count > 0 && out.is_null() {
            return Err(bad("null output array"));
        }
        let hits = rays(body(b)?, &o, &d, min, max)?;
        std::ptr::copy_nonoverlapping(hits.as_ptr(), out, hits.len());
        Ok(())
    }
}

export! {
    /// Per-face visibility from +`dir` (`occt_shape_visible_faces`), one entry per record face.
    fn sc_visible_faces(b: *const ScBody, dir: *const f64, samples: u32, max_threads: u32, out: *mut ScFaceVisibilities) {
        ScFaceVisibilities::put(out, visible_faces(body(b)?, v3(dir)?, samples as usize, max_threads as usize)?)
    }
}

export! {
    /// Total edge length and the centroid of the edges (`occt_shape_linear_props`), to `out`
    /// (double[4]: length, x, y, z).
    fn sc_linear_props(b: *const ScBody, out: *mut f64) {
        let v = linear_props(body(b)?)?;
        if out.is_null() {
            return Err(bad("null output pointer"));
        }
        std::ptr::copy_nonoverlapping(v.as_ptr(), out, 4);
        Ok(())
    }
}

export! {
    /// Whether two handles are one body: the same handle, or bodies of identical records.
    fn sc_is_same(a: *const ScBody, b: *const ScBody, out: *mut bool) {
        if std::ptr::eq(a, b) {
            return put(out, !a.is_null());
        }
        put(out, is_same(body(a)?, body(b)?)?)
    }
}

export! {
    /// A stable content hash of the body's record (128 bits, to `out` as u64[2]): equal records,
    /// equal hashes, in every run. For caches keyed on geometry.
    fn sc_content_hash(b: *const ScBody, out: *mut u64) {
        let h = content_hash(body(b)?)?;
        if out.is_null() {
            return Err(bad("null output pointer"));
        }
        std::ptr::copy_nonoverlapping(h.as_ptr(), out, 2);
        Ok(())
    }
}

#[cfg(test)]
#[path = "inspect_tests.rs"]
mod tests;
// layout checks: the .NET side mirrors these sizes
const _: () = {
    assert!(std::mem::size_of::<ScFaceInfo>() == 160);
    assert!(std::mem::size_of::<ScEdgeInfo>() == 16);
    assert!(std::mem::size_of::<ScFaceEdgeRange>() == 24);
    assert!(std::mem::size_of::<ScBore>() == 80);
    assert!(std::mem::size_of::<ScTopoDefect>() == 32);
    assert!(std::mem::size_of::<ScSectionProps>() == 88);
    assert!(std::mem::size_of::<ScFaceRange>() == 20);
    assert!(std::mem::size_of::<ScRayHit>() == 64);
    assert!(std::mem::size_of::<ScFaceVisibility>() == 24);
};
