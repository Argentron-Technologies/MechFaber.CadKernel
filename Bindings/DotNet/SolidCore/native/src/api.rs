//! The exported operations. Each mirrors the faber-core (Python) binding of the same kernel call.

use super::*;

use mfcad_kernel::columns::piece_kind;
use mfcad_kernel::{BoolOp, CheckLevel, EdgePieces, Join, OpResult};


fn which_op(op: i32) -> R<BoolOp> {
    match op {
        0 => Ok(BoolOp::Fuse),
        1 => Ok(BoolOp::Cut),
        2 => Ok(BoolOp::Common),
        _ => Err(bad("boolean: op must be 0 union, 1 cut, 2 intersect")),
    }
}

/// Curves as the trait's `EdgePieces` (one edge holding them all; the piece layouts are this
/// ABI's packed curve data, see the crate docs).
fn edge_pieces_of(cs: &[Piece]) -> EdgePieces {
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    for c in cs {
        p.kind.push(c.kind);
        p.data.extend_from_slice(&c.data);
        p.data_offsets.push(p.data.len() as u32);
    }
    p.edge_offsets.push(p.kind.len() as u32);
    p
}

/// Curves as the trait's `EdgePieces`, one edge per curve (fill boundaries, network curves).
fn edges_of(cs: &[Piece]) -> EdgePieces {
    let mut p = EdgePieces { edge_offsets: vec![0], data_offsets: vec![0], ..EdgePieces::default() };
    for c in cs {
        let one = edge_pieces_of(std::slice::from_ref(c));
        p.kind.extend_from_slice(&one.kind);
        p.data.extend_from_slice(&one.data);
        p.data_offsets.push(p.data.len() as u32);
        p.edge_offsets.push(p.kind.len() as u32);
    }
    p
}

/// The trait's pieces packed one after another as this ABI returns curves (`[kind, len, data...]`
/// per piece, kind 0 line, 1 arc, 2 NURBS), at most `max` pieces.
fn pack_pieces(p: &EdgePieces, max: usize) -> Vec<f64> {
    let mut v = Vec::new();
    for j in 0..p.kind.len().min(max) {
        let d = &p.data[p.data_offsets[j] as usize..p.data_offsets[j + 1] as usize];
        v.push(match p.kind[j] {
            piece_kind::LINE => 0.0,
            piece_kind::ARC => 1.0,
            _ => 2.0,
        });
        v.push(d.len() as f64);
        v.extend_from_slice(d);
    }
    v
}

/// The trait's `EdgePieces` packed as this ABI returns edge curves:
/// `[edge_count, then per edge: piece_count, packed pieces...]`.
fn pack_edge_pieces(p: &EdgePieces) -> R<Vec<f64>> {
    let edges = p.edge_offsets.len().saturating_sub(1);
    let mut v = vec![edges as f64];
    for e in 0..edges {
        let (a, b) = (p.edge_offsets[e] as usize, p.edge_offsets[e + 1] as usize);
        if a == b {
            return Err(bad("edge without interval"));
        }
        v.push((b - a) as f64);
        for j in a..b {
            let d = &p.data[p.data_offsets[j] as usize..p.data_offsets[j + 1] as usize];
            let kind = match p.kind[j] {
                piece_kind::LINE => 0.0,
                piece_kind::ARC => 1.0,
                _ => 2.0,
            };
            v.push(kind);
            v.push(d.len() as f64);
            v.extend_from_slice(d);
        }
    }
    Ok(v)
}

/// A trait result's shape as a new handle.
unsafe fn put_op(out: *mut *mut ScBody, r: KResult<mfcad_kernel::OpResult>) -> R<()> {
    put_shape(out, tr(r)?.shape)
}

fn u32s(p: *const u32, n: usize) -> R<Vec<u32>> {
    Ok(unsafe { slice(p, n)? }.to_vec())
}

// ============================================================================ primitives

/// A primitive at `at`: built at the origin by the trait, then moved there. At the origin no copy is
/// made (the primitive keeps its template); elsewhere the move is baked once.
unsafe fn put_primitive(out: *mut *mut ScBody, at: [f64; 3], make: impl FnOnce(&SolidcoreKernel, &Placement) -> KResult<OpResult>) -> R<()> {
    let s = tr(make(kernel()?, &Placement::IDENTITY))?.shape;
    put_shape(out, if at == [0.0; 3] { s } else { s.moved(&Placement::translation(at)) })
}

export! {
    /// Axis-aligned box from its minimum corner and size. (trait)
    fn sc_box(corner: *const f64, size: *const f64, out: *mut *mut ScBody) {
        let (c, s) = (v3(corner)?, v3(size)?);
        put_primitive(out, c, |k, p| k.make_box(s, p))
    }
}

export! {
    /// Cylinder along +Z standing on `base`. (trait)
    fn sc_cylinder(base: *const f64, r: f64, h: f64, out: *mut *mut ScBody) {
        put_primitive(out, v3(base)?, |k, p| k.make_cylinder(r, h, p))
    }
}

export! {
    /// Cone (or frustum) along +Z standing on `base`, radius r1 at the base, r2 at the top. (trait)
    fn sc_cone(base: *const f64, r1: f64, r2: f64, h: f64, out: *mut *mut ScBody) {
        put_primitive(out, v3(base)?, |k, p| k.make_cone(r1, r2, h, p))
    }
}

export! {
    /// (trait)
    fn sc_sphere(center: *const f64, r: f64, out: *mut *mut ScBody) {
        put_primitive(out, v3(center)?, |k, p| k.make_sphere(r, p))
    }
}

export! {
    /// Torus about +Z. (trait)
    fn sc_torus(center: *const f64, major: f64, minor: f64, out: *mut *mut ScBody) {
        put_primitive(out, v3(center)?, |k, p| k.make_torus(major, minor, p))
    }
}

export! {
    /// solidcore wedge: base at y=0 over x in [0,dx], z in [0,dz]; face at y=dy over
    /// top_x = [xmin, xmax], top_z = [zmin, zmax]. (trait)
    fn sc_wedge(corner: *const f64, dims: *const f64, top_x: *const f64, top_z: *const f64, out: *mut *mut ScBody) {
        let (c, d) = (v3(corner)?, v3(dims)?);
        let (tx, tz) = (slice(top_x, 2)?, slice(top_z, 2)?);
        put_primitive(out, c, |k, p| k.make_wedge(d[0], d[1], d[2], tx[0], tz[0], tx[1], tz[1], p))
    }
}

// ============================================================================ from curves

export! {
    /// Planar face(s) bounded by closed loops of curves (inner loops become holes): a sheet. (trait)
    fn sc_planar_face(loops: *const ScCurve, n: usize, out: *mut *mut ScBody) {
        let pieces = edge_pieces_of(&curves(loops, n)?);
        put_shape(out, tr(kernel()?.planar_face(&pieces))?.shape)
    }
}

export! {
    /// Extrude a closed planar profile along `dir` by `dist`, draft in radians; cap=0 gives a sheet.
    /// (trait)
    fn sc_extrude(profile: *const ScCurve, n: usize, dir: *const f64, dist: f64, draft: f64, cap: bool, out: *mut *mut ScBody) {
        put_op(out, kernel()?.extrude_profile(&edge_pieces_of(&curves(profile, n)?), v3(dir)?, dist, draft, cap))
    }
}

export! {
    /// Revolve a planar profile about the axis through `origin` by `angle` radians.
    /// (trait)
    fn sc_revolve(profile: *const ScCurve, n: usize, origin: *const f64, axis: *const f64, angle: f64, cap: bool, out: *mut *mut ScBody) {
        put_op(out, kernel()?.revolve_profile(&edge_pieces_of(&curves(profile, n)?), v3(origin)?, v3(axis)?, angle, cap))
    }
}

export! {
    /// Revolve a sheet about the axis through `origin` by `angle` radians (0 < angle <= 2 pi): the
    /// profile is the sheet's boundary (the edges one face uses), so a planar face sweeps into a
    /// solid (OCCT's `BRepPrimAPI_MakeRevol` of a face). A closed solid has no boundary to sweep and
    /// is refused with code "Argument".
    fn sc_revolve_body(b: *const ScBody, origin: *const f64, axis: *const f64, angle: f64, out: *mut *mut ScBody) {
        // (adapter)
        put_shape(out, tr(kernel()?.revolve_sheet(body(b)?.shape(), v3(origin)?, v3(axis)?, angle))?)
    }
}

export! {
    /// Sweep a profile along a path. frame: 0 follow, 1 translate, 2 upright (keeps `up`, default +Z).
    /// (trait: a path with corners is carried across them as the adapter does for every binding)
    fn sc_sweep(profile: *const ScCurve, n: usize, path: *const ScCurve, m: usize, frame: i32, up: *const f64, cap: bool, out: *mut *mut ScBody) {
        let f = match frame {
            1 => mfcad_kernel::SweepFrame::Translate,
            2 => mfcad_kernel::SweepFrame::Upright(opt_v3(up)?.unwrap_or([0.0, 0.0, 1.0])),
            _ => mfcad_kernel::SweepFrame::Follow,
        };
        let (p, q) = (edge_pieces_of(&curves(profile, n)?), edge_pieces_of(&curves(path, m)?));
        put_op(out, kernel()?.sweep(&p, &q, f, mfcad_kernel::SweepTransition::default(), cap))
    }
}

export! {
    /// Loft through sections: `curves` holds every section's closed loop in order, `counts[i]` the
    /// number of curves of section i. degree 1 is ruled.
    fn sc_loft(all: *const ScCurve, counts: *const u32, sections: usize, degree: u32, cap: bool, out: *mut *mut ScBody) {
        let counts = slice(counts, sections)?;
        let total: usize = counts.iter().map(|&c| c as usize).sum();
        let mut it = curves(all, total)?.into_iter();
        let secs: Vec<EdgePieces> = counts.iter().map(|&c| edge_pieces_of(&it.by_ref().take(c as usize).collect::<Vec<_>>())).collect();
        put_op(out, kernel()?.loft(&secs, degree, cap))
    }
}

export! {
    /// Ruled sheet between two curves (arcs as NURBS).
    /// (trait)
    fn sc_ruled(a: ScCurve, b: ScCurve, out: *mut *mut ScBody) {
        let (pa, pb) = (edge_pieces_of(&[curve(&a)?]), edge_pieces_of(&[curve(&b)?]));
        put_op(out, kernel()?.ruled_surface(&pa, &pb))
    }
}

export! {
    /// Sheet filling 3, 4 or more boundary curves meeting end to end.
    /// (trait)
    fn sc_fill(boundary: *const ScCurve, n: usize, out: *mut *mut ScBody) {
        put_op(out, kernel()?.fill_surface(&edges_of(&curves(boundary, n)?)))
    }
}

export! {
    /// Gordon surface through a network of u and v curves.
    /// (trait)
    fn sc_network(us: *const ScCurve, nu: usize, vs: *const ScCurve, nv: usize, out: *mut *mut ScBody) {
        put_op(out, kernel()?.network_surface(&edges_of(&curves(us, nu)?), &edges_of(&curves(vs, nv)?)))
    }
}

export! {
    /// B-spline sheet from a rows x cols point grid (row-major, xyz), control net or interpolated.
    /// (trait)
    fn sc_grid_surface(points: *const f64, rows: u64, cols: u64, interpolate: bool, out: *mut *mut ScBody) {
        let (r, c) = (u32::try_from(rows).map_err(|_| bad("grid: too many rows"))?, u32::try_from(cols).map_err(|_| bad("grid: too many columns"))?);
        let pts = slice(points, 3 * (rows * cols) as usize)?;
        put_op(out, kernel()?.grid_surface(pts, r, c, interpolate))
    }
}

export! {
    /// Interpolating spline through points (xyz triples), optional end tangents (null = free).
    /// The curve is packed into `out` (see the crate docs).
    /// (trait)
    fn sc_spline_through(points: *const f64, n: usize, degree: u32, start: *const f64, end: *const f64, out: *mut ScDoubles) {
        let p = tr(kernel()?.spline_through(slice(points, 3 * n)?, degree, opt_v3(start)?, opt_v3(end)?))?;
        put_doubles(out, pack_pieces(&p, 1))
    }
}

export! {
    /// Exact offset of a planar curve in its plane (left of its direction about the plane normal
    /// when `left`). Pieces packed into `out`, the normal written to `normal` (double[3]).
    /// (trait)
    fn sc_offset_curve(c: ScCurve, distance: f64, left: bool, tolerance: f64, out: *mut ScDoubles, normal: *mut f64) {
        let (p, nrm) = tr(kernel()?.offset_curve(&edge_pieces_of(&[curve(&c)?]), distance, left, tolerance))?;
        if !normal.is_null() {
            std::ptr::copy_nonoverlapping(nrm.as_ptr(), normal, 3);
        }
        put_doubles(out, pack_pieces(&p, usize::MAX))
    }
}

export! {
    /// Screw sweep of a closed polygon given as (radius, axial) pairs about an axis (threads).
    /// (trait)
    fn sc_screw(section: *const f64, n: usize, origin: *const f64, axis: *const f64, radial: *const f64, pitch: f64, turns: f64, out: *mut *mut ScBody) {
        put_op(out, kernel()?.thread_groove(slice(section, 2 * n)?, v3(origin)?, v3(axis)?, v3(radial)?, pitch, turns))
    }
}

export! {
    /// Thread groove section from the catalogue ("M6", ...): (radius, axial) pairs and the pitch.
    /// (trait)
    fn sc_thread_section(designation: *const c_char, internal: bool, face_r: f64, out: *mut ScDoubles, pitch: *mut f64) {
        let (pts, p) = tr(kernel()?.thread_section(text(designation)?, internal, face_r))?;
        put(pitch, p)?;
        put_doubles(out, pts)
    }
}

// ============================================================================ booleans

export! {
    /// Boolean of two bodies. op: 0 union, 1 cut (a - b), 2 intersect. proved: run under the
    /// kernel's proved contract (operands and result proved valid and facing out; slower).
    /// Fails with code "EmptyResult" when nothing is left.
    /// (trait; `proved` runs direct: the trait has no contract argument)
    fn sc_boolean(a: *const ScBody, b: *const ScBody, op: i32, proved: bool, out: *mut *mut ScBody) {
        // (trait / adapter)
        let bop = which_op(op)?;
        let (sa, sb) = (body(a)?, body(b)?);
        if proved {
            return put_shape(out, tr(kernel()?.boolean_proved(bop, sa.shape(), sb.shape()))?);
        }
        put_op(out, kernel()?.boolean(bop, sa.shape(), std::slice::from_ref(sb.shape())))
    }
}

export! {
    /// Union of many bodies at once. (trait)
    fn sc_union_all(items: *const *const ScBody, n: usize, out: *mut *mut ScBody) {
        // (trait / adapter)
        let bs = bodies(items, n)?;
        match bs.split_first() {
            None => put_shape(out, tr(kernel()?.empty_union())?),
            Some((first, [])) => put_shape(out, first.shape().clone()),
            Some((first, rest)) => {
                let tools: Vec<Shape> = rest.iter().map(|b| b.shape().clone()).collect();
                put_op(out, kernel()?.boolean(BoolOp::Fuse, first.shape(), &tools))
            }
        }
    }
}

// ============================================================================ queries

export! {
    /// (trait)
    fn sc_volume(b: *const ScBody, out: *mut f64) {
        put(out, tr(kernel()?.mass_properties(body(b)?.shape()))?.volume)
    }
}

export! {
    /// Writes area, volume and the centroid (xyz) to `out` (double[5]). (trait)
    fn sc_mass_properties(b: *const ScBody, out: *mut f64) {
        let m = tr(kernel()?.mass_properties(body(b)?.shape()))?;
        let v = [m.area, m.volume, m.centroid[0], m.centroid[1], m.centroid[2]];
        std::ptr::copy_nonoverlapping(v.as_ptr(), out, 5);
        Ok(())
    }
}

export! {
    /// Writes the inertia tensor about the centroid at unit density, row-major, to `out`
    /// (double[9]). (trait)
    fn sc_inertia(b: *const ScBody, out: *mut f64) {
        let m = tr(kernel()?.mass_properties(body(b)?.shape()))?;
        std::ptr::copy_nonoverlapping(m.inertia.as_ptr(), out, 9);
        Ok(())
    }
}

export! {
    /// Writes the tight box min xyz then max xyz to `out` (double[6]). (trait)
    fn sc_bounds(b: *const ScBody, out: *mut f64) {
        let bb = tr(kernel()?.bbox(body(b)?.shape()))?;
        let v = [bb.min[0], bb.min[1], bb.min[2], bb.max[0], bb.max[1], bb.max[2]];
        std::ptr::copy_nonoverlapping(v.as_ptr(), out, 6);
        Ok(())
    }
}

export! {
    /// Writes the face, edge and vertex counts to `out` (u32[3]). (trait)
    fn sc_counts(b: *const ScBody, out: *mut u32) {
        let c = tr(kernel()?.counts(body(b)?.shape()))?;
        let v = [c.faces, c.edges, c.vertices];
        std::ptr::copy_nonoverlapping(v.as_ptr(), out, 3);
        Ok(())
    }
}

export! {
    /// The full soundness check (closed, valid, volume proved positive). `reason` gets null when
    /// sound, else the reason (free with sc_string_free). (trait)
    fn sc_check(b: *const ScBody, reason: *mut *mut c_char) {
        match tr(kernel()?.check(body(b)?.shape(), CheckLevel::Full))?.reason {
            None => put(reason, std::ptr::null_mut()),
            Some(r) => put_string(reason, &r),
        }
    }
}

export! {
    /// The validity check alone (no volume-sign proof, a fraction of sc_check's cost).
    fn sc_check_valid(b: *const ScBody, reason: *mut *mut c_char) {
        // (trait)
        match tr(kernel()?.check_valid(body(b)?.shape()))?.reason {
            None => put(reason, std::ptr::null_mut()),
            Some(s) => put_string(reason, &s),
        }
    }
}

export! {
    fn sc_solid_count(b: *const ScBody, out: *mut u32) {
        // (trait)
        put(out, tr(kernel()?.counts(body(b)?.shape()))?.solids)
    }
}

export! {
    /// Whether the body is one closed manifold solid (not a sheet).
    fn sc_is_solid(b: *const ScBody, out: *mut bool) {
        // (adapter)
        put(out, tr(kernel()?.is_manifold_solid(body(b)?.shape()))?)
    }
}

export! {
    /// Point classification: 0 outside, 1 inside, 2 on the boundary. (trait)
    fn sc_classify(b: *const ScBody, p: *const f64, out: *mut i32) {
        use mfcad_kernel::PointClass as K;
        let c = tr(kernel()?.classify_points(body(b)?.shape(), &v3(p)?))?;
        put(out, match c.first() { Some(K::Outside) => 0, Some(K::Inside) => 1, _ => 2 })
    }
}

export! {
    /// The portable B-rep record as JSON (faces, edges, vertices, their geometry).
    fn sc_record_json(b: *const ScBody, out: *mut *mut c_char) {
        // (adapter)
        put_string(out, &tr(kernel()?.record_json(body(b)?.shape()))?)
    }
}

export! {
    /// Per face: area, centroid xyz (4 numbers per face). (trait: the face columns)
    fn sc_face_props(b: *const ScBody, out: *mut ScDoubles) {
        let c = tr(kernel()?.face_columns(body(b)?.shape()))?;
        let mut v = Vec::with_capacity(4 * c.count);
        for f in 0..c.count {
            v.extend_from_slice(&[c.area[f], c.centroid[3 * f], c.centroid[3 * f + 1], c.centroid[3 * f + 2]]);
        }
        put_doubles(out, v)
    }
}

export! {
    /// Per edge: length, middle point xyz (4 numbers per edge). (trait: the edge columns)
    fn sc_edge_props(b: *const ScBody, out: *mut ScDoubles) {
        let c = tr(kernel()?.edge_columns(body(b)?.shape()))?;
        let mut v = Vec::with_capacity(4 * c.count);
        for e in 0..c.count {
            v.extend_from_slice(&[c.length[e], c.mid[3 * e], c.mid[3 * e + 1], c.mid[3 * e + 2]]);
        }
        put_doubles(out, v)
    }
}

export! {
    /// Outward unit normal of `face` at the middle of `edge`, to `out` (double[3]). (trait)
    fn sc_face_normal_at_edge(b: *const ScBody, edge: u32, face: u32, out: *mut f64) {
        let n = tr(kernel()?.face_normal_at_edge(body(b)?.shape(), face, edge))?;
        std::ptr::copy_nonoverlapping(n.as_ptr(), out, 3);
        Ok(())
    }
}

export! {
    /// The curves of every edge: `[edge_count, then per edge: piece_count, packed pieces...]`. (trait)
    fn sc_edge_curves(b: *const ScBody, out: *mut ScDoubles) {
        put_doubles(out, pack_edge_pieces(&tr(kernel()?.edge_pieces(body(b)?.shape()))?)?)
    }
}

export! {
    /// Faces hit by a ray, nearest first: face, point xyz, distance (5 numbers per hit).
    fn sc_ray_hits(b: *const ScBody, origin: *const f64, dir: *const f64, out: *mut ScDoubles) {
        // (trait)
        let h = tr(kernel()?.ray_hits(body(b)?.shape(), &v3(origin)?, &v3(dir)?))?;
        put_doubles(out, (0..h.face.len()).flat_map(|i| [h.face[i] as f64, h.point[3 * i], h.point[3 * i + 1], h.point[3 * i + 2], h.distance[i]]).collect())
    }
}

// ============================================================================ contact

unsafe fn put_contact(verdict: *mut *mut c_char, numbers: *mut f64, r: (String, [f64; 8])) -> R<()> {
    std::ptr::copy_nonoverlapping(r.1.as_ptr(), numbers, 8);
    put_string(verdict, &r.0)
}

export! {
    /// Whether a and b meet within `tol`: verdict "yes" | "no" | "undecided"; `numbers` (double[8])
    /// gets the distance bracket lower, upper and the witness points (NaN when none).
    fn sc_meets(a: *const ScBody, b: *const ScBody, tol: f64, verdict: *mut *mut c_char, numbers: *mut f64) {
        // (adapter)
        put_contact(verdict, numbers, tr(kernel()?.meets(body(a)?.shape(), body(b)?.shape(), tol))?)
    }
}

export! {
    /// Certified bracket of the boundary distance, to the given bracket `width` (as sc_meets).
    fn sc_distance(a: *const ScBody, b: *const ScBody, width: f64, verdict: *mut *mut c_char, numbers: *mut f64) {
        // (adapter)
        put_contact(verdict, numbers, tr(kernel()?.boundary_distance(body(a)?.shape(), body(b)?.shape(), width))?)
    }
}

export! {
    /// "yes" when no interior overlap is proved, "no" when overlap is proved, else "undecided".
    fn sc_interiors_disjoint(a: *const ScBody, b: *const ScBody, verdict: *mut *mut c_char) {
        // (adapter)
        put_string(verdict, &tr(kernel()?.interiors_disjoint(body(a)?.shape(), body(b)?.shape()))?)
    }
}

// ============================================================================ transforms and features

export! {
    /// Copy transformed by a row-vector 4x4 matrix (rows = images of x, y, z; row 4 = translation),
    /// row-major double[16].
    /// (trait)
    fn sc_transformed(b: *const ScBody, m: *const f64, out: *mut *mut ScBody) {
        let s = slice(m, 16)?;
        // row-vector form (p' = p M) transposed into the trait's column-vector placement (p' = M p)
        let mut cols = [0.0; 16];
        for i in 0..4 {
            for j in 0..4 {
                cols[4 * j + i] = s[4 * i + j];
            }
        }
        let (b, p) = (body(b)?, Placement::from_rows(cols));
        if p.is_rigid(1e-12) {
            return put_shape(out, b.source.moved(&p));
        }
        put_shape(out, tr(kernel()?.transform(b.shape(), &p))?.shape)
    }
}

export! {
    /// A new handle to the same immutable body (no geometry is copied).
    fn sc_copy(b: *const ScBody, out: *mut *mut ScBody) {
        put(out, Box::into_raw(Box::new(body(b)?.clone())))
    }
}

export! {
    /// The body with every analytic surface and edge curve rewritten as its exact (rational)
    /// B-spline (the kernel's `turn_to_nurbs`): the same geometry, so every measurement is
    /// unchanged, but no face is a plane, cylinder, cone, sphere or torus any more.
    fn sc_to_nurbs(b: *const ScBody, out: *mut *mut ScBody) {
        // (adapter)
        put_shape(out, tr(kernel()?.to_nurbs(body(b)?.shape()))?)
    }
}

export! {
    /// Constant-radius fillet of edges. (trait)
    fn sc_fillet(b: *const ScBody, edges: *const u32, n: usize, r: f64, out: *mut *mut ScBody) {
        put_op(out, kernel()?.fillet(body(b)?.shape(), &u32s(edges, n)?, r))
    }
}

export! {
    /// Variable-radius fillet of one edge: radii at evenly spaced stations from the end nearer
    /// `start`. (trait)
    fn sc_fillet_variable(b: *const ScBody, edge: u32, start: *const f64, radii: *const f64, n: usize, out: *mut *mut ScBody) {
        put_op(out, kernel()?.fillet_variable(body(b)?.shape(), edge, v3(start)?, slice(radii, n)?))
    }
}

export! {
    /// Chamfer edges: equal distance d1 (d2 NaN or equal), or two distances with d1 measured
    /// along face `along[i]` of edge i (`along` null for equal chamfers). (trait)
    fn sc_chamfer(b: *const ScBody, edges: *const u32, n: usize, d1: f64, d2: f64, along: *const u32, out: *mut *mut ScBody) {
        let s = body(b)?;
        let edges = u32s(edges, n)?;
        if !d2.is_nan() && (d2 - d1).abs() > 1e-12 && !along.is_null() {
            put_op(out, kernel()?.chamfer_sided(s.shape(), &edges, &u32s(along, n)?, d1, mfcad_kernel::ChamferSecond::Distance(d2)))
        } else {
            // the trait's equal chamfer cuts every corner where all edges are chamfered by one
            // plane through the chamfers' rail crossings (a box corner: one triangle), as
            // mainstream CAD and faber's Python binding build it
            put_op(out, kernel()?.chamfer(s.shape(), &edges, d1))
        }
    }
}

export! {
    /// Chamfer by distance along face `along[i]` and angle (radians) to it. (trait)
    fn sc_chamfer_angle(b: *const ScBody, edges: *const u32, along: *const u32, n: usize, d: f64, angle: f64, out: *mut *mut ScBody) {
        put_op(out, kernel()?.chamfer_sided(body(b)?.shape(), &u32s(edges, n)?, &u32s(along, n)?, d, mfcad_kernel::ChamferSecond::Angle(angle)))
    }
}

export! {
    /// Hollow with wall thickness t (inward), removing the `open` faces. (trait)
    fn sc_shell(b: *const ScBody, open: *const u32, n: usize, t: f64, out: *mut *mut ScBody) {
        put_op(out, kernel()?.shell(body(b)?.shape(), &u32s(open, n)?, -t.abs(), Join::Intersection))
    }
}

/// An offset's join kind by OpenCascade's `GeomAbs_JoinType` numbers: 0 `GeomAbs_Arc` (the gaps
/// between the moved faces rounded with the distance as radius), 2 `GeomAbs_Intersection` (the
/// faces extended to a mitre); 1 (`GeomAbs_Tangent`) and anything else is refused.
fn join_kind(join: u32) -> R<Join> {
    match join {
        0 => Ok(Join::Arc),
        2 => Ok(Join::Intersection),
        _ => Err(bad("join must be 0 (arc) or 2 (intersection)")),
    }
}

export! {
    /// Hollow with wall thickness t (inward), removing the `open` faces, the gaps the wall opens
    /// (at concave edges and vertices) closed by `join` (0 arc, 2 intersection; [`join_kind`]). (trait)
    fn sc_shell_join(b: *const ScBody, open: *const u32, n: usize, t: f64, join: u32, out: *mut *mut ScBody) {
        let join = join_kind(join)?;
        put_op(out, kernel()?.shell(body(b)?.shape(), &u32s(open, n)?, -t.abs(), join))
    }
}

export! {
    /// Offset every face by d (out when positive); `round` rounds convex edges. (trait)
    fn sc_offset(b: *const ScBody, d: f64, round: bool, out: *mut *mut ScBody) {
        put_op(out, kernel()?.offset_solid(body(b)?.shape(), d, if round { Join::Arc } else { Join::Intersection }))
    }
}

export! {
    /// Offset every face by d (out when positive), the gaps between the moved faces closed by
    /// `join` (0 arc, 2 intersection; [`join_kind`]). (trait)
    fn sc_offset_join(b: *const ScBody, d: f64, join: u32, out: *mut *mut ScBody) {
        let join = join_kind(join)?;
        put_op(out, kernel()?.offset_solid(body(b)?.shape(), d, join))
    }
}

export! {
    /// Draft faces by `angle` radians about the neutral plane (origin, normal), pulling along
    /// `pull`. (trait)
    fn sc_draft(b: *const ScBody, faces: *const u32, n: usize, origin: *const f64, normal: *const f64, pull: *const f64, angle: f64, out: *mut *mut ScBody) {
        put_op(out, kernel()?.draft(body(b)?.shape(), &u32s(faces, n)?, v3(origin)?, v3(normal)?, v3(pull)?, angle))
    }
}

export! {
    /// Split by the plane through `origin` spanned by u and v (a square of half-size `extent`).
    /// `found` is false when the plane misses; else `behind` and `front` get the two sides.
    fn sc_split(b: *const ScBody, origin: *const f64, u: *const f64, v: *const f64, extent: f64, found: *mut bool, behind: *mut *mut ScBody, front: *mut *mut ScBody) {
        // (trait / adapter)
        match tr(kernel()?.split_plane(body(b)?.shape(), v3(origin)?, v3(u)?, v3(v)?, extent))? {
            Some((x, y)) => {
                put(found, true)?;
                put_shape(behind, x.shape)?;
                put_shape(front, y.shape)
            }
            None => put(found, false),
        }
    }
}

export! {
    /// Thicken a sheet by t (both sides when symmetric) into a solid. (trait)
    fn sc_thicken(b: *const ScBody, t: f64, symmetric: bool, out: *mut *mut ScBody) {
        put_op(out, kernel()?.thicken(body(b)?.shape(), t, symmetric))
    }
}

export! {
    /// (trait)
    fn sc_offset_sheet(b: *const ScBody, d: f64, out: *mut *mut ScBody) {
        put_op(out, kernel()?.offset_sheet(body(b)?.shape(), d))
    }
}

export! {
    /// Sew sheets into one body; `closed` tells whether it closed into a solid. (trait)
    fn sc_sew(items: *const *const ScBody, n: usize, tolerance: f64, closed: *mut bool, out: *mut *mut ScBody) {
        let shapes: Vec<Shape> = bodies(items, n)?.iter().map(|b| b.shape().clone()).collect();
        let (s, c) = tr(kernel()?.sew(&shapes, tolerance))?;
        put(closed, c)?;
        put_shape(out, s.shape)
    }
}

export! {
    /// Cross-section of a solid by the plane (origin, x, y): planar sheet faces.
    /// (trait)
    fn sc_section(b: *const ScBody, origin: *const f64, x: *const f64, y: *const f64, out: *mut *mut ScBody) {
        put_op(out, kernel()?.section(body(b)?.shape(), v3(origin)?, v3(x)?, v3(y)?))
    }
}

export! {
    /// Project curves onto a face along `dir`; the projected curves are packed into `out`.
    /// (trait)
    fn sc_project_curves(b: *const ScBody, face: u32, cs: *const ScCurve, n: usize, dir: *const f64, out: *mut ScDoubles) {
        let p = tr(kernel()?.project_curves(body(b)?.shape(), face, &edge_pieces_of(&curves(cs, n)?), v3(dir)?))?;
        put_doubles(out, pack_pieces(&p, usize::MAX))
    }
}

export! {
    /// Imprint curves lying on a face: the face is split along them.
    /// (trait)
    fn sc_split_face(b: *const ScBody, face: u32, cs: *const ScCurve, n: usize, out: *mut *mut ScBody) {
        put_op(out, kernel()?.split_face(body(b)?.shape(), face, &edge_pieces_of(&curves(cs, n)?)))
    }
}

export! {
    /// (trait)
    fn sc_remove_faces(b: *const ScBody, faces: *const u32, n: usize, out: *mut *mut ScBody) {
        put_shape(out, tr(kernel()?.remove_faces(body(b)?.shape(), &u32s(faces, n)?))?.shape)
    }
}

export! {
    /// Trim an over-long prism at the first faces of `targets` it meets along `along`. Fails with
    /// code "NoStop" when the kernel cannot prove the stop.
    fn sc_extrude_to_next(prism: *const ScBody, targets: *const *const ScBody, n: usize, along: *const f64, out: *mut *mut ScBody) {
        // (adapter)
        let ts: Vec<Shape> = bodies(targets, n)?.iter().map(|t| t.shape().clone()).collect();
        put_shape(out, tr(kernel()?.extrude_to_next(body(prism)?.shape(), &ts, v3(along)?))?)
    }
}

// ============================================================================ output and exchange

export! {
    /// Triangle mesh at chord tolerance `chord` (mm): positions (xyz per vertex), triangles
    /// (3 indices each).
    /// (trait)
    fn sc_mesh(b: *const ScBody, chord: f64, positions: *mut ScDoubles, triangles: *mut ScUInts) {
        let options = mfcad_kernel::TessOptions { chord, angle: 0.0 };
        let m = tr(kernel()?.tessellate(body(b)?.shape(), &options))?;
        put_doubles(positions, m.positions)?;
        let (ptr, len) = leak(m.triangles);
        put(triangles, ScUInts { ptr, len })
    }
}

export! {
    /// Hidden-line drawing viewed along `dir` with `up`, as JSON (solidcore_ops::hlr::Drawing).
    fn sc_hlr_json(b: *const ScBody, dir: *const f64, up: *const f64, out: *mut *mut c_char) {
        // (adapter)
        put_string(out, &tr(kernel()?.hidden_lines_json(&[body(b)?.shape().clone()], v3(dir)?, v3(up)?))?)
    }
}

export! {
    /// Hidden-line drawing of `n` bodies seen together along `dir` with `up`, as JSON
    /// (solidcore_ops::hlr::Drawing): each body hides the others' lines and a line's `placement`
    /// is its body's index. Edges between tangent faces come with `"tangent": true`.
    fn sc_hlr_scene_json(items: *const *const ScBody, n: usize, dir: *const f64, up: *const f64, out: *mut *mut c_char) {
        // (adapter)
        let ss: Vec<Shape> = bodies(items, n)?.iter().map(|b| b.shape().clone()).collect();
        put_string(out, &tr(kernel()?.hidden_lines_json(&ss, v3(dir)?, v3(up)?))?)
    }
}

export! {
    /// A solid from a triangle mesh (planes and cylinders recognised where certified).
    fn sc_mesh_to_body(positions: *const f64, nv: usize, triangles: *const u32, nt: usize, tolerance: f64, out: *mut *mut ScBody) {
        // (adapter)
        put_shape(out, tr(kernel()?.mesh_reconstruct(slice(positions, 3 * nv)?, slice(triangles, 3 * nt)?, tolerance))?)
    }
}

export! {
    /// solidcore's native exact B-rep file bytes (untagged: the trait's payload without its
    /// CADKNB1 header; MechFaber.CadKernel.SolidCore adds or strips the tag itself). (trait)
    fn sc_brep_encode(b: *const ScBody, out: *mut ScBytes) {
        let tagged = tr(kernel()?.native_encode(&body(b)?.source))?;
        let bytes = tr(mfcad_kernel::NativeBytes::payload_for(&tagged, mfcad_solidcore::ID))?;
        let (ptr, len) = leak(bytes);
        put(out, ScBytes { ptr, len })
    }
}

export! {
    /// A body from native bytes, untagged or tagged by solidcore. (trait)
    fn sc_brep_decode(data: *const u8, len: usize, out: *mut *mut ScBody) {
        put_shape(out, tr(kernel()?.native_decode(slice(data, len)?))?)
    }
}

export! {
    /// AP242 STEP text for bodies with names (`names` holds n UTF-8 strings).
    /// (trait)
    fn sc_step_export(items: *const *const ScBody, names: *const *const c_char, n: usize, file_name: *const c_char, out: *mut *mut c_char) {
        let bs = bodies(items, n)?;
        let ns = slice(names, n)?.iter().map(|&p| text(p)).collect::<R<Vec<_>>>()?;
        let pairs: Vec<(String, Shape)> = ns.iter().zip(bs.iter()).map(|(n, b)| (n.to_string(), b.shape().clone())).collect();
        let header = mfcad_kernel::StepHeader { file_name: text(file_name)?.to_string(), originating_system: "MechFaber.CadKernel.SolidCore".into() };
        put_string(out, &tr(kernel()?.write_step_header(&pairs, &header))?)
    }
}

export! {
    /// Solids read from STEP text: the bodies, and `info` = JSON {"names": [...], "failures": [...]}.
    /// Each solid is placed where the file's assembly puts it (every transform down its product's
    /// path of NEXT_ASSEMBLY_USAGE_OCCURRENCEs composed), one body per use of its product, all
    /// named alike: as faber's import_step (`solidcore_exchange::step_place`).
    /// (trait: read_step_assembly, one body per instance, each at its placement)
    fn sc_step_import(step: *const c_char, out: *mut ScBodyList, info: *mut *mut c_char) {
        let a = tr(kernel()?.read_step_assembly(text(step)?))?;
        let (mut shapes, mut names) = (Vec::new(), Vec::new());
        for b in &a.bodies {
            for m in &b.instances {
                shapes.push(if m.is_identity() { b.shape.clone() } else { b.shape.moved(m) });
                names.push(b.name.clone());
            }
        }
        put_string(info, &serde_json::json!({ "names": names, "failures": a.failures }).to_string())?;
        put_shape_list(out, shapes)
    }
}

export! {
    /// Faces laid flat in one plane (sheet-metal development), as JSON: per face
    /// {"mirrored": bool, "loops": [[{"kind": "seg"|"curve"|"spans", ...}]]}.
    fn sc_flatten_faces(b: *const ScBody, faces: *const u32, n: usize, depth: f64, target: f64, out: *mut *mut c_char) {
        // (adapter)
        put_string(out, &tr(kernel()?.flatten_faces_json(body(b)?.shape(), &indices(faces, n)?, depth, target))?)
    }
}

#[cfg(test)]
#[path = "api_tests.rs"]
mod tests;