//! Step 6c-geom trait methods: the geometry the build123d fork's 2D / split / boolean / clean
//! modules still did in Python (topology/two_d.py, _split.py, _booleans.py, _clean.py,
//! _convexity.py, _order.py, _project.py), moved here onto the kernel. Kept apart from the rest
//! of the implementation so parallel steps merge cleanly; the trait impl in lib.rs delegates here.
//!
//! Each operation runs one way, chosen from its input before it runs; a refusal is the kernel's
//! error, never a second attempt.

use std::sync::Arc;

use mfcad_kernel::columns::{piece_kind, surface_kind};
use mfcad_kernel::placement::{cross, dot, norm, normalized};
use mfcad_kernel::{
    BoolOp, ConvexityQuery, EdgePieces, FaceResult, ICadKernel, KResult, KernelError, OpResult, Placement, PointClass,
    PrimitiveOrder, Shape, SheetSplit, SideSplit, TessOptions,
};
use solidcore_ops::body::Body as OpsBody;

use crate::err::ops;
use crate::ncurve::{self as nc, NC};
use crate::pieces::{Chain, Piece};

use crate::{ScBody, SolidcoreKernel, ID};

type V = [f64; 3];

fn invalid(op: &str, why: impl std::fmt::Display) -> KernelError {
    KernelError::invalid(op, why)
}

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}


fn mul(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn at3(v: &[f64], i: usize) -> V {
    [v[3 * i], v[3 * i + 1], v[3 * i + 2]]
}

fn dist(a: V, b: V) -> f64 {
    norm(sub(a, b))
}

/// Convexity answers ([`ICadKernel::convexity`]), build123d's Convexity members.
pub mod convexity {
    pub const SMOOTH: u8 = 0;
    pub const CONVEX: u8 = 1;
    pub const CONCAVE: u8 = 2;
    pub const SADDLE: u8 = 3;
}

/// The convexity of a set of findings (build123d's: one kind of turn, else SADDLE).
fn combine(kinds: &[u8]) -> u8 {
    let mut turning: Vec<u8> = kinds.iter().copied().filter(|k| *k != convexity::SMOOTH).collect();
    turning.sort_unstable();
    turning.dedup();
    match turning.as_slice() {
        [] => convexity::SMOOTH,
        [k] => *k,
        _ => convexity::SADDLE,
    }
}

/// The edge pieces of one edge as exact pieces.
fn edge_chain(op: &str, ep: &EdgePieces, e: usize) -> KResult<Vec<Piece>> {
    let ps: Vec<Piece> = ep.pieces(e).into_iter().filter_map(|(k, v)| Piece::from_layout(k, v)).collect();
    if ps.is_empty() {
        return Err(invalid(op, format!("edge {e} has no curve pieces")));
    }
    Ok(ps)
}

/// A chain of pieces as one NURBS piece (exact: the pieces' B-splines laid end to end).
fn one_nurbs(op: &str, ep: &EdgePieces, e: usize) -> KResult<(u8, Vec<f64>)> {
    let ps = ep.pieces(e);
    if ps.len() == 1 {
        return Ok((ps[0].0, ps[0].1.to_vec()));
    }
    let b = nc::compose(&ps).map_err(|m| invalid(op, m))?;
    Ok(nc::nurbs_piece(&b))
}

fn one_edge(pieces: &[(u8, Vec<f64>)]) -> EdgePieces {
    let mut out = crate::pieces::empty();
    for (k, d) in pieces {
        out.kind.push(*k);
        out.data.extend_from_slice(d);
        out.data_offsets.push(out.data.len() as u32);
    }
    out.edge_offsets.push(out.kind.len() as u32);
    out
}

impl SolidcoreKernel {
    // ------------------------------------------------------------------ unify (clean)

    pub(crate) fn g6_unify_same_domain(&self, shapes: &[Shape]) -> KResult<OpResult> {
        use solidcore_ops::stitch::{merge_faces_with, KeptEdges, MergeOptions};
        // one body in place: whether any planar faces join is asked of the body itself, whose faces
        // are read once; only one that has such faces is worked on
        let in_place = matches!(shapes, [s] if s.placement().is_identity());
        let nothing_joins = in_place && self.coplanar_groups(&shapes[0])?.is_none();
        let body = match shapes {
            [] => return Err(invalid("unify_same_domain", "no shapes")),
            [s] => self.copy_placed_ordered(s, "unify_same_domain")?.0,
            _ => {
                let baked: Vec<Arc<ScBody>> = shapes.iter().map(|s| self.body(s)?.placed(s.placement())).collect::<KResult<_>>()?;
                let refs: Vec<&OpsBody> = baked.iter().map(|b| &b.body).collect();
                ops("unify_same_domain", solidcore_ops::stitch::sew(&refs, 1e-6))?.body
            }
        };
        let body = if nothing_joins { ops("unify_same_domain", body.copy())? } else { self.coplanar_merged(body)? };
        let merged = match ops("unify_same_domain", merge_faces_with(body, KeptEdges::Native(&[]), MergeOptions::default()))? {
            Ok(b) => b,
            Err(_) => return Err(invalid("unify_same_domain", "no edge to keep was named")),
        };
        let result = Shape::new(ID, Arc::new(ScBody::new(merged)), Placement::IDENTITY);
        // a sheet's edges on one circle that meet at a vertex of their own joined (UnifyEdges)
        let result = match self.joined_cocircular(&result)? {
            Some(j) => j,
            None => result,
        };
        let (inputs, r) = (shapes.to_vec(), result.clone());
        Ok(OpResult::deferred(result, move || crate::lineage::correspond(&SolidcoreKernel::lineage_kernel(), &inputs, &r, 1e-6)))
    }

    /// The groups of planar faces of `s` that lie on one plane, facing one way, joined through shared
    /// edges (every other face a group of its own), and each face's group; None when no faces join.
    fn coplanar_groups(&self, s: &Shape) -> KResult<Option<(Vec<Vec<usize>>, Vec<usize>)>> {
        let fc = self.face_frames(s)?;
        let adj = self.adjacency(s)?;
        let planar = (0..fc.count).map(|f| self.planar_in(s, &fc, f)).collect::<KResult<Vec<bool>>>()?;
        // the neighbours facing one way whose normals agree; a plane's offset is read at the face's
        // centroid, an integral, so only these faces' are asked
        let direction = |f: usize| plane_key(at3(&fc.normal, f), [0.0; 3]).0;
        let mut pairs: Vec<(usize, usize)> = Vec::new();
        for e in 0..adj.edge_faces.rows() {
            if let [a, b] = adj.edge_faces.row(e) {
                let (a, b) = (*a as usize, *b as usize);
                if planar[a] && planar[b] && dot(at3(&fc.normal, a), at3(&fc.normal, b)) > 0.0 && parallel(direction(a), direction(b)) {
                    pairs.push((a, b));
                }
            }
        }
        let mut asked: Vec<usize> = pairs.iter().flat_map(|(a, b)| [*a, *b]).collect();
        asked.sort_unstable();
        asked.dedup();
        let (body, p) = self.view(s)?;
        let mut keys: Vec<Option<(V, f64)>> = vec![None; fc.count];
        for (&f, (_, centroid)) in asked.iter().zip(body.area_centroids(&asked)?) {
            keys[f] = Some(plane_key(at3(&fc.normal, f), p.apply_point(centroid)));
        }
        let mut parent: Vec<usize> = (0..fc.count).collect();
        fn find(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        for (a, b) in pairs {
            if same_plane(&keys[a], &keys[b]) {
                let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
                parent[ra] = rb;
            }
        }
        let mut groups: Vec<Vec<usize>> = Vec::new();
        let mut group_of_root: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
        let mut group_of = vec![0usize; fc.count];
        for f in 0..fc.count {
            let r = find(&mut parent, f);
            let g = *group_of_root.entry(r).or_insert_with(|| {
                groups.push(Vec::new());
                groups.len() - 1
            });
            groups[g].push(f);
            group_of[f] = g;
        }
        Ok(groups.iter().any(|g| g.len() > 1).then_some((groups, group_of)))
    }

    /// The body with each group of planar faces that lie on one plane and are joined through
    /// shared edges made one face bounded by the group's outline (faces whose planes the kernel's face merge
    /// does not recognise as one surface: planar B-splines, swept planes), sewn again; the body
    /// itself when there is no such group.
    fn coplanar_merged(&self, body: OpsBody) -> KResult<OpsBody> {
        let s = Shape::new(ID, Arc::new(ScBody::new(body)), Placement::IDENTITY);
        let b = self.body(&s)?;
        let Some((groups, group_of)) = self.coplanar_groups(&s)? else {
            return ops("unify_same_domain", b.body.copy());
        };
        let fc = self.face_frames(&s)?;
        let adj = self.adjacency(&s)?;
        // each group's outline: the edges of its faces that no other face of it shares (every
        // edge once, linear in the faces), made one planar face by the kernel's faces from
        // curves, which sorts loops of any order and nesting; no 2D boolean of the group
        let ep = self.edge_pieces(&s)?;
        let mut outline: Vec<Vec<usize>> = vec![Vec::new(); groups.len()];
        for e in 0..adj.edge_faces.rows() {
            let fs = adj.edge_faces.row(e);
            let mut seen: Vec<usize> = Vec::with_capacity(2);
            for &f in fs {
                let g = group_of[f as usize];
                if groups[g].len() > 1 && !seen.contains(&g) && fs.iter().filter(|&&h| group_of[h as usize] == g).count() == 1 {
                    outline[g].push(e);
                }
                seen.push(g);
            }
        }
        let mut sheets: Vec<Shape> = Vec::new();
        for (gi, g) in groups.iter().enumerate() {
            if g.len() == 1 {
                sheets.push(self.face_sheet(&b, g[0])?);
                continue;
            }
            let mut prof = crate::pieces::empty();
            for &e in &outline[gi] {
                for (k, d) in ep.pieces(e) {
                    let p = crate::pieces::Piece::from_layout(k, d).ok_or_else(|| invalid("unify_same_domain", "a malformed edge piece"))?;
                    p.write(&mut prof);
                }
            }
            prof.edge_offsets.push(prof.kind.len() as u32);
            let made = self.planar_face(&prof)?.shape;
            let mc = self.face_frames(&made)?;
            let n = at3(&fc.normal, g[0]);
            if (0..mc.count).any(|f| dot(at3(&mc.normal, f), n) < 0.0) {
                let mb = self.body(&made)?;
                let all: Vec<u32> = (0..mc.count as u32).collect();
                ops("unify_same_domain", mb.body.turn_over_listed(&all))?;
            }
            sheets.push(made);
        }
        Ok(self.sew(&sheets, 1e-6)?.0.shape.body().clone().downcast::<ScBody>().map_err(|_| invalid("unify_same_domain", "a sewn body"))
            .and_then(|x| ops("unify_same_domain", x.body.copy()))?)
    }

    // ------------------------------------------------------------------ booleans of faces

    /// (bbox lo, bbox hi) of each shape.
    fn boxes(&self, shapes: &[Shape]) -> KResult<Vec<(V, V)>> {
        shapes.iter().map(|s| self.bbox(s).map(|b| (b.min, b.max))).collect()
    }

    pub(crate) fn g6_overlap_groups(&self, shapes: &[Shape], gap: f64) -> KResult<Vec<Vec<u32>>> {
        let boxes = self.boxes(shapes)?;
        Ok(overlap_groups(&boxes, gap))
    }

    pub(crate) fn g6_faces_boolean(&self, op: BoolOp, a: &[Shape], b: &[Shape]) -> KResult<Vec<FaceResult>> {
        // every face one shape (the operands are one-face sheets)
        let all: Vec<Shape> = a.iter().chain(b.iter()).cloned().collect();
        let na = a.len();
        let mut keys: Vec<Option<(V, f64)>> = Vec::with_capacity(all.len());
        for s in &all {
            let fc = self.face_columns(s)?;
            if fc.count != 1 {
                return Err(invalid("faces_boolean", "each operand one face"));
            }
            keys.push(if self.planar(s, 0)? { Some(plane_key(at3(&fc.normal, 0), at3(&fc.centroid, 0))) } else { None });
        }
        let boxes = self.boxes(&all)?;
        let meet = |i: usize, j: usize| boxes_meet(boxes[i], boxes[j], 1e-7);
        // a non-planar face is left as it is only where no other face it could combine with comes
        // near it (2D booleans work on planes)
        let pairs: Vec<(usize, usize)> = match op {
            BoolOp::Fuse => (0..all.len()).flat_map(|i| (0..all.len()).map(move |j| (i, j))).collect(),
            _ => (0..na).flat_map(|i| (na..all.len()).map(move |j| (i, j))).collect(),
        };
        for (i, j) in pairs {
            if i != j && (keys[i].is_none() || keys[j].is_none()) && meet(i, j) {
                // faces all on one cylinder, cone, sphere or torus combine on its (u, v) plane
                if let Some(r) = self.uv_faces_boolean(op, a, b)? {
                    return Ok(r);
                }
                return Err(KernelError::unsupported(ID, "faces_boolean: a non-planar face meeting another face (booleans of faces work on planar faces)"));
            }
        }
        // the planes in order of first appearance
        let mut planes: Vec<Option<(V, f64)>> = Vec::new();
        let mut group_of = Vec::with_capacity(all.len());
        for k in &keys {
            let g = match planes.iter().position(|p| same_plane(p, k)) {
                Some(g) => g,
                None => {
                    planes.push(*k);
                    planes.len() - 1
                }
            };
            group_of.push(g);
        }
        let mut out = Vec::new();
        for (g, key) in planes.iter().enumerate() {
            let ga: Vec<usize> = (0..na).filter(|i| group_of[*i] == g).collect();
            let gb: Vec<usize> = (na..all.len()).filter(|i| group_of[*i] == g).collect();
            let shapes_of = |idx: &[usize]| idx.iter().map(|i| all[*i].clone()).collect::<Vec<_>>();
            if key.is_none() {
                // apart from every other face (checked above)
                let keep: Vec<usize> = if op == BoolOp::Fuse { ga.iter().chain(gb.iter()).copied().collect() } else if op == BoolOp::Cut { ga.clone() } else { Vec::new() };
                out.extend(keep.into_iter().map(|i| FaceResult::Input(i as u32)));
                continue;
            }
            match op {
                BoolOp::Fuse => {
                    // faces lying apart from the rest stay as they are (OCCT's fuse keeps them)
                    let idx: Vec<usize> = ga.iter().chain(gb.iter()).copied().collect();
                    let local: Vec<(V, V)> = idx.iter().map(|i| boxes[*i]).collect();
                    for grp in overlap_groups(&local, 1e-7) {
                        if grp.len() == 1 {
                            out.push(FaceResult::Input(idx[grp[0] as usize] as u32));
                        } else {
                            let members: Vec<usize> = grp.iter().map(|k| idx[*k as usize]).collect();
                            out.extend(self.planar_boolean(BoolOp::Fuse, &shapes_of(&members), &[])?.into_iter().map(FaceResult::Made));
                        }
                    }
                }
                BoolOp::Cut => {
                    if ga.is_empty() {
                        continue;
                    }
                    if gb.is_empty() {
                        out.extend(ga.iter().map(|i| FaceResult::Input(*i as u32)));
                    } else {
                        out.extend(self.planar_boolean(BoolOp::Cut, &shapes_of(&ga), &shapes_of(&gb))?.into_iter().map(FaceResult::Made));
                    }
                }
                BoolOp::Common => {
                    if !ga.is_empty() && !gb.is_empty() {
                        out.extend(self.planar_boolean(BoolOp::Common, &shapes_of(&ga), &shapes_of(&gb))?.into_iter().map(FaceResult::Made));
                    }
                }
            }
        }
        Ok(out)
    }

    // ------------------------------------------------------------------ splits

    /// A point on the material of face `f` of `s`.
    fn face_point(&self, s: &Shape, f: u32) -> KResult<V> {
        let def = self.step6bf_face_surface_def(s, f, None, None)?;
        let b = self.step6bf_face_uv_bounds(s, f, &def)?;
        self.step6bf_face_interior_point(s, f, &def, b.bounds)
    }

    pub(crate) fn g6_split_sheet_by(&self, s: &Shape, tool: &Shape) -> KResult<SheetSplit> {
        if self.counts(s)?.solids > 0 {
            return Err(invalid("split_sheet_by", "a solid (split_solid_by_sheet splits solids)"));
        }
        let b = self.body(s)?.placed(s.placement())?;
        let t = self.body(tool)?.placed(tool.placement())?;
        let regions = match solidcore_ops::trim::split_sheet(&b.body, &t.body) {
            Ok(r) => r.into_iter().map(|x| Shape::new(ID, Arc::new(ScBody::new(x)), Placement::IDENTITY)).collect::<Vec<_>>(),
            // the tool separates nothing: the sheet is one piece (the kernel's answer, not a refusal)
            Err(solidcore_ops::Error::CurveDoesNotCut) => vec![s.clone()],
            Err(e) => return Err(crate::err::ops_err("split_sheet_by", &e)),
        };
        let mut out = SheetSplit { pieces: Vec::new(), sides: Vec::new() };
        for r in regions {
            let nf = self.counts(&r)?.faces as usize;
            let mut sides = Vec::with_capacity(nf);
            for f in 0..nf {
                let p = self.face_point(&r, f as u32)?;
                let d = self.step6bf_signed_distances(tool, &p)?[0];
                sides.push(if d >= 0.0 { 1 } else { -1 });
            }
            out.sides.push(sides);
            let operand = s.clone();
            out.pieces.push(OpResult::deferred(r.clone(), move || {
                crate::lineage::correspond(&SolidcoreKernel::lineage_kernel(), &[operand], &r, 1e-6)
            }));
        }
        Ok(out)
    }

    /// A point inside a solid: its centroid when that is inside, else a point just inside one of
    /// its faces.
    fn solid_point(&self, s: &Shape) -> KResult<V> {
        let c = self.mass_properties(s)?.centroid;
        if self.classify_points(s, &c)?[0] == PointClass::Inside {
            return Ok(c);
        }
        let q = self.face_point(s, 0)?;
        let n = self.step6bf_face_normals_at(s, 0, &q)?;
        Ok(sub(q, mul([n[0], n[1], n[2]], 1e-4)))
    }

    pub(crate) fn g6_split_solid_by_sheet(&self, s: &Shape, sheet: &Shape) -> KResult<SideSplit> {
        let b = self.body(s)?.placed(s.placement())?;
        let t = self.body(sheet)?.placed(sheet.placement())?;
        let order = t.order()?;
        let wrap = |x: OpsBody| Shape::new(ID, Arc::new(ScBody::new(x)), Placement::IDENTITY);
        let result = |r: Shape| {
            let operand = s.clone();
            let r2 = r.clone();
            OpResult::deferred(r, move || crate::lineage::correspond(&SolidcoreKernel::lineage_kernel(), &[operand], &r2, 1e-6))
        };
        // a sheet that closes on itself (a whole sphere) bounds a solid: the part inside it (behind its
        // outward normal) is the common with that solid, the part outside the difference
        let (enclosed, closed) = self.sew(std::slice::from_ref(sheet), 1e-6)?;
        if closed {
            let side = |op: BoolOp| -> KResult<Vec<OpResult>> {
                match self.boolean(op, s, std::slice::from_ref(&enclosed.shape)) {
                    Ok(r) => Ok(vec![r]),
                    Err(e) if e.code == mfcad_kernel::ErrorCode::Empty => Ok(Vec::new()),
                    Err(e) => Err(e),
                }
            };
            return Ok(SideSplit { back: side(BoolOp::Common)?, front: side(BoolOp::Cut)? });
        }
        match ops("split_solid_by_sheet", solidcore_ops::split::split_body_by_sheet(&b.body, &t.body, &order, 0))? {
            // an open sheet that misses leaves both parts the whole solid (the kernel's answer): no split
            Some((back, front)) if !self.whole_twice(&b.body, &back, &front)? => {
                Ok(SideSplit { back: vec![result(wrap(back))], front: vec![result(wrap(front))] })
            }
            _ => {
                // the sheet does not divide the solid: it lies whole on one side of it
                let d = self.step6bf_signed_distances(sheet, &self.solid_point(s)?)?[0];
                let whole = OpResult::new(s.clone(), mfcad_kernel::Lineage::untracked());
                Ok(if d >= 0.0 { SideSplit { back: vec![], front: vec![whole] } } else { SideSplit { back: vec![whole], front: vec![] } })
            }
        }
    }

    /// Whether a split's two parts are each the whole body (volumes adding up to twice it, beyond
    /// the kernel's noise), as a sheet that misses leaves them.
    fn whole_twice(&self, whole: &OpsBody, a: &OpsBody, b: &OpsBody) -> KResult<bool> {
        let vol = |o: &OpsBody| ops("split_solid_by_sheet", o.mass_properties(1e-8)).map(|m| m.volume.abs());
        Ok(vol(a)? + vol(b)? > vol(whole)? * 1.5)
    }

    // ------------------------------------------------------------------ primitive order

    pub(crate) fn g6_primitive_order(&self, s: &Shape, frame: &Placement) -> KResult<Option<PrimitiveOrder>> {
        let inv = frame.inverse().ok_or_else(|| invalid("primitive_order", "a singular frame"))?;
        let fc = self.face_columns(s)?;
        let ec = self.edge_columns(s)?;
        let vc = self.vertex_columns(s)?;
        let nv = vc.points.len() / 3;
        let verts: Vec<V> = (0..nv).map(|i| at3(&vc.points, i)).collect();
        let mut kinds: Vec<u8> = fc.surface_kind.clone();
        kinds.sort_unstable();
        use surface_kind::{CONE, CYLINDER, PLANE, SPHERE, TORUS};
        let local_p = |p: V| inv.apply_point(p);
        let local_d = |d: V| inv.apply_vector(d);
        if kinds == [PLANE; 6] && ec.count == 12 && nv == 8 {
            return Ok(primitive_box(&fc, &ec, &verts, &local_p, &local_d));
        }
        if fc.count == 3 && (kinds == [PLANE, PLANE, CYLINDER] || kinds == [PLANE, PLANE, CONE]) {
            return Ok(primitive_cylinder(&fc, &ec, &local_d));
        }
        if kinds == [SPHERE] {
            if ec.count != 1 {
                return Ok(None);
            }
            let z = local_d([0.0, 0.0, 1.0]);
            let (a, b) = (at3(&ec.start, 0), at3(&ec.end, 0));
            let north_first = dot(sub(a, b), z) > 0.0;
            let mut pts = verts.clone();
            pts.sort_by(|p, q| dot(*q, z).total_cmp(&dot(*p, z)));
            return Ok(Some(PrimitiveOrder { faces: vec![0], edges: vec![(0, north_first)], vertices: pts }));
        }
        if kinds == [TORUS] {
            if ec.count != 2 {
                return Ok(None);
            }
            let (long, short) = if ec.length[1] > ec.length[0] { (1, 0) } else { (0, 1) };
            return Ok(Some(PrimitiveOrder { faces: vec![0], edges: vec![(long, true), (short, true)], vertices: verts }));
        }
        Ok(None)
    }

    // ------------------------------------------------------------------ convexity

    pub(crate) fn g6_convexity(&self, s: &Shape, query: &ConvexityQuery) -> KResult<u8> {
        match *query {
            ConvexityQuery::Face(f) => self.face_convexity(s, f),
            ConvexityQuery::Edge { edge, faces } => self.edge_convexity(s, edge, faces),
            ConvexityQuery::Corner { face, point } => self.corner_convexity(s, face, point),
        }
    }

    fn face_convexity(&self, s: &Shape, f: u32) -> KResult<u8> {
        let fc = self.face_columns(s)?;
        let i = f as usize;
        if i >= fc.count {
            return Err(invalid("convexity", format!("face {f} past the body's {} faces", fc.count)));
        }
        let (n, p, o, ax) = (at3(&fc.normal, i), at3(&fc.uv_center_point, i), at3(&fc.frame_origin, i), at3(&fc.frame_axis, i));
        match fc.surface_kind[i] {
            surface_kind::PLANE => return Ok(convexity::SMOOTH),
            surface_kind::CYLINDER | surface_kind::CONE => {
                // the material behind the face: toward the axis (a boss) or away from it (a hole)
                let rel = sub(p, o);
                let radial = sub(rel, mul(normalized(ax), dot(rel, normalized(ax))));
                return Ok(if dot(n, radial) < 0.0 { convexity::CONCAVE } else { convexity::CONVEX });
            }
            surface_kind::SPHERE => return Ok(if dot(n, sub(p, o)) < 0.0 { convexity::CONCAVE } else { convexity::CONVEX }),
            _ => {}
        }
        // from the face's tessellation: across each mesh edge, does the neighbour lie behind the
        // tangent plane (curving away from the material) or in front of it
        let (b, _) = self.view(s)?;
        let sheet = self.face_sheet(&b, i)?;
        let mesh = self.tessellate(&sheet, &TessOptions { chord: 0.01, angle: 0.0 })?;
        let (mut away, mut into, mut flat) = (0usize, 0usize, 0usize);
        for t in mesh.triangles.chunks_exact(3) {
            for (x, y) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let (x, y) = (x as usize, y as usize);
                let nx = at3(&mesh.normals, x);
                if norm(nx) < 1e-12 {
                    continue;
                }
                let d = sub(at3(&mesh.positions, y), at3(&mesh.positions, x));
                let h = dot(normalized(nx), d) / norm(d).max(1e-18);
                if h < -1e-3 {
                    away += 1;
                } else if h > 1e-3 {
                    into += 1;
                } else {
                    flat += 1;
                }
            }
        }
        let total = away + into + flat;
        if total == 0 {
            return Err(invalid("convexity", "the surface is degenerate everywhere it was sampled"));
        }
        let mut kinds = Vec::new();
        if away as f64 > 0.05 * total as f64 {
            kinds.push(convexity::CONVEX);
        }
        if into as f64 > 0.05 * total as f64 {
            kinds.push(convexity::CONCAVE);
        }
        Ok(combine(&kinds))
    }

    fn edge_convexity(&self, s: &Shape, e: u32, faces: [u32; 2]) -> KResult<u8> {
        const SAMPLES: usize = 7;
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        let fc = self.face_columns(s)?;
        let chain = Chain::new(edge_chain("convexity", &ep, e as usize)?);
        // the edge's sense in the second face's loops (counter-clockwise about its outward normal)
        let f2 = faces[1] as usize;
        let fwd2 = adj
            .face_edges
            .row(f2)
            .iter()
            .zip(adj.face_edges.row_orient(f2))
            .find(|(x, _)| **x == e)
            .map_or(true, |(_, o)| *o >= 0);
        // a free-form face's normal is good to a few degrees where the faces meet
        let analytic = |f: usize| matches!(fc.surface_kind[f], surface_kind::PLANE | surface_kind::CYLINDER | surface_kind::CONE | surface_kind::SPHERE | surface_kind::TORUS);
        let sin_tol = if analytic(faces[0] as usize) && analytic(f2) { 1e-4 } else { 7e-2 };
        let mut kinds = Vec::new();
        for i in 0..SAMPLES {
            let t = (i as f64 + 0.5) / SAMPLES as f64;
            let p = chain.point_at(t);
            let tan = chain_tangent(&chain, t);
            let n1 = self.step6bf_face_normals_at(s, faces[0], &p)?;
            let n2 = self.step6bf_face_normals_at(s, faces[1], &p)?;
            let (n1, n2) = ([n1[0], n1[1], n1[2]], [n2[0], n2[1], n2[2]]);
            if norm(tan) < 1e-12 || norm(n1) < 1e-12 || norm(n2) < 1e-12 {
                continue;
            }
            let (mut tan, n1, n2) = (normalized(tan), normalized(n1), normalized(n2));
            if norm(cross(n1, n2)) < sin_tol {
                kinds.push(convexity::SMOOTH);
                continue;
            }
            if !fwd2 {
                tan = mul(tan, -1.0);
            }
            let into2 = cross(n2, tan);
            kinds.push(if dot(into2, n1) < 0.0 { convexity::CONVEX } else { convexity::CONCAVE });
        }
        if kinds.is_empty() {
            return Err(invalid("convexity", "the faces are degenerate along this edge"));
        }
        Ok(combine(&kinds))
    }

    fn corner_convexity(&self, s: &Shape, face: u32, p: V) -> KResult<u8> {
        const SIN_TOL: f64 = 1e-4;
        let tol = 1e-6;
        let adj = self.adjacency(s)?;
        let ep = self.edge_pieces(s)?;
        let ec = self.edge_columns(s)?;
        let f = face as usize;
        let (mut incoming, mut outgoing) = (None, None);
        let mut ends = 0;
        let mut seen = Vec::new();
        // a closed edge has both ends at its vertex: on a face with no seam that is a corner it makes with
        // itself (a circle's vertex: SMOOTH, as upstream reads it in the face's parameters); on a periodic
        // face's seam only one of its ends is at the corner in the face's parameters, which 3D cannot tell
        let row = adj.face_edges.row(f);
        let seamed = row.iter().enumerate().any(|(i, e)| row[..i].contains(e));
        // a vertex on a seam (an open edge the face uses twice) is two corners in the face's parameters, one
        // each side of the seam; upstream reads the one its first edge there gives (BRep_Tool::Parameters):
        // the two edges the loop runs through that vertex at the first use touching it
        let ends_of = |e: usize, fwd: bool| -> KResult<(V, V)> {
            let ch = Chain::new(edge_chain("convexity", &ep, e)?);
            Ok(if fwd { (ch.point_at(0.0), ch.point_at(1.0)) } else { (ch.point_at(1.0), ch.point_at(0.0)) })
        };
        // In the parameters the loop is continuous, so the corner upstream reads is the junction of the loop
        // where its point lies: that of the first use touching the vertex, at the vertex's end of it (a closed
        // edge: the start of its curve). Of the two uses there only an edge's first use counts (a seam is met
        // once per side, its first pcurve read): a junction whose other use is a seam's second is no corner.
        // A whole circle meeting the seam there (a closed edge, one end each side) is left to the reading
        // below, which refuses it: which corner upstream reads then rests on the order its wire stores the
        // edges in (it refuses a cylinder's rim corner, reads a boolean's), which the kernel's loops don't keep.
        let on_seam = {
            let (mut hit, mut closed_there) = (false, false);
            for (i, &e) in row.iter().enumerate() {
                let (a, b) = ends_of(e as usize, true)?;
                let touches = dist(a, p) < tol || dist(b, p) < tol;
                if ec.is_closed[e as usize] != 0 {
                    closed_there |= touches;
                } else if row[..i].contains(&e) {
                    hit |= touches;
                }
            }
            hit && !closed_there
        };
        if on_seam {
            let loops = crate::step6b_faces::face_loops(&adj, f);
            let mut seen_use: Vec<usize> = Vec::new();
            let mut first_use: Vec<(usize, usize)> = Vec::new(); // (loop, index) of each edge's first use
            for (li, lp) in loops.iter().enumerate() {
                for (k, &(e, _)) in lp.iter().enumerate() {
                    if !seen_use.contains(&e) {
                        seen_use.push(e);
                        first_use.push((li, k));
                    }
                }
            }
            for (li, lp) in loops.iter().enumerate() {
                let m = lp.len();
                for k in 0..m {
                    let (e, fwd) = lp[k];
                    let (a, b) = ends_of(e, fwd)?;
                    let closed = ec.is_closed[e] != 0;
                    let at_start = if closed { fwd } else { dist(a, p) < tol };
                    if !(dist(a, p) < tol || dist(b, p) < tol) {
                        continue;
                    }
                    let (ki, ko) = if at_start { ((k + m - 1) % m, k) } else { (k, (k + 1) % m) };
                    let (inc, out) = (lp[ki], lp[ko]);
                    if !first_use.contains(&(li, ki)) || !first_use.contains(&(li, ko)) {
                        return Err(invalid("convexity", "1 edge end(s) meet this vertex on the face, expected 2 - a corner is where exactly two of them do"));
                    }
                    let dir = |(e, fwd): (usize, bool), at_end: bool| -> KResult<V> {
                        let ch = Chain::new(edge_chain("convexity", &ep, e)?);
                        let t = if at_end == fwd { 1.0 } else { 0.0 };
                        let d = chain_tangent(&ch, t);
                        Ok(normalized(if fwd { d } else { mul(d, -1.0) }))
                    };
                    let (i, o) = (dir(inc, true)?, dir(out, false)?);
                    let n = self.step6bf_face_normals_at(s, face, &p)?;
                    let n = normalized([n[0], n[1], n[2]]);
                    let turn = cross(i, o);
                    if norm(turn) < SIN_TOL {
                        return Ok(if dot(i, o) > 0.0 { convexity::SMOOTH } else { convexity::CONCAVE });
                    }
                    return Ok(if dot(turn, n) > 0.0 { convexity::CONVEX } else { convexity::CONCAVE });
                }
            }
        }
        for (&e, &o) in row.iter().zip(adj.face_edges.row_orient(f)) {
            let ch = Chain::new(edge_chain("convexity", &ep, e as usize)?);
            let (a, b) = if o >= 0 { (ch.point_at(0.0), ch.point_at(1.0)) } else { (ch.point_at(1.0), ch.point_at(0.0)) };
            if !seen.contains(&e) {
                // a seam edge is met once per side
                seen.push(e);
                ends += (dist(a, p) < tol) as usize + (dist(b, p) < tol) as usize;
            }
            let closed = seamed && ec.is_closed[e as usize] != 0;
            let walk = |t: f64| {
                let d = chain_tangent(&ch, t);
                if o >= 0 { d } else { mul(d, -1.0) }
            };
            if dist(b, p) < tol && !closed {
                incoming = Some(normalized(walk(if o >= 0 { 1.0 } else { 0.0 })));
            }
            if dist(a, p) < tol && !closed {
                outgoing = Some(normalized(walk(if o >= 0 { 0.0 } else { 1.0 })));
            }
        }
        let (Some(i), Some(o)) = (incoming, outgoing) else {
            return Err(invalid("convexity", format!("{ends} edge end(s) meet this vertex on the face, expected 2 - a corner is where exactly two of them do")));
        };
        if ends != 2 {
            return Err(invalid("convexity", format!("{ends} edge end(s) meet this vertex on the face, expected 2 - a corner is where exactly two of them do")));
        }
        let n = self.step6bf_face_normals_at(s, face, &p)?;
        let n = normalized([n[0], n[1], n[2]]);
        let turn = cross(i, o);
        if norm(turn) < SIN_TOL {
            return Ok(if dot(i, o) > 0.0 { convexity::SMOOTH } else { convexity::CONCAVE });
        }
        Ok(if dot(turn, n) > 0.0 { convexity::CONVEX } else { convexity::CONCAVE })
    }

    // ------------------------------------------------------------------ surfaces from curves

    pub(crate) fn g6_ruled_between(&self, a: &EdgePieces, b: &EdgePieces) -> KResult<OpResult> {
        if a.edges() != 1 || b.edges() != 1 {
            return Err(invalid("ruled_between", "one curve each"));
        }
        let pa = one_edge(&[one_nurbs("ruled_between", a, 0)?]);
        let pb = one_edge(&[one_nurbs("ruled_between", b, 0)?]);
        self.ruled_surface(&pa, &pb)
    }

    pub(crate) fn g6_gordon_surface(&self, profiles: &EdgePieces, guides: &EdgePieces) -> KResult<OpResult> {
        // the kernel's network surface takes non-rational curves, one piece each: a chain laid end
        // to end; a rational curve (an arc, an ellipse) approximated by a polynomial B-spline within
        // 1e-8 of its size
        let poly = |ep: &EdgePieces| -> KResult<EdgePieces> {
            let mut out = crate::pieces::empty();
            for e in 0..ep.edges() {
                let (k, d) = one_nurbs("gordon_surface", ep, e)?;
                let (k, d) = if k == piece_kind::NURBS || k == piece_kind::ARC {
                    let (c, u0, u1) = nc::from_piece(k, &d).map_err(|m| invalid("gordon_surface", m))?;
                    let bs = match &c {
                        NC::Bs(b) => b.clone(),
                        _ => c.to_bspline(u0, u1).map_err(|m| invalid("gordon_surface", m))?,
                    };
                    let rational = bs.weights.as_ref().is_some_and(|w| w.iter().any(|x| (x - 1.0).abs() > 1e-15));
                    if rational {
                        let size = bs.poles.iter().map(|q| dist(*q, bs.poles[0])).fold(0.0, f64::max).max(1.0);
                        let approx = crate::ncurve_ops::approximate_curve(&NC::Bs(bs.clone()), bs.first(), bs.last(), 1e-8 * size)
                            .map_err(|m| invalid("gordon_surface", m))?;
                        nc::nurbs_piece(&approx)
                    } else {
                        (k, d)
                    }
                } else {
                    (k, d)
                };
                out.kind.push(k);
                out.data.extend_from_slice(&d);
                out.data_offsets.push(out.data.len() as u32);
                out.edge_offsets.push(out.kind.len() as u32);
            }
            Ok(out)
        };
        self.network_surface(&poly(profiles)?, &poly(guides)?)
    }

    pub(crate) fn g6_bezier_surface(&self, points: &[f64], weights: &[f64], rows: u32, cols: u32) -> KResult<OpResult> {
        let (r, c) = (rows as usize, cols as usize);
        if r < 2 || c < 2 || points.len() != 3 * r * c || weights.len() != r * c {
            return Err(invalid("bezier_surface", "rows x cols points (at least 2 x 2) and as many weights"));
        }
        if r <= 4 && c <= 4 {
            return self.rational_grid_surface(points, weights, rows, cols, rows - 1, cols - 1);
        }
        // a degree above the kernel's 3: interpolated through 25 x 25 points of the exact patch
        let bern = |n: usize, i: usize, t: f64| -> f64 {
            let mut binom = 1.0;
            for k in 0..i {
                binom = binom * (n - k) as f64 / (k + 1) as f64;
            }
            binom * t.powi(i as i32) * (1.0 - t).powi((n - i) as i32)
        };
        let n = 25;
        let mut grid = Vec::with_capacity(3 * n * n);
        for a in 0..n {
            let u = a as f64 / (n - 1) as f64;
            for bb in 0..n {
                let v = bb as f64 / (n - 1) as f64;
                let (mut acc, mut den) = ([0.0; 3], 0.0);
                for i in 0..r {
                    let bu = bern(r - 1, i, u);
                    for j in 0..c {
                        let w = bu * bern(c - 1, j, v) * weights[i * c + j];
                        den += w;
                        for k in 0..3 {
                            acc[k] += w * points[3 * (i * c + j) + k];
                        }
                    }
                }
                grid.extend_from_slice(&[acc[0] / den, acc[1] / den, acc[2] / den]);
            }
        }
        self.grid_surface(&grid, n as u32, n as u32, true)
    }
}

/// A curve chain's tangent (along increasing u) at a fraction of its length.
pub(crate) fn chain_tangent(c: &Chain, u: f64) -> V {
    let h = 1e-6;
    let (a, b) = ((u - h).max(0.0), (u + h).min(1.0));
    let d = sub(c.point_at(b), c.point_at(a));
    if b > a { mul(d, 1.0 / (b - a)) } else { d }
}

/// A plane's key: its unit normal turned to a canonical sense and its offset.
fn plane_key(n: V, p: V) -> (V, f64) {
    let n = normalized(n);
    let r = |x: f64| (x * 1e7).round() / 1e7 + 0.0;
    let n = if (r(n[0]), r(n[1]), r(n[2])) < (0.0, 0.0, 0.0) { mul(n, -1.0) } else { n };
    (n, dot(n, p))
}

/// Two plane keys' normals one direction, to `same_plane`'s rounding.
fn parallel(na: V, nb: V) -> bool {
    dot(na, nb) > 0.0 && norm(cross(na, nb)) <= 1e-9
}

fn same_plane(a: &Option<(V, f64)>, b: &Option<(V, f64)>) -> bool {
    match (a, b) {
        (None, None) => true,
        // parallel to rounding (the sine of the angle 1e-9 at most, read off the cross product,
        // which keeps small angles where the dot product loses them): faces of one plane made in
        // double precision are, faces nearly on one (a mesh's facets, a sphere's quads' halves
        // parted by an STL file's single-precision corners) are not, as OCCT's UnifySameDomain
        // (angular tolerance 1e-12) leaves them; within the kernel's 2D boolean's own angle
        // (`EFF_ZERO_DEG`, 1e-4 degrees), which fuses the group
        (Some((na, da)), Some((nb, db))) => {
            parallel(*na, *nb) && (da - db).abs() <= 1e-7 * da.abs().max(1.0)
        }
        _ => false,
    }
}

fn boxes_meet(a: (V, V), b: (V, V), g: f64) -> bool {
    (0..3).all(|k| a.0[k] <= b.1[k] + g && b.0[k] <= a.1[k] + g)
}

/// Groups of boxes joined where they meet (each box apart from the rest a group of its own), in
/// order of their first member.
fn overlap_groups(boxes: &[(V, V)], gap: f64) -> Vec<Vec<u32>> {
    let n = boxes.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    for i in 0..n {
        for j in i + 1..n {
            if boxes_meet(boxes[i], boxes[j], gap) {
                let (a, b) = (find(&mut parent, i), find(&mut parent, j));
                parent[a] = b;
            }
        }
    }
    let mut roots: Vec<usize> = Vec::new();
    let mut out: Vec<Vec<u32>> = Vec::new();
    for i in 0..n {
        let r = find(&mut parent, i);
        match roots.iter().position(|x| *x == r) {
            Some(g) => out[g].push(i as u32),
            None => {
                roots.push(r);
                out.push(vec![i as u32]);
            }
        }
    }
    out
}

/// OCCT's BRepPrim order of a box (faces -x +x -y +y -z +z; its twelve edges with their
/// directions; corners by level), recognised in the frame's coordinates.
fn primitive_box(
    fc: &mfcad_kernel::FaceColumns,
    ec: &mfcad_kernel::EdgeColumns,
    verts: &[V],
    local_p: &dyn Fn(V) -> V,
    local_d: &dyn Fn(V) -> V,
) -> Option<PrimitiveOrder> {
    let axis_index = |n: V, tol: f64| -> Option<(usize, i32)> { (0..3).find(|i| (n[*i].abs() - 1.0).abs() < tol).map(|i| (i, if n[i] > 0.0 { 1 } else { -1 })) };
    let mut order: Vec<((usize, i32), u32)> = Vec::new();
    for f in 0..fc.count {
        let hit = axis_index(normalized(local_d(at3(&fc.normal, f))), 1e-7)?;
        order.retain(|(k, _)| *k != hit);
        order.push((hit, f as u32));
    }
    if order.len() != 6 {
        return None;
    }
    let face_of = |k: (usize, i32)| order.iter().find(|(x, _)| *x == k).map(|(_, f)| *f);
    let mut faces = Vec::new();
    for i in 0..3 {
        for s in [-1, 1] {
            faces.push(face_of((i, s))?);
        }
    }
    let pts: Vec<V> = verts.iter().map(|p| local_p(*p)).collect();
    let lo: V = [0, 1, 2].map(|i| pts.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min));
    let hi: V = [0, 1, 2].map(|i| pts.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max));
    let lvl = |v: f64, i: usize| -> u8 { if (v - lo[i]).abs() < (v - hi[i]).abs() { 0 } else { 1 } };
    // (axis of the edge, fixed levels of the two other axes, direction +1 lo->hi / -1)
    const TABLE: [(usize, [(usize, u8); 2], i32); 12] = [
        (2, [(0, 0), (1, 0)], -1),
        (1, [(0, 0), (2, 1)], -1),
        (2, [(0, 0), (1, 1)], 1),
        (1, [(0, 0), (2, 0)], 1),
        (2, [(0, 1), (1, 0)], 1),
        (1, [(0, 1), (2, 1)], 1),
        (2, [(0, 1), (1, 1)], -1),
        (1, [(0, 1), (2, 0)], -1),
        (0, [(1, 0), (2, 0)], -1),
        (0, [(1, 0), (2, 1)], 1),
        (0, [(1, 1), (2, 0)], 1),
        (0, [(1, 1), (2, 1)], -1),
    ];
    let mut info = Vec::new();
    for e in 0..ec.count {
        let (a, b) = (local_p(at3(&ec.start, e)), local_p(at3(&ec.end, e)));
        let d = sub(b, a);
        let ax = (0..3).max_by(|i, j| d[*i].abs().total_cmp(&d[*j].abs())).expect("three axes");
        let fixed: Vec<(usize, u8)> = (0..3).filter(|i| *i != ax).map(|i| (i, lvl((a[i] + b[i]) / 2.0, i))).collect();
        info.push((e as u32, ax, fixed, if d[ax] > 0.0 { 1 } else { -1 }));
    }
    let mut edges = Vec::new();
    for (ax, fixed, direction) in TABLE {
        let hit: Vec<_> = info.iter().filter(|x| x.1 == ax && x.2.as_slice() == fixed.as_slice()).collect();
        if hit.len() != 1 {
            return None;
        }
        edges.push((hit[0].0, hit[0].3 == direction));
    }
    let mut corners = verts.to_vec();
    let key = |p: &V| {
        let q = local_p(*p);
        (lvl(q[0], 0), lvl(q[1], 1), std::cmp::Reverse(lvl(q[2], 2)))
    };
    corners.sort_by_key(key);
    Some(PrimitiveOrder { faces, edges, vertices: corners })
}

/// OCCT's order of a cylinder or cone (side, top, bottom; top circle, seam downward, bottom circle).
fn primitive_cylinder(fc: &mfcad_kernel::FaceColumns, ec: &mfcad_kernel::EdgeColumns, local_d: &dyn Fn(V) -> V) -> Option<PrimitiveOrder> {
    let side = (0..fc.count).find(|f| fc.surface_kind[*f] != surface_kind::PLANE)?;
    let mut planes: Vec<usize> = (0..fc.count).filter(|f| fc.surface_kind[*f] == surface_kind::PLANE).collect();
    let mut axis = normalized(at3(&fc.frame_axis, side));
    let zl = normalized(local_d(axis));
    if (zl[2].abs() - 1.0).abs() < 1e-9 && zl[2] < 0.0 {
        axis = mul(axis, -1.0);
    }
    let origin = at3(&fc.frame_origin, side);
    planes.sort_by(|a, b| dot(sub(at3(&fc.centroid, *b), origin), axis).total_cmp(&dot(sub(at3(&fc.centroid, *a), origin), axis)));
    let (top, bottom) = (planes[0], planes[1]);
    let (mut circles, mut lines) = (Vec::new(), Vec::new());
    for e in 0..ec.count {
        if ec.is_closed[e] != 0 {
            circles.push(e);
        } else {
            lines.push(e);
        }
    }
    if lines.len() != 1 || circles.len() != 2 {
        return None;
    }
    let seam = lines[0];
    circles.sort_by(|a, b| dot(sub(at3(&ec.start, *b), origin), axis).total_cmp(&dot(sub(at3(&ec.start, *a), origin), axis)));
    let (s0, s1) = (at3(&ec.start, seam), at3(&ec.end, seam));
    let seam_down = dot(sub(s0, s1), axis) > 0.0;
    let edges = vec![(circles[0] as u32, true), (seam as u32, seam_down), (circles[1] as u32, true)];
    let (top_pt, bottom_pt) = if seam_down { (s0, s1) } else { (s1, s0) };
    Some(PrimitiveOrder { faces: vec![side as u32, top as u32, bottom as u32], edges, vertices: vec![top_pt, bottom_pt] })
}

/// The arc `b` continuing the arc `a` on its circle, the same way round, joined into one arc.
pub(crate) fn arc_join(a: &Piece, b: &Piece, tol: f64) -> Option<Piece> {
    let (Piece::Arc { c, ax, r, rad, a0, a1 }, Piece::Arc { c: c2, ax: ax2, rad: rad2, a0: b0, a1: b1, .. }) = (a, b) else {
        return None;
    };
    let along = dot(*ax, *ax2);
    if dist(*c, *c2) > tol || (rad - rad2).abs() > tol || along.abs() < 1.0 - 1e-12 {
        return None;
    }
    let sweep_b = if along > 0.0 { b1 - b0 } else { -(b1 - b0) };
    if (a1 - a0) * sweep_b <= 0.0 || dist(a.point(1.0), b.point(0.0)) > tol || ((a1 - a0) + sweep_b).abs() > 2.0 * std::f64::consts::PI + 1e-12 {
        return None;
    }
    Some(Piece::Arc { c: *c, ax: *ax, r: *r, rad: *rad, a0: *a0, a1: a1 + sweep_b })
}

/// The direction a NURBS piece leaves its start (`at_end` false) or arrives at its end, from its first
/// control leg of non-zero length.
fn spline_end_leg(p: &Piece, at_end: bool) -> V {
    let Piece::Nurbs { pts, .. } = p else { return [0.0; 3] };
    // the layout's control points are Cartesian (the weight beside them)
    let xyz = |q: &[f64; 4]| [q[0], q[1], q[2]];
    let ordered: Vec<V> = if at_end { pts.iter().rev().map(xyz).collect() } else { pts.iter().map(xyz).collect() };
    let leg = ordered.iter().skip(1).map(|q| sub(*q, ordered[0])).find(|v| norm(*v) > 1e-12).unwrap_or([0.0; 3]);
    if at_end { mul(leg, -1.0) } else { leg }
}

/// Two NURBS pieces, the first's end at the second's start, as one B-spline laid end to end.
fn spline_join(a: &Piece, b: &Piece) -> Option<Piece> {
    let bs = |p: &Piece| -> Option<nc::Bs> {
        let mut ep = crate::pieces::empty();
        crate::pieces::push_edge(&mut ep, std::slice::from_ref(p));
        let (k, d) = ep.pieces(0).into_iter().next()?;
        match nc::from_piece(k, d).ok()?.0 {
            NC::Bs(b) => Some(b),
            _ => None,
        }
    };
    let joined = nc::join_bsplines(&[bs(a)?, bs(b)?]).ok()?;
    let (k, d) = nc::nurbs_piece(&joined);
    Piece::from_layout(k, &d)
}

/// [`ICadKernel::unify_curves`]: straight edges on one line meeting end to end, where no other
/// edge ends, joined (OCCT's UnifySameDomain on loose edges, which keeps a vertex several edges
/// share).
pub(crate) fn unify_curves(curves: &EdgePieces, tol: f64) -> KResult<EdgePieces> {
    let mut edges: Vec<Vec<Piece>> = (0..curves.edges()).map(|e| edge_chain("unify_curves", curves, e)).collect::<KResult<_>>()?;
    let ends = |e: &[Piece]| (e[0].point(0.0), e[e.len() - 1].point(1.0));
    let line = |e: &[Piece]| match e {
        [Piece::Line { a, b }] if dist(*a, *b) > 1e-12 => Some((*a, *b)),
        _ => None,
    };
    loop {
        let pts: Vec<(V, V)> = edges.iter().map(|e| ends(e)).collect();
        let at = |p: V| pts.iter().map(|(a, b)| (dist(*a, p) < tol) as usize + (dist(*b, p) < tol) as usize).sum::<usize>();
        let mut joined = None;
        'search: for i in 0..edges.len() {
            let Some((a0, a1)) = line(&edges[i]) else { continue };
            for j in 0..edges.len() {
                if j == i {
                    continue;
                }
                let Some((b0, b1)) = line(&edges[j]) else { continue };
                // the point they share, with each run toward it / away from it
                for (p, far_a, far_b) in [(a1, a0, if dist(b0, a1) < tol { b1 } else { b0 }), (a0, a1, if dist(b0, a0) < tol { b1 } else { b0 })] {
                    // the two run on through it, one's end the other's start (OCCT's IsMergingPossible
                    // reads each edge's tangent the way it runs: lines that meet head to head or tail to
                    // tail stay apart)
                    let runs_on = if dist(a1, p) < tol { dist(b0, p) < tol } else { dist(b1, p) < tol };
                    if !runs_on || at(p) != 2 {
                        continue;
                    }
                    let (d1, d2) = (normalized(sub(p, far_a)), normalized(sub(far_b, p)));
                    if dot(d1, d2) < 1.0 - 1e-12 {
                        continue;
                    }
                    // the first edge's sense kept
                    let merged = if dist(a1, p) < tol { Piece::Line { a: a0, b: far_b } } else { Piece::Line { a: far_b, b: a1 } };
                    joined = Some((i, j, merged));
                    break 'search;
                }
            }
        }
        // arcs of one circle meeting end to end where no other edge ends (OCCT's unify joins edges on
        // one curve)
        if joined.is_none() {
            'arcs: for i in 0..edges.len() {
                for j in 0..edges.len() {
                    if j == i {
                        continue;
                    }
                    let ([a @ Piece::Arc { .. }], [b @ Piece::Arc { .. }]) = (edges[i].as_slice(), edges[j].as_slice()) else { continue };
                    // one's end the other's start, each as it runs
                    let tries = [(a.clone(), b.clone()), (b.clone(), a.clone())];
                    for (x, y) in tries.iter() {
                        let p = x.point(1.0);
                        if dist(p, y.point(0.0)) >= tol || at(p) != 2 {
                            continue;
                        }
                        if let Some(m) = arc_join(x, y, tol) {
                            joined = Some((i, j, m));
                            break 'arcs;
                        }
                    }
                }
            }
        }
        // B-spline (Bezier) edges meeting end to end where no other edge ends, their tangents there
        // parallel within Precision::Angular (OCCT's IsMergingPossible for two spline edges), joined
        // into one B-spline (MergeSubSeq's concatenation)
        if joined.is_none() {
            'splines: for i in 0..edges.len() {
                for j in 0..edges.len() {
                    if j == i {
                        continue;
                    }
                    let ([a @ Piece::Nurbs { .. }], [b @ Piece::Nurbs { .. }]) = (edges[i].as_slice(), edges[j].as_slice()) else { continue };
                    let tries = [(a.clone(), b.clone()), (b.clone(), a.clone())];
                    for (x, y) in tries.iter() {
                        let p = x.point(1.0);
                        if dist(p, y.point(0.0)) >= tol || at(p) != 2 {
                            continue;
                        }
                        let (dx, dy) = (spline_end_leg(x, true), spline_end_leg(y, false));
                        if norm(dx) < 1e-300 || norm(dy) < 1e-300 {
                            continue;
                        }
                        let ang = dot(normalized(dx), normalized(dy)).clamp(-1.0, 1.0).acos();
                        if ang > 1e-12 {
                            continue;
                        }
                        if let Some(m) = spline_join(x, y) {
                            joined = Some((i, j, m));
                            break 'splines;
                        }
                    }
                }
            }
        }
        let Some((i, j, merged)) = joined else { break };
        edges[i] = vec![merged];
        edges.remove(j);
    }
    let mut out = crate::pieces::empty();
    for e in &edges {
        crate::pieces::push_edge(&mut out, e);
    }
    Ok(out)
}
