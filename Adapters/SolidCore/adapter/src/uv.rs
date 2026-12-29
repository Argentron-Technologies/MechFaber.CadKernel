//! Parity group uv on solidcore: the geodesic margin of a face's boundary (`ICadKernel::geodesic_margin`),
//! the face's loops gathered here and followed along geodesics in develop/geodesic.rs.

use mfcad_kernel::{EdgePieces, ICadKernel, KResult, KernelError, Shape, SurfaceDef};

use crate::pieces::{push_edge, Chain};
use crate::SolidcoreKernel;

const OP: &str = "geodesic_margin";

impl SolidcoreKernel {
    pub(crate) fn uv_geodesic_margin(&self, s: &Shape, face: u32, surface: &SurfaceDef, stretch: [f64; 2], distance: f64, tolerance: f64)
        -> KResult<EdgePieces> {
        let f = face as usize;
        let adj = self.adjacency(s)?;
        if f >= adj.face_wires.rows() {
            return Err(KernelError::invalid(OP, format!("face {face} past the body's faces")));
        }
        let ep = self.edge_pieces(s)?;
        // the face's loops in its own sense, outer first; each edge's uv start as face_uv_boundary has it
        let (uv, _) = self.g6_face_uv_boundary(s, face, surface)?;
        let mut edges = crate::pieces::empty();
        let mut offsets = Vec::new();
        let mut boundary = Vec::new();
        let mut uses = std::collections::BTreeMap::<u32, usize>::new();
        let mut order = Vec::new();
        for &w in adj.face_wires.row(f) {
            let w = w as usize;
            offsets.push(order.len() as u32);
            for (&e, &o) in adj.wire_edges.row(w).iter().zip(adj.wire_edges.row_orient(w)) {
                *uses.entry(e).or_default() += 1;
                order.push((e, o >= 0));
            }
        }
        for &(e, fwd) in &order {
            let c = Chain::from_edge(&ep, e as usize).ok_or_else(|| KernelError::invalid(OP, format!("edge {e} has no curve pieces")))?;
            let pieces: Vec<_> = if fwd { c.pieces.clone() } else { c.pieces.iter().rev().map(|p| p.reversed()).collect() };
            push_edge(&mut edges, &pieces);
            // a seam edge (in its face twice) or a degenerate one (a pole) bounds nothing
            boundary.push(uses[&e] == 1 && c.length() > 1e-9);
        }
        // a piece that cannot be read is refused, never read as the origin
        let end_of = |e: usize, at: f64| -> KResult<[f64; 2]> {
            let ps = uv.pieces(e);
            let (k, d) = if at < 0.5 { ps[0] } else { ps[ps.len() - 1] };
            let p = crate::pieces::Piece::from_layout(k, d)
                .ok_or_else(|| KernelError::invalid("uv_geodesic_margin", "a uv piece that cannot be read"))?
                .point(at);
            Ok([p[0], p[1]])
        };
        if uv.edges() != boundary.len() {
            return Err(KernelError::invalid(OP, "the face's boundary in (u, v) does not match its loops"));
        }
        // each loop chained in (u, v): an edge moved by whole periods to start where the one before ends
        // (face_uv_boundary puts both uses of a seam edge on one side); build123d's flat face is chained so
        let info = self.step6bf_surface_info(surface)?;
        let mut starts: Vec<[f64; 2]> = Vec::with_capacity(boundary.len());
        let mut bounds: Vec<usize> = offsets.iter().map(|x| *x as usize).collect();
        bounds.push(boundary.len());
        for w in bounds.windows(2) {
            let mut prev_end: Option<[f64; 2]> = None;
            for e in w[0]..w[1] {
                let (mut s, mut t) = (end_of(e, 0.0)?, end_of(e, 1.0)?);
                if let Some(p) = prev_end {
                    for i in 0..2 {
                        if info.periodic[i] {
                            let shift = std::f64::consts::TAU * ((p[i] - s[i]) / std::f64::consts::TAU).round();
                            s[i] += shift;
                            t[i] += shift;
                        }
                    }
                }
                starts.push(s);
                prev_end = Some(t);
            }
        }
        crate::develop::geodesic::geodesic_margin(surface, &edges, &offsets, &boundary, &starts, stretch, distance, tolerance)
    }
}

// ---------------------------------------------------------------------- booleans of faces on one surface

/// Whether two surface values are one surface (whatever their parameter frames): same kind, axis
/// line, radii (a cone's apex and angle).
fn same_surface(a: &SurfaceDef, b: &SurfaceDef) -> bool {
    use mfcad_kernel::columns::surface_kind as sk;
    use mfcad_kernel::placement::{cross, dot, norm, normalized};
    if a.kind != b.kind || a.data.len() != b.data.len() {
        return false;
    }
    let p = |d: &[f64], i: usize| [d[i], d[i + 1], d[i + 2]];
    let (oa, ob) = (p(&a.data, 0), p(&b.data, 0));
    let (za, zb) = (normalized(cross(p(&a.data, 3), p(&a.data, 6))), normalized(cross(p(&b.data, 3), p(&b.data, 6))));
    let scale = 1.0 + norm(oa).max(norm(ob));
    let tol = 1e-9 * scale;
    let d = [ob[0] - oa[0], ob[1] - oa[1], ob[2] - oa[2]];
    let close = |x: f64, y: f64| (x - y).abs() <= 1e-9 * (1.0 + x.abs().max(y.abs()));
    match a.kind {
        sk::CYLINDER => norm(cross(za, zb)) <= 1e-9 && norm(cross(d, za)) <= tol && close(a.data[9], b.data[9]),
        sk::SPHERE => norm(d) <= tol && close(a.data[9], b.data[9]),
        sk::TORUS => norm(cross(za, zb)) <= 1e-9 && dot(za, zb) > 0.0 && norm(d) <= tol && close(a.data[9], b.data[9]) && close(a.data[10], b.data[10]),
        sk::CONE => {
            // the apex and the half angle about the same axis
            let apex = |o: [f64; 3], z: [f64; 3], r: f64, ang: f64| {
                let s = -r / ang.tan();
                [o[0] + z[0] * s, o[1] + z[1] * s, o[2] + z[2] * s]
            };
            let (pa, pb) = (apex(oa, za, a.data[9], a.data[10]), apex(ob, zb, b.data[9], b.data[10]));
            let gap = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let (ha, hb) = (a.data[10] * dot(za, zb).signum(), b.data[10]);
            norm(cross(za, zb)) <= 1e-9 && norm(gap) <= tol && close(ha.abs(), hb.abs())
        }
        _ => false,
    }
}

impl SolidcoreKernel {
    /// A one-face sheet's boundary laid on the (u, v) plane of `def` as a face facing +z, its loops
    /// chained across seams; shifted by `shift` (u, v).
    fn uv_plane_face(&self, s: &Shape, def: &SurfaceDef, periodic: [bool; 2], shift: [f64; 2]) -> KResult<Shape> {
        let (uv, counts) = self.g6_face_uv_boundary(s, 0, def)?;
        let mut loops: Vec<Vec<Vec<crate::pieces::Piece>>> = Vec::new();
        let mut e = 0;
        for n in counts {
            let mut lp: Vec<Vec<crate::pieces::Piece>> = Vec::new();
            let mut prev_end: Option<[f64; 3]> = None;
            for _ in 0..n {
                let mut pcs: Vec<crate::pieces::Piece> = uv.pieces(e).into_iter().filter_map(|(k, d)| crate::pieces::Piece::from_layout(k, d)).collect();
                e += 1;
                let start = pcs[0].point(0.0);
                let mut m = shift;
                if let Some(p) = prev_end {
                    for i in 0..2 {
                        if periodic[i] {
                            m[i] = std::f64::consts::TAU * ((p[i] - start[i]) / std::f64::consts::TAU).round();
                        }
                    }
                }
                if m != [0.0, 0.0] {
                    let t = [[1.0, 0.0, 0.0, m[0]], [0.0, 1.0, 0.0, m[1]], [0.0, 0.0, 1.0, 0.0]];
                    pcs = pcs.iter().map(|p| p.mapped(&t)).collect();
                }
                prev_end = Some(pcs[pcs.len() - 1].point(1.0));
                lp.push(pcs);
            }
            loops.push(lp);
        }
        let r = self.planar_face(&crate::step6b_faces::loops_profile(&loops))?;
        let rc = self.face_columns(&r.shape)?;
        if rc.count == 1 && rc.normal[2] < 0.0 {
            return Ok(self.planar_face(&crate::step6b_faces::loops_profile(&crate::step6b_faces::reversed_loops(loops)))?.shape);
        }
        Ok(r.shape)
    }

    /// Booleans of one-face sheets that all lie on one cylinder, cone, sphere or torus: done on the
    /// surface's (u, v) plane (cut and common against the tools a period either side as well) and the
    /// regions written back onto the surface (face_on_surface on the first operand's face), each as a
    /// made face. None when the faces are not all on one such surface.
    pub(crate) fn uv_faces_boolean(&self, op: mfcad_kernel::BoolOp, a: &[Shape], b: &[Shape]) -> KResult<Option<Vec<mfcad_kernel::FaceResult>>> {
        use mfcad_kernel::columns::surface_kind as sk;
        use mfcad_kernel::{BoolOp, FaceResult, FlatFrame, FlatMap};
        let all: Vec<&Shape> = a.iter().chain(b.iter()).collect();
        if a.is_empty() || all.len() < 2 {
            return Ok(None);
        }
        let def = self.step6bf_face_surface_def(all[0], 0, None, None)?;
        if !matches!(def.kind, sk::CYLINDER | sk::CONE | sk::SPHERE | sk::TORUS) {
            return Ok(None);
        }
        for s in &all[1..] {
            let d = self.step6bf_face_surface_def(s, 0, None, None)?;
            if !same_surface(&def, &d) {
                return Ok(None);
            }
        }
        let periodic = self.step6bf_surface_info(&def)?.periodic;
        let ua: Vec<Shape> = a.iter().map(|s| self.uv_plane_face(s, &def, periodic, [0.0, 0.0])).collect::<KResult<_>>()?;
        let mut ub: Vec<Shape> = Vec::new();
        let tau = std::f64::consts::TAU;
        for s in b {
            if op == BoolOp::Fuse {
                ub.push(self.uv_plane_face(s, &def, periodic, [0.0, 0.0])?);
                continue;
            }
            let ks = |p: bool| if p { vec![-1.0, 0.0, 1.0] } else { vec![0.0] };
            for ku in ks(periodic[0]) {
                for kv in ks(periodic[1]) {
                    ub.push(self.uv_plane_face(s, &def, periodic, [ku * tau, kv * tau])?);
                }
            }
        }
        let regions = if op == BoolOp::Fuse {
            let mut every = ua.clone();
            every.extend(ub);
            self.planar_boolean(BoolOp::Fuse, &every, &[])?
        } else {
            self.planar_boolean(op, &ua, &ub)?
        };
        let frame = FlatFrame { surface: def.clone(), map: FlatMap::Affine([1.0, 0.0, 0.0, 0.0, 1.0, 0.0]), tolerance: 1e-6 };
        let mut out = Vec::new();
        for r in regions {
            let lps = self.loop_chains(&r.shape, 0)?;
            let mut flat = crate::pieces::empty();
            let mut offsets = Vec::new();
            for lp in &lps {
                offsets.push(flat.edges() as u32);
                for e in lp {
                    crate::pieces::push_edge(&mut flat, e);
                }
            }
            let written = self.write_flat_edges(&frame, &flat, false)?;
            let (made, _) = self.g6_face_on_surface(&a[0], 0, &written.pieces, &offsets)?;
            out.push(FaceResult::Made(made));
        }
        Ok(Some(out))
    }
}
