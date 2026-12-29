//! Hidden lines (step 3b; the fork's _exchange_2d hidden-line reader moved here): the kernel's
//! exact orthographic hidden-line removal on the handles' bodies (each body prepared once from
//! its cached record, placed by its handle's rigid placement: no copy, no JSON), its drawing
//! segments turned into curve pieces on the screen plane, and with `DrawOptions::exact` a
//! free-form edge the kernel drew as chords replaced by the exact projection of the edge's
//! curve over the same run.

use mfcad_kernel::analysis::draw_kind;
use mfcad_kernel::{DrawOptions, Drawing, EdgePieces, ErrorCode, ICadKernel, KResult, KernelError, Shape, Vec3};
use solidcore_ops::hlr::{self, Options, Placement as HlrPlacement, Source, View, Visibility};
use solidcore_record::{Seg2, Vec3 as RV};

use crate::err::code;
use crate::pieces::{self, Chain, Piece, V3};
use crate::{position, SolidcoreKernel};

fn failed(e: impl std::fmt::Debug) -> KernelError {
    code(ErrorCode::Failed, "DrawingFailed", format!("hidden_lines: {e:?}"))
}

/// One drawing segment as a piece on the screen plane (z = 0), origin shifted.
fn seg_piece(seg: &Seg2, ox: f64, oy: f64) -> Piece {
    let p = |x: f64, y: f64| [x - ox, y - oy, 0.0];
    let bez = |ctrl: Vec<V3>| {
        let n = ctrl.len();
        let mut knots = vec![0.0; n];
        knots.extend(std::iter::repeat(1.0).take(n));
        Piece::Nurbs { p: n - 1, pts: ctrl.into_iter().map(|q| [q[0], q[1], q[2], 1.0]).collect(), knots }
    };
    match *seg {
        Seg2::Line { a, b } => Piece::Line { a: p(a.x, a.y), b: p(b.x, b.y) },
        Seg2::Arc { center, radius, start, sweep } => {
            Piece::Arc { c: p(center.x, center.y), ax: [0.0, 0.0, 1.0], r: [1.0, 0.0, 0.0], rad: radius, a0: start, a1: start + sweep }
        }
        Seg2::Cubic { p0, p1, p2, p3 } => bez(vec![p(p0.x, p0.y), p(p1.x, p1.y), p(p2.x, p2.y), p(p3.x, p3.y)]),
        Seg2::Conic { a, apex, b, w } => {
            let (a, m, b) = (p(a.x, a.y), p(apex.x, apex.y), p(b.x, b.y));
            Piece::Nurbs { p: 2, pts: vec![[a[0], a[1], 0.0, 1.0], [m[0], m[1], 0.0, w], [b[0], b[1], 0.0, 1.0]], knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0] }
        }
        Seg2::Bezier { n, p: ref ctrl } => bez(ctrl[..=n as usize].iter().map(|q| p(q.x, q.y)).collect()),
    }
}

/// The part of a chain of screen pieces from the point nearest `a` to the point nearest `b`.
fn sub_chain(exact: &Chain, a: V3, b: V3) -> Option<Vec<Piece>> {
    let (_, u0) = exact.closest(a);
    let (_, u1) = exact.closest(b);
    if u0 <= u1 {
        let out = exact.sub(u0, u1);
        (!out.is_empty()).then_some(out)
    } else {
        let out: Vec<Piece> = exact.sub(u1, u0).iter().rev().map(Piece::reversed).collect();
        (!out.is_empty()).then_some(out)
    }
}

/// Consecutive NURBS pieces of one degree joined into one B-spline piece (double knots).
fn join(chain: Vec<Piece>) -> Vec<Piece> {
    let mut out: Vec<Piece> = Vec::new();
    for pc in chain {
        if let (Some(Piece::Nurbs { p: p1, pts: pts1, knots: u1 }), Piece::Nurbs { p: p2, pts: pts2, knots: u2 }) = (out.last_mut(), &pc) {
            let (l, f) = (pts1[pts1.len() - 1], pts2[0]);
            if *p1 == *p2 && pieces::dist([l[0], l[1], l[2]], [f[0], f[1], f[2]]) < 1e-9 && (l[3] - f[3]).abs() < 1e-12 {
                // u1 ends at its last knot (p + 1 times): the new segment on [k, k + 1]
                let k = u1[u1.len() - 1];
                let (a, z) = (u2[0], u2[u2.len() - 1]);
                u1.pop();
                u1.extend(u2[*p2 + 1..].iter().map(|u| k + (u - a) / (z - a)));
                pts1.extend_from_slice(&pts2[1..]);
                continue;
            }
        }
        out.push(pc);
    }
    out
}

pub(crate) fn hidden_lines(k: &SolidcoreKernel, shapes: &[Shape], view: Vec3, up: Vec3, o: &DrawOptions) -> KResult<Drawing> {
    // the faces are trimmed on sampled boundaries: at the default 256 samples a silhouette ends
    // ~1e-6 past the edge it meets (a rounded block's corner, 2 mm radius), at 1024 under 1e-7
    // (step6da_hidden_lines_silhouette_ends); the error falls with the square of the samples
    let opts = Options { tangent_edges: true, freeform: true, trim_samples: 1024, ..Options::default() };
    let mut defs = Vec::with_capacity(shapes.len());
    let mut scene = Vec::with_capacity(shapes.len());
    let mut edge_maps = Vec::with_capacity(shapes.len());
    for (i, s) in shapes.iter().enumerate() {
        let (b, p) = k.view(s)?;
        let rec = b.record()?;
        defs.push(hlr::prepare(&rec.0, &opts).map_err(failed)?);
        let m = &p.m;
        scene.push(HlrPlacement {
            body: i,
            rotation: [RV::new(m[0], m[4], m[8]), RV::new(m[1], m[5], m[9]), RV::new(m[2], m[6], m[10])],
            translation: RV::new(m[3], m[7], m[11]),
        });
        // record edge -> this handle's edge index
        let epos = position(&b.topo()?.edges);
        edge_maps.push(rec.1.edges.iter().map(|e| epos.get(e).copied().unwrap_or(u32::MAX)).collect::<Vec<u32>>());
    }
    let v = View::new(RV::new(view[0], view[1], view[2]), RV::new(up[0], up[1], up[2])).map_err(failed)?;
    let drawing = hlr::hidden_lines(&defs, &scene, &v, &opts, &|| false).map_err(failed)?;
    let (x, y) = ([v.x.x, v.x.y, v.x.z], [v.y.x, v.y.y, v.y.z]);
    let (ox, oy) = (pieces::dot(o.origin, x), pieces::dot(o.origin, y));
    let screen = [[x[0], x[1], x[2], -ox], [y[0], y[1], y[2], -oy], [0.0, 0.0, 0.0, 0.0]];

    let mut out = Drawing { curves: pieces::empty(), ..Drawing::default() };
    let mut exact_cache: std::collections::HashMap<(usize, u32), Option<Chain>> = std::collections::HashMap::new();
    let mut edge_pieces: Vec<Option<EdgePieces>> = vec![None; shapes.len()];
    for line in &drawing.lines {
        let (kind, tangent, edge) = match line.source {
            Source::Edge { edge, tangent } => {
                (draw_kind::EDGE, tangent, edge_maps[line.placement].get(edge).copied().unwrap_or(u32::MAX))
            }
            Source::Silhouette { .. } => (draw_kind::SILHOUETTE, false, u32::MAX),
        };
        for piece in &line.pieces {
            let visible = piece.visibility == Visibility::Visible;
            let mut chain: Vec<Piece> = piece.geometry.iter().map(|s| seg_piece(s, ox, oy)).collect();
            if chain.iter().map(Piece::length).sum::<f64>() <= o.min_length {
                continue;
            }
            if o.exact && kind == draw_kind::EDGE && edge != u32::MAX && chain.len() > 2 && chain.iter().all(|p| matches!(p, Piece::Line { .. })) {
                // the kernel drew a free-form edge as a polyline: the exact projection of the
                // edge's curve over the same run
                let key = (line.placement, edge);
                if !exact_cache.contains_key(&key) {
                    if edge_pieces[line.placement].is_none() {
                        // the exact edges, or the refusal: never the polyline kept for want of them
                        edge_pieces[line.placement] = Some(k.edge_pieces(&shapes[line.placement])?);
                    }
                    let projected = edge_pieces[line.placement]
                        .as_ref()
                        .and_then(|ep| Chain::from_edge(ep, edge as usize))
                        .map(|c| Chain::new(c.pieces.iter().map(|pc| pc.mapped(&screen)).collect()));
                    exact_cache.insert(key, projected);
                }
                if let Some(Some(exact)) = exact_cache.get(&key) {
                    let (a, b) = (chain[0].point(0.0), chain[chain.len() - 1].point(1.0));
                    if let Some(sub) = sub_chain(exact, a, b) {
                        chain = sub;
                    }
                }
            }
            let parts = if o.exact { join(chain) } else { chain };
            for pc in parts {
                if !o.exact && pc.length() <= o.min_length {
                    continue;
                }
                pieces::push_edge(&mut out.curves, std::slice::from_ref(&pc));
                out.visible.push(visible as u8);
                out.covered.push(piece.covered as u8);
                out.kind.push(kind);
                out.tangent.push(tangent as u8);
                out.shape.push(line.placement as u32);
                out.edge.push(edge);
            }
        }
    }
    out.unsupported = drawing.unsupported.iter().map(|u| format!("{}:{}: {}", u.placement, u.face, u.reason)).collect();
    Ok(out)
}
