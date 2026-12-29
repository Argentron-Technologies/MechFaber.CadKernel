//! Mesh import (step 3b): STL triangles read, the soup repaired the way OCCT's sewing tolerates
//! it, and made into a body by the kernel's mesh reconstruction directly (no record: a mesh body
//! of thousands of facets is never written as a record and read back, which heals every face).
//! A mesh the reconstruction refuses (open, or not a valid faceted solid) becomes a sheet of
//! its facets sewn.

use std::collections::{BTreeSet, HashMap};

use mfcad_kernel::{ErrorCode, KResult, KernelError, TriMesh};
use solidcore_ops::body::Body as OpsBody;

use crate::err::ops;
use crate::pieces::{cross, dot, sub, V3};

/// The triangles of an STL file, ASCII or binary.
pub fn read_stl(data: &[u8]) -> KResult<TriMesh> {
    let bad = |why: &str| KernelError::new(ErrorCode::ImportFailed, format!("read_stl: {why}"));
    let binary_size = if data.len() >= 84 { Some(84 + 50 * u32::from_le_bytes([data[80], data[81], data[82], data[83]]) as usize) } else { None };
    let mut out = TriMesh::default();
    let ascii = binary_size != Some(data.len()) && data.len() >= 5 && data[..5].eq_ignore_ascii_case(b"solid");
    if ascii {
        let text = String::from_utf8_lossy(data);
        let mut toks = text.split_ascii_whitespace();
        let mut corners: Vec<f64> = Vec::new();
        while let Some(t) = toks.next() {
            if t.eq_ignore_ascii_case("vertex") {
                for _ in 0..3 {
                    let v = toks.next().and_then(|x| x.parse::<f64>().ok()).ok_or_else(|| bad("a vertex without three numbers"))?;
                    corners.push(v);
                }
            }
        }
        let n = corners.len() / 9;
        out.positions = corners[..n * 9].to_vec();
    } else {
        let Some(size) = binary_size else {
            return Err(bad("not an STL file (too short)"));
        };
        if data.len() < size {
            return Err(bad("a binary STL shorter than its triangle count says"));
        }
        let n = (size - 84) / 50;
        out.positions.reserve(n * 9);
        for i in 0..n {
            let o = 84 + 50 * i + 12;
            for j in 0..9 {
                let b = &data[o + 4 * j..o + 4 * j + 4];
                out.positions.push(f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64);
            }
        }
    }
    out.triangles = (0..(out.positions.len() / 3) as u32).collect();
    Ok(out)
}

fn pt(pos: &[V3], i: u32) -> V3 {
    pos[i as usize]
}

/// The soup welded within `tol`, triangles with a repeated corner dropped, needles (three
/// corners on a line: an STL's way of splitting an edge at a T-junction) removed by splitting
/// the neighbour across their long edge at their middle corner, and open T-junctions split.
pub fn clean(mesh: &TriMesh, tol: f64) -> (Vec<V3>, Vec<[u32; 3]>) {
    let inv = 1.0 / tol;
    let mut index: HashMap<[i64; 3], u32> = HashMap::new();
    let mut pos: Vec<V3> = Vec::new();
    let n = mesh.positions.len() / 3;
    let mut remap = Vec::with_capacity(n);
    for i in 0..n {
        let p = [mesh.positions[3 * i], mesh.positions[3 * i + 1], mesh.positions[3 * i + 2]];
        // Python's round(): half to even
        let key = [(p[0] * inv).round_ties_even() as i64, (p[1] * inv).round_ties_even() as i64, (p[2] * inv).round_ties_even() as i64];
        let id = *index.entry(key).or_insert_with(|| {
            pos.push(p);
            (pos.len() - 1) as u32
        });
        remap.push(id);
    }
    let mut tris: Vec<[u32; 3]> = Vec::new();
    for t in mesh.triangles.chunks_exact(3) {
        let (a, b, c) = (remap[t[0] as usize], remap[t[1] as usize], remap[t[2] as usize]);
        if a != b && b != c && a != c {
            tris.push([a, b, c]);
        }
    }

    let degenerate = |t: &[u32; 3], pos: &[V3]| {
        let (pa, pb, pc) = (pt(pos, t[0]), pt(pos, t[1]), pt(pos, t[2]));
        let nrm = cross(sub(pb, pa), sub(pc, pa));
        let scale = dot(sub(pb, pa), sub(pb, pa)).max(dot(sub(pc, pa), sub(pc, pa))).max(dot(sub(pc, pb), sub(pc, pb))).max(1e-300);
        dot(nrm, nrm) <= (1e-9 * scale) * (1e-9 * scale)
    };

    for _ in 0..16 {
        let bad: Vec<usize> = (0..tris.len()).filter(|i| degenerate(&tris[*i], &pos)).collect();
        if bad.is_empty() {
            break;
        }
        let mut edge_of: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
        for (i, t) in tris.iter().enumerate() {
            for k in 0..3 {
                edge_of.entry((t[k], t[(k + 1) % 3])).or_default().push(i);
            }
        }
        let drop: BTreeSet<usize> = bad.iter().copied().collect();
        let mut changed: BTreeSet<usize> = BTreeSet::new();
        let mut new: Vec<[u32; 3]> = Vec::new();
        for &i in &bad {
            let t = tris[i];
            let mut found = None;
            for k in 0..3 {
                let (m, p, q) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                let d = sub(pt(&pos, q), pt(&pos, p));
                let dd = dot(d, d);
                let s = dot(sub(pt(&pos, m), pt(&pos, p)), d) / if dd != 0.0 { dd } else { 1.0 };
                if 0.0 < s && s < 1.0 {
                    found = Some((m, p, q));
                    break;
                }
            }
            let Some((m, p, q)) = found else { continue };
            for (u, v) in [(p, q), (q, p)] {
                let Some(js) = edge_of.get(&(u, v)) else { continue };
                let mut done = false;
                for &j in js {
                    if drop.contains(&j) || changed.contains(&j) {
                        continue;
                    }
                    let tj = tris[j];
                    let Some(kk) = (0..3).find(|x| tj[*x] == u && tj[(*x + 1) % 3] == v) else { continue };
                    let r = tj[(kk + 2) % 3];
                    new.push([u, m, r]);
                    new.push([m, v, r]);
                    changed.insert(j);
                    done = true;
                    break;
                }
                let _ = done;
            }
        }
        if changed.is_empty() && drop.is_empty() {
            break;
        }
        tris = tris.iter().enumerate().filter(|(i, _)| !drop.contains(i) && !changed.contains(i)).map(|(_, t)| *t).collect::<Vec<_>>();
        tris.extend(new);
    }

    // T-junctions left open: a boundary edge with another boundary corner on it is split there
    for _ in 0..64 {
        let mut count: HashMap<(u32, u32), u32> = HashMap::new();
        for t in &tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *count.entry(if a < b { (a, b) } else { (b, a) }).or_insert(0) += 1;
            }
        }
        let open_edges: BTreeSet<(u32, u32)> = count.into_iter().filter(|(_, v)| *v == 1).map(|(k, _)| k).collect();
        if open_edges.is_empty() {
            break;
        }
        let open_verts: BTreeSet<u32> = open_edges.iter().flat_map(|e| [e.0, e.1]).collect();
        let open_list: Vec<u32> = open_verts.iter().copied().collect();
        let mut split = false;
        let mut out: Vec<[u32; 3]> = Vec::with_capacity(tris.len());
        let mut done: BTreeSet<u32> = BTreeSet::new();
        for t in &tris {
            if t.iter().any(|v| done.contains(v)) {
                out.push(*t);
                continue;
            }
            let mut hit = None;
            for k in 0..3 {
                let (u, v, r) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                if !open_edges.contains(&if u < v { (u, v) } else { (v, u) }) {
                    continue;
                }
                let d = sub(pt(&pos, v), pt(&pos, u));
                let dd0 = dot(d, d);
                let dd = if dd0 != 0.0 { dd0 } else { 1.0 };
                let mut best: Option<(f64, u32)> = None;
                for &w in &open_list {
                    if w == u || w == v || w == r {
                        continue;
                    }
                    let rel = sub(pt(&pos, w), pt(&pos, u));
                    let s = dot(rel, d) / dd;
                    if !(1e-9 < s && s < 1.0 - 1e-9) {
                        continue;
                    }
                    let off = sub(rel, [s * d[0], s * d[1], s * d[2]]);
                    if dot(off, off) <= (tol * 10.0) * (tol * 10.0) + 1e-18 * dd && best.map_or(true, |b| s < b.0) {
                        best = Some((s, w));
                    }
                }
                if let Some((_, w)) = best {
                    hit = Some((u, w, v, r));
                    break;
                }
            }
            match hit {
                None => out.push(*t),
                Some((u, w, v, r)) => {
                    out.push([u, w, r]);
                    out.push([w, v, r]);
                    done.insert(u);
                    done.insert(v);
                    split = true;
                }
            }
        }
        tris = out;
        if !split {
            break;
        }
    }
    (pos, tris)
}

/// The mesh's facets, one planar face per triangle, sewn at `tol` (OCCT's sewing of the
/// triangles, as build123d 0.14's mesh import has them): the body, and whether it closed into a
/// solid.
pub fn facets(pos: &[V3], tris: &[[u32; 3]], tol: f64) -> KResult<(OpsBody, bool)> {
    use solidcore_ops::sweep::Curve as SCurve;
    let mut sheets = Vec::with_capacity(tris.len());
    for t in tris {
        let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
        let loops = [SCurve::Line { start: a, end: b }, SCurve::Line { start: b, end: c }, SCurve::Line { start: c, end: a }];
        sheets.push(ops("mesh_to_shape", solidcore_ops::sweep::planar_faces(&loops))?);
    }
    if sheets.len() == 1 {
        return Ok((sheets.pop().expect("one"), false));
    }
    let refs: Vec<&OpsBody> = sheets.iter().collect();
    let sewn = ops("mesh_to_shape", solidcore_ops::stitch::sew(&refs, tol.max(1e-6)))?;
    Ok((sewn.body, sewn.closed))
}
