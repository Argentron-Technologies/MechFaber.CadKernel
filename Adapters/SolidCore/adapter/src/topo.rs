//! Native topology traversal: the kernel's own entity links, read under the body's lock
//! (no JSON). Index order (documented contract of SolidcoreKernel):
//! - faces, edges, vertices: the record's canonical order (`Body::to_record`'s `Order`): the
//!   order native bytes store, so indices survive an encode / decode round trip and agree with
//!   every other binding of the kernel (record_json, solidcore-ffi's `sc_*`); the kernel's own
//!   lists only when no record can be made.
//! - wires: the edge loops of face 0 (outer first), then face 1, ...; vertex loops are not wires.
//! - solids: the material regions in arena order; shells: each solid's shells, outer first, then
//!   sheet shells (faces with void on both sides) in region order.
//! A face's loops are oriented counter-clockwise about its outward normal (outer loop), as OCCT
//! orients a face's wires; an edge's orientation in a wire is +1 where the wire runs along it.

use std::collections::BTreeMap;

use mfcad_kernel::{Adjacency, Counts, Csr};
use solidcore::{Brep, EdgeId, FaceId, Kernel, VertexId};

pub struct Topo {
    pub faces: Vec<FaceId>,
    pub edges: Vec<EdgeId>,
    pub vertices: Vec<VertexId>,
    /// Per face: the outward normal is opposite the surface's natural normal.
    pub reversed: Vec<bool>,
    /// Per edge: used twice by one face (a periodic surface's seam).
    pub seam: Vec<bool>,
    pub adjacency: Adjacency,
    pub counts: Counts,
}

fn same(o: impl std::fmt::Debug) -> bool {
    format!("{o:?}") == "Same"
}

/// A planar face's loop that passes through one vertex twice, as the kernel's booleans leave a hole touching
/// the outer boundary at a point, split there into the loops OCCT keeps: the outer one (counter-clockwise
/// about the face's normal) and the holes (clockwise). Kept whole where the pieces are not one outer loop and
/// holes (a boundary pinched at a vertex is one wire in OCCT too), where the face is not planar, or where an
/// edge is used twice (a seam). The face's normal is the whole loop's area vector (outer area minus holes).
fn split_pinched(k: &Kernel, b: &Brep, edges: &[EdgeId], w: &[(u32, i8)]) -> solidcore::Result<Vec<Vec<(u32, i8)>>> {
    let whole = || Ok(vec![w.to_vec()]);
    if w.len() < 2 {
        return whole();
    }
    let mut starts = Vec::with_capacity(w.len());
    for (i, &(e, o)) in w.iter().enumerate() {
        if w[..i].iter().any(|x| x.0 == e) {
            return whole();
        }
        let Some(&id) = edges.get(e as usize) else { return whole() };
        let Ok(edge) = b.edge(id) else { return whole() };
        starts.push(if o >= 0 { edge.vertices[0] } else { edge.vertices[1] });
    }
    if (0..starts.len()).all(|i| !starts[..i].contains(&starts[i])) {
        return whole();
    }
    // the closed sub-loops: each time the walk comes back to a vertex it has stood on, what it walked since
    let mut parts: Vec<Vec<(u32, i8)>> = Vec::new();
    let (mut stack, mut at): (Vec<(u32, i8)>, Vec<VertexId>) = (Vec::new(), Vec::new());
    for (i, &x) in w.iter().enumerate() {
        if let Some(p) = at.iter().position(|v| *v == starts[i]) {
            parts.push(stack.split_off(p));
            at.truncate(p);
        }
        stack.push(x);
        at.push(starts[i]);
    }
    if !stack.is_empty() {
        parts.push(stack);
    }
    if parts.len() < 2 {
        return whole();
    }
    // each piece's area vector from points along its edges, the way the loop walks them; None for a
    // loop with an edge that has no curve (it is not split); a kernel failure is refused
    let area = |lp: &[(u32, i8)]| -> solidcore::Result<Option<([f64; 3], Vec<[f64; 3]>)>> {
        let mut pts = Vec::new();
        for &(e, o) in lp {
            let Some(&id) = edges.get(e as usize) else { return Ok(None) };
            let edge = b.edge(id)?;
            let Some(c) = edge.curve.as_ref() else { return Ok(None) };
            let (t0, t1) = (edge.interval.min(), edge.interval.max());
            for j in 0..16 {
                let s = j as f64 / 16.0;
                let t = if o >= 0 { t0 + s * (t1 - t0) } else { t1 - s * (t1 - t0) };
                pts.push(crate::geom::curve_d1(k, c, t)?.0);
            }
        }
        let mut a = [0.0; 3];
        for i in 0..pts.len() {
            let (p, q) = (pts[i], pts[(i + 1) % pts.len()]);
            a = [a[0] + p[1] * q[2] - p[2] * q[1], a[1] + p[2] * q[0] - p[0] * q[2], a[2] + p[0] * q[1] - p[1] * q[0]];
        }
        Ok(Some(([0.5 * a[0], 0.5 * a[1], 0.5 * a[2]], pts)))
    };
    let Some((total, all)) = area(w)? else { return whole() };
    let size = mfcad_kernel::placement::norm(total);
    if size < 1e-12 {
        return whole();
    }
    let n = [total[0] / size, total[1] / size, total[2] / size];
    let p0 = all[0];
    let span = all.iter().map(|p| mfcad_kernel::placement::norm([p[0] - p0[0], p[1] - p0[1], p[2] - p0[2]])).fold(0.0, f64::max).max(1.0);
    if all.iter().any(|p| ((p[0] - p0[0]) * n[0] + (p[1] - p0[1]) * n[1] + (p[2] - p0[2]) * n[2]).abs() > 1e-7 * span) {
        return whole();
    }
    let mut signed = Vec::with_capacity(parts.len());
    for part in &parts {
        let Some((a, _)) = area(part)? else { return whole() };
        signed.push(a[0] * n[0] + a[1] * n[1] + a[2] * n[2]);
    }
    let outer: Vec<usize> = (0..parts.len()).filter(|&i| signed[i] > 0.0).collect();
    if outer.len() != 1 {
        return whole();
    }
    let mut out = vec![parts[outer[0]].clone()];
    out.extend(parts.iter().enumerate().filter(|(i, _)| *i != outer[0]).map(|(_, p)| p.clone()));
    Ok(out)
}

/// `order`: the lists to index by (the record's canonical order, see lib.rs); None: the kernel's own.
/// `kern`: the kernel, to read edge geometry where a loop must be split (see `split_pinched`).
pub fn build(kern: Option<&Kernel>, b: &Brep, order: Option<&solidcore_ops::Order>) -> solidcore::Result<Topo> {
    let (faces, edges, vertices) = match order {
        Some(o) => (o.faces.clone(), o.edges.clone(), o.vertices.clone()),
        None => (b.face_list().to_vec(), b.edge_list().to_vec(), b.vertex_list().to_vec()),
    };
    // first index wins: a record edge split for sheet faces copies its kernel edge (see Order::split_edges)
    fn first<T: Ord + Copy>(list: &[T]) -> BTreeMap<T, u32> {
        let mut m = BTreeMap::new();
        for (i, x) in list.iter().enumerate() {
            m.entry(*x).or_insert(i as u32);
        }
        m
    }
    let fi: BTreeMap<FaceId, u32> = first(&faces);
    let ei: BTreeMap<EdgeId, u32> = first(&edges);
    let vi: BTreeMap<VertexId, u32> = first(&vertices);
    let infinite = b.infinite_region();
    let material = |r: Option<solidcore::topology::RegionId>| -> bool {
        match r {
            Some(r) if Some(r) != infinite => b.region(r).map(|g| g.is_void == 0).unwrap_or(false),
            _ => false,
        }
    };

    // Orientation: the face use on the empty side faces out of the material; its orientation
    // says whether that is the surface's natural normal.
    let mut reversed = Vec::with_capacity(faces.len());
    for &f in &faces {
        let face = b.face(f)?;
        let mut rev = false;
        if let Some(fu) = face.faceuse {
            let u = b.faceuse(fu)?;
            let region_of = |s: Option<solidcore::ShellId>| s.and_then(|s| b.shell(s).ok()).and_then(|s| s.region);
            let here = material(region_of(u.shell));
            let mate = u.mate.and_then(|m| b.faceuse(m).ok());
            match mate {
                Some(m) if here && !material(region_of(m.shell)) => rev = !same(m.orientation),
                _ if !here => rev = !same(u.orientation),
                _ => {}
            }
        }
        reversed.push(rev);
    }

    // Wires, face -> edges.
    let mut face_wires: Vec<Vec<(u32, i8)>> = Vec::with_capacity(faces.len());
    let mut wire_edges: Vec<Vec<(u32, i8)>> = Vec::new();
    let mut face_edges: Vec<Vec<(u32, i8)>> = Vec::with_capacity(faces.len());
    let mut seam = vec![false; edges.len()];
    let mut edge_faces: Vec<Vec<(u32, i8)>> = vec![Vec::new(); edges.len()];
    for (k, &f) in faces.iter().enumerate() {
        let face = b.face(f)?;
        let (mut wires, mut fe) = (Vec::new(), Vec::new());
        for &l in &face.loops {
            let lp = b.loop_(l)?;
            if lp.edges.is_empty() {
                continue;
            }
            let mut w: Vec<(u32, i8)> = Vec::with_capacity(lp.edges.len());
            for le in &lp.edges {
                let Some(&e) = ei.get(&le.edge) else { continue };
                let fwd = le.forward != reversed[k];
                w.push((e, if fwd { 1 } else { -1 }));
            }
            if reversed[k] {
                w.reverse();
            }
            fe.extend_from_slice(&w);
            let parts = match kern {
                Some(kn) => split_pinched(kn, b, &edges, &w)?,
                None => vec![w.clone()],
            };
            for part in parts {
                wires.push((wire_edges.len() as u32, 1));
                wire_edges.push(part);
            }
        }
        let mut seen: BTreeMap<u32, u32> = BTreeMap::new();
        for (e, _) in &fe {
            *seen.entry(*e).or_insert(0) += 1;
        }
        for (e, n) in seen {
            if n > 1 {
                seam[e as usize] = true;
            }
            edge_faces[e as usize].push((k as u32, 1));
        }
        face_wires.push(wires);
        face_edges.push(fe);
    }

    let mut edge_vertices: Vec<Vec<(u32, i8)>> = Vec::with_capacity(edges.len());
    for &e in &edges {
        let [a, c] = b.edge(e)?.vertices;
        edge_vertices.push(vec![(vi.get(&a).copied().unwrap_or(u32::MAX), 1), (vi.get(&c).copied().unwrap_or(u32::MAX), 1)]);
    }

    // Solids (material regions) and their shells, outer first; then sheet shells.
    let outer = solidcore::topology::brep::outer_shells::outer_shells(b)?;
    let mut solid_shells: Vec<Vec<(u32, i8)>> = Vec::new();
    let mut shell_faces: Vec<Vec<(u32, i8)>> = Vec::new();
    let mut placed = vec![false; faces.len()];
    let shell_rows = |s: solidcore::ShellId, placed: &mut Vec<bool>| -> solidcore::Result<Vec<(u32, i8)>> {
        let mut row = Vec::new();
        for f in &b.shell(s)?.faces {
            if let Some(&i) = fi.get(f) {
                if !placed[i as usize] {
                    placed[i as usize] = true;
                    row.push((i, 1));
                }
            }
        }
        Ok(row)
    };
    let regions: Vec<_> = b.regions().iter().map(|(id, r)| (id, r.shells.clone())).collect();
    for (id, shells) in &regions {
        if !material(Some(*id)) {
            continue;
        }
        let mut order: Vec<solidcore::ShellId> = shells.clone();
        if let Some(o) = outer.get(id) {
            if let Some(p) = order.iter().position(|s| s == o) {
                let s = order.remove(p);
                order.insert(0, s);
            }
        }
        let mut row = Vec::new();
        for s in order {
            let faces_row = shell_rows(s, &mut placed)?;
            if faces_row.is_empty() {
                continue;
            }
            row.push((shell_faces.len() as u32, 1));
            shell_faces.push(faces_row);
        }
        solid_shells.push(row);
    }
    for (id, shells) in &regions {
        if material(Some(*id)) {
            continue;
        }
        for s in shells {
            let faces_row = shell_rows(*s, &mut placed)?;
            if !faces_row.is_empty() {
                shell_faces.push(faces_row);
            }
        }
    }

    let counts = Counts {
        solids: solid_shells.len() as u32,
        shells: shell_faces.len() as u32,
        faces: faces.len() as u32,
        wires: wire_edges.len() as u32,
        edges: edges.len() as u32,
        vertices: vertices.len() as u32,
    };
    let adjacency = Adjacency {
        face_edges: Csr::from_rows(&face_edges, true),
        face_wires: Csr::from_rows(&face_wires, false),
        wire_edges: Csr::from_rows(&wire_edges, true),
        edge_faces: Csr::from_rows(&edge_faces, false),
        edge_vertices: Csr::from_rows(&edge_vertices, false),
        shell_faces: Csr::from_rows(&shell_faces, false),
        solid_shells: Csr::from_rows(&solid_shells, false),
    };
    Ok(Topo { faces, edges, vertices, reversed, seam, adjacency, counts })
}
