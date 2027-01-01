//! The kernel's own pcurves for a face's uses that have no closed form (a file's B-spline edge on
//! a B-spline surface, an approximated intersection curve on a cone): most writers leave PCURVE
//! out of their files, and ISO 10303-42 does not ask for it, so a reader makes them. The face goes
//! to the kernel alone, as a one-face open sheet, with the pcurves it has and without the others
//! (`solidcore_convert::brep::to_kernel_with_bare_uses`), and the kernel makes those as it makes
//! every trim it needs: each edge is dropped onto the surface (`GetOrCreateUVTrimCurve`, the
//! drop of `intersect::surface_drop_lib`), and an edge that lies off the surface by more than its
//! tolerance has its tolerance raised to the distance the drop measured. They are relayed as the
//! kernel holds them, on the record's parameters; nothing here fits a curve. The reader then
//! checks every pcurve against its edge as it checks a closed form (`pcurve::pcurves_within`) and
//! raises an edge's tolerance where the lifted pcurve lies off it.
//!
//! Origin: SolidCraft's `crates/smlib/src/pcurves.rs` (MIT OR Apache-2.0), which hands the face
//! to the C++ SMLib; here the same sheet goes to solidcore's port of it.
//!
//! Deviations: none. Moved here from MechFaber's private solidcore-step (it uses only the
//! kernel's public API); the reader takes it through upstream's `read_solids_with`.

use solidcore_ops::pcurve::{TrimEdge, TrimFace, Trims};
use solidcore_record::brep::{self as b, Curve2, EdgeUseRef, Loop, OrientedEdge, OrientedFace, Region, Shell, Vertex};

/// [`Trims`] by solidcore's kernel: what [`crate::topology::read_solids`] makes the pcurves a
/// file leaves out with.
#[derive(Clone, Copy, Debug, Default)]
pub struct KernelTrims;

impl Trims for KernelTrims {
    fn trims(&self, face: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
        trims(face).map_err(|e| format!("kernel pcurves: {e}"))
    }
}

fn trims(face: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
    let (record, bare) = sheet(face)?;
    let mut k = solidcore::kernel::Kernel::default();
    // A file's trims are raised by the drop's sampled distance, as the kernel's own file import
    // raises them (`Kernel::with_sampled_trim_raise`): the reader checks every pcurve against its
    // edge afterwards and raises the edge itself where the pcurve lies off it, so proving each
    // drop's distance here (a certified enclosure per trim) is work the import does not use.
    let (made, given, order) = k.with_sampled_trim_raise(|k| -> Result<_, String> {
        let (mut body, given) = solidcore_convert::brep::to_kernel_with_bare_uses(k, &record, true, &bare).map_err(|e| e.to_string())?;
        // `to_record` gives every use without a trim the kernel's own first.
        let (made, order) = solidcore_convert::brep::to_record(k, &mut body).map_err(|e| e.to_string())?;
        Ok((made, given, order))
    })?;
    let [made_face] = made.faces.as_slice() else { return Err(format!("the kernel made {} faces of one", made.faces.len())) };
    let made_uses: Vec<&OrientedEdge> = made_face
        .loops
        .iter()
        .flat_map(|l| match l {
            Loop::Edges { edges } => edges.as_slice(),
            Loop::Vertex { .. } => &[],
        })
        .collect();
    // Our edge `e` is the kernel's `given.edges[e]`, which the made record lists at `order`.
    let made_edge = |e: u32| -> Result<usize, String> {
        let kernel_edge = given.edges.get(e as usize).ok_or("an edge the kernel lost")?;
        order.edges.iter().position(|x| x == kernel_edge).ok_or_else(|| "an edge the kernel lost".to_string())
    };
    // The made sheet's loops may run against ours: a use is the same pcurve either way (on its
    // edge's interval in its curve's direction), and which way the loops run is read from an
    // edge the face uses once.
    let ours = face.loops.iter().flatten();
    let once = ours.clone().find(|u| ours.clone().filter(|v| v.edge == u.edge).count() == 1).ok_or("a face of seam edges only")?;
    let at = made_edge(once.edge)?;
    let reversed = made_uses.iter().find(|m| m.edge as usize == at).ok_or("a use the kernel did not keep")?.forward != once.forward;
    let mut result = Vec::new();
    for l in &face.loops {
        let mut pcs = Vec::new();
        for u in l {
            let e = made_edge(u.edge)?;
            let edge = made.edges.get(e).ok_or("an edge the kernel lost")?;
            let ours = face.edges.get(u.edge as usize).ok_or("edge reference")?;
            let found = made_uses.iter().find(|m| m.edge as usize == e && m.forward == (u.forward != reversed));
            let pc = found.ok_or("a use the kernel did not keep")?.pcurve.clone();
            let tolerance = edge.tolerance.max(ours.tolerance);
            let reach = ours.vertices.map(|v| face.vertex_tolerances.get(v as usize).copied().unwrap_or(0.0));
            pcs.push(on_our_interval(pc.into_inner(), ours, edge.interval, tolerance, reach)?);
        }
        result.push(pcs);
    }
    Ok(result)
}

/// A pcurve the kernel made on its edge's interval `theirs`, on ours. The kernel may end an
/// edge at a parameter of its own (where its drop onto the patch ends, within the edge's
/// tolerance of its vertex): where each end it chose is within `tolerance` of ours along the
/// edge's curve (the edge's tolerance as the kernel holds it), or within `reach` of it (that
/// end's vertex's tolerance, where the caller covers the gap the move makes,
/// [`TrimFace::vertex_tolerances`]), the pcurve is put on our interval by the affine change of
/// parameter (exact for a B-spline: its knots move), and the reader checks it against the edge
/// as any pcurve. Farther is the kernel trimming the edge, refused with how far.
fn on_our_interval(pc: Curve2, ours: &TrimEdge<'_>, theirs: [f64; 2], tolerance: f64, reach: [f64; 2]) -> Result<Curve2, String> {
    let [a, b] = ours.interval;
    let [c, d] = theirs;
    if a == c && b == d {
        return Ok(pc);
    }
    let kc = solidcore_convert::curve(ours.nurbs.unwrap_or(ours.curve)).map_err(|e| e.to_string())?;
    let curve = solidcore::eval::CurveEval::new(&kc).map_err(|e| e.to_string())?;
    let at = |t: f64| curve.point(t).ok_or_else(|| format!("the edge's curve has no point at {t}"));
    let moved = [at(a)?.distance(at(c)?), at(b)?.distance(at(d)?)];
    let within = moved.iter().zip(reach).all(|(m, r)| *m <= tolerance.max(r));
    if !within || !(d > c) {
        let shift = moved[0].max(moved[1]);
        return Err(format!(
            "the kernel moved an edge's interval from {:?} to {theirs:?}, its ends {shift} mm along its curve (tolerance {tolerance} mm, its vertices' {reach:?} mm)",
            ours.interval
        ));
    }
    let map = |x: f64| {
        if x == c {
            a
        } else if x == d {
            b
        } else {
            a + (x - c) * ((b - a) / (d - c))
        }
    };
    Ok(match pc {
        Curve2::Spline { knots, points } => Curve2::Spline { knots: knots.into_iter().map(map).collect(), points },
        Curve2::RationalSpline { knots, homogeneous } => Curve2::RationalSpline { knots: knots.into_iter().map(map).collect(), homogeneous },
    })
}

/// The face as a one-face open sheet, and its uses that go without pcurves (sorted).
fn sheet(face: &TrimFace<'_>) -> Result<(b::Brep, Vec<(u32, u32, u32)>), String> {
    let mut edges: Vec<b::Edge> = face
        .edges
        .iter()
        .map(|e| b::Edge {
            curve: e.curve.clone(),
            nurbs: e.nurbs.cloned().map(Into::into),
            interval: e.interval,
            vertices: e.vertices,
            tolerance: e.tolerance,
            uses: Vec::new(),
        })
        .collect();
    let mut bare = Vec::new();
    let mut loops = Vec::new();
    for (li, l) in face.loops.iter().enumerate() {
        let li = u32::try_from(li).map_err(|_| "too many loops")?;
        let mut uses = Vec::new();
        for (p, u) in l.iter().enumerate() {
            let p = u32::try_from(p).map_err(|_| "too many uses")?;
            let edge = edges.get_mut(u.edge as usize).ok_or("edge reference")?;
            edge.uses.push(EdgeUseRef { face: 0, r#loop: li, position: p, upper: !u.forward });
            let pcurve = match &u.pcurve {
                Some(pc) => pc.clone(),
                None => {
                    bare.push((0, li, p));
                    // Not read: the use goes without a trim (`to_kernel_with_bare_uses`).
                    let [t0, t1] = edge.interval;
                    Curve2::Spline { knots: vec![t0, t0, t1, t1], points: vec![[0.0; 2]; 2] }
                }
            };
            uses.push(OrientedEdge { edge: u.edge, forward: u.forward, pcurve: pcurve.into() });
        }
        loops.push(Loop::Edges { edges: uses });
    }
    let vertices = face.vertices.iter().map(|&point| Vertex { point, tolerance: face.tolerance }).collect();
    let record = b::Brep {
        version: b::VERSION,
        tolerance: face.tolerance,
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: Vec::new() }],
        faces: vec![b::Face { surface: face.surface.clone(), nurbs: face.nurbs.cloned().map(Into::into), domain: face.domain, loops }],
        edges,
        vertices,
    };
    Ok((record, bare))
}
