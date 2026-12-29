//! Assembly placements of a STEP file's solids: where each solid item's product sits in the
//! world, once per use of that product.
//!
//! The kernel's STEP reader (`solidcore_step::topology::read_solids`) returns each solid in its
//! product's own frame; a file written from an assembly (build123d / XCAF, most CAD systems)
//! places products by `NEXT_ASSEMBLY_USAGE_OCCURRENCE`s whose `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`
//! carries an `ITEM_DEFINED_TRANSFORMATION` (two `AXIS2_PLACEMENT_3D`s). This module resolves
//! those chains: a product used in a sub-assembly that is itself placed has the composition of
//! every transform down its path, and a product used n times has n placements.
//!
//! A port of faber's `python/mechfaber_cad_engine/_step.py` (`read_metadata`, `_placements`, `_pd_of_rep`,
//! `_axis_matrix`, `_length_unit`) and of the matching in `python/mechfaber_cad_engine/_io.py` (`import_step`),
//! with the same semantics, so faber and the C ABI (MechFaber.CadKernel.SolidCore) place the same solids at the
//! same places under the same names. It reads the parsed exchange structure rather than the raw
//! text; a complex entity instance has no "kind" of its own, as in faber.

use solidcore_step::p21::{Entity, Exchange, Param};
use std::collections::{HashMap, HashSet};

/// A 4x4 matrix.
pub type Mat4 = [[f64; 4]; 4];

/// The identity.
pub const IDENTITY: Mat4 = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];

/// Deepest assembly nesting followed up from a product (faber's limit).
const MAX_DEPTH: usize = 32;

/// One solid item of a file (`MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, `SHELL_BASED_SURFACE_MODEL`).
#[derive(Clone, Debug, PartialEq)]
pub struct SolidItem {
    /// Its entity id.
    pub item: u64,
    /// Its own name ("" when it has none).
    pub name: String,
    /// The name of the product it belongs to.
    pub product: Option<String>,
    /// Its product's world placements, row-vector (rows = images of x, y, z; last row = the
    /// translation, mm), the form `Body::transform_imported` takes; one per path of assembly
    /// usages up to a root, `[IDENTITY]` for a product no assembly uses.
    pub placements: Vec<Mat4>,
}

/// Whether `m` is the identity (to 1e-12, as faber tests it).
pub fn is_identity(m: &Mat4) -> bool {
    (0..4).all(|i| (0..4).all(|j| (m[i][j] - if i == j { 1.0 } else { 0.0 }).abs() <= 1e-12))
}

/// A simple instance's type name; "" for a complex one (faber's `_kind`, which reads a complex
/// instance's text `( A(..) B(..) )` as no kind).
fn kind(e: &Entity) -> &str {
    if e.is_complex() { "" } else { e.name() }
}

fn kind_of(ex: &Exchange, id: u64) -> &str {
    ex.get(id).map_or("", kind)
}

/// Every reference in `p`, in file order.
fn param_refs(p: &Param, out: &mut Vec<u64>) {
    match p {
        Param::Ref(r) => out.push(*r),
        Param::List(l) | Param::Typed(_, l) => l.iter().for_each(|q| param_refs(q, out)),
        _ => {}
    }
}

/// Every reference of an entity instance, in file order (faber's `_refs` of its text).
fn refs(e: &Entity) -> Vec<u64> {
    let mut out = Vec::new();
    for r in &e.records {
        r.params.iter().for_each(|p| param_refs(p, &mut out));
    }
    out
}

/// The references in one parameter (faber's `_refs(_args(e)[i])`).
fn arg_refs(e: &Entity, i: usize) -> Vec<u64> {
    let mut out = Vec::new();
    if let Some(p) = e.params().get(i) {
        param_refs(p, &mut out);
    }
    out
}

fn first_arg_ref(e: &Entity, i: usize) -> Option<u64> {
    arg_refs(e, i).first().copied()
}

fn arg_str(e: &Entity, i: usize) -> String {
    e.params().get(i).and_then(Param::as_str).unwrap_or("").to_string()
}

/// Millimetres per file length unit: the first length unit the file states (faber's
/// `_length_unit`).
fn length_unit(ex: &Exchange) -> f64 {
    for e in ex.entities.values() {
        if !e.records.iter().any(|r| r.name.contains("LENGTH_UNIT")) {
            continue;
        }
        if let Some(p) = e.record("CONVERSION_BASED_UNIT") {
            let name = p.first().and_then(Param::as_str).unwrap_or("").to_ascii_uppercase();
            return match name.as_str() {
                "INCH" => 25.4,
                "FOOT" => 304.8,
                "MILLIMETRE" => 1.0,
                "METRE" => 1000.0,
                _ => 1.0,
            };
        }
        if let Some(p) = e.record("SI_UNIT")
            && p.get(1).and_then(Param::as_enum) == Some("METRE")
        {
            return match p.first().and_then(Param::as_enum) {
                Some("MILLI") => 1.0,
                Some("CENTI") => 10.0,
                Some("DECI") => 100.0,
                Some("KILO") => 1e6,
                Some("MICRO") => 1e-3,
                _ => 1000.0,
            };
        }
    }
    1.0
}

/// The first three numbers of the last parameter of the entity a parameter refers to (a
/// `CARTESIAN_POINT`'s coordinates, a `DIRECTION`'s ratios).
fn vec3(ex: &Exchange, p: Option<&Param>) -> Option<[f64; 3]> {
    let id = p.and_then(Param::as_ref_id)?;
    let last = ex.get(id)?.params().last()?;
    let nums: Vec<f64> = last.as_list()?.iter().filter_map(Param::as_f64).collect();
    (nums.len() >= 3).then(|| [nums[0], nums[1], nums[2]])
}

fn unit_v(v: [f64; 3]) -> [f64; 3] {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let n = if n == 0.0 { 1.0 } else { n };
    [v[0] / n, v[1] / n, v[2] / n]
}

/// Column-vector 4x4 of an `AXIS2_PLACEMENT_3D` (origin in mm).
fn axis_matrix(ex: &Exchange, id: u64, unit: f64) -> Option<Mat4> {
    let e = ex.get(id)?;
    if kind(e) != "AXIS2_PLACEMENT_3D" {
        return None;
    }
    let a = e.params();
    let o = vec3(ex, a.get(1)).unwrap_or([0.0; 3]);
    let z = vec3(ex, a.get(2)).unwrap_or([0.0, 0.0, 1.0]);
    let x = vec3(ex, a.get(3)).unwrap_or(if z[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] });
    let z = unit_v(z);
    let d = x[0] * z[0] + x[1] * z[1] + x[2] * z[2];
    let x = unit_v([x[0] - d * z[0], x[1] - d * z[1], x[2] - d * z[2]]);
    let y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
    Some([
        [x[0], y[0], z[0], o[0] * unit],
        [x[1], y[1], z[1], o[1] * unit],
        [x[2], y[2], z[2], o[2] * unit],
        [0.0, 0.0, 0.0, 1.0],
    ])
}

fn mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut m = [[0.0; 4]; 4];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    m
}

fn inv_rigid(m: &Mat4) -> Mat4 {
    let r = |i: usize, j: usize| m[j][i];
    let t = |i: usize| -(0..3).map(|k| r(i, k) * m[k][3]).sum::<f64>();
    [
        [r(0, 0), r(0, 1), r(0, 2), t(0)],
        [r(1, 0), r(1, 1), r(1, 2), t(1)],
        [r(2, 0), r(2, 1), r(2, 2), t(2)],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn transpose(m: &Mat4) -> Mat4 {
    let mut t = [[0.0; 4]; 4];
    for (i, row) in t.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = m[j][i];
        }
    }
    t
}

/// The `PRODUCT_DEFINITION` a `PRODUCT_DEFINITION_SHAPE` shapes, if it shapes one.
fn pds_definition(ex: &Exchange, pds: &Entity) -> Option<u64> {
    if kind(pds) != "PRODUCT_DEFINITION_SHAPE" {
        return None;
    }
    let pd = first_arg_ref(pds, 2)?;
    (kind_of(ex, pd) == "PRODUCT_DEFINITION").then_some(pd)
}

/// The plain `SHAPE_REPRESENTATION_RELATIONSHIP`s that tie two representations (two refs).
fn rep_links(ex: &Exchange) -> Vec<(u64, u64)> {
    ex.entities
        .values()
        .filter(|e| kind(e) == "SHAPE_REPRESENTATION_RELATIONSHIP")
        .filter_map(|e| match refs(e).as_slice() {
            [a, b] => Some((*a, *b)),
            _ => None,
        })
        .collect()
}

/// Representation -> the `PRODUCT_DEFINITION` it shapes (through `SHAPE_DEFINITION_REPRESENTATION`,
/// and plain `SHAPE_REPRESENTATION_RELATIONSHIP`s that tie a geometry representation to a
/// product's): faber's `_pd_of_rep`.
fn pd_of_rep(ex: &Exchange, links: &[(u64, u64)]) -> HashMap<u64, u64> {
    let mut out = HashMap::new();
    for e in ex.entities.values() {
        if kind(e) != "SHAPE_DEFINITION_REPRESENTATION" {
            continue;
        }
        let r = refs(e);
        if let (Some(&pds), Some(&rep)) = (r.first(), r.get(1))
            && let Some(pd) = ex.get(pds).and_then(|p| pds_definition(ex, p))
        {
            out.insert(rep, pd);
        }
    }
    for _ in 0..3 {
        for &(a0, b0) in links {
            for (a, b) in [(a0, b0), (b0, a0)] {
                if let Some(&pd) = out.get(&a)
                    && !out.contains_key(&b)
                {
                    out.insert(b, pd);
                }
            }
        }
    }
    out
}

/// Representation -> the name of the product it shapes (faber's `product_of_rep`: one pass of
/// the relationships).
fn product_of_rep(ex: &Exchange, links: &[(u64, u64)]) -> HashMap<u64, String> {
    let mut pds_product = HashMap::new();
    for (&i, e) in &ex.entities {
        let Some(pd) = pds_definition(ex, e) else { continue };
        let Some(pdf) = ex.get(pd).and_then(|p| first_arg_ref(p, 2)).and_then(|f| ex.get(f)) else { continue };
        let Some(prod) = first_arg_ref(pdf, 2).and_then(|p| ex.get(p)) else { continue };
        if kind(prod) == "PRODUCT" {
            pds_product.insert(i, arg_str(prod, 0));
        }
    }
    let mut out = HashMap::new();
    for e in ex.entities.values() {
        if kind(e) != "SHAPE_DEFINITION_REPRESENTATION" {
            continue;
        }
        let r = refs(e);
        if let (Some(pds), Some(&rep)) = (r.first(), r.get(1))
            && let Some(name) = pds_product.get(pds)
        {
            out.insert(rep, name.clone());
        }
    }
    for &(a0, b0) in links {
        for (a, b) in [(a0, b0), (b0, a0)] {
            if let Some(name) = out.get(&a).cloned()
                && !out.contains_key(&b)
            {
                out.insert(b, name);
            }
        }
    }
    out
}

/// The rep-to-rep transform of a `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`'s relationship (a complex
/// `REPRESENTATION_RELATIONSHIP` + `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION` instance whose
/// transformation is an `ITEM_DEFINED_TRANSFORMATION`), oriented from the child's frame into the
/// parent's; the identity when it is anything else (as faber).
fn usage_transform(ex: &Exchange, rr: &Entity, parent: u64, pd_of_rep: &HashMap<u64, u64>, unit: f64) -> Mat4 {
    let rel = rr
        .record("REPRESENTATION_RELATIONSHIP")
        .or_else(|| rr.records.iter().find(|r| r.name.ends_with("REPRESENTATION_RELATIONSHIP") && r.params.len() >= 4).map(|r| r.params.as_slice()));
    let rep_1 = rel.and_then(|p| p.get(2)).and_then(Param::as_ref_id);
    let tr = rr.record("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION").and_then(|p| p.first()).and_then(Param::as_ref_id);
    let (Some(rep_1), Some(tr)) = (rep_1, tr) else { return IDENTITY };
    let Some(idt) = ex.get(tr).filter(|e| kind(e) == "ITEM_DEFINED_TRANSFORMATION") else { return IDENTITY };
    let ia = refs(idt);
    let (Some(a1), Some(a2)) = (
        ia.first().and_then(|&i| axis_matrix(ex, i, unit)),
        ia.get(1).and_then(|&i| axis_matrix(ex, i, unit)),
    ) else {
        return IDENTITY;
    };
    let t = mul(&a2, &inv_rigid(&a1)); // rep_1's frame onto rep_2's
    if pd_of_rep.get(&rep_1) == Some(&parent) { inv_rigid(&t) } else { t } // rep_1 is the parent: the other way
}

/// pd -> its world placements (column-vector, mm): one per path of assembly usages up to a root.
struct Placements {
    usages: HashMap<u64, Vec<(u64, Mat4)>>, // child pd -> [(parent pd, T)]
    memo: HashMap<u64, Vec<Mat4>>,
}

impl Placements {
    fn new(ex: &Exchange, pd_of_rep: &HashMap<u64, u64>) -> Self {
        let unit = length_unit(ex);
        let mut usages: HashMap<u64, Vec<(u64, Mat4)>> = HashMap::new();
        for e in ex.entities.values() {
            if kind(e) != "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION" {
                continue;
            }
            let r = refs(e);
            let (Some(rr), Some(pds)) = (r.first().and_then(|&i| ex.get(i)), r.get(1).and_then(|&i| ex.get(i))) else {
                continue;
            };
            if kind(pds) != "PRODUCT_DEFINITION_SHAPE" {
                continue;
            }
            let Some(nauo) = first_arg_ref(pds, 2).and_then(|i| ex.get(i)) else { continue };
            if kind(nauo) != "NEXT_ASSEMBLY_USAGE_OCCURRENCE" {
                continue;
            }
            let (Some(parent), Some(child)) = (first_arg_ref(nauo, 3), first_arg_ref(nauo, 4)) else { continue };
            let t = usage_transform(ex, rr, parent, pd_of_rep, unit);
            usages.entry(child).or_default().push((parent, t));
        }
        Placements { usages, memo: HashMap::new() }
    }

    fn world(&mut self, pd: u64, depth: usize) -> Vec<Mat4> {
        if let Some(w) = self.memo.get(&pd) {
            return w.clone();
        }
        let res = match self.usages.get(&pd).cloned() {
            Some(uses) if depth <= MAX_DEPTH => {
                let mut res = Vec::new();
                for (parent, t) in uses {
                    for w in self.world(parent, depth + 1) {
                        res.push(mul(&w, &t));
                    }
                }
                res
            }
            _ => vec![IDENTITY],
        };
        self.memo.insert(pd, res.clone());
        res
    }
}

/// Every solid item of the file, in file order, with its name, its product's name and its
/// product's world placements (faber's `read_metadata`, colours left out).
pub fn solid_items(ex: &Exchange) -> Vec<SolidItem> {
    const SOLIDS: [&str; 3] = ["MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS", "SHELL_BASED_SURFACE_MODEL"];
    // the representation each item is first listed in
    let mut rep_of: HashMap<u64, u64> = HashMap::new();
    for (&i, e) in &ex.entities {
        if kind(e).ends_with("SHAPE_REPRESENTATION") {
            for r in arg_refs(e, 1) {
                rep_of.entry(r).or_insert(i);
            }
        }
    }
    let links = rep_links(ex);
    let products = product_of_rep(ex, &links);
    let pds = pd_of_rep(ex, &links);
    let mut places = Placements::new(ex, &pds);
    let mut out = Vec::new();
    for (&s, e) in &ex.entities {
        if !SOLIDS.contains(&kind(e)) {
            continue;
        }
        let rep = rep_of.get(&s);
        let placements = match rep.and_then(|r| pds.get(r)) {
            Some(&pd) => places.world(pd, 0).iter().map(transpose).collect(),
            None => vec![IDENTITY],
        };
        out.push(SolidItem { item: s, name: arg_str(e, 0), product: rep.and_then(|r| products.get(r)).cloned(), placements });
    }
    out
}

/// What to make of each solid the kernel read (its name and solid item entity, in the order the
/// reader returned them): the name each instance carries and the placements to put it at, as
/// faber's `import_step` matches them: by the solid item's entity, else the next unused item of
/// the same name, else the next unused unnamed item of the same product. The name is the
/// reader's, else the product's; a solid matched to no item stays where it is.
pub fn instances(items: &[SolidItem], solids: &[(String, u64)]) -> Vec<(String, Vec<Mat4>)> {
    let mut used: HashSet<usize> = HashSet::new();
    let mut out = Vec::with_capacity(solids.len());
    for (n, item) in solids {
        let free = |k: &usize| !used.contains(k);
        let k = (0..items.len())
            .filter(free)
            .find(|&k| items[k].item == *item)
            .or_else(|| (0..items.len()).filter(free).find(|&k| items[k].name == *n))
            .or_else(|| (0..items.len()).filter(free).find(|&k| items[k].name.is_empty() && items[k].product.as_deref() == Some(n.as_str())));
        let (name, placements) = match k {
            Some(k) => {
                used.insert(k);
                let it = &items[k];
                let name = if n.is_empty() { it.product.clone().unwrap_or_default() } else { n.clone() };
                (name, if it.placements.is_empty() { vec![IDENTITY] } else { it.placements.clone() })
            }
            None => (n.clone(), vec![IDENTITY]),
        };
        out.push((name, placements));
    }
    out
}
