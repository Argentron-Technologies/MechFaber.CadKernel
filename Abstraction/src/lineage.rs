//! Lineage: which sub-shapes of an operation's result come from
//! which sub-shapes of its operands. OCCT history and solidcore provenance both
//! map onto it.
//!
//! Every shape-producing operation returns an [`OpResult`]: its shape and its lineage. The lineage
//! is computed when first asked ([`OpResult::lineage`]), not when the operation runs: an
//! implementation hands over a closure holding what it needs (result and operand handles), so a
//! caller that never asks pays nothing for it.

use std::sync::{Arc, Mutex, OnceLock};

use crate::handle::{Shape, SubKind};

/// A sub-shape of an operand: operand `operand` (0 = the target / first input, 1.. = tools in order).
/// For an operation on curves (extrude, revolve) operand 0 is the profile: its edges are the
/// curves in order (wire after wire), its vertices each curve's start point, in the same order.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SubRef {
    pub operand: u32,
    pub kind: SubKind,
    pub index: u32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Lineage {
    /// True when the implementation tracked this operation (the lists are then complete for
    /// faces, edges and vertices); false: not tracked, the lists are empty.
    pub tracked: bool,
    /// An operand face/edge/vertex -> the result entities of the same kind that continue it
    /// (kept, moved, cut, split or merged).
    pub modified: Vec<(SubRef, Vec<u32>)>,
    /// An operand entity -> result entities of kind `.1` made from it (OCCT `Generated`): a
    /// fillet face from its edge, a prism wall from its profile edge, a side edge from a profile
    /// vertex, a section edge from the faces it lies on, a vertex splitting an edge.
    pub generated: Vec<(SubRef, SubKind, Vec<u32>)>,
    /// Operand entities with no continuation in the result.
    pub deleted: Vec<SubRef>,
    /// Result entities that continue no operand entity (a fillet's faces, a primitive's
    /// everything). A generated entity is fresh too.
    pub fresh: Vec<(SubKind, u32)>,
}

impl Lineage {
    pub fn untracked() -> Lineage {
        Lineage::default()
    }

    /// Every face, edge and vertex of the result fresh: a primitive's lineage.
    pub fn all_fresh(faces: usize, edges: usize, vertices: usize) -> Lineage {
        let mut fresh = Vec::with_capacity(faces + edges + vertices);
        for (kind, n) in [(SubKind::Face, faces), (SubKind::Edge, edges), (SubKind::Vertex, vertices)] {
            fresh.extend((0..n as u32).map(|i| (kind, i)));
        }
        Lineage { tracked: true, fresh, ..Lineage::default() }
    }

    /// Result indices continuing `r`, empty when none.
    pub fn modified_of(&self, r: SubRef) -> &[u32] {
        self.modified.iter().find(|(k, _)| *k == r).map(|(_, v)| v.as_slice()).unwrap_or(&[])
    }

    /// Result entities of kind `kind` generated from `r`, empty when none.
    pub fn generated_of(&self, r: SubRef, kind: SubKind) -> &[u32] {
        self.generated.iter().find(|(k, g, _)| *k == r && *g == kind).map(|(_, _, v)| v.as_slice()).unwrap_or(&[])
    }

    pub fn is_fresh(&self, kind: SubKind, index: u32) -> bool {
        self.fresh.contains(&(kind, index))
    }

    /// This operation followed by `next`, whose operand 0 is this result (`next`'s other operands
    /// become operands `base + i - 1`, `base` one past this lineage's highest operand): the
    /// lineage from this operation's operands to `next`'s result.
    pub fn then(&self, next: &Lineage) -> Lineage {
        use std::collections::{BTreeMap, BTreeSet};
        if !self.tracked || !next.tracked {
            return Lineage::untracked();
        }
        let base = self
            .modified
            .iter()
            .map(|(r, _)| r.operand)
            .chain(self.generated.iter().map(|(r, _, _)| r.operand))
            .chain(self.deleted.iter().map(|r| r.operand))
            .max()
            .map_or(1, |m| m + 1);
        let lift = |r: SubRef| SubRef { operand: base + r.operand - 1, ..r };
        // what next made of each entity of this result
        let nmod: BTreeMap<(SubKind, u32), &Vec<u32>> =
            next.modified.iter().filter(|(r, _)| r.operand == 0).map(|(r, v)| ((r.kind, r.index), v)).collect();
        let mut modified: BTreeMap<SubRef, BTreeSet<u32>> = BTreeMap::new();
        let mut generated: BTreeMap<(SubRef, SubKind), BTreeSet<u32>> = BTreeMap::new();
        for (r, mids) in &self.modified {
            for m in mids {
                if let Some(v) = nmod.get(&(r.kind, *m)) {
                    modified.entry(*r).or_default().extend(v.iter().copied());
                }
            }
        }
        for (r, gk, gids) in &self.generated {
            for g in gids {
                if let Some(v) = nmod.get(&(*gk, *g)) {
                    generated.entry((*r, *gk)).or_default().extend(v.iter().copied());
                }
            }
        }
        // what next generated from a continuation of one of our operands' entities, that entity
        // generated too
        for (nr, gk, v) in &next.generated {
            if nr.operand != 0 {
                generated.entry((lift(*nr), *gk)).or_default().extend(v.iter().copied());
                continue;
            }
            for (r, mids) in &self.modified {
                if r.kind == nr.kind && mids.contains(&nr.index) {
                    generated.entry((*r, *gk)).or_default().extend(v.iter().copied());
                }
            }
        }
        for (nr, v) in next.modified.iter().filter(|(r, _)| r.operand != 0) {
            modified.entry(lift(*nr)).or_default().extend(v.iter().copied());
        }
        // fresh: next's own, and next's continuations of this result's fresh entities
        let mut fresh: BTreeSet<(SubKind, u32)> = next.fresh.iter().copied().collect();
        for (kind, i) in &self.fresh {
            if let Some(v) = nmod.get(&(*kind, *i)) {
                fresh.extend(v.iter().map(|j| (*kind, *j)));
            }
        }
        let mut deleted: Vec<SubRef> = self.deleted.clone();
        deleted.extend(self.modified.iter().map(|(r, _)| *r).filter(|r| !modified.contains_key(r)));
        deleted.extend(next.deleted.iter().filter(|r| r.operand != 0).map(|r| lift(*r)));
        deleted.sort_unstable();
        deleted.dedup();
        Lineage {
            tracked: true,
            modified: modified.into_iter().map(|(r, v)| (r, v.into_iter().collect())).collect(),
            generated: generated.into_iter().map(|((r, k), v)| (r, k, v.into_iter().collect())).collect(),
            deleted,
            fresh: fresh.into_iter().collect(),
        }
    }
}

type Make = Box<dyn FnOnce() -> Lineage + Send>;

/// A lineage computed on first use, once (clones share it).
#[derive(Clone)]
pub struct LazyLineage(Arc<(OnceLock<Lineage>, Mutex<Option<Make>>)>);

impl LazyLineage {
    pub fn ready(l: Lineage) -> LazyLineage {
        let cell = OnceLock::new();
        let _ = cell.set(l);
        LazyLineage(Arc::new((cell, Mutex::new(None))))
    }

    pub fn deferred(f: impl FnOnce() -> Lineage + Send + 'static) -> LazyLineage {
        LazyLineage(Arc::new((OnceLock::new(), Mutex::new(Some(Box::new(f))))))
    }

    pub fn get(&self) -> &Lineage {
        self.0 .0.get_or_init(|| {
            let f = self.0 .1.lock().unwrap_or_else(|e| e.into_inner()).take();
            f.map_or_else(Lineage::untracked, |f| f())
        })
    }

    pub fn is_ready(&self) -> bool {
        self.0 .0.get().is_some()
    }
}

impl std::fmt::Debug for LazyLineage {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.0 .0.get() {
            Some(l) => l.fmt(f),
            None => f.write_str("LazyLineage(not computed yet)"),
        }
    }
}

/// An operation's result: its shape and its lineage (computed when first asked).
#[derive(Clone, Debug)]
pub struct OpResult {
    pub shape: Shape,
    lineage: LazyLineage,
}

impl OpResult {
    pub fn new(shape: Shape, lineage: Lineage) -> OpResult {
        OpResult { shape, lineage: LazyLineage::ready(lineage) }
    }

    pub fn deferred(shape: Shape, f: impl FnOnce() -> Lineage + Send + 'static) -> OpResult {
        OpResult { shape, lineage: LazyLineage::deferred(f) }
    }

    pub fn lineage(&self) -> &Lineage {
        self.lineage.get()
    }

    /// Whether the lineage has been computed (it is on first [`OpResult::lineage`]).
    pub fn lineage_ready(&self) -> bool {
        self.lineage.is_ready()
    }

    /// This result followed by `next` (whose operand 0 is this shape): `next`'s shape with the
    /// composed lineage ([`Lineage::then`]), composed when first asked.
    pub fn then(&self, next: &OpResult) -> OpResult {
        let (a, b) = (self.lineage.clone(), next.lineage.clone());
        OpResult::deferred(next.shape.clone(), move || a.get().then(b.get()))
    }
}
