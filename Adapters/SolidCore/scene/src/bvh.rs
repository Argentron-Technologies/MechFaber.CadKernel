//! A bounding volume hierarchy over one part's triangles, in the part's REST frame. Built once
//! and only read afterwards: a pose is applied during traversal, never by rebuilding.
//!
//! The builder is adapted from SolidCraft's `crates/geom/src/bvh.rs` (`Bvh::try_new`: a median
//! split on the widest axis of the box centres, a few items per leaf), MIT OR Apache-2.0,
//! (c) the SolidCraft authors. Here it reorders the triangles themselves so every leaf is one
//! contiguous range, which is what lets a traversal read a leaf's vertices without indirection.

use crate::math::V3;

/// Most triangles in a leaf.
const LEAF: usize = 4;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Node {
    pub lo: V3,
    pub hi: V3,
    /// Leaf: first triangle. Inner: left child (the right child is `first + 1`).
    pub first: u32,
    /// Leaf: triangle count (> 0). Inner: 0.
    pub count: u32,
}

impl Node {
    #[inline]
    pub fn is_leaf(&self) -> bool {
        self.count > 0
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Tree {
    pub nodes: Vec<Node>,
}

/// Builds the tree over `boxes` (one per item) and returns it with the item order: leaf `n` holds
/// items `order[first .. first + count]`.
pub(crate) fn build(boxes: &[(V3, V3)]) -> (Tree, Vec<u32>) {
    let mut order: Vec<u32> = (0..boxes.len() as u32).collect();
    if order.is_empty() {
        return (Tree::default(), order);
    }
    let centres: Vec<V3> = boxes.iter().map(|(lo, hi)| (*lo + *hi) * 0.5).collect();
    let centre = |i: u32| centres[i as usize];
    let mut nodes: Vec<Node> = Vec::with_capacity((boxes.len() / LEAF).max(1) * 2);
    nodes.push(Node { lo: V3::ZERO, hi: V3::ZERO, first: 0, count: 0 });
    let mut todo: Vec<(usize, usize, usize)> = vec![(0, 0, order.len())];
    while let Some((n, start, end)) = todo.pop() {
        let span = &mut order[start..end];
        let inf = V3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let (mut lo, mut hi) = (inf, -inf);
        let (mut clo, mut chi) = (inf, -inf);
        for &i in span.iter() {
            let (a, b) = boxes[i as usize];
            lo = lo.min(a);
            hi = hi.max(b);
            let c = centre(i);
            clo = clo.min(c);
            chi = chi.max(c);
        }
        let size = chi - clo;
        let axis = if size.x >= size.y && size.x >= size.z {
            0
        } else if size.y >= size.z {
            1
        } else {
            2
        };
        if span.len() <= LEAF || !(size[axis] > 0.0) {
            nodes[n] = Node { lo, hi, first: start as u32, count: span.len() as u32 };
            continue;
        }
        let mid = span.len() / 2;
        span.select_nth_unstable_by(mid, |a, b| centre(*a)[axis].total_cmp(&centre(*b)[axis]));
        let left = nodes.len();
        nodes.push(Node { lo: V3::ZERO, hi: V3::ZERO, first: 0, count: 0 });
        nodes.push(Node { lo: V3::ZERO, hi: V3::ZERO, first: 0, count: 0 });
        nodes[n] = Node { lo, hi, first: left as u32, count: 0 };
        todo.push((left, start, start + mid));
        todo.push((left + 1, start + mid, end));
    }
    (Tree { nodes }, order)
}

impl Tree {
    /// Up to ~32 nodes whose union is the whole tree. Transforming these, rather than the root box
    /// alone, keeps a rotated part's broad-phase box close to the part instead of growing by up to
    /// sqrt(3) on every axis.
    pub fn frontier(&self) -> Vec<u32> {
        const MAX: usize = 32;
        let mut current = vec![0u32];
        loop {
            let mut next = Vec::with_capacity(current.len() * 2);
            let mut split = false;
            for &n in &current {
                let node = &self.nodes[n as usize];
                if node.is_leaf() {
                    next.push(n);
                } else {
                    next.push(node.first);
                    next.push(node.first + 1);
                    split = true;
                }
            }
            if !split || next.len() > MAX {
                return current;
            }
            current = next;
        }
    }
}
