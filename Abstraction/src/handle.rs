//! Handles: data stays native, behind an `Arc` the implementation
//! owns; the neutral side carries only the placement and the kernel id.
//!
//! Identity rules (OCCT's, which build123d exposes):
//! - `is_partner`: the same body, any placement (OCCT `IsPartner`).
//! - `is_same`: the same body and the same placement (OCCT `IsSame`).
//! - `is_equal`: `is_same` and the same orientation; whole-body handles carry no orientation
//!   flag, so it equals `is_same` here (OCCT `IsEqual`).
//!
//! design §2 wrote "partners (`is_same`)"; OCCT's names are kept, with the partner case named
//! `is_partner`, so build123d's facades map one to one.

use std::any::Any;
use std::sync::Arc;

use crate::placement::Placement;

/// The implementation's body, type-erased. An implementation downcasts it to its own type.
pub type Body = Arc<dyn Any + Send + Sync>;

/// A shape: an immutable body plus a placement. Moving it never touches the body.
#[derive(Clone)]
pub struct Shape {
    body: Body,
    placement: Placement,
    kernel: &'static str,
}

impl std::fmt::Debug for Shape {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Shape({}@{:#x}, placement {:?})", self.kernel, self.body_key(), self.placement.m)
    }
}

impl Shape {
    pub fn new(kernel: &'static str, body: Body, placement: Placement) -> Shape {
        Shape { body, placement, kernel }
    }

    pub fn kernel_id(&self) -> &'static str {
        self.kernel
    }

    pub fn body(&self) -> &Body {
        &self.body
    }

    pub fn body_as<T: 'static>(&self) -> Option<&T> {
        self.body.downcast_ref::<T>()
    }

    pub fn placement(&self) -> &Placement {
        &self.placement
    }

    /// Moved by `m` (applied after the current placement): no geometry is copied.
    pub fn moved(&self, m: &Placement) -> Shape {
        Shape { body: self.body.clone(), placement: m.then_after(&self.placement), kernel: self.kernel }
    }

    /// The same body at placement `p` (replacing the current one).
    pub fn located(&self, p: &Placement) -> Shape {
        Shape { body: self.body.clone(), placement: *p, kernel: self.kernel }
    }

    pub fn is_partner(&self, other: &Shape) -> bool {
        Arc::ptr_eq(&self.body, &other.body)
    }

    pub fn is_same(&self, other: &Shape) -> bool {
        self.is_partner(other) && self.placement.key() == other.placement.key()
    }

    pub fn is_equal(&self, other: &Shape) -> bool {
        self.is_same(other)
    }

    /// The body's address: equal for partners, stable while the body lives.
    pub fn body_key(&self) -> usize {
        Arc::as_ptr(&self.body) as *const () as usize
    }

    /// A hash of (body, placement), consistent with `is_same`.
    pub fn hash_code(&self) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325 ^ self.body_key() as u64;
        for k in self.placement.key() {
            h = (h ^ k).wrapping_mul(0x0100_0000_01b3);
        }
        h
    }
}

/// The kind of a sub-shape. Values are stable (FFI).
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum SubKind {
    Solid = 0,
    Shell = 1,
    Face = 2,
    Wire = 3,
    Edge = 4,
    Vertex = 5,
}

impl SubKind {
    pub fn from_u8(v: u8) -> Option<SubKind> {
        Some(match v {
            0 => SubKind::Solid,
            1 => SubKind::Shell,
            2 => SubKind::Face,
            3 => SubKind::Wire,
            4 => SubKind::Edge,
            5 => SubKind::Vertex,
            _ => return None,
        })
    }

    pub fn name(self) -> &'static str {
        match self {
            SubKind::Solid => "solid",
            SubKind::Shell => "shell",
            SubKind::Face => "face",
            SubKind::Wire => "wire",
            SubKind::Edge => "edge",
            SubKind::Vertex => "vertex",
        }
    }

    pub fn parse(s: &str) -> Option<SubKind> {
        [SubKind::Solid, SubKind::Shell, SubKind::Face, SubKind::Wire, SubKind::Edge, SubKind::Vertex]
            .into_iter()
            .find(|k| k.name() == s)
    }
}

/// A sub-shape: (shape, kind, index). `index` is stable for the body and follows the order the
/// implementation documents (solidcore: the kernel's own entity lists).
#[derive(Clone, Debug)]
pub struct SubShape {
    pub shape: Shape,
    pub kind: SubKind,
    pub index: u32,
}

impl SubShape {
    pub fn new(shape: &Shape, kind: SubKind, index: u32) -> SubShape {
        SubShape { shape: shape.clone(), kind, index }
    }

    pub fn is_partner(&self, other: &SubShape) -> bool {
        self.kind == other.kind && self.index == other.index && self.shape.is_partner(&other.shape)
    }

    pub fn is_same(&self, other: &SubShape) -> bool {
        self.kind == other.kind && self.index == other.index && self.shape.is_same(&other.shape)
    }
}

/// An exact curve, implementation-owned (an edge's curve or a constructed one), plus a placement.
#[derive(Clone)]
pub struct Curve {
    geom: Body,
    placement: Placement,
    kernel: &'static str,
}

/// An exact surface, implementation-owned (a face's surface), plus a placement.
#[derive(Clone)]
pub struct Surface {
    geom: Body,
    placement: Placement,
    kernel: &'static str,
}

macro_rules! geom_handle {
    ($t:ident) => {
        impl $t {
            pub fn new(kernel: &'static str, geom: Body, placement: Placement) -> $t {
                $t { geom, placement, kernel }
            }
            pub fn kernel_id(&self) -> &'static str {
                self.kernel
            }
            pub fn geom(&self) -> &Body {
                &self.geom
            }
            pub fn geom_as<T: 'static>(&self) -> Option<&T> {
                self.geom.downcast_ref::<T>()
            }
            pub fn placement(&self) -> &Placement {
                &self.placement
            }
            pub fn moved(&self, m: &Placement) -> $t {
                $t { geom: self.geom.clone(), placement: m.then_after(&self.placement), kernel: self.kernel }
            }
        }
        impl std::fmt::Debug for $t {
            fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                write!(f, "{}({})", stringify!($t), self.kernel)
            }
        }
    };
}
geom_handle!(Curve);
geom_handle!(Surface);
