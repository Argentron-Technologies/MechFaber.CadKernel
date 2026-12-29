//! Capabilities: non-universal operations are behind a flag; calling one without it returns
//! `Unsupported` (never a fallback).

#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Cap {
    Primitives = 0,
    Wedge = 1,
    BooleanManyTools = 2,
    Fillet = 3,
    Chamfer = 4,
    Extrude = 5,
    Revolve = 6,
    Columns = 7,
    Adjacency = 8,
    Eval = 9,
    Tessellate = 10,
    NativeFormat = 11,
    Step = 12,
    /// Lineage for booleans and blends (faces and edges: modified / deleted / fresh).
    LineageBlendBoolean = 13,
    /// Placements other than rigid motions (scale, mirror) on handles; baked on use.
    NonRigidPlacement = 14,
}

pub const ALL_CAPS: [Cap; 15] = [
    Cap::Primitives,
    Cap::Wedge,
    Cap::BooleanManyTools,
    Cap::Fillet,
    Cap::Chamfer,
    Cap::Extrude,
    Cap::Revolve,
    Cap::Columns,
    Cap::Adjacency,
    Cap::Eval,
    Cap::Tessellate,
    Cap::NativeFormat,
    Cap::Step,
    Cap::LineageBlendBoolean,
    Cap::NonRigidPlacement,
];

impl Cap {
    pub fn name(self) -> &'static str {
        match self {
            Cap::Primitives => "primitives",
            Cap::Wedge => "wedge",
            Cap::BooleanManyTools => "boolean_many_tools",
            Cap::Fillet => "fillet",
            Cap::Chamfer => "chamfer",
            Cap::Extrude => "extrude",
            Cap::Revolve => "revolve",
            Cap::Columns => "columns",
            Cap::Adjacency => "adjacency",
            Cap::Eval => "eval",
            Cap::Tessellate => "tessellate",
            Cap::NativeFormat => "native_format",
            Cap::Step => "step",
            Cap::LineageBlendBoolean => "lineage_blend_boolean",
            Cap::NonRigidPlacement => "non_rigid_placement",
        }
    }
}

/// A set of capabilities as a bit mask (bit = `Cap as u32`).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CapSet(pub u64);

impl CapSet {
    pub fn of(caps: &[Cap]) -> CapSet {
        CapSet(caps.iter().fold(0, |m, c| m | (1u64 << (*c as u32))))
    }
    pub fn has(&self, c: Cap) -> bool {
        self.0 & (1u64 << (c as u32)) != 0
    }
    pub fn names(&self) -> Vec<&'static str> {
        ALL_CAPS.iter().filter(|c| self.has(**c)).map(|c| c.name()).collect()
    }
}
