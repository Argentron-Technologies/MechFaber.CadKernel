//! Step 5 trait methods (blends and offsets solidcore-ffi's `sc_*` ABI runs), kept apart from the
//! rest of the implementation so the additions of parallel steps merge cleanly. The trait impl in
//! lib.rs delegates each method here.
//!
//! Placement: shell, offsets and thicken keep a rigid placement (they commute with rigid motions)
//! and bake any other; draft and the variable fillet take world points and directions, so they
//! bake the placement and return identity. Lineage: as fillets', from the provenance tags the
//! copy carries through the edit (vertices and generated derived, lineage.rs), read when first asked.

use std::sync::Arc;

use mfcad_kernel::{ChamferSecond, Join, KResult, KernelError, OpResult, Placement, Shape, Vec3};
use solidcore_ops::body::Body as OpsBody;
use solidcore_ops::Order;

use crate::err::ops;
use crate::{lineage, ScBody, SolidcoreKernel};

fn ops_join(j: Join) -> crate::kcompat::Join {
    match j {
        Join::Arc => crate::kcompat::Join::Arc,
        Join::Intersection => crate::kcompat::Join::Intersection,
    }
}

fn idx(v: &[u32]) -> Vec<usize> {
    v.iter().map(|i| *i as usize).collect()
}

/// The copy's faces and edges tagged as operand 0 before the operation edits it (lineage.rs); a
/// tagging the kernel refuses is refused, never a result without its lineage.
fn tag(c: &OpsBody, o: &Order) -> KResult<Option<Vec<lineage::Tagged>>> {
    Ok(Some(vec![ops("lineage", lineage::tag(c, o, 0))?]))
}

/// The edited copy as the result; its lineage (against the input `s`) read when first asked.
fn done(body: OpsBody, placement: Placement, s: &Shape, tagged: Option<Vec<lineage::Tagged>>) -> OpResult {
    SolidcoreKernel::tagged_result(Arc::new(ScBody::new(body)), placement, vec![s.clone()], tagged)
}

impl SolidcoreKernel {
    /// A copy of the shape's body (rigid placement kept aside, others baked) with its index order.
    fn edit_copy(&self, s: &Shape, op: &str) -> KResult<(OpsBody, Order, Placement)> {
        let (src, pl) = self.view(s)?;
        let (copy, order) = ops(op, src.body.copy_with_order(&src.order()?))?;
        Ok((copy, order, pl))
    }

    /// A copy of the placed geometry (placement baked) with its index order.
    fn baked_copy(&self, s: &Shape, op: &str) -> KResult<(OpsBody, Order)> {
        self.copy_placed_ordered(s, op)
    }

    pub(crate) fn step5_shell(&self, s: &Shape, open: &[u32], thickness: f64, join: Join) -> KResult<OpResult> {
        let (c, o, pl) = self.edit_copy(s, "shell")?;
        let t = tag(&c, &o)?;
        ops("shell", crate::kcompat::shell_joined(&c, &o, &idx(open), thickness, ops_join(join)))?;
        Ok(done(c, pl, s, t))
    }

    pub(crate) fn step5_offset_solid(&self, s: &Shape, distance: f64, join: Join) -> KResult<OpResult> {
        let (c, o, pl) = self.edit_copy(s, "offset")?;
        let t = tag(&c, &o)?;
        ops("offset", crate::kcompat::offset_solid_joined(&c, distance, ops_join(join)))?;
        Ok(done(c, pl, s, t))
    }

    pub(crate) fn step5_offset_sheet(&self, s: &Shape, distance: f64) -> KResult<OpResult> {
        let (c, o, pl) = self.edit_copy(s, "offset")?;
        let t = tag(&c, &o)?;
        // a face whose offset surface collapses leaves the sheet's offset no face there: Empty,
        // as a sheet whose collapsed face is its only one ends up (whichever way it points). The
        // kernel names the face and says it in words (its `ExtendedFaceCollapses` has no typed
        // refusal upstream); the collapse is read here off that face's own surface: a cylinder's
        // or a sphere's offset by its radius or more reaches its axis or centre.
        solidcore_ops::offset::offset_sheet(&c, distance).map_err(|e| {
            if let solidcore_ops::error::Error::OffsetRefused { face: Some(i), why: solidcore_ops::OffsetRefusal::Phrase { .. } } = &e {
                if self.face_round_radius(s, *i).is_some_and(|r| r <= distance.abs()) {
                    return crate::err::code(mfcad_kernel::ErrorCode::Empty, "FaceCollapses", format!("offset: {e}"));
                }
            }
            crate::err::ops_err("offset", &e)
        })?;
        Ok(done(c, pl, s, t))
    }

    /// The radius of record face `i` of `s` where its surface is a cylinder or a sphere.
    fn face_round_radius(&self, s: &Shape, i: usize) -> Option<f64> {
        use solidcore_record::brep::Surface as RSurface;
        let rec = self.body(s).ok()?.record().ok()?;
        match rec.0.faces.get(i)?.surface {
            RSurface::Cylinder { radius, .. } | RSurface::Sphere { radius, .. } | RSurface::BallPatch { radius, .. } => Some(radius),
            _ => None,
        }
    }

    pub(crate) fn step5_thicken(&self, s: &Shape, thickness: f64, symmetric: bool) -> KResult<OpResult> {
        let (c, o, pl) = self.edit_copy(s, "thicken")?;
        let t = tag(&c, &o)?;
        ops("thicken", solidcore_ops::offset::thicken(&c, thickness, symmetric))?;
        Ok(done(c, pl, s, t))
    }

    pub(crate) fn step5_draft(&self, s: &Shape, faces: &[u32], origin: Vec3, normal: Vec3, pull: Vec3, angle: f64) -> KResult<OpResult> {
        let (c, o) = self.baked_copy(s, "draft")?;
        let t = tag(&c, &o)?;
        ops("draft", solidcore_ops::offset::draft(&c, &o, &idx(faces), origin, normal, pull, angle))?;
        Ok(done(c, Placement::IDENTITY, s, t))
    }

    pub(crate) fn step5_chamfer_sided(&self, s: &Shape, edges: &[u32], faces: &[u32], distance: f64, second: ChamferSecond) -> KResult<OpResult> {
        use solidcore_ops::blend::{chamfer_sides_ordered, ChamferSecond as Second};
        if edges.len() != faces.len() {
            return Err(KernelError::invalid("chamfer", "one face per edge"));
        }
        let (c, o, pl) = self.edit_copy(s, "chamfer")?;
        let t = tag(&c, &o)?;
        let second = match second {
            ChamferSecond::Distance(d) => Second::Distance(d),
            ChamferSecond::Angle(a) => Second::Angle(a),
        };
        ops("chamfer", chamfer_sides_ordered(&c, &o, &idx(edges), &idx(faces), distance, second))?;
        Ok(done(c, pl, s, t))
    }

    pub(crate) fn step5_fillet_variable(&self, s: &Shape, edge: u32, start: Vec3, radii: &[f64]) -> KResult<OpResult> {
        if radii.is_empty() {
            return Err(KernelError::invalid("fillet", "no radii"));
        }
        let (c, o) = self.baked_copy(s, "fillet")?;
        let t = tag(&c, &o)?;
        // a degree-1 radius law through the stations, evenly spaced over [0, 1]
        let n = radii.len();
        let mut knots = vec![0.0; 2];
        for i in 1..n.saturating_sub(1) {
            knots.push(i as f64 / (n - 1) as f64);
        }
        knots.extend([1.0, 1.0]);
        ops("fillet", solidcore_ops::blend::fillet_variable_ordered(&c, &o, edge as usize, start, 1, &knots, radii))?;
        Ok(done(c, Placement::IDENTITY, s, t))
    }
}
