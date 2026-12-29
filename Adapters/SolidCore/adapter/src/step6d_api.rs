//! Step 6d-api trait methods: geometry for build123d API the fork lacked (step 6d-api). Kept apart from the rest of the implementation so parallel steps merge cleanly;
//! the trait impl in lib.rs delegates here.
//!
//! Each operation runs one way, chosen from its input before it runs; a refusal is the kernel's
//! error, never a second attempt.

use mfcad_kernel::placement::{cross, dot, normalized};
use mfcad_kernel::{EdgePieces, ICadKernel, KResult, KernelError, OpResult, Placement, Vec3};

use crate::err::ops;
use crate::pieces::{mul, sub, unit};
use crate::step4::{piece_at, scurves, settled, shape_of, swept_shape};
use crate::SolidcoreKernel;

impl SolidcoreKernel {
    /// The uncapped walls of a chain swept along `direction`, each facing `direction` x its piece's
    /// tangent: the kernel's sweep, turned over (`reverse_sheet`) when its walls face the other way.
    /// Which way they face is read once, on the first piece's wall half way along and half way up.
    pub(crate) fn d6_extrude_walls(&self, profile: &EdgePieces, direction: Vec3, distance: f64) -> KResult<OpResult> {
        let op = "extrude_walls";
        let cs = scurves(op, profile)?;
        let first = cs.first().ok_or_else(|| KernelError::invalid(op, "no curves"))?;
        let d = normalized(direction);
        let body = ops(op, solidcore_ops::sweep::extrude(&cs, d, distance, 0.0, solidcore_ops::sweep::DraftCorner::default(), false))?;
        let shape = shape_of(settled(body)?);

        // the first piece's wall: its point half way along the piece, half way up
        let h = 1e-4;
        let tangent = unit(sub(piece_at(first, 0.5 + h), piece_at(first, 0.5 - h)));
        let want = cross(d, tangent);
        let q = crate::pieces::add(piece_at(first, 0.5), mul(d, 0.5 * distance));
        let faces = self.counts(&shape)?.faces;
        let mut wall = None;
        for f in 0..faces {
            if self.points_on_face(&shape, f, &q, 1e-7)?[0] {
                wall = Some(f);
                break;
            }
        }
        let wall = wall.ok_or_else(|| KernelError::invalid(op, "the first curve sweeps no wall (a curve along the direction?)"))?;
        let n = self.face_normals_at(&shape, wall, &q)?;
        let shape = if dot([n[0], n[1], n[2]], want) < 0.0 { self.turned_over(&shape)? } else { shape };

        let v = mul(d, distance);
        Ok(swept_shape(shape, &cs, Placement::translation(v), Placement::translation(mul(v, 0.5)), false))
    }
}
