//! **A clearance the solids' boxes settle** (#1888).  Two solids in boxes that stand apart are
//! disjoint and no nearer than the boxes are, so where that is more than is asked by more than the
//! boxes may be off, the claim holds and neither solid is meshed: most parts of an assembly are
//! nowhere near most others, and a rounded one's facets are the greater part of what judging costs.
//!
//! **A box only ever settles that a claim holds.**  Boxes that meet, or stand nearer than is asked,
//! say nothing of the solids in them, and the pair is measured.  The box is one the kernel proves
//! (`solid::evaluated::Ahead::proved`), and what the build may stand off the drawing is taken from
//! the gap, so no claim holds here that a measurement would refute.

use super::evidence::{GeometricEvidence, Measurement, Predicate};
use crate::model::{Sketch, SolidRequirement};
use crate::solid::{Box3, EvaluatedSolid};

/// That solids `a` and `b` meet `requirement`, read off their boxes, or `None` where the boxes do
/// not say so.
pub(super) fn apart(sk: &Sketch, requirement: &SolidRequirement, a: usize, b: usize, unit: f64)
    -> Option<GeometricEvidence>
{
    if !matches!(requirement, SolidRequirement::Clear { .. }) || requirement.pressed().is_some() {
        return None;
    }
    let asked = requirement.gap()?.value();
    let (x, y) = (EvaluatedSolid::box_ahead(sk, a, unit)?, EvaluatedSolid::box_ahead(sk, b, unit)?);
    // the boxes a cull reads first: no proved one is worth its reading where these stand too near
    let near = gap(&x.culled(), &y.culled());
    if near <= 0.0 || near < asked {
        return None;
    }
    let ((x, off_x), (y, off_y)) = (x.proved()?, y.proved()?);
    let least = gap(&x, &y) - (off_x + off_y);
    (least > 0.0 && least >= asked).then(|| GeometricEvidence {
        requirement: requirement.clone(),
        predicate: Predicate::Satisfied,
        measurement: Measurement::AtLeast(least),
        nearest: None,
        slack: 0.0,
        finer: None,
        exact: false,
    })
}

/// How far apart two boxes stand: no more than the distance between any point of one and any of the
/// other, and 0 where they meet.
fn gap(a: &Box3, b: &Box3) -> f64 {
    let apart = std::array::from_fn(|k| (a.lo[k] - b.hi[k]).max(b.lo[k] - a.hi[k]).max(0.0));
    // (a hair under, for the rounding of the reading)
    crate::plane::norm(apart) * (1.0 - 1e-12)
}
