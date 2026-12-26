//! **An operand built exactly, read by its own boundary** (#419): a body whose terms read its
//! faces (a rounded plate) and that this kernel builds, read in another body's field as the
//! signed distance from its B-rep rather than as the composition of its terms.  The composition
//! reads a sheet of nothing where a round's cut lies on the face it rounds — the prism's top and
//! the round's region both zero there — and a fill crossing that sheet ends a feature curve on
//! another; the boundary has no such sheet.
//!
//! The distance is `BodyFaces::signed_distance`, the boundary located once.  Its pieces are the
//! faces, each carried by its whole surface's signed distance (`BodyFaces::side`), so a crease —
//! the plate's foot — is found as a region's terms' are.  Where every face is a plane, a cylinder,
//! a cone, a sphere or a torus, its feet are exact; where one is a sheet (a twisted loft's wall),
//! the distance is the kernel's, proved to within the boundary's tolerances over the sheets'
//! enclosures (`cad_kernel::Distances`, #243).  A box's enclosure is the value at its centre
//! widened by its half-diagonal, the distance being one-Lipschitz.
use super::{Error, I, V};
use crate::solid::faces::BodyFaces;
use std::sync::Arc;

type P3 = [f64; 3];

/// What a reading is read at.
enum At { Face(usize), Edge(u32) }

/// A boundary built exactly, read as a field (model units).
#[derive(Clone, Debug)]
pub struct BuiltField {
    faces: Arc<BodyFaces>,
    /// The distance proved over its sheets, where a face lies on one.
    proved: Option<Arc<crate::brep::Distances>>,
    /// The box the faces lie within, grown by the boundary's tolerance.
    support: [[f64; 2]; 3],
    /// A rounding allowance for enclosures: a point within the tolerance of a face reads nothing
    /// (`Located`'s `On`).
    slack: f64,
}

impl BuiltField {
    /// Whether every face's nearest point is a closed form: the distance read without a search.
    pub fn closed(exact: &crate::solid::Exact) -> bool {
        exact.brep.faces().iter().all(|f| f.surface.nearest_foot())
    }

    /// Whether it is read by a search (`Distances`), and so cached for a mesher.
    pub fn searched(&self) -> bool { self.proved.is_some() }

    /// An exact boundary as a field, or why it is none: it has no face, or one on a surface no
    /// distance is proved from.
    pub fn new(exact: &crate::solid::Exact) -> Result<Self, String> {
        if exact.brep.faces().is_empty() {
            return Err("holds no face".into());
        }
        let faces = BodyFaces::of(exact.clone(), Vec::new());
        let (tol, (lo, hi)) = (faces.tolerance(), faces.reach());
        // (the slack is the tolerance the boundary itself is read to)
        let proved = if Self::closed(exact) { None } else {
            let tol = tol * exact.mm;
            Some(Arc::new(crate::brep::Distances::new(exact.brep.clone(), tol, tol)
                .map_err(|e| format!("has {}", e.msg))?))
        };
        let support = std::array::from_fn(|k| [lo[k] - tol, hi[k] + tol]);
        let size = support.iter().fold(1.0f64, |m, [a, z]| m.max(a.abs()).max(z.abs()));
        let read = proved.as_ref().map_or(0.0, |d: &Arc<crate::brep::Distances>| d.slack() / exact.mm);
        Ok(Self { faces: Arc::new(faces), proved, support, slack: 4.0 * tol.max(read) + 1e-12 * size })
    }

    pub fn value(&self, p: P3) -> f64 { self.read(p).0 }

    /// The signed distance from the boundary (positive outside) and the face nearest.
    pub fn value_piece(&self, p: P3) -> (f64, usize) {
        let (v, at) = self.read(p);
        (v, match at {
            At::Face(face) => face,
            At::Edge(edge) => self.faces.beside(edge, p, v),
        })
    }

    /// The signed distance, and the face or the edge it is read at. Where no ray settles the side `p`
    /// stands on, the proved distance has no sign: the side is then the one a boundary of closed
    /// forms is read by. (Always a number: a sweep's search asks again for one it has not.)
    fn read(&self, p: P3) -> (f64, At) {
        use crate::brep::Feature;
        let Some(proved) = &self.proved else {
            let (v, face) = self.faces.signed_distance(p);
            return (v, At::Face(face));
        };
        let (_, mm, _) = self.faces.brep();
        match proved.nearest(self.faces.q(p)) {
            Some(n) => (n.signed / mm, match n.feature {
                Feature::Face { face, .. } => At::Face(face),
                Feature::Edge { edge, .. } => At::Edge(edge as u32),
            }),
            None => { let (v, face) = self.faces.signed_distance(p); (v, At::Face(face)) }
        }
    }

    /// How far a reading may be over the distance beyond rounding: nothing where the feet are exact.
    pub(super) fn over(&self) -> f64 { if self.proved.is_some() { self.slack } else { 0.0 } }

    pub fn piece_count(&self) -> usize { self.faces.brep().0.faces().len() }

    /// Face `piece`'s whole surface's signed distance, positive away from the material.
    pub fn carrier(&self, p: P3, piece: usize) -> Option<f64> {
        (piece < self.piece_count()).then(|| self.faces.side(piece, p))
    }

    pub fn support_bounds(&self) -> Result<Option<V>, Error> {
        let b = self.support;
        Ok(Some([I::new(b[0][0], b[0][1])?, I::new(b[1][0], b[1][1])?, I::new(b[2][0], b[2][1])?]))
    }

    /// The field over a box: its value at the centre within the half-diagonal (one-Lipschitz),
    /// widened by a rounding allowance.
    pub fn bounds(&self, p: V) -> Result<I, Error> {
        let (c, diagonal) = crate::space::box_centre_diagonal(&p);
        let v = self.value(c);
        let half = 0.5 * diagonal + self.slack;
        I::new(v - half, v + half)
    }
}
