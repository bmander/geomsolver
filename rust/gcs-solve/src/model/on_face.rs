//! **A curve on a face of a solid** (#1394, §6.9 [0.303]): a drawn line, arc, circle or spline,
//! and the face — bounded by its edges — it lies in.  What `score in plate.body.far` states and
//! `claim score in plate.body.far` claims.  The rows that lay the curve in the
//! face's surface are the drawing's constraints; that it stays within the face's edges is no
//! equation, and is read off the exact face once the drawing is solved (`solid::on_face`).

use super::{EntRef, FaceRef};

/// One curve said to lie on one face.
#[derive(Clone, Debug)]
pub struct OnFace {
    /// The curve: a line, an arc, a circle or a spline.
    pub curve: EntRef,
    /// What the document calls it, as a reader writes it (`plate.score`).
    pub name: String,
    /// The face.
    pub face: FaceRef,
    /// Claimed, so checked and nothing more; stated, the curve is a mark on the part
    /// (`Sketch::marks_on`), which goes where its solid goes.
    pub claim: bool,
    pub stmt: u32,
}

impl OnFace {
    /// What is said, in the document's words: `claim plate.score in plate.body.far`.
    pub fn text(&self, sk: &super::Sketch) -> String {
        format!("{}{} in {}", if self.claim { "claim " } else { "" }, self.name, self.face_said(sk))
    }

    /// The face as the document names it, `plate.body.far`, or the set of faces it is given by.
    pub fn face_said(&self, sk: &super::Sketch) -> String {
        crate::vocab::face_said(&self.face_key(sk))
    }

    /// The face's path from the document, a file's face by its key.
    pub fn face_key(&self, sk: &super::Sketch) -> String {
        self.face.key(sk)
    }
}

impl super::Sketch {
    /// **The curves that lie on solid `i`'s faces**: each a statement of the document puts there
    /// (`c in body.far`), in the order stated, and none that is only claimed to or that happens
    /// to.  **A body made of another alone is that body** (`flat := solid(blank)`, nothing done to it),
    /// so what is marked on the one is on the other.  The one question every output that writes a part
    /// with what is marked on it asks.
    pub fn marks_on(&self, i: usize) -> impl Iterator<Item = &OnFace> {
        let same: Vec<usize> = std::iter::successors(Some(i), |&i| self.made_of_alone(i))
            .take(self.solids.len()).collect();
        self.on_faces.iter().filter(move |m| !m.claim && same.contains(&(m.face.solid as usize)))
    }

    /// The solid that solid `i` is made of, where it is that one and nothing is done to it.
    fn made_of_alone(&self, i: usize) -> Option<usize> {
        match &self.solids.get(i)?.def {
            super::SolidDef::Body { stock, on, through, bound }
                if on.is_empty() && through.is_empty() && bound.is_empty() => Some(*stock as usize),
            _ => None,
        }
    }
}

// Object file schema.
crate::record!(OnFace { curve, name, face, claim, stmt });
