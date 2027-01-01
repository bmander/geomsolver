//! **Two faces of two solids claimed to touch** (#1895, §9.8): `claim ring.back touches
//! shaft.shoulder`.  They lie on one surface, face opposite ways and share area.  Nothing holds
//! them there: it is read off the exact faces once the drawing is solved (`solid::touching`).

use super::FaceRef;

/// Two faces claimed to touch.
#[derive(Clone, Debug)]
pub struct FaceTouch {
    pub a: FaceRef,
    pub b: FaceRef,
    pub stmt: u32,
}

impl FaceTouch {
    /// What is claimed, in the document's words: `claim ring.back touches shaft.shoulder`.
    pub fn text(&self, sk: &super::Sketch) -> String {
        let [a, b] = [&self.a, &self.b].map(|f| crate::vocab::face_said(&f.key(sk)));
        format!("claim {a} touches {b}")
    }
}

impl FaceRef {
    /// The face's path from the document, a file's face by its key.
    pub fn key(&self, sk: &super::Sketch) -> String {
        self.path.said(&sk.solid_name(self.solid as usize))
    }
}

// Object file schema.
crate::record!(FaceTouch { a, b, stmt });
