//! **Whether two faces of two solids touch, read off their exact faces** (#1895,
//! `model::FaceTouch`): the solids' boundaries put in one frame, in millimetres, and the kernel's
//! reading of the two faces there (`brep::bearing`) brought back to the drawing.

use super::faces::BodyFaces;
use crate::brep::bearing::{bearing, Bearing};
pub use crate::brep::bearing::How;
use crate::brep::geom::{tolerance, Rigid};
use crate::brep::topo::Brep;
use crate::clear::CONTACT;
use crate::model::{FaceRef, FaceTouch, Sketch};
use crate::space::{add, scale, sub};
use std::borrow::Cow;

type V = [f64; 3];

/// What two faces claimed to touch come to, in model units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Touch {
    /// They touch over `area`, known to `within`: at least that where not `whole`, a patch of one
    /// lying on a surface the area on which is not read.
    Over { area: f64, within: f64, whole: bool },
    /// They do not: how they stand, how far apart, and where — a point of each, the nearest found.
    Off { how: How, gap: f64, at: [V; 2] },
}

/// What reading one of `Sketch::face_touches` came to.
#[derive(Clone, Debug)]
pub struct TouchVerdict {
    pub on: FaceTouch,
    /// The claim as the document words it.
    pub text: String,
    /// The two faces as it names them.
    pub faces: [String; 2],
    /// What was read, or why it could not be.
    pub read: Result<Touch, String>,
}

impl TouchVerdict {
    /// Whether the two touch; `None` where that could not be read.
    pub fn holds(&self) -> Option<bool> {
        self.read.as_ref().ok().map(|t| matches!(t, Touch::Over { .. }))
    }
}

/// Every two faces claimed to touch, read where the drawing stands, in the order claimed.
pub fn judge(sk: &Sketch) -> Vec<TouchVerdict> {
    if sk.face_touches.is_empty() {
        return Vec::new();
    }
    let _holding = sk.caches.held.open();
    let stands = crate::diagnose::current_pose(sk);
    sk.face_touches.iter().map(|t| verdict(sk, t, &stands)).collect()
}

/// One of them, where the drawing stands — undecided where that is no pose of it (`stands`).
pub fn verdict(sk: &Sketch, t: &FaceTouch, stands: &Result<(), String>) -> TouchVerdict {
    let read = if crate::solid::EVALUATES { stands.clone().and_then(|()| read(sk, t)) } else {
        Err(crate::solid::UNEVALUATED.into())
    };
    TouchVerdict {
        on: t.clone(), text: t.text(sk),
        faces: [&t.a, &t.b].map(|f| crate::vocab::face_said(&f.key(sk))), read,
    }
}

/// A face's patches on its solid's exact boundary: the boundary, millimetres to the model unit,
/// and where it stands in the world.
struct Patches {
    body: std::sync::Arc<BodyFaces>,
    faces: Vec<usize>,
    mirror: Option<super::Rigid>,
}

impl Patches {
    fn of(sk: &Sketch, f: &FaceRef) -> Result<Patches, String> {
        let body = BodyFaces::whole(sk, f.solid as usize)?;
        let faces = body.faces(f);
        if faces.is_empty() {
            return Err(format!("there is no {} left: what the solid is made of leaves none of \
                                it", crate::vocab::face_quoted(&f.key(sk))));
        }
        // a mirrored solid's boundary is read where its body was solved (`Sketch::exact_preimage`)
        Ok(Patches { body, faces, mirror: sk.mirror_of(f.solid as usize) })
    }

    /// Where the point its boundary is written about stands in the world.
    fn origin(&self) -> V {
        let o = self.body.brep().2;
        self.mirror.as_ref().map_or(o, |m| m.point(o))
    }

    /// Its boundary written about `o` of the world.
    fn about(&self, o: V) -> Result<Cow<'_, Brep>, String> {
        let (b, mm, _) = self.body.brep();
        let t = scale(sub(self.origin(), o), mm);
        let r = self.mirror.as_ref().map_or(Rigid::identity().r, |m| m.r);
        if self.mirror.is_none() && t == [0.0; 3] {
            return Ok(Cow::Borrowed(b));
        }
        b.placed(&Rigid { r, t }).map(Cow::Owned).map_err(|e| e.to_string())
    }
}

/// Whether faces `t.a` and `t.b` touch where the drawing stands; `Err` where that is not decided —
/// a body does not build exactly, a face is none of it, or it lies on a surface that is not read.
pub fn read(sk: &Sketch, t: &FaceTouch) -> Result<Touch, String> {
    let (a, b) = (Patches::of(sk, &t.a)?, Patches::of(sk, &t.b)?);
    let (o, mm) = (a.origin(), a.body.brep().1);
    let (pa, pb) = (a.about(o)?, b.about(o)?);
    // two surfaces are one to the thickest film that is contact between two solids, as an
    // assembly's interference reads it, and what they share is read to the kernel's own
    // tolerance where they are one to that
    let size = pa.size().max(pb.size());
    match bearing(&pa, &a.faces, &pb, &b.faces, tolerance(size), CONTACT * size) {
        Bearing::Bears { area, within, whole } => {
            let unit = mm * mm;
            Ok(Touch::Over { area: area / unit, within: within / unit, whole })
        }
        Bearing::Off(off) => Ok(Touch::Off {
            how: off.how, gap: off.gap / mm, at: off.at.map(|p| add(scale(p, 1.0 / mm), o)),
        }),
        Bearing::Unread(why) => Err(why),
    }
}
