//! What a boundary read from a file must be to be a solid's (`crate::sound`, where the rules are),
//! said as the file's own refusal: against the uncertainty the file states, and by the entity that
//! witnesses it.
use super::context::Context;
use super::{Given,Refusal,Why};
use crate::sound;
use crate::topo::Brep;

pub use crate::sound::LOOSE;

/// A boundary that is no solid's: why, the face or the edge of it that witnesses it (by its
/// index in the `Brep`), and what there is to say.
#[derive(Clone,Debug,PartialEq)]
pub struct Unsound { pub why: Why,pub face: Option<usize>,pub edge: Option<usize>,pub msg: String }

impl Unsound {
    /// The refusal of the file this is, its witness the entity `given` read that face or edge
    /// from.
    pub fn refusal(&self,given: &Given) -> Refusal {
        let entity = self.face.and_then(|f| given.faces.get(f)).or(self.edge.and_then(|e| given.edges.get(e))).copied().filter(|&e| e != 0);
        Refusal::new(self.why,entity.or(Some(given.entity)),self.msg.clone())
    }
}

impl From<sound::Unsound> for Unsound {
    fn from(u: sound::Unsound) -> Unsound { Unsound {why:Why::of(u.kind),face:u.face,edge:u.edge,msg:u.msg} }
}

/// A boundary that is no solid's, as the kernel's error: its kind as its file's refusal says it
/// (`Refusal`'s), about the face and the edge that witness it.
impl From<Unsound> for crate::KernelError {
    fn from(u: Unsound) -> crate::KernelError { sound::Unsound {kind:u.why.kind(),face:u.face,edge:u.edge,msg:u.msg}.into() }
}

/// Whether `b`, read in `context`, is a solid's boundary.
pub fn sound(b: &Brep,context: &Context) -> Result<(),Unsound> { sound_nesting(b,context).map(|_| ()) }

/// Like [`sound`], returning the verified shell nesting so callers can certify `Brep::shells`
/// without re-running geometric probes.
pub(crate) fn sound_nesting(b: &Brep,context: &Context) -> Result<crate::query::Nesting,Unsound> {
    Ok(sound::sound_nesting(b,context.uncertainty)?)
}
