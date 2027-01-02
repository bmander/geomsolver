//! **Typed face provenance** (#1081): a face's structured origin ([`FaceOrigin`], its solid key
//! and its own face name, with no embedded `'\u{1}'` separator) and the per-face derivation
//! history ([`FaceSource`]) carried across Booleans, rounds and offsets.
use std::fmt;
use super::FaceId;

/// **A face's origin by name** (#1081): the solid key (primitive or placed route, e.g. `"pocket"`
/// or `"placed.bore"`) and the face's own name within that solid (e.g. `"near"`, `"wall"`).
///
/// Replaces the `'\u{1}'`-joined string (`NAMED`) so solid keys and face names are always distinct
/// fields and no control character ever appears in a face's name.
///
/// **A face on the boundary of several solids answers to every one's name** (#1930): `solid` and `face`
/// are the one it is written under where a face has one name (a STEP file's), and `others` the rest.
#[derive(Clone,Debug,Default,PartialEq,Eq,PartialOrd,Ord,Hash)]
pub struct FaceOrigin {
    /// The solid key this face belongs to (empty for an unattributed primitive face).
    pub solid: String,
    /// The face's own name within its solid (empty when the solid alone names the face).
    pub face: String,
    /// Its names in the other solids it lies on the boundary of, in order, each once and with none
    /// of its own.
    also: Vec<FaceOrigin>,
}

impl FaceOrigin {
    /// An empty, unnamed face origin.
    pub const fn empty() -> FaceOrigin { FaceOrigin {solid:String::new(),face:String::new(),also:Vec::new()} }

    /// An unattributed primitive face's own name (`solid` empty, `face` set).
    pub fn face(name: impl Into<String>) -> FaceOrigin {
        FaceOrigin {solid:String::new(),face:name.into(),also:Vec::new()}
    }

    /// A face attributed under solid key `solid` with its own name `face`.
    pub fn under(solid: impl Into<String>,face: impl Into<String>) -> FaceOrigin {
        FaceOrigin {solid:solid.into(),face:face.into(),also:Vec::new()}
    }

    /// Whether both `solid` and `face` are empty.
    #[inline]
    pub fn is_empty(&self) -> bool { self.solid.is_empty() && self.face.is_empty() }

    /// The two halves `(solid_or_whole, face)`: when `solid` is non-empty, `(&self.solid,
    /// &self.face)`; when `solid` is empty, `(&self.face, "")`.
    #[inline]
    pub fn parts(&self) -> (&str,&str) {
        if self.solid.is_empty() { (&self.face,"") } else { (&self.solid,&self.face) }
    }

    /// The face's own name when non-empty, otherwise its solid key.
    #[inline]
    pub fn own(&self) -> &str {
        if self.face.is_empty() { &self.solid } else { &self.face }
    }

    /// The solid key and face name joined by `'.'` where both are non-empty, or whichever half is
    /// non-empty (e.g. `"mill.bottom"`, `"wall"`, `"pocket"`, or `""`).
    pub fn joined(&self) -> String {
        match (self.solid.is_empty(),self.face.is_empty()) {
            (true,_) => self.face.clone(),
            (false,true) => self.solid.clone(),
            (false,false) => format!("{}.{}",self.solid,self.face),
        }
    }

    /// Attribute this face under solid key `key`: if `solid` was empty, moves it under `key`
    /// keeping `face`; if `solid` was already set, replaces `solid` with `key`.
    pub fn place_under(&mut self,key: impl Into<String>) {
        self.solid = key.into();
    }

    /// This face attributed under solid key `key` by each name it answers to (`place_under`): a face of
    /// a tool two solids share is, where a cut places the tool, a face of both there too.
    pub(crate) fn place_each_under(&mut self,key: &str) { self.rewrite(|n| n.place_under(key)) }

    /// Its names in the other solids it lies on the boundary of, none of them this one.
    pub fn others(&self) -> &[FaceOrigin] { &self.also }

    /// Whether `other` is this name, whatever other names either face answers to.
    pub(crate) fn is(&self,other: &FaceOrigin) -> bool { self.solid == other.solid && self.face == other.face }

    /// This face answering to each name `other` does as well as to its own. A name under no solid is
    /// left out: it says nothing of whose face it is.
    pub fn answer_to(&mut self,other: &FaceOrigin) {
        for n in std::iter::once(other).chain(&other.also) {
            if n.solid.is_empty() || self.is(n) { continue }
            let n = FaceOrigin::under(n.solid.clone(),n.face.clone());
            if let Err(at) = self.also.binary_search(&n) { self.also.insert(at,n); }
        }
    }

    /// The names both this face and `other` answer to, this one's own first where it is one.
    pub(crate) fn in_common(&self,other: &FaceOrigin) -> FaceOrigin {
        let names = |f: &FaceOrigin| -> Vec<FaceOrigin> {
            std::iter::once(f).chain(&f.also).map(|n| FaceOrigin::under(n.solid.clone(),n.face.clone())).collect()
        };
        let theirs = names(other);
        let mut both = names(self).into_iter().filter(|n| theirs.contains(n));
        let Some(mut out) = both.next() else { return FaceOrigin::empty() };
        for n in both { out.answer_to(&n) }
        out
    }

    /// Each name it answers to rewritten by `f`, those `f` makes one held once.
    pub(crate) fn rewrite(&mut self,mut f: impl FnMut(&mut FaceOrigin)) {
        let also = std::mem::take(&mut self.also);
        f(self);
        for mut n in also { f(&mut n); self.answer_to(&n); }
    }

    /// Whether this is the unattributed name `other` (`FaceOrigin::from(other)`): its solid half
    /// empty and its own name `other`. A name under a solid equals no string — its dotted join
    /// (`joined`) is ambiguous where a key holds a dot (`placed.bore` and `wall`, or `placed` and
    /// `bore.wall`) — so it is compared as a `FaceOrigin`, or by its halves.
    pub fn eq_str(&self,other: &str) -> bool { self.solid.is_empty() && self.face == other }
}

impl fmt::Display for FaceOrigin {
    fn fmt(&self,f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match (self.solid.is_empty(),self.face.is_empty()) {
            (true,_) => f.write_str(&self.face),
            (false,true) => f.write_str(&self.solid),
            (false,false) => write!(f,"{}.{}",self.solid,self.face),
        }
    }
}

impl From<String> for FaceOrigin {
    fn from(s: String) -> FaceOrigin { FaceOrigin::face(s) }
}

impl From<&str> for FaceOrigin {
    fn from(s: &str) -> FaceOrigin { FaceOrigin::face(s) }
}

/// `eq_str`: an unattributed name only.
impl PartialEq<str> for FaceOrigin {
    fn eq(&self,other: &str) -> bool { self.eq_str(other) }
}

impl PartialEq<&str> for FaceOrigin {
    fn eq(&self,other: &&str) -> bool { self.eq_str(other) }
}

impl PartialEq<String> for FaceOrigin {
    fn eq(&self,other: &String) -> bool { self.eq_str(other.as_str()) }
}

/// **Where a face in a resulting [`super::Brep`] came from** (#1081): one provenance channel
/// carried by Booleans, rounds and offsets in place of ad-hoc side tables (a draft's and a
/// defeature's results record none yet: `Brep::history` is empty there).
#[derive(Clone,Debug,PartialEq,Eq,Hash)]
pub enum FaceSource {
    /// Built directly as a primitive face (no parent solid).
    Primitive,
    /// Carried (whole or split) from operand `operand`'s face `face`.
    From { operand: usize,face: FaceId },
    /// Merged from two coincident operand faces (e.g. a Boolean piece on both operands).
    Coincident { a: (usize,FaceId),b: (usize,FaceId) },
    /// Generated along an edge or corner between `parents` (e.g. a round, chamfer, or offset wall).
    Generated { parents: Vec<FaceId> },
    /// Offset from `face` of the input solid (`grown`, `shrunk`, `shelled`, `thickened`).
    Offset { face: FaceId,reversed: bool },
}

impl FaceSource {
    /// Primary `(operand, face)` key used by Boolean healing to identify pieces of one operand face.
    pub(crate) fn origin_key(&self) -> Option<(usize,FaceId)> {
        match *self {
            FaceSource::From {operand,face} => Some((operand,face)),
            FaceSource::Coincident {a,..} => Some(a),
            _ => None,
        }
    }
}
