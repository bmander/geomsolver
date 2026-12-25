//! **The kernel's one error** (#1080): every refusal in the crate, from the innermost search to the
//! door, is a [`KernelError`] — what kind it is, what it says, a witness where there is one (a
//! point, a parameter, the box a search could not settle), what it is about by id (a face, an edge,
//! an entity of a file, a node of the recipe) and the phase it stopped in.  A typed refusal kept
//! where a caller matches on it (`query::Refusal`, `ssi::Shallow`, `swept::closed::Unbuilt`,
//! `step_read::Refusal`, …) converts into it keeping its witness; nothing converts a bare string
//! into it, so the compiler refuses one as an error.
//!
//! Said, an error is its message alone, word for word as the solver and `solventc` print it: the
//! kind, the witness, what it is about and the phase are for a caller to act on, never part of the
//! words, and a caller never matches the words.

/// What a kernel error is, where a caller acts on it rather than only saying it. More kinds may
/// come, so a match on it outside the crate has an arm for the rest.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
#[non_exhaustive]
pub enum Kind {
    /// A boundary that is no manifold: an edge used as often along as against, more than once
    /// (`topo::Brep::check`), as where two pieces of material touch along it.
    NotManifold,
    /// A boundary that does not close: an edge used more often one way than the other, or by no
    /// face (`topo::Brep::check`), where a face is missing — never what two bodies touching leave, so
    /// the kernel's own failure.
    Open,
    /// A recipe of another kind than a route builds (`recipe::Recipe::meridian`,
    /// `section::Sectioned`), or a sweep refused by its road: its caller builds it another way.
    Refused,
    /// A search that proved nothing (#814): where a curve meets a surface not proved
    /// (`query::Refusal`), a box a root search could not settle (`util::isolate::GaveUp`), a march
    /// between two surfaces nearly touching (`ssi::Shallow`). Never a guess in its place; its
    /// witness says where.
    Unproved,
    /// A build that went past its budget (`util::meter`): counted in steps, so the same build is
    /// stopped the same way every time, and nothing more is read of it.
    Stopped,
    /// **No such shape exists**: what was asked for is shown not to be there at all, as a round whose
    /// ball is wider than the wall it would stand in. Only where that is shown: a shape this kernel
    /// has not learnt to build, or could not finish, is `Failed`.
    Impossible,
    /// Anything else this kernel could not do.
    Failed,
}

/// **Where a refusal is witnessed**: a point of space, a parameter, a point of a surface's
/// parameters, or a box (each unknown's stretch) a search could not settle.
#[derive(Clone,Debug,PartialEq)]
pub enum Witness {
    /// A point in space.
    Point([f64;3]),
    /// A parameter: of a curve, of a motion's roll.
    Param(f64),
    /// A point of a surface's parameters.
    Uv([f64;2]),
    /// A box: each unknown's stretch, the curve's parameter first where there is one.
    Box(Vec<[f64;2]>),
}

/// **What a refusal is about**, by id: a face, an edge or a vertex of the B-rep the refusing step
/// read (its index there), an entity of a file (its `#n`), a node of the recipe (its id).
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum About { Face(usize),Edge(usize),Vertex(usize),Entity(u32),Node(i64) }

/// **An error of this kernel**: what kind it is, what it says, where it is witnessed, what it is
/// about and the phase it stopped in. Said, it is its message alone, and a caller wanting a
/// `String` takes that (`From`). Made by `new`, `failed` or `refused`, so it may come to say more.
#[derive(Clone,PartialEq)]
#[non_exhaustive]
pub struct KernelError {
    pub kind: Kind,
    pub msg: String,
    /// Where it is witnessed, where there is a place: the innermost refusal's.
    pub witness: Option<Witness>,
    /// What it is about, innermost first.
    pub about: Vec<About>,
    /// The phase or step it stopped in (`"arrangement"`, `"selection"`, a stage of a sweep): the
    /// innermost one named.
    pub phase: Option<&'static str>,
}

impl KernelError {
    pub fn new(kind: Kind,msg: impl Into<String>) -> KernelError {
        KernelError {kind,msg:msg.into(),witness:None,about:Vec::new(),phase:None}
    }
    /// Anything else this kernel could not do (`Kind::Failed`), saying `msg`.
    pub fn failed(msg: impl Into<String>) -> KernelError { KernelError::new(Kind::Failed,msg) }
    /// Of another kind than the route asked builds (`Kind::Refused`), saying `msg`.
    pub fn refused(msg: impl Into<String>) -> KernelError { KernelError::new(Kind::Refused,msg) }
    /// The same error of kind `kind`, everything else kept.
    pub(crate) fn being(self,kind: Kind) -> KernelError { KernelError {kind,..self} }
    /// The same error saying `f` of what it said, everything else kept.
    pub fn saying(self,f: impl FnOnce(&str) -> String) -> KernelError { KernelError {msg:f(&self.msg),..self} }
    /// The same error witnessed at `w`, unless an inner refusal named a witness already.
    pub fn at(mut self,w: Witness) -> KernelError {
        if self.witness.is_none() { self.witness = Some(w) }
        self
    }
    /// The same error about `a` as well (after what an inner refusal named).
    pub fn of(mut self,a: About) -> KernelError {
        if !self.about.contains(&a) { self.about.push(a) }
        self
    }
    /// The same error stopped in `phase`, unless an inner refusal named its phase already.
    pub fn during(mut self,phase: &'static str) -> KernelError {
        if self.phase.is_none() { self.phase = Some(phase) }
        self
    }
}

impl std::fmt::Display for KernelError {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result { f.write_str(&self.msg) }
}

/// Written out (`{:?}`), its kind and its words as before #1080 (`KernelError { kind: Failed, msg:
/// "…" }`), so a message that writes an error out says what it said; the witness, what it is about
/// and the phase are read from the fields.
impl std::fmt::Debug for KernelError {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.debug_struct("KernelError").field("kind",&self.kind).field("msg",&self.msg).finish()
    }
}

impl std::error::Error for KernelError {}

impl From<KernelError> for String { fn from(e: KernelError) -> String { e.msg } }
