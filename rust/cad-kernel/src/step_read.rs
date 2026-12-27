//! A STEP file read into the solids it gives (#993, stage 1): AP203, AP214 and AP242's advanced
//! B-rep, each face on the surface the file gives it and each edge on its curve, nothing
//! refitted. **Read correctly or refused, never read wrong**: what the reader does not read — an
//! entity it has no geometry for, a shell that does not close, a face whose bounds cross — is a
//! `Refusal` naming the entity (`Refusal::entity`, the file's own `#n`), and no solid is returned
//! beside it. The file's units and its stated uncertainty are read (`context`), never assumed:
//! the solid is in millimetres and radians whatever the file measures in. A tolerance is
//! *measured* (`topo::Brep::measure_tolerances`: how far each edge's curve stands from its
//! faces' surfaces and its ends from its vertices), never taken from the file's bookkeeping and
//! never widened to make a check pass.
//!
//! The parts: `step_file` is the text's syntax; `context` finds the solids a file represents,
//! each with its units and uncertainty; `geometry` reads a curve or a surface; `topology` walks a
//! solid from its shells down into a `Brep`; `sound` holds the result to what a solid's boundary
//! must be, beyond `Brep::check`.
pub mod context;
pub mod geometry;
pub mod topology;
pub mod sound;

use super::topo::Brep;
use super::{KernelError,Kind};

/// Why a file was not read.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Why {
    /// The text is no STEP file, or an entity of it does not say what its kind must (a parameter
    /// missing or of another type, a reference to an entity of the wrong kind).
    Malformed,
    /// An entity, a unit or a structure the reader does not read yet: the file may be a good one.
    Unsupported,
    /// The file represents no solid.
    Empty,
    /// A shell that does not close (`Kind::Open`).
    Open,
    /// A boundary that is no manifold (`Kind::NotManifold`).
    NotManifold,
    /// A boundary that closes and is no solid's: a face whose bounds cross or turn the wrong way,
    /// a shell inside out, an edge off its face farther than the reader accepts.
    Unsound,
}

impl Why {
    /// The kernel's kind of a refusal for this reason: a shell open `Open`, no manifold
    /// `NotManifold`, unread `Refused`, the rest `Failed` — and back, a kind the check gives.
    pub(crate) fn kind(self) -> Kind {
        match self { Why::Open => Kind::Open,Why::NotManifold => Kind::NotManifold,Why::Unsupported => Kind::Refused,
            Why::Malformed | Why::Empty | Why::Unsound => Kind::Failed }
    }
    pub(crate) fn of(kind: Kind) -> Why { match kind { Kind::Open => Why::Open,Kind::NotManifold => Why::NotManifold,_ => Why::Unsound } }
}

/// A file refused: why, the entity that witnesses it (the file's `#n`; none where the witness is
/// the file itself, as a text that does not parse), and what there is to say.
#[derive(Clone,Debug,PartialEq)]
pub struct Refusal { pub why: Why,pub entity: Option<u32>,pub msg: String }

impl Refusal {
    pub fn new(why: Why,entity: Option<u32>,msg: impl Into<String>) -> Refusal { Refusal {why,entity,msg:msg.into()} }
    /// `#entity` does not say what its kind must.
    pub(crate) fn malformed(entity: u32,msg: impl Into<String>) -> Refusal { Refusal::new(Why::Malformed,Some(entity),msg) }
    /// `#entity` is something the reader does not read yet.
    pub(crate) fn unsupported(entity: u32,msg: impl Into<String>) -> Refusal { Refusal::new(Why::Unsupported,Some(entity),msg) }
}

impl std::fmt::Display for Refusal {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self.entity { Some(e) => write!(f,"#{e}: {}",self.msg),None => f.write_str(&self.msg) }
    }
}

impl std::error::Error for Refusal {}

impl From<Refusal> for KernelError {
    fn from(r: Refusal) -> KernelError {
        let e = KernelError::new(r.why.kind(),r.to_string());
        match r.entity { Some(n) => e.of(crate::About::Entity(n)),None => e }
    }
}

/// A solid a file gives: its boundary in millimetres and radians, and where each part of it came
/// from.
#[derive(Clone,Debug)]
pub struct Given {
    /// Its product's name, as the file says it (empty where it says none).
    pub name: String,
    /// The solid's entity (a `MANIFOLD_SOLID_BREP` or a `BREP_WITH_VOIDS`).
    pub entity: u32,
    pub brep: Brep,
    /// The units and uncertainty of the representation it was read from.
    pub context: context::Context,
    /// The entity each face, edge and vertex of `brep` was read from, by its index there; 0 for
    /// one the file does not write and the reader laid (a pole's degenerate edge).
    pub faces: Vec<u32>,
    pub edges: Vec<u32>,
    pub vertices: Vec<u32>,
}

/// What a file gives: its solids (`read`), and what it holds beside them that the reader does not
/// give as a solid — a surface model, a wireframe, construction geometry, tessellated geometry,
/// annotation — each by its entity (`context::Beside`), so that a caller can say what was left.
#[derive(Clone,Debug)]
pub struct Reading { pub solids: Vec<Given>,pub beside: Vec<Beside> }

pub(crate) use context::Beside;

/// Every solid `text` gives, in the file's order, each in its product's space; refused where any
/// of them is, or where there is none.
pub fn read(text: &str) -> Result<Vec<Given>,Refusal> { reading(text).map(|r| r.solids) }

/// Every solid `text` gives (`read`), and what the file holds beside them. A solid its product's
/// shape places (a mapped item, a representation relationship with a transformation) is read in
/// its own representation's context and moved by that rigid motion, exactly (`Brep::moved`).
pub fn reading(text: &str) -> Result<Reading,Refusal> {
    let file = context::parse(text)?;
    let shapes = context::shapes(&file)?;
    if shapes.solids.is_empty() { return Err(Refusal::new(Why::Empty,None,"the file represents no solid")) }
    let solids = shapes.solids.into_iter().map(|f| {
        let placed = f.placed;
        let mut given = topology::sound_solid(&file,&f)?;
        if let Some(p) = placed { given.brep = given.brep.moved(&p.motion); }
        Ok(given)
    }).collect::<Result<_,_>>()?;
    Ok(Reading {solids,beside:shapes.beside})
}

/// **An assembly read** (#1056): each solid the file gives once, in its own representation's space,
/// and each place its product structure stands one.
#[derive(Clone,Debug)]
pub struct Assembly { pub parts: Vec<Given>,pub components: Vec<Component>,pub beside: Vec<Beside> }

/// A solid of an assembly where it stands: which (of `Assembly::parts`), what the assembly calls it
/// (`wheel.hub`, the uses it is within before it), those uses one by one from the root down to its
/// own (none for a solid of the root's own shape), and the motion, in millimetres, standing it in
/// the assembly's space.  Two of one name are told apart by their uses' entities.
#[derive(Clone,Debug,PartialEq)]
pub struct Component { pub part: usize,pub name: String,pub uses: Vec<Occurrence>,pub motion: super::geom::Rigid }

/// A use of a product in an assembly: its `NEXT_ASSEMBLY_USAGE_OCCURRENCE`, and what it is called
/// there, without the names of the uses it is within.
#[derive(Clone,Debug,PartialEq)]
pub struct Occurrence { pub entity: u32,pub name: String }

/// `text` read as an assembly (`context::structure`), a file of one product an assembly of its own
/// solids; refused where `read` would refuse a solid, or where the structure does not say where one
/// stands.
pub fn assembly(text: &str) -> Result<Assembly,Refusal> {
    let file = context::parse(text)?;
    let s = context::structure(&file)?;
    if s.solids.is_empty() { return Err(Refusal::new(Why::Empty,None,"the file represents no solid")) }
    let parts = crate::util::par::indices(s.solids.len(),|k| topology::sound_solid(&file,&s.solids[k])).into_iter().collect::<Result<_,_>>()?;
    let components = s.stands.into_iter().map(|c| Component {part:c.solid,name:c.name,uses:c.uses,motion:c.motion}).collect();
    Ok(Assembly {parts,components,beside:s.beside})
}
