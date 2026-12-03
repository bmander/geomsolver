//! A boundary-representation (B-rep) solid-modelling kernel: exact analytic and NURBS faces and
//! edges with their topology, built from profiles, combined by Booleans, rounded, offset, measured
//! without meshing, meshed to a stated sag, and read and written as STEP.
//!
//! **Its public surface is what this root names** (#1078): the items re-exported below and the
//! root's namespaces [`region`], [`sweeps`], [`exchange`], [`space`] and [`plane`].  Build on those
//! paths; they stay where they are when the modules behind them move.  The modules themselves are
//! hidden from the documentation: they are the door through which geomsolver's solver and this
//! crate's own tests and probes reach its internals, by paths any release may change, and semver
//! does not hold them.  The surface is listed item by item in the crate's `api.txt`, and a release
//! that changes no line of it is a patch release.
//!
//! ```
//! use cad_kernel::{combined, disc, prism, square, volume, Op};
//!
//! // a 10 mm block with a 3 mm hole through it
//! let block = prism(&square([0., 0., 0.], [0., 0., 1.], 5.), 0., 10.)?;
//! let pin = prism(&disc([0., 0., -1.], [0., 0., 1.], 3.), 0., 12.)?;
//! let drilled = combined(&block, &pin, Op::Cut, 0.)?;
//! assert!((volume(&drilled) - (1000. - 90. * std::f64::consts::PI)).abs() < 1e-6);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! It is its own crate, depending on nothing: the solver (`gcs-solve`) re-exports it as `brep`,
//! and its numerical ground (`util`: the deterministic elementary functions, vectors, intervals,
//! roots, the dense linear algebra, JSON) as the modules it always named them by.  Nothing here
//! knows the solver or Solvent; the compiler holds that line.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments, clippy::type_complexity)]
#[doc(hidden)] pub mod util;
#[doc(hidden)] pub mod geom;
#[doc(hidden)] pub mod affine;
#[doc(hidden)] pub mod mesh;
#[doc(hidden)] pub mod nurbs;
#[doc(hidden)] pub mod topo;
#[doc(hidden)] pub mod boolean;
#[doc(hidden)] pub mod flush;
#[doc(hidden)] pub mod sliver;
#[doc(hidden)] pub mod complex;
#[doc(hidden)] pub mod meeting;
#[doc(hidden)] pub mod tolerant;
#[doc(hidden)] pub mod build;
#[doc(hidden)] pub mod sew;
#[doc(hidden)] pub mod props;
#[doc(hidden)] pub mod fit;
#[doc(hidden)] pub mod step;
#[doc(hidden)] pub mod step_check;
#[doc(hidden)] pub mod step_file;
#[doc(hidden)] pub mod step_read;
#[doc(hidden)] pub mod query;
#[doc(hidden)] pub mod enclose;
#[doc(hidden)] pub mod ssi;
#[doc(hidden)] pub mod recipe;
#[doc(hidden)] pub mod graph;
#[doc(hidden)] pub mod json;
#[doc(hidden)] pub mod pattern;
#[doc(hidden)] pub mod planar;
#[doc(hidden)] pub mod corners;
#[doc(hidden)] pub mod plane2;
#[doc(hidden)] pub mod section;
#[doc(hidden)] pub mod fillet;
#[doc(hidden)] pub mod rounds;
#[doc(hidden)] pub mod spill;
#[doc(hidden)] pub mod family;
#[doc(hidden)] pub mod trajectory;
#[doc(hidden)] pub mod contact;
#[doc(hidden)] pub mod cubic;
#[doc(hidden)] pub mod swept;
#[doc(hidden)] pub mod canal;
#[doc(hidden)] pub mod offset;
#[doc(hidden)] pub mod defeature;
#[doc(hidden)] pub mod draft;
#[doc(hidden)] pub mod turned;
#[doc(hidden)] pub mod slid;
#[doc(hidden)] pub mod trochoid;
pub(crate) mod parallel;
pub(crate) mod traced;
#[doc(hidden)] pub mod zero_set;


// ---- The public surface (#1078): what a stranger builds on, named from the root ----------------
// A line added here is a public item added; `api.txt` lists them all, and CI holds the two equal.

// the B-rep and its parts
#[doc(inline)] pub use topo::{Brep,Coedge,Edge,EdgeCurve,Face,Pcurve,Vertex};
// geometry: frames, motions, surfaces and curves, splines, affine images
#[doc(inline)] pub use geom::{tolerance,tolerance_over,Box3,Carry,Curve,Frame,Rigid,Surface,V};
#[doc(inline)] pub use nurbs::{arc,coons,interpolate,interpolate_net,BSpline,Net,Parametrization};
#[doc(inline)] pub use affine::Affine;
// solids built from profiles and by their numbers
#[doc(inline)] pub use build::{ball_section,block,canal,capped,cone,cut_before,disc,drafted,
    ellipsoid,face,grid_sheet,hull,kept,kept_by_solid,lofted,offset as offset_profile,prism,revolve,
    screwed,sheet,sphere,square,torus,tube,Profile,ProfileEdge};
#[doc(inline)] pub use family::{Run,Sheet,Stations,Wall,NODES};
#[doc(inline)] pub use build::family::family;
#[doc(inline)] pub use recipe::FamilyWall;
// Booleans, sewing and local edits
#[doc(inline)] pub use boolean::{combined_known,glued,split,Known,Op};
#[doc(inline)] pub use sew::sewn;
#[doc(inline)] pub use defeature::deleted;
// rounds and chamfers
#[doc(inline)] pub use rounds::rounded;
#[doc(inline)] pub use fillet::{corner,flat_along,joined,roll,roll_varying_creased,Rolled};
// offsets: grown, shrunk, shelled, thickened
#[doc(inline)] pub use offset::{grown,normal_sweep,sheet_of,shelled,shrunk,thickened,Join,Side};
// measures, queries and the mesh
#[doc(inline)] pub use props::{area,volume};
#[doc(inline)] pub use query::{Located,Place};
#[doc(inline)] pub use mesh::{mesh,Mesh};
// motions a sweep follows
#[doc(inline)] pub use trajectory::{Along,Guide,Motion,Pace,Path,Piece,Pieces,Pose,Screw,Stretch,
    Trajectory,Twist};
#[doc(inline)] pub use util::interval::{Error as IntervalError,Interval};
// the solid graph a program writes, and what refuses it
#[doc(inline)] pub use graph::{combined,Operand,Solid};
#[doc(inline)] pub use recipe::plan::{Mode,Refusal,Why};
#[doc(inline)] pub use swept::closed::Unbuilt;

/// **Regions of the plane**: loops of lines, arcs and conics combined by Booleans, their corners
/// rounded or chamfered, and a region read as a profile to build a solid from.
pub mod region {
    #[doc(inline)] pub use crate::planar::{boolean,Chart,Op,Region,Seg,Step};
    #[doc(inline)] pub use crate::corners::{chamfer,corners,flat,round,Carrier,Cut,Leg};
    #[doc(inline)] pub use crate::recipe::region_profile as profile;
}

/// **Solids swept by a tool under a motion**: the general sweep (a node of the solid graph), the
/// closed sweeps of a tool along a path, cut from a blank or not, and the canal a ball sweeps.
pub mod sweeps {
    #[doc(inline)] pub use crate::graph::{cut_from,sweep};
    #[doc(inline)] pub use crate::swept::closed::{closed,ring,ring_cut_from,slid};
    #[doc(inline)] pub use crate::canal::{ball,tube,Tube,Why};
}

/// **STEP files** (ISO 10303-21): a B-rep written as AP214, and the solids of an AP203, AP214 or
/// AP242 file read, or refused naming the entity at fault.
pub mod exchange {
    #[doc(inline)] pub use crate::step::{write,Fit};
    #[doc(inline)] pub use crate::step_read::{read,Given,Refusal,Why};
    #[doc(inline)] pub use crate::step_read::context::Context;
}

/// **Points and vectors in space**, `[f64; 3]`: the arithmetic every signature here speaks.
pub mod space {
    #[doc(inline)] pub use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
}

/// **Points and vectors in a plane**, `[f64; 2]`.
pub mod plane {
    #[doc(inline)] pub use crate::plane2::{add,cross,dist,dot,norm,scale,sub,unit,P};
}

use std::sync::OnceLock;

/// What a kernel error is, where a caller acts on it rather than only saying it.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Kind {
    /// A boundary that is no manifold: an edge used as often along as against, more than once
    /// (`topo::Brep::check`), as where two pieces of material touch along it.
    NotManifold,
    /// A boundary that does not close: an edge used more often one way than the other, or by no
    /// face (`topo::Brep::check`), where a face is missing — never what two bodies touching leave, so
    /// the kernel's own failure.
    Open,
    /// A recipe of another kind than a route builds (`recipe::Recipe::meridian`,
    /// `section::Sectioned`): its caller builds it another way.
    Refused,
    /// Anything else this kernel could not do.
    Failed,
}

/// An error of this kernel: what kind it is, and what it says. Said, it is its message alone, and
/// a caller wanting a `String` takes that (`From`).
#[derive(Clone,Debug,PartialEq)]
pub struct KernelError { pub kind: Kind,pub msg: String }

impl KernelError {
    pub fn new(kind: Kind,msg: impl Into<String>) -> KernelError { KernelError {kind,msg:msg.into()} }
    /// The same error saying `f` of what it said, its kind kept.
    pub(crate) fn saying(self,f: impl FnOnce(&str) -> String) -> KernelError { KernelError {msg:f(&self.msg),..self} }
}

impl std::fmt::Display for KernelError {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result { f.write_str(&self.msg) }
}

impl std::error::Error for KernelError {}

impl From<String> for KernelError { fn from(msg: String) -> KernelError { KernelError {kind:Kind::Failed,msg} } }
impl From<&str> for KernelError { fn from(msg: &str) -> KernelError { KernelError {kind:Kind::Failed,msg:msg.into()} } }
impl From<KernelError> for String { fn from(e: KernelError) -> String { e.msg } }

/// `SOLVENT_BREP_DEBUG` is set: the kernel narrates its Booleans and traces (read once).
pub(crate) fn debug() -> bool {
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("SOLVENT_BREP_DEBUG").is_some())
}

/// `SOLVENT_BREP_TIME` is set: the kernel times its slow Boolean steps (read once).
pub(crate) fn timing() -> bool {
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("SOLVENT_BREP_TIME").is_some())
}
