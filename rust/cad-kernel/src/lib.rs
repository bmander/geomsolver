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
#[doc(hidden)] pub mod error;
#[doc(hidden)] pub mod geom;
#[doc(hidden)] pub mod blend;
#[doc(hidden)] pub mod affine;
mod nearest;
#[doc(hidden)] pub mod mesh;
#[doc(hidden)] pub mod facets;
#[doc(hidden)] pub mod apart;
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
#[doc(hidden)] pub mod bearing;
#[doc(hidden)] pub mod enclose;
#[doc(hidden)] pub mod ssi;
mod creased;
#[doc(hidden)] pub mod recipe;
#[doc(hidden)] pub mod graph;
#[doc(hidden)] pub mod json;
#[doc(hidden)] pub mod pattern;
#[doc(hidden)] pub mod planar;
#[doc(hidden)] pub mod corners;
#[doc(hidden)] pub mod plane2;
#[doc(hidden)] pub mod section;
#[doc(hidden)] pub mod analytical;
#[doc(hidden)] pub mod fillet;
#[doc(hidden)] pub mod rounds;
#[doc(hidden)] pub mod spill;
#[doc(hidden)] pub mod family;
#[doc(hidden)] pub mod trajectory;
#[doc(hidden)] pub mod contact;
#[doc(hidden)] pub mod cubic;
#[doc(hidden)] pub mod jets;
#[doc(hidden)] pub mod swept;
#[doc(hidden)] pub mod canal;
#[doc(hidden)] pub mod offset;
#[doc(hidden)] pub mod defeature;
#[doc(hidden)] pub mod taken_out;
#[doc(hidden)] pub mod sound;
#[doc(hidden)] pub mod draft;
#[doc(hidden)] pub mod turned;
#[doc(hidden)] pub mod slid;
#[doc(hidden)] pub mod trochoid;
#[doc(hidden)] pub mod chained;
pub(crate) mod drafts;
pub(crate) mod parallel;
pub(crate) mod plane_parallel;
pub(crate) mod traced;
pub(crate) mod near_axis;
#[doc(hidden)] pub mod zero_set;


// ---- The public surface (#1078): what a stranger builds on, named from the root ----------------
// A line added here is a public item added; `api.txt` lists them all, and CI holds the two equal.

// the one error, from the innermost refusal to the door (#1080)
#[doc(inline)] pub use error::{About,KernelError,Kind,Witness};
// what a caller sets for the kernel's work, passed in (#1082)
#[doc(inline)] pub use util::context::{Context,Counts,Say};
#[doc(inline)] pub use tolerant::Tol;
// the B-rep and its parts
#[doc(inline)] pub use topo::{Brep,Coedge,Edge,EdgeCurve,EdgeId,EdgeUse,Editor,Face,FaceId,FaceOrigin,FaceSource,Lump,Pcurve,Shell,ShellId,Vertex,VertexId};
#[doc(inline)] pub use analytical::{compile_sections,RadialSection,RadialSolid};
// geometry: frames, motions, surfaces and curves, splines, affine images
#[doc(inline)] pub use geom::{tolerance,tolerance_over,Box3,Carry,Curve,CurveDefinition,Defined,DefinedSurface,Frame,Rigid,Same,Surface,
    SurfaceDefinition,V};
#[doc(inline)] pub use nurbs::{arc,coons,interpolate,interpolate_net,BSpline,Net,Parametrization};
#[doc(inline)] pub use affine::Affine;
// solids built from profiles and by their numbers
#[doc(inline)] pub use build::{ball_section,block,canal,capped,cone,cut_before,disc,drafted,
    ellipsoid,face,grid_sheet,hull,hull_of_circles,kept,kept_by_solid,lofted,offset as offset_profile,
    prism,revolve,screwed,sheet,sphere,square,torus,tube,Profile,ProfileEdge};
#[doc(inline)] pub use family::{Run,Sheet,Stations,Wall,NODES};
#[doc(inline)] pub use build::family::family;
#[doc(inline)] pub use recipe::FamilyWall;
// Booleans, sewing and local edits
#[doc(inline)] pub use boolean::{combined_known,glued,split,Known,Op};
#[doc(inline)] pub use sew::sewn;
#[doc(inline)] pub use defeature::deleted;
#[doc(inline)] pub use taken_out::taken_out;
// rounds and chamfers
#[doc(inline)] pub use rounds::rounded;
#[doc(inline)] pub use fillet::{corner,corner_at,flat_along,flat_chord_along,joined,roll,roll_varying_creased,Corner,Rolled};
// offsets: grown, shrunk, shelled, thickened
#[doc(inline)] pub use offset::{grown,normal_sweep,sheet_of,shelled,shrunk,thickened,Join,Side};
// measures, queries and the mesh
#[doc(inline)] pub use props::{area,volume};
#[doc(inline)] pub use query::{Distances,Feature,Located,Nearest,Place};
#[doc(inline)] pub use mesh::{mesh,mesh_faces,Mesh};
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
///
/// For a full cubic Bézier translation along a coordinate axis, [sweep](sweeps::sweep)
/// and [closed](sweeps::closed) can build complete spheres and rings with
/// aligned polar axes directly from circular trim cycles. This requires
/// strictly monotone controls and zero rotation. The kernel checks the
/// selected shell and its geometry error before returning it. Inconclusive
/// cases continue through the existing solvers. A proved nonmanifold
/// contact is refused.
///
/// For a polyhedral tool under a general rigid motion, both
/// [sweep](sweeps::sweep) and [closed](sweeps::closed) automatically
/// build and trim ruled sheets. A failed trim can retry the same poses
/// in reverse for relative twists and split a sheet at a detected fold.
/// The retries share the original work budget and validation checks.
///
/// For a convex polyhedron, sharp or uniformly rounded, the automatic
/// builder tries analytical contact faces under two relative turns.
/// It checks that each facet keeps its velocity sign and that no other
/// pose can cover a contact. Rounded boxes also support selected
/// self-contacts. [RoundedEnvelope](sweeps::RoundedEnvelope) evaluates
/// the sections of a rounded box independently of the built solid.
///
/// For relative rotations, an uncut thread can use [BandSweep](sweeps::BandSweep)
/// to fit long spline faces from circular orbit intervals. If that fails,
/// the kernel can try a grid of smaller patches, also available for a
/// whole torus. Both fits require a suitable length tolerance and pass
/// sampled boundary residual and membership checks before acceptance.
/// Sharp details within the tolerance can round off. Tighter tolerances
/// can bypass the fit entirely. [fitted](sweeps::fitted) and
/// [fitted_cut](sweeps::fitted_cut) set section spacing explicitly.
pub mod sweeps {
    #[doc(inline)] pub use crate::contact::ruled::RulingContacts;
    #[doc(inline)] pub use crate::swept::{RoundedEnvelope,RoundedPanel,RoundedProfile,RoundedCrossing,RoundedTrim,RoundedPoint,RoundedSection};
    #[doc(inline)] pub use crate::swept::member::band::orbit::{BandSweep,OrbitArc,OrbitEnd,Generator,OrbitWall};
    #[doc(inline)] pub use crate::swept::envelope::{sweep_surface,ContactSheet,EnvelopePoint,SurfaceSweep,GlobalTrim,TrimCell,Visibility};
    #[doc(inline)] pub use crate::graph::{cut_from,sweep};
    #[doc(inline)] pub use crate::swept::fitted::{fitted,fitted_cut};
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

/// The context says its Booleans (`Say::Booleans`, `SOLVENT_BREP_DEBUG` where the caller reads its
/// environment): the kernel narrates its Booleans and traces.
pub(crate) fn debug() -> bool { crate::util::context::says(crate::util::context::Say::Booleans) }

/// The context says its times (`Say::Time`, `SOLVENT_BREP_TIME`): the kernel times its slow Boolean
/// steps.
pub(crate) fn timing() -> bool { crate::util::context::says(crate::util::context::Say::Time) }
