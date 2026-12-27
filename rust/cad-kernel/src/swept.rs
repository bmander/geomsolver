//! **What a sweep is built from, the kernel's** (#721 F2): the tool a solid is swept as, read as
//! its faces (`surface`, `tool`), from its own B-rep too (`read`, #721 F1), and what the kernel builds of it along a trajectory — a constant
//! twist's characteristic walked (`constant_twist`) and its sheet (`helical`), a generating sweep's
//! contact times (`generating`), its cutter's sections (`cutter`) and their contacts traced
//! (`trace`), a ball's tube (`canal`), each sheet fitted (`sheet`). The solver reads the tool, the blank and the motion off
//! a drawing, lowers them to these and puts what the kernel refuses into words.
pub mod surface;
pub mod flap;
pub mod tool;
pub mod constant_twist;
pub mod sheet;
pub mod helical;
pub mod generating;
pub mod envelope;
pub mod trace;
pub mod cutter;
pub mod planar;
pub mod region;
pub mod admission;
pub mod sector;
pub mod planar_cut;
pub mod extruded;
pub mod member;
pub mod cuts;
pub mod closed;
pub mod coverage;
pub mod degree;
pub mod shell;
pub mod trim;
pub mod contacts;
pub mod general;
mod ruled_branch;
pub mod fold_witness;
pub mod fold_curve;
mod bands;
pub mod smooth;
mod silhouette;
pub mod fold;
mod leaving;
pub(crate) mod fit;
pub(crate) mod other_patch;
pub mod generated;
pub mod shadow;
pub mod through;
pub mod planar_solid;
pub mod instant;
pub mod patches;
pub mod rings;
pub mod depth;
mod torus;
pub mod tube;
mod touched;
pub mod dump;
pub mod read;
pub mod subtraction;
pub mod pocket;
pub mod dispatch;
pub(crate) mod raster;
mod radial;
pub(crate) mod pieces;
pub mod upright;
pub mod door;
pub mod strips;
mod arranged;
pub use arranged::rounded::{RoundedEnvelope,RoundedPanel,RoundedProfile,RoundedCrossing,RoundedTrim,RoundedPoint,RoundedSection};
pub mod fitted;
