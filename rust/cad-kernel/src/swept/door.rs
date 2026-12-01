//! **The front door** (#880 T6, P1): `sweep(tool, path, roll, tolerance)`, the closed solid `tool`
//! fills under `path` over `roll`, and nothing else. No argument of it is a blank, and nothing it
//! reads, admits or refuses depends on what the solid is later cut from: subtracting is the
//! Boolean's (`boolean::combined`, `Op::Cut`).
//!
//! It asks the blank-free roads, read off what the tool and the motion are (the tool's B-rep, the
//! trajectory's structure), never off how a body was made, in the order `closed::closed` asks them
//! with no blank:
//!
//! 1. **the quotient's closed forms**, a whole turn: a convex polyhedral tool by its slices' radial
//!    spans (`turned_whole`), any other by its shadow in a half-plane through the axis
//!    (`shadow::turned`);
//! 2. **the arrangement**, a slide, a turn, a screw or a path of pieces of them whose tool the closed
//!    class reads (`closed::reads`): its candidates in closed form, the box holding the sweep split
//!    by them at once and classified by membership;
//! 3. **the contact's road**, a constant twist whose tool the closed class refuses as `Curved` or
//!    `Folded` (`contacts::candidates`, trimmed by membership, `trim`);
//! 4. **a motion keeping a plane**: a prism by its section's planar sweep (`planar_solid`), an
//!    upright tool of revolution by its sections' discs (`upright`);
//! 5. **any other rigid motion** (K2): a convex solid of revolution by its contact's sheet
//!    (`patches`), a polyhedral tool by the general road (`general`, trimmed), a ring by the ring
//!    road and, where it refuses, the tube road (`rings`, `tube`).
//!
//! Each road judges what it builds against the sweep's definition before it is returned (`judge`,
//! a trim's own judgement, the tube road's `held`). Where a road refuses, the refusal that names
//! what stops the sweep is the one returned, typed with its witness (`Unbuilt`): the closed class's
//! where the contact's road refuses too, a planar or an upright road's where K2 cannot read the
//! tool at all. None of them names a blank.
//!
//! **Membership's bar is the door's**, not the caller's: the tool is meshed for membership within
//! `BAR_SHARE` of the least radius its round faces and circles hold (`bar`), the feature the mesh
//! must follow, or of its size where it holds none (a flat tool meshes exactly, whatever the bar).
//! What reads a blank — `closed::cut_from`, `dispatch::sweep` and the blank-scoped classes — is
//! #699's, kept beside the door as measured optimisations of the sweep and then the Boolean.
use crate::geom::{Curve,Surface};
use crate::topo::{Brep,EdgeCurve};
use crate::trajectory::Trajectory;
use super::closed::{self,Unbuilt};

/// How finely the tool is meshed for membership, as a part of the least radius it holds: a
/// thousandth, the share brep-bench's entries chose by hand for a round tool (the drum's, the
/// ball's, the bull nose's corner), which every road here was measured at.
pub const BAR_SHARE: f64 = 1e-3;

/// **The closed solid `tool` sweeps under `path` over `roll`**, built to `tol` (the module's roads,
/// in their order), or refused by what stops it, with its witness.
pub fn sweep(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64) -> Result<Brep,Unbuilt> {
    sweep_meshed(tool,path,roll,bar(tool),tol)
}

/// `sweep` with membership read on the tool meshed within `bar`, the door's own being `bar(tool)`.
pub fn sweep_meshed(tool: &Brep,path: &Trajectory,roll: [f64;2],bar: f64,tol: f64) -> Result<Brep,Unbuilt> {
    if tool.faces.is_empty() { return Err(Unbuilt::Failed("the tool has no face".into())) }
    if !(roll[0].is_finite() && roll[1].is_finite()) { return Err(Unbuilt::Failed("the roll is not finite".into())) }
    if !(bar > 0. && bar.is_finite()) { return Err(Unbuilt::Failed("the membership bar is not a length".into())) }
    closed::closed(tool,path,roll,bar,tol)
}

/// **How finely the door meshes `tool` for membership**: `BAR_SHARE` of the least radius its round
/// faces hold (a cylinder's, a ball's, a torus's tube's) and its circles (a cone's rims, a round's
/// edges), or of the tool's size where it holds none — a flat tool, or one whose faces are free
/// forms, which their mesh follows by its own measure of the sag (`member::Solid`).
pub fn bar(tool: &Brep) -> f64 {
    let size = tool.size();
    let held = |r: f64| (r.is_finite() && r.abs() > 1e-9*(1.+size)).then_some(r.abs());
    let faces = tool.faces.iter().filter_map(|f| match &f.surface {
        Surface::Cylinder(_,r) | Surface::Sphere(_,r) => held(*r),
        Surface::Torus(_,_,minor) => held(*minor),
        _ => None,
    });
    let edges = tool.edges.iter().filter_map(|e| match &e.curve {
        EdgeCurve::Curve(Curve::Circle(_,r)) => held(*r),
        EdgeCurve::Curve(Curve::Ellipse(_,a,b)) => held(a.abs().min(b.abs())),
        _ => None,
    });
    let least = faces.chain(edges).fold(f64::INFINITY,f64::min);
    BAR_SHARE*if least.is_finite() { least.min(size) } else { size }
}
