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
//!    by them at once and classified by membership — but a path of pieces with a screw among them,
//!    asked before the rest, is each piece by the road that takes it alone and the sweeps united by
//!    the Boolean, the union judged against the whole path (#880 K1, `closed::united`);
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
//! `BAR_SHARE` of the least radius its round faces and curved edges hold (`bar`), the feature the
//! mesh must follow, or of its size where it holds none (a flat tool meshes exactly, whatever the
//! bar). Read at a thousandth of its size, the spline bar screwed through brep-bench's rod (0.0184)
//! is refused `Curved` by the contact's road; at a thousandth of its section's tip's radius of
//! curvature (6.6e-4) it builds the solid the bench's own 0.01 built.
//! What reads a blank — `closed::cut_from`, `dispatch::sweep` and the blank-scoped classes — is
//! #699's, kept beside the door as measured optimisations of the sweep and then the Boolean.
use crate::geom::{Curve,Surface};
use crate::topo::{Brep,EdgeCurve};
use crate::util::space::{cross,norm};
use crate::trajectory::Trajectory;
use super::closed::{self,Unbuilt};

/// How finely the tool is meshed for membership, as a part of the least radius it holds: a
/// thousandth, the share brep-bench's entries chose by hand for a round tool (the drum's, the
/// ball's, the bull nose's corner), which every road here was measured at.
pub const BAR_SHARE: f64 = 1e-3;

/// **The closed solid `tool` sweeps under `path` over `roll`**, built to `tol` (the module's roads,
/// in their order), or refused by what stops it, with its witness.
/// Membership reads the tool meshed within `bar(tool)`; a caller with a bar of its own calls
/// `closed::closed`.
///
/// **It writes a node and builds nothing** (#1068 G3): the sweep is a node of a solid graph
/// (`graph::Solid`), refused here only by what is cheap and reads no other node (a tool with no face,
/// a roll that is not finite, a tool too small to bar). It is built where its root is: `built()`
/// alone (its own road, `whole`), or as the operand of `boolean::combined`, which plans the cut —
/// the sweep asked only for what the blank can reach, or the cut answered at once by a rule.
pub fn sweep(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64) -> Result<crate::graph::Solid,Unbuilt> {
    if tool.faces.is_empty() { return Err(Unbuilt::Failed("the tool has no face".into())) }
    if !(roll[0].is_finite() && roll[1].is_finite()) { return Err(Unbuilt::Failed("the roll is not finite".into())) }
    let bar = bar(tool);
    if !(bar > 0. && bar.is_finite()) { return Err(Unbuilt::Failed("the membership bar is not a length".into())) }
    crate::graph::Solid::swept(&crate::graph::Solid::leaf(tool.clone()),path,roll,tol)
}

/// **The closed solid `tool` sweeps under `path` over `roll`, built now**, whole, by the door's
/// roads (the sweep's own road, which the plan asks where no rule applies).
pub fn whole(tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64) -> Result<Brep,Unbuilt> {
    if tool.faces.is_empty() { return Err(Unbuilt::Failed("the tool has no face".into())) }
    if !(roll[0].is_finite() && roll[1].is_finite()) { return Err(Unbuilt::Failed("the roll is not finite".into())) }
    let bar = bar(tool);
    if !(bar > 0. && bar.is_finite()) { return Err(Unbuilt::Failed("the membership bar is not a length".into())) }
    closed::closed(tool,path,roll,bar,tol)
}

/// **How finely the door meshes `tool` for membership**: `BAR_SHARE` of the least radius it
/// holds — its round faces' (a cylinder's, a ball's, a torus's tube's) and its curved edges' (a
/// circle's radius, any other curve's least radius of curvature, read at `SAMPLES` points along
/// it: a cone's rims, a free-form section's tip) — or of the tool's size where it holds none: a flat
/// tool, which meshes exactly whatever the bar. A free-form face is read by its edges: a face
/// curved across with no curved edge is meshed by its own measure of the sag (`member::Solid`).
pub fn bar(tool: &Brep) -> f64 {
    let size = tool.size();
    let held = |r: f64| (r.is_finite() && r.abs() > 1e-9*(1.+size)).then_some(r.abs());
    let faces = tool.faces.iter().filter_map(|f| match &f.surface {
        Surface::Cylinder(_,r) | Surface::Sphere(_,r) => held(*r),
        Surface::Torus(_,_,minor) => held(*minor),
        _ => None,
    });
    let edges = tool.edges.iter().filter_map(|e| match &e.curve {
        EdgeCurve::Curve(Curve::Line {..}) | EdgeCurve::Degenerate => None,
        EdgeCurve::Curve(Curve::Circle(_,r)) => held(*r),
        EdgeCurve::Curve(c) => {
            let [a,b] = e.t;
            let most = (0..=SAMPLES).map(|i| {
                let (_,d,dd) = c.d2(a+(b-a)*i as f64/SAMPLES as f64);
                let speed = norm(d);
                if speed > 0. { norm(cross(d,dd))/(speed*speed*speed) } else { 0. }
            }).filter(|k| k.is_finite()).fold(0.,f64::max);
            (most > 0.).then(|| held(1./most)).flatten()
        }
    });
    let least = faces.chain(edges).fold(f64::INFINITY,f64::min);
    BAR_SHARE*if least.is_finite() { least.min(size) } else { size }
}

/// How many stretches a curved edge is read at for its least radius of curvature (`bar`).
const SAMPLES: usize = 64;
