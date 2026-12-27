//! A tool under one constant twist, as it is whatever the pace: a slide, a turn
//! or a screw.
//!
//! Such a motion slides along itself, and with it every surface that a curve of
//! the tool draws: the planes and prisms along a line, the surfaces of
//! revolution about an axis, the helicoids. There may be any number of them on
//! one tool, lying in one another's way. Two edges that are mirror images in a
//! plane through the axis draw one surface between them, each at its own
//! instants. The tracing has a contact to follow for none of these. The
//! arrangement (`closed`) has no need of one: its candidates are what the tool
//! is, where it starts and where it ends, and the surfaces its edges and contours
//! draw, each once and in closed form. A whole turn has no start and no end, and
//! is its shadow in a half-plane, revolved (`shadow`).
use super::super::{closed, degree, door, shadow};
use crate::topo::Brep;
use crate::trajectory::Trajectory;

/// What `tool` sweeps under a constant twist, exactly, or none: the motion is no
/// such, or the tool is not read, which is then traced.
pub(super) fn swept(tool: &Brep, path: &Trajectory, tol: f64) -> Option<Brep> {
    let even = degree::twisted(path, super::center(tool), 0.5 * tool.size()).ok()??;
    let Trajectory::Placed { twist, at } = even else { return None };
    let bar = door::bar(tool);
    let made = super::timed("constant", || {
        if twist.is_turn() && twist.ratio >= std::f64::consts::TAU {
            let tool = tool.moved(&crate::geom::Rigid { r: at.r, t: at.p });
            closed::metered(closed::BUDGET, || shadow::turned(&tool, twist.origin, twist.axis, bar, tol))
        } else {
            closed::closed_within(tool, &even, [0., 1.], bar, tol, closed::BUDGET)
        }
    });
    if let Err(why) = &made {
        if crate::timing() {
            eprintln!("the arrangement does not sweep it: {why:?}");
        }
    }
    made.ok()
}
