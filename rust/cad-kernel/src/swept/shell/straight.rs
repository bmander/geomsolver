//! A tool that goes along a line, as it does whatever its pace.
//!
//! Every plane, cylinder and prism of it along the line slides in itself, and
//! there may be any number of them, lying in one another's way; an edge along
//! the line sweeps no sheet, and a round face is in contact along a line or a
//! circle at every instant. The tracing has a contact to follow for none of
//! these. The arrangement (`closed`) has no need of one: its candidates are
//! what the tool is, where it starts and where it ends, and the prisms of its
//! edges and contours, all of them in closed form.
use super::super::{closed, degree, door};
use crate::topo::Brep;
use crate::trajectory::Trajectory;

/// What `tool` sweeps along a line, exactly, or none: the motion is not
/// straight, or the arrangement does not read the tool, which is then traced.
pub(super) fn swept(tool: &Brep, path: &Trajectory, tol: f64) -> Option<Brep> {
    let even = degree::twisted(path, super::center(tool), 0.5 * tool.size()).ok()??;
    if !matches!(&even, Trajectory::Placed { twist, .. } if twist.is_slide()) {
        return None;
    }
    let made = super::timed("straight", || {
        closed::closed_within(tool, &even, [0., 1.], door::bar(tool), tol, closed::BUDGET)
    });
    if let Err(why) = &made {
        if crate::timing() {
            eprintln!("the arrangement does not sweep it straight: {why:?}");
        }
    }
    made.ok()
}
