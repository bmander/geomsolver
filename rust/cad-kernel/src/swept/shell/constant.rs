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
//! is its shadow in a half-plane, revolved (`shadow`). A turned tool is under such a
//! twist too where a spin about its own axis makes one of its motion (`spun`).
use super::super::{closed, degree, door, shadow};
use crate::affine::Affine;
use crate::geom::{Rigid, Surface};
use crate::topo::Brep;
use crate::trajectory::{Screw, Trajectory};
use crate::util::space::*;
use std::f64::consts::TAU;

/// What `tool` sweeps under a constant twist, exactly, or none: the motion is no
/// such, or the tool is not read, which is then traced.
pub(super) fn swept(tool: &Brep, path: &Trajectory, tol: f64) -> Option<Brep> {
    let even = degree::twisted(path, super::center(tool), 0.5 * tool.size()).ok()?;
    let even = even.or_else(|| super::spun::twisted(tool, path))?;
    let Trajectory::Placed { twist, at } = even else { return None };
    let bar = door::bar(tool);
    // What the arrangement makes is exact, and its tolerance is how near two points are one.
    let near = tol.min(10. * crate::geom::tolerance(tool.size()));
    let along = |tool: &Brep, path: &Trajectory, near: f64| {
        closed::closed_within(tool, path, [0., 1.], door::bar(tool), near, closed::BUDGET)
    };
    let made = super::timed("constant", || {
        if twist.is_turn() && twist.ratio >= TAU {
            // (its shadow fits what has no closed form, to the tolerance of the sweep)
            let tool = tool.moved(&Rigid { r: at.r, t: at.p });
            closed::metered(closed::BUDGET, || {
                shadow::turned(&tool, twist.origin, twist.axis, bar, tol)
            })
        } else if let Some((of, path, map)) = twist.is_slide().then(|| image(tool, &even)).flatten() {
            along(&of, &path, near / map.stretches()[2]).map(|b| b.mapped(&map))
        } else {
            along(tool, &even, near)
        }
    });
    if let Err(why) = &made {
        if crate::timing() {
            eprintln!("the arrangement does not sweep it: {why:?}");
        }
    }
    made.ok()
}

/// What a tool with a face that is an image is the image of, with the way that
/// goes, and the map: a line goes to a line, and an elliptic drum is swept as
/// the round one.
fn image(tool: &Brep, path: &Trajectory) -> Option<(Brep, Trajectory, Affine)> {
    let (map, back) = tool.faces().iter().find_map(|f| match &f.surface {
        Surface::Affine(m) => Some((m.map, m.back)),
        _ => None,
    })?;
    let [a, b] = [path.pose(0.).ok()?, path.pose(1.).ok()?];
    // The map is on the tool where it is, and not where it starts.
    let map = map.then(&Affine::of_rigid(&Rigid { r: a.r, t: a.p }));
    let way = map.inverse().vector(sub(b.p, a.p));
    let twist = Screw { origin: [0.; 3], axis: unit(way), ratio: 0., advance: TAU * norm(way) };
    Some((tool.mapped(&back), Trajectory::Twist(twist), map))
}
