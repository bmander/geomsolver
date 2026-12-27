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
use crate::affine::Affine;
use crate::geom::{Rigid, Surface};
use crate::topo::Brep;
use crate::trajectory::{Screw, Trajectory};
use crate::util::space::*;
use std::f64::consts::TAU;

/// What `tool` sweeps along a line, exactly, or none: the motion is not
/// straight, or the arrangement does not read the tool, which is then traced.
pub(super) fn swept(tool: &Brep, path: &Trajectory, tol: f64) -> Option<Brep> {
    let even = degree::twisted(path, super::center(tool), 0.5 * tool.size()).ok()??;
    if !matches!(&even, Trajectory::Placed { twist, .. } if twist.is_slide()) {
        return None;
    }
    // What it makes is exact, and the tolerance is how near two points are one.
    let tol = tol.min(10. * crate::geom::tolerance(tool.size()));
    let along = |tool: &Brep, path: &Trajectory, tol: f64| {
        closed::closed_within(tool, path, [0., 1.], door::bar(tool), tol, closed::BUDGET)
    };
    let made = super::timed("straight", || match image(tool, &even) {
        Some((of, path, map)) => {
            along(&of, &path, tol / map.stretches()[2]).map(|b| b.mapped(&map))
        }
        None => along(tool, &even, tol),
    });
    if let Err(why) = &made {
        if crate::timing() {
            eprintln!("the arrangement does not sweep it straight: {why:?}");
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
