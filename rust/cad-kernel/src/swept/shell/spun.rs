//! A turned tool on a motion that a spin about its own axis makes a constant twist.
//!
//! Such a tool is the same solid however far it is spun about its axis, so a motion
//! that carries it sweeps what the motion sweeps with any spin before it. An axis that
//! keeps its direction and whose foot runs on a circle square to it, on a helix or on a
//! line, is one twist with the right spin, whatever the tool's own turning: an orbit is
//! a turn about the middle of its circle. The sheets of the motion as it is given can
//! close to a point there, which every pose's contact goes through.
use super::super::degree;
use crate::geom::{Curve, Surface};
use crate::topo::{Brep, EdgeCurve, EdgeId};
use crate::trajectory::{Motion, Path, Trajectory};
use crate::util::{fmath::Det, space::*};
use crate::{KernelError, V};

/// How far from square, aside or along an axis may be to be that axis, of the
/// tool's size.
const OFF: f64 = 1e-10;
/// Poses the way of the axis is read at.
const POSES: usize = 128;

/// The motion of `tool` along `path` with the spin about the tool's axis that
/// makes it one twist at an even pace, if there is such.
pub(super) fn twisted(tool: &Brep, path: &Trajectory) -> Option<Trajectory> {
    let (foot, axis) = turned(tool)?;
    let first = path.at(0.).ok()?;
    let mut feet = Vec::with_capacity(POSES + 1);
    for k in 0..=POSES {
        let m = path.at(k as f64 / POSES as f64).ok()?;
        if axis.is_some_and(|a| norm(sub(m.vector(a), first.vector(a))) > OFF) {
            return None;
        }
        feet.push(m.point(foot));
    }
    // A ball is turned about any line through its middle, so about that square to
    // the plane it goes in. On a line none is, and any does.
    let way = axis.map_or_else(
        || {
            let [a, b] = spread(&feet, |v| v);
            normalised(cross(a, b)).unwrap_or([0., 0., 1.])
        },
        |a| first.vector(a),
    );
    let about = middle(&feet, way, tool.size());
    let spun = Spun { path: path.clone(), foot, first, way, about };
    let spun = Trajectory::General(std::sync::Arc::new(spun));
    degree::twisted(&spun, super::center(tool), 0.5 * tool.size()).ok()?
}

/// A point of the line that a solid is a solid of revolution about, and the way
/// of it, where that is not any.
fn turned(tool: &Brep) -> Option<(V, Option<V>)> {
    let size = tool.size();
    let faces = tool.faces();
    let axis = faces.iter().find_map(|f| match &f.surface {
        Surface::Sphere(..) => None,
        s => s.axis(),
    });
    let Some((o, a)) = axis else {
        let Surface::Sphere(of, _) = &faces.first()?.surface else { return None };
        let near = |o: V| norm(sub(o, of.o)) <= OFF * size;
        let ball = faces.iter().all(|f| matches!(&f.surface, Surface::Sphere(f, _) if near(f.o)));
        return (ball && tool.edge_ids().all(|e| smooth(tool, e))).then_some((of.o, None));
    };
    let on = |p: V| norm(cross(sub(p, o), a)) <= OFF * size;
    let along = |v: V| norm(cross(v, a)) <= OFF;
    // Every surface goes into itself as it is turned, and every edge, but one that
    // two such surfaces run on into each other along: they are one surface.
    let whole = faces.iter().all(|f| match &f.surface {
        Surface::Plane(f) => along(f.z),
        Surface::Sphere(f, _) => on(f.o),
        s => s.axis().is_some_and(|(p, z)| along(z) && on(p)),
    });
    let kept = |e: EdgeId| match &tool.edge(e).curve {
        EdgeCurve::Curve(Curve::Circle(f, _)) if along(f.z) && on(f.o) => true,
        _ => smooth(tool, e),
    };
    (whole && tool.edge_ids().all(kept)).then_some((o, Some(a)))
}

/// Whether the two sides of an edge run on into each other there.
fn smooth(tool: &Brep, id: EdgeId) -> bool {
    let e = tool.edge(id);
    if matches!(e.curve, EdgeCurve::Degenerate) {
        return true;
    }
    let [u, v] = tool.edge_uses(id) else { return false };
    let sides = [u, v].map(|u| &tool.faces()[u.face.index()]);
    [0.25, 0.5, 0.75].into_iter().all(|k| {
        let p = e.point(e.t[0] + k * (e.t[1] - e.t[0]), tool.vertices());
        matches!(sides.map(|f| f.outward(p)), [Some(m), Some(n)] if norm(sub(m, n)) < 1e-9)
    })
}

/// Two of the ways from the first of `points` to others: the longest, and the one
/// farthest aside from that. `flat` is what is seen of a way.
fn spread(points: &[V], flat: impl Fn(V) -> V) -> [V; 2] {
    let most = |f: &dyn Fn(V) -> f64| {
        let ways = points.iter().map(|&p| flat(sub(p, points[0])));
        ways.fold([0.; 3], |m, v| if f(v) > f(m) { v } else { m })
    };
    let a = most(&|v| norm(v));
    [a, most(&|v| norm(cross(v, a)))]
}

/// The middle of the circle that points run on, seen along `way`, or none where
/// that is a line or a point. Whether they do run on it is for the twist to say.
fn middle(points: &[V], way: V, size: f64) -> Option<V> {
    let flat = |v: V| sub(v, scale(way, dot(v, way)));
    let [a, b] = spread(points, flat);
    let n = cross(a, b);
    if norm(n) <= 1e-9 * size.max(norm(a)) * norm(a) {
        return None;
    }
    let to = sub(scale(cross(b, n), dot(a, a)), scale(cross(a, n), dot(b, b)));
    Some(add(points[0], scale(to, 0.5 / dot(n, n))))
}

/// `path`, with the tool turned about its axis as far as the axis has gone about
/// `about`, and not at all where there is no such point.
#[derive(Debug)]
struct Spun {
    path: Trajectory,
    foot: V,
    first: Motion,
    way: V,
    about: Option<V>,
}

impl Path for Spun {
    fn at(&self, t: f64) -> Result<Motion, KernelError> {
        let m = self.path.at(t)?;
        let (p, v) = (m.point(self.foot), m.velocity(self.foot));
        let bad = |_| KernelError::failed("the spin of a turned tool could not be read");
        let from = self.first.point(self.foot);
        let (angle, rate) = match self.about {
            None => (0., 0.),
            Some(o) => {
                let flat = |v: V| sub(v, scale(self.way, dot(v, self.way)));
                let [r, x] = [p, from].map(|p| flat(sub(p, o)));
                let y = cross(self.way, x);
                (dot(r, y).datan2(dot(r, x)), dot(cross(self.way, r), v) / dot(r, r))
            }
        };
        // The first pose about its foot, turned there and carried.
        let still = self.first.paced(0.);
        let start = still.then(Motion::translation(scale(from, -1.), [0.; 3]).map_err(bad)?);
        let turn = Motion::rotation(self.way, angle, rate).map_err(bad)?;
        Ok(start.then(turn).then(Motion::translation(p, v).map_err(bad)?))
    }
}
