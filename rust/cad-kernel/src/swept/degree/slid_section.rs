//! Curves a tool's faces have in a kept plane without lying in it.
//!
//! A face that goes through the plane has a section there. One that only
//! touches it, as a drum does a plane along a line of its side, has a ridge:
//! the tool comes to a point of the plane as the ridge passes and is gone at
//! once, and yet what the ridge has passed over is of the sweep's boundary.
//! Every point of a ridge is a contact at every instant, so the face's own
//! contact equation is nought there whatever the motion does.
//!
//! Such a curve ends at the edges of its face, at a vertex or in the middle of
//! one, and what stands on that end is the sheet of that edge.
use super::slid::*;
use super::*;
use crate::geom::{Curve, Frame};

/// Where an edge of the tool comes to the plane.
#[derive(Clone, Copy, Debug)]
pub(super) struct Foot {
    pub point: V,
    /// A vertex of the tool by its number, and any other place after those.
    pub id: usize,
    pub edge: usize,
    /// On the edge.
    pub at: f64,
}

/// The levels of the planes across `n` that a face only touches along a curve,
/// with the face.
pub(super) fn ridge_levels(tool: &Brep, n: V) -> Vec<(f64, usize)> {
    let faces = tool.faces().iter().enumerate().filter(|(_, f)| !f.reversed);
    faces.flat_map(|(i, f)| {
        let both = |o: V, r: f64| vec![(dot(o, n) - r, i), (dot(o, n) + r, i)];
        match &f.surface {
            Surface::Cylinder(g, r) if dot(g.z, n).abs() < 1e-9 => both(g.o, *r),
            Surface::Torus(g, _, r) if norm(cross(g.z, n)) < 1e-9 => both(g.o, *r),
            _ => vec![],
        }
    }).collect()
}

/// Every place an edge that does not lie in the plane comes to it.
pub(super) fn feet(tool: &Brep, body: &Flat, lying: &[usize], near: f64) -> Vec<Foot> {
    const EVERY: usize = 64;
    let mut out: Vec<Foot> = vec![];
    for (i, e) in tool.edges().iter().enumerate().filter(|(i, _)| !lying.contains(i)) {
        let EdgeCurve::Curve(c) = &e.curve else { continue };
        let [a, b] = e.t;
        let h = |u: f64| body.height(c.point(u));
        for (k, u) in e.t.into_iter().enumerate() {
            if h(u).abs() <= near {
                out.push(Foot { point: c.point(u), id: e.v[k].index(), edge: i, at: u });
            }
        }
        let at = |k: usize| a + (b - a) * k as f64 / EVERY as f64;
        let mut add = |u: f64| {
            let id = tool.vertices().len() + out.len();
            let ends = e.t.map(|t| norm(sub(c.point(t), c.point(u))));
            if ends.iter().all(|d| *d > 10. * near) {
                out.push(Foot { point: c.point(u), id, edge: i, at: u });
            }
        };
        for k in 0..EVERY {
            let (mut lo, mut hi) = (at(k), at(k + 1));
            let from = h(lo);
            if from.abs() > near && h(hi).abs() > near && (from > 0.) != (h(hi) > 0.) {
                for _ in 0..100 {
                    let mid = 0.5 * (lo + hi);
                    if (h(mid) > 0.) == (from > 0.) { lo = mid } else { hi = mid }
                }
                add(0.5 * (lo + hi));
                continue;
            }
            // Where it only touches it, its rise is nought.
            let rise = |u: f64| dot(c.d1(u).1, body.normal(c.point(u)));
            let (mut lo, mut hi) = (at(k), at(k + 1));
            let from = rise(lo);
            if (from > 0.) == (rise(hi) > 0.) {
                continue;
            }
            for _ in 0..100 {
                let mid = 0.5 * (lo + hi);
                if (rise(mid) > 0.) == (from > 0.) { lo = mid } else { hi = mid }
            }
            if h(lo).abs() <= near {
                add(0.5 * (lo + hi));
            }
        }
    }
    out
}

/// The whole curves a surface has in the plane, each with whether it is a
/// ridge. None where they are of no simple kind.
pub(super) fn curves(s: &Surface, body: &Flat, near: f64) -> Option<Vec<(Curve, bool)>> {
    let f = *body.surface.frame();
    let up = f.z;
    let line = |p: V, d: V| Curve::Line { p, d };
    let circle = |c: V, r: f64| Curve::Circle(Frame::new(c, f.z, f.x), r);
    match s {
        Surface::Plane(g) => {
            let across = cross(g.z, up);
            if norm(across) < 1e-9 {
                return Some(vec![]);
            }
            // Down the plane from its middle to the level.
            let down = sub(up, scale(g.z, dot(up, g.z)));
            let p = sub(g.o, scale(down, body.height(g.o) / dot(down, down)));
            Some(vec![(line(p, unit(across)), false)])
        }
        Surface::Cylinder(g, r) if dot(g.z, up).abs() < 1e-9 => {
            let h = body.height(g.o);
            let p = sub(g.o, scale(up, h));
            let side = unit(cross(g.z, up));
            if (h.abs() - r).abs() <= near {
                Some(vec![(line(p, g.z), true)])
            } else if h.abs() > *r {
                Some(vec![])
            } else {
                let w = (r * r - h * h).sqrt();
                Some([-w, w].map(|w| (line(add(p, scale(side, w)), g.z), false)).to_vec())
            }
        }
        Surface::Sphere(g, r) => {
            let h = body.height(g.o);
            if h.abs() >= r - near {
                return Some(vec![]);
            }
            Some(vec![(circle(sub(g.o, scale(up, h)), (r * r - h * h).sqrt()), false)])
        }
        Surface::Torus(g, a, r) if norm(cross(g.z, up)) < 1e-9 => {
            let h = body.height(g.o);
            if (h.abs() - r).abs() <= near {
                return Some(vec![(circle(sub(g.o, scale(up, h)), *a), true)]);
            }
            Some(circles(s, body, near).into_iter().map(|(g, r)| (Curve::Circle(g, r), false)).collect())
        }
        Surface::Cylinder(g, _) | Surface::Cone(g, ..) if norm(cross(g.z, up)) < 1e-9 => {
            Some(circles(s, body, near).into_iter().map(|(g, r)| (Curve::Circle(g, r), false)).collect())
        }
        _ => None,
    }
}

/// The parts of a whole curve of face `i` that are in it, each between two
/// places its edges come to the plane at, or all of it.
pub(super) fn within(
    tool: &Brep,
    i: usize,
    curve: &Curve,
    feet: &[Foot],
    near: f64,
) -> Result<Vec<([f64; 2], [Option<Foot>; 2])>, &'static str> {
    let f = &tool.faces()[i];
    let d = trim::Domain::new(tool, i);
    // Whichever turn of its parameters the face is written on.
    let turns = f.surface.periods().map(|p| p.map_or(vec![0.], |p| vec![0., p, -p]));
    let inside = |u: f64| {
        let [a, b] = f.surface.inverse(curve.point(u));
        turns[0].iter().any(|x| turns[1].iter().any(|y| d.contains(tool, i, [a + x, b + y])))
    };
    let own = |e: usize| tool.edge_uses(crate::topo::EdgeId::new(e)).iter().any(|u| u.face.index() == i);
    let mut marks: Vec<(f64, Foot)> = vec![];
    for q in feet.iter().filter(|q| own(q.edge)) {
        let u = match curve {
            Curve::Line { p, d } => dot(sub(q.point, *p), *d),
            Curve::Circle(g, _) => {
                let [x, y, _] = g.local(q.point);
                y.atan2(x).rem_euclid(std::f64::consts::TAU)
            }
            _ => return Err("a section of no simple kind"),
        };
        let off = norm(sub(curve.point(u), q.point));
        if off <= 100. * near && marks.iter().all(|m| m.1.id != q.id) {
            marks.push((u, *q));
        }
    }
    marks.sort_by(|a, b| a.0.total_cmp(&b.0));
    let round = curve.period();
    let mut out = vec![];
    if let Some(p) = round {
        if marks.is_empty() {
            return Ok(match (0..64).filter(|k| inside((*k as f64 + 0.5) * p / 64.)).count() {
                0 => vec![],
                64 => vec![([0., p], [None; 2])],
                _ => return Err("a section that ends at no edge"),
            });
        }
        marks.push((marks[0].0 + p, marks[0].1));
    }
    for w in marks.windows(2) {
        let [a, b] = [w[0].0, w[1].0];
        if b - a <= 100. * near {
            continue;
        }
        let read = [0.21, 0.5, 0.83].map(|x| inside(a + x * (b - a)));
        if read[0] != read[1] || read[1] != read[2] {
            return Err("a section that ends at no edge");
        }
        if read[0] {
            out.push(([a, b], [Some(w[0].1), Some(w[1].1)]));
        }
    }
    Ok(out)
}
