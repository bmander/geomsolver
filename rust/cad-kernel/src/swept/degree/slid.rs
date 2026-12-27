//! Surfaces a motion maps to themselves, and what the tool covers of them.
//!
//! A tool that turns about z and moves in x and y keeps every plane across
//! z, and one that turns about an axis while it moves along it keeps every
//! cylinder about that. A face in such a surface slides in it: each of its
//! points is a contact at every instant, and the contact equation is nought
//! all over it. No contact curve bounds what it sweeps, and the sheets of the
//! edges that lie in the surface all lie in it too, one over another.
//!
//! So the surface itself is one sheet, `Generator::Slid`, and none of those.
//! The tool is known beside it by two flat figures, its sections just under
//! and just over, whose outlines are edges of the tool. How often each figure
//! comes over a point is counted along the point's way through the tool.
use super::*;
use crate::geom::{Curve, Frame, Rigid};
use std::collections::BTreeSet;
use slid_section::{feet, ridge_levels, Foot};

/// Instants a point's way through the tool is stepped by.
const STEPS: usize = 768;

/// The two sides of the surface: against its normal, and along it.
pub(super) const UNDER: usize = 0;
pub(super) const OVER: usize = 1;

pub(super) type P2 = [f64; 2];

pub(super) fn sub2(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
pub(super) fn dot2(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
/// How far `b` is to the left of `a`, times both.
pub(super) fn left(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// A kept surface with lengths for coordinates: a plane's own, and on a
/// cylinder the way round and the height.
#[derive(Clone, Debug)]
pub(super) struct Flat {
    pub surface: Surface,
    /// The way once round.
    pub round: Option<f64>,
}

impl Flat {
    fn new(surface: Surface) -> Self {
        let round = match surface {
            Surface::Cylinder(_, r) => Some(r * std::f64::consts::TAU),
            _ => None,
        };
        Self { surface, round }
    }
    pub fn at(&self, p: V) -> P2 {
        let [u, v] = self.surface.inverse(p);
        match self.surface {
            Surface::Cylinder(_, r) => [u * r, v],
            _ => [u, v],
        }
    }
    /// The image of a vector at `p`, and what is left of it off the surface.
    pub fn vector(&self, p: V, d: V) -> P2 {
        let f = self.surface.frame();
        match self.surface {
            Surface::Cylinder(..) => {
                let [x, y, _] = f.local(p);
                let [a, b, c] = f.dir_local(d);
                [(x * b - y * a) / x.hypot(y), c]
            }
            _ => [dot(d, f.x), dot(d, f.y)],
        }
    }
    pub fn uv(&self, p: P2) -> Uv {
        match self.surface {
            Surface::Cylinder(_, r) => [p[0] / r, p[1]],
            _ => p,
        }
    }
    pub fn point(&self, p: P2) -> V {
        self.surface.point(self.uv(p))
    }
    pub fn normal(&self, p: V) -> V {
        let f = self.surface.frame();
        match self.surface {
            Surface::Cylinder(..) => {
                let [x, y, _] = f.local(p);
                unit(f.dir([x, y, 0.]))
            }
            _ => f.z,
        }
    }
    /// How far `p` is off the surface, along its normal.
    pub fn height(&self, p: V) -> f64 {
        let [x, y, z] = self.surface.frame().local(p);
        match self.surface {
            Surface::Cylinder(_, r) => x.hypot(y) - r,
            _ => z,
        }
    }
    /// `d` by the shortest way round.
    pub fn short(&self, d: P2) -> P2 {
        match self.round {
            Some(l) => [d[0] - l * (d[0] / l).round(), d[1]],
            None => d,
        }
    }
}

/// An edge's image, with its parameter as it runs along it.
#[derive(Clone, Debug)]
enum Shape {
    /// `a + (u - from) d`.
    Line { a: P2, d: P2, from: f64 },
    /// Its middle, its radius, and whether it goes round to the left.
    Arc { c: P2, r: f64, left: bool, axes: [P2; 2] },
    /// Points along it with their parameters.
    Free(Vec<(f64, P2)>),
}

/// An edge of the tool that lies in the surface, or a circle one of its faces
/// crosses the surface in.
#[derive(Clone, Debug)]
pub(super) struct Rim {
    pub edge: Option<usize>,
    curve: Curve,
    pub t: [f64; 2],
    pub v: [usize; 2],
    shape: Shape,
    /// The tool beside it, `[left, right]`, under the surface and over it.
    beside: [[bool; 2]; 2],
    /// How often the tool comes over a point just under and just over the
    /// surface that crosses the edge, from its left and from its right.
    enters: [[i32; 2]; 2],
    /// Its faces off the surface.
    pub walls: Vec<Wall>,
    /// The half of the tool that only touches the surface along it, if one
    /// does and no more.
    pub ridge: Option<usize>,
    /// The edges its ends are on, where it is no edge itself.
    pub feet: [Option<Foot>; 2],
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Wall {
    pub face: usize,
    /// The side of the surface it is on, and how far to the rim's left it
    /// goes for each step off that.
    pub side: usize,
    pub lean: f64,
    /// Which use of the edge is its.
    pub of: usize,
    /// Whether it leaves along the surface, and touches it all along the edge.
    pub along: bool,
}

impl Rim {
    /// Whether it goes round with no corner.
    pub fn round(&self) -> bool {
        self.v[0] == self.v[1]
            && self.curve.period().is_some_and(|p| (p - (self.t[1] - self.t[0])).abs() < 1e-9 * p)
    }
    pub fn straight(&self) -> bool {
        matches!(self.shape, Shape::Line { .. })
    }
    /// How far to the left of the edge `q` is, or of what runs on from it,
    /// where along it that is, and the way it runs there.
    fn off(&self, flat: &Flat, q: P2) -> (f64, f64, P2) {
        match &self.shape {
            Shape::Line { a, d, from } => {
                let w = flat.short(sub2(q, *a));
                let l = d[0].hypot(d[1]);
                // Its nearest turn along it, for a line that goes round.
                let mut u = from + dot2(w, *d) / (l * l);
                if let Some(p) = self.curve.period() {
                    u = self.t[0] + (u - self.t[0]).rem_euclid(p);
                }
                (left(*d, w) / l, u, [d[0] / l, d[1] / l])
            }
            Shape::Arc { c, r, left, axes } => {
                let w = sub2(q, *c);
                let l = w[0].hypot(w[1]);
                let u = dot2(w, axes[1]).atan2(dot2(w, axes[0]));
                let u = self.t[0] + (u - self.t[0]).rem_euclid(std::f64::consts::TAU);
                let hand = if *left { 1. } else { -1. };
                let run = if l > 0. { [-w[1] / l * hand, w[0] / l * hand] } else { [1., 0.] };
                (hand * (r - l), u, run)
            }
            Shape::Free(points) => {
                let far = |i: usize| {
                    let w = flat.short(sub2(q, points[i].1));
                    dot2(w, w)
                };
                let i = (0..points.len()).min_by(|&i, &j| far(i).total_cmp(&far(j))).unwrap();
                let mut u = points[i].0;
                // A closed one goes on over its seam, and any other ends there.
                let span = self.t[1] - self.t[0];
                let closed = self.round();
                let held = |u: f64| if closed {
                    self.t[0] + (u - self.t[0]).rem_euclid(span)
                } else {
                    u.clamp(self.t[0], self.t[1])
                };
                let read = |u: f64| {
                    let (p, d) = self.curve.d1(held(u));
                    (flat.short(sub2(q, flat.at(p))), flat.vector(p, d))
                };
                let most = span / points.len() as f64;
                for _ in 0..12 {
                    let (w, d) = read(u);
                    let (w1, d1) = read(u + 1e-6 * most);
                    let g = dot2(w, d);
                    let slope = (dot2(w1, d1) - g) / (1e-6 * most);
                    let step = if slope < 0. { -g / slope } else { g.signum() * most };
                    let next = held(u + step.clamp(-most, most));
                    let still = (next - u).abs() < 1e-14 * span;
                    u = next;
                    if still {
                        break;
                    }
                }
                let (w, d) = read(u);
                let l = d[0].hypot(d[1]);
                // Past an end it runs straight on.
                let along = dot2(w, d) / (l * l);
                let end = (u == self.t[1] && along > 0.) || (u == self.t[0] && along < 0.);
                let past = end && !closed;
                (left(d, w) / l, if past { u + along } else { u }, [d[0] / l, d[1] / l])
            }
        }
    }
    fn on(&self, u: f64) -> bool {
        u >= self.t[0] && u <= self.t[1]
    }
    /// How far `q` is from the edge.
    fn far(&self, flat: &Flat, q: P2) -> f64 {
        let (f, u, _) = self.off(flat, q);
        if self.on(u) {
            return f.abs();
        }
        let ends = self.t.map(|u| {
            let w = flat.short(sub2(q, flat.at(self.curve.point(u))));
            w[0].hypot(w[1])
        });
        ends[0].min(ends[1])
    }
    /// Its point in the tool, how it runs, and both in the surface.
    pub fn d1(&self, flat: &Flat, u: f64) -> (V, V, P2) {
        let (p, d) = self.curve.d1(u);
        (p, d, flat.vector(p, d))
    }
}

/// A surface kept by the motion, with what the tool has in it.
#[derive(Clone, Debug)]
pub(super) struct Slid {
    /// The tool it is read from: the one that is swept, or that with an edge
    /// wherever a face of it goes through the surface. Those edges are no
    /// source of a sheet, and `rims` and `faces` count in this one.
    pub tool: std::sync::Arc<Brep>,
    /// The edge and the face of the tool that is swept that each of them is of.
    pub edge_of: Vec<Option<usize>>,
    pub face_of: Vec<usize>,
    /// In the tool and in space.
    pub body: Flat,
    pub space: Flat,
    pub faces: Vec<usize>,
    pub rims: Vec<Rim>,
    /// Vertices of the rims, and the instants each goes the way an edge there
    /// leaves along the surface.
    pub turnings: Vec<(usize, f64)>,
    /// A disc about all the edges, in the tool.
    middle: P2,
    reach: f64,
    /// Poses the span is stepped by, and how far the middle has gone and the
    /// tool has turned up to each.
    steps: Vec<(f64, Motion, [f64; 2])>,
    /// Whether the motion goes round.
    turns: bool,
}

/// What the tool covers of a point, just under the surface and just over it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Cover {
    /// In how many stretches of time. On a circle of times, one that the tool
    /// never leaves is covered in none.
    pub times: [i32; 2],
    pub ever: [bool; 2],
}

/// Which surfaces a motion keeps: planes across a way, or cylinders about a
/// line, given by a point and the way.
enum Kept {
    Planes(V),
    Cylinders(V, V),
}

/// A direction by its line alone. Which instant of a motion gives it is a
/// matter of rounding where many do, and the kept surfaces are counted in it.
fn positive(n: V) -> V {
    let most = n.into_iter().fold(0., |m: f64, x| if x.abs() > m.abs() + 1e-6 { x } else { m });
    if most < 0. { scale(n, -1.) } else { n }
}

/// Read at every step to the rounding of a pose: a motion is known by its
/// poses alone. One that goes straight keeps more than one family, and none is
/// taken for it. One that turns about one fixed line keeps every surface of
/// revolution about that. Of those only the planes across it are taken.
fn kept(steps: &[(f64, Motion, [f64; 2])], size: f64) -> Option<Kept> {
    const ROUNDING: f64 = 1e-10;
    let twists: Vec<Twist> = steps.iter().map(|s| Twist::body(s.1)).collect();
    let most = |f: &dyn Fn(&Twist) -> f64| twists.iter().map(f).fold(0., f64::max);
    let (spin, speed) = (most(&|w| norm(w.omega)), most(&|w| norm(w.v0)));
    let whole = spin * size + speed;
    if !(whole > 0.) {
        return None;
    }
    if spin * size <= ROUNDING * whole {
        // All ways it goes in one plane, and not all in one line.
        let a = twists.iter().max_by(|a, b| norm(a.v0).total_cmp(&norm(b.v0)))?.v0;
        let n = twists.iter().map(|w| cross(a, w.v0)).max_by(|a, b| norm(*a).total_cmp(&norm(*b)))?;
        if norm(n) <= 1e-6 * speed * speed {
            return None;
        }
        let n = positive(unit(n));
        return (most(&|w| dot(w.v0, n).abs()) <= ROUNDING * whole).then_some(Kept::Planes(n));
    }
    let fast = twists.iter().max_by(|a, b| norm(a.omega).total_cmp(&norm(b.omega)))?;
    let a = positive(unit(fast.omega));
    if most(&|w| norm(cross(w.omega, a))) > ROUNDING * spin {
        return None;
    }
    let along = most(&|w| dot(w.v0, a).abs());
    let o = scale(cross(a, fast.v0), 1. / dot(fast.omega, a));
    let off = most(&|w| norm(cross(w.velocity(o), a)));
    match (along <= ROUNDING * whole, off <= ROUNDING * (whole + spin * norm(o))) {
        (true, _) => Some(Kept::Planes(a)),
        (false, true) => Some(Kept::Cylinders(o, a)),
        _ => None,
    }
}

/// The surfaces a motion keeps that have a sheet of their own, where they
/// stand in space, in the order `Generator::Slid` counts them in.
pub fn kept_surfaces(tool: &Brep, path: &Trajectory) -> Vec<Surface> {
    slid(tool, path, [0., 1.]).into_iter().map(|s| s.space.surface).collect()
}

fn steps(path: &Trajectory, [a, b]: [f64; 2]) -> Vec<(f64, Motion, [f64; 2])> {
    let at = |i: usize| a + (b - a) * i as f64 / STEPS as f64;
    let all = (0..=STEPS).map(|i| path.at(at(i)).ok().map(|m| (at(i), m, [0.; 2])));
    all.collect::<Option<Vec<_>>>().unwrap_or_default()
}

/// Whether a motion ends where it began.
fn shuts(steps: &[(f64, Motion, [f64; 2])], size: f64) -> bool {
    let (Some(a), Some(b)) = (steps.first(), steps.last()) else { return false };
    let corners = [[0.; 3], [size, 0., 0.], [0., size, 0.], [0., 0., size]];
    corners.iter().all(|&p| norm(sub(a.1.point(p), b.1.point(p))) <= 1e-9 * size)
}

/// The way across the planes a motion keeps, on the body.
pub fn kept_across(tool: &Brep, path: &Trajectory) -> Option<V> {
    match kept(&steps(path, [0., 1.]), tool.size())? {
        Kept::Planes(n) => Some(n),
        _ => None,
    }
}

/// The tool with an edge along every curve that a round face of it touches a
/// kept plane in. A plane that has no sheet for all that has none.
pub fn part_kept(tool: Brep, path: &Trajectory) -> Result<Brep, KernelError> {
    let Some(n) = kept_across(&tool, path) else { return Ok(tool) };
    let near = 1e-9 * tool.size();
    let mut levels = divide::touched_levels(&tool, n);
    while !levels.is_empty() {
        let parted = divide::part_touching(&tool, n, &levels)?;
        let made: Vec<f64> = slid(&parted, path, [0., 1.]).iter()
            .map(|s| dot(n, s.body.surface.frame().o))
            .collect();
        let before = levels.len();
        levels.retain(|l| made.iter().any(|m| (m - l).abs() <= 4. * near));
        if levels.len() == before {
            return Ok(parted);
        }
    }
    Ok(tool)
}

/// Whether one face of an edge leaves it up `n` and the other down it. The
/// edge is then nowhere the last of the tool to either side, and sweeps no
/// boundary.
fn goes_through(tool: &Brep, i: usize, c: &Curve, n: V) -> bool {
    let e = &tool.edges()[i];
    let mid = 0.5 * (e.t[0] + e.t[1]);
    let d = c.d1(mid).1;
    let rises = tool.edge_uses(crate::topo::EdgeId::new(i)).iter().map(|side| {
        let f = tool.face(side.face);
        let use_ = &f.loops[side.lp][side.at];
        let uv = use_.pcurve.at(mid, e, &f.surface, tool.vertices());
        let normal = f.surface.normal(uv).unwrap_or([0.; 3]);
        let into = cross(normal, d);
        dot(n, into) / norm(d) * if f.reversed != use_.reversed { -1. } else { 1. }
    });
    let rises: Vec<f64> = rises.collect();
    rises.iter().any(|x| *x > 1e-9) && rises.iter().any(|x| *x < -1e-9)
}

/// The surfaces a motion keeps that have an edge of the tool in them, and so
/// what that sweeps.
pub(super) fn slid(tool: &Brep, path: &Trajectory, span: [f64; 2]) -> Vec<Slid> {
    let steps = steps(path, span);
    let size = tool.size();
    let Some(kept) = kept(&steps, size) else { return vec![] };
    let near = 1e-9 * size;
    // The level of each edge that keeps to one.
    let level = |p: V| match kept {
        Kept::Planes(n) => dot(n, p),
        Kept::Cylinders(o, a) => norm(cross(sub(p, o), a)),
    };
    let levels = |tool: &Brep| {
        let mut out: Vec<(f64, usize)> = vec![];
        for (i, e) in tool.edges().iter().enumerate() {
            let EdgeCurve::Curve(c) = &e.curve else { continue };
            let at = |k: usize| level(c.point(e.t[0] + (e.t[1] - e.t[0]) * k as f64 / 16.));
            let l = at(0);
            if (0..=16).all(|k| (at(k) - l).abs() <= near)
                && (matches!(kept, Kept::Planes(_)) || l > 1e-6 * size) {
                out.push((l, i));
            }
        }
        out
    };
    // One that ends where it began has no first pose and no last one, and is
    // traced with the tool as it is: what a face has in a plane is then a rim
    // of the plane's own. For any other the tool is parted there.
    let shut = shuts(&steps, size);
    let whole = std::sync::Arc::new(tool.clone());
    let mut levels_of = levels(tool);
    // The edges come before the faces that touch a plane of the kept ones.
    let edges = tool.edges().len();
    if let (Kept::Planes(n), true) = (&kept, shut) {
        levels_of.extend(ridge_levels(tool, *n).into_iter().map(|(l, f)| (l, edges + f)));
    }
    levels_of.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let mut out = vec![];
    for group in levels_of.chunk_by(|a, b| b.0 - a.0 <= 2. * near) {
        let mut parted = None;
        if let (Kept::Planes(n), false) = (&kept, shut) {
            let n = *n;
            let through = |&(_, i): &(f64, usize)| match &tool.edges()[i].curve {
                EdgeCurve::Curve(c) => goes_through(tool, i, c, n),
                _ => true,
            };
            if group.iter().all(through) {
                continue;
            }
            parted = divide::part_through(tool, n, group[0].0);
        }
        let frame = match kept {
            Kept::Planes(n) => Frame::about(scale(n, group[0].0), n),
            Kept::Cylinders(o, a) => Frame::about(o, a),
        };
        let surface = match kept {
            Kept::Planes(_) => Surface::Plane(frame),
            Kept::Cylinders(..) => Surface::Cylinder(frame, group[0].0),
        };
        let mut lying: Vec<usize> = group.iter().map(|g| g.1).filter(|&i| i < edges).collect();
        // Nothing slides where two faces go through it as one, their edge a
        // line drawn on them and no more.
        let surface = Flat::new(surface);
        if lying.len() == group.len() && lying.iter().all(|&i| drawn_on(tool, &surface, i)) {
            continue;
        }
        let source = match parted {
            Some((b, face_of)) => {
                let on = |l: &(f64, usize)| (l.0 - group[0].0).abs() <= 2. * near;
                lying = levels(&b).into_iter().filter(on).map(|l| l.1).collect();
                let edge_of = (0..b.edges().len()).map(|i| same_edge(&b, i, tool, near)).collect();
                (std::sync::Arc::new(b), edge_of, face_of)
            }
            None => (
                whole.clone(),
                (0..tool.edges().len()).map(Some).collect(),
                (0..tool.faces().len()).collect(),
            ),
        };
        match read(source, surface, &lying, &steps, shut, size) {
            Ok(mut s) => {
                if !shut {
                    s.turnings = s.turned(path);
                }
                out.push(s)
            }
            Err(why) => {
                if crate::timing() {
                    eprintln!(
                        "a kept surface at {:.4} is not a sheet of its own: {why}",
                        group[0].0,
                    )
                }
            }
        }
    }
    out
}

/// The edge of `whole` that an edge of its parted self is a stretch of.
fn same_edge(parted: &Brep, i: usize, whole: &Brep, near: f64) -> Option<usize> {
    let e = &parted.edges()[i];
    let EdgeCurve::Curve(c) = &e.curve else { return None };
    let at = [0.25, 0.5, 0.75].map(|f| e.t[0] + (e.t[1] - e.t[0]) * f);
    whole.edges().iter().position(|w| {
        let EdgeCurve::Curve(d) = &w.curve else { return false };
        at.iter().all(|&t| t > w.t[0] && t < w.t[1] && norm(sub(c.point(t), d.point(t))) <= near)
    })
}

/// The tool a kept surface is read from, and what its edges and faces are of
/// the swept one.
type Source = (std::sync::Arc<Brep>, Vec<Option<usize>>, Vec<usize>);

fn read(
    (tool, edge_of, face_of): Source,
    body: Flat,
    edges: &[usize],
    steps: &[(f64, Motion, [f64; 2])],
    shut: bool,
    size: f64,
) -> Result<Slid, &'static str> {
    let part = tool;
    let tool = &*part;
    let near = 1e-9 * size;
    // A face lies in it if it is on such a surface and has an edge there.
    let inside = |f: usize| {
        let s = &tool.faces()[f].surface;
        match (s, &body.surface) {
            (Surface::Plane(g), Surface::Plane(f)) => norm(cross(g.z, f.z)) < 1e-9
                && body.height(g.o).abs() <= near,
            (Surface::Cylinder(g, r), Surface::Cylinder(f, q)) => {
                (r - q).abs() <= near && norm(cross(g.z, f.z)) < 1e-9
                    && norm(cross(sub(g.o, f.o), f.z)) <= near
            }
            _ => false,
        }
    };
    let faces: Vec<usize> = (0..tool.faces().len()).filter(|&f| inside(f)).collect();
    let mut rims = vec![];
    for &i in edges {
        rims.push(rim(tool, &body, i, &faces, shut, size)?);
    }
    if shut && matches!(body.surface, Surface::Plane(_)) {
        sections(tool, &body, edges, &faces, size, &mut rims)?;
        return settle((part, edge_of, face_of), body, faces, rims, steps, size);
    }
    // Every other face is on one side of it, or crosses it in a circle.
    for (i, f) in tool.faces().iter().enumerate().filter(|(i, _)| !faces.contains(i)) {
        let d = trim::Domain::new(tool, i);
        const EVERY: usize = 24;
        let at =
            |j: usize, k: usize| d.lo[j] + (d.hi[j] - d.lo[j]) * (k as f64 + 0.5) / EVERY as f64;
        let inner = (0..EVERY * EVERY)
            .map(|k| [at(0, k % EVERY), at(1, k / EVERY)])
            .filter(|&uv| d.contains(tool, i, uv));
        let h: Vec<f64> = inner.map(|uv| body.height(f.surface.point(uv))).collect();
        let crosses = h.iter().any(|h| *h > 1e-6 * size) && h.iter().any(|h| *h < -1e-6 * size);
        let before = rims.len();
        for (g, r) in circles(&f.surface, &body, near) {
            let circle = Curve::Circle(g, r);
            let on = |&k: &usize| {
                let p = circle.point(std::f64::consts::TAU * k as f64 / 64.);
                d.contains(tool, i, f.surface.inverse(p))
            };
            let on = (0..64).filter(on).count();
            // One that is an edge is known.
            let edge = rims.iter().any(|q: &Rim| q.round() && same_circle(&q.curve, g, r, near));
            match on {
                _ if edge => {}
                0 => {}
                64 => rims.push(crossing(&body, i, f, circle)?),
                _ => return Err("a face of the tool goes through it"),
            }
        }
        if crosses && rims.len() == before {
            return Err("a face of the tool goes through it");
        }
    }
    settle((part, edge_of, face_of), body, faces, rims, steps, size)
}

/// The curves in a kept plane of the faces that are not in it.
fn sections(
    tool: &Brep,
    body: &Flat,
    edges: &[usize],
    faces: &[usize],
    size: f64,
    rims: &mut Vec<Rim>,
) -> Result<(), &'static str> {
    let near = 1e-9 * size;
    let feet = feet(tool, body, edges, near);
    for (i, f) in tool.faces().iter().enumerate().filter(|(i, _)| !faces.contains(i)) {
        let Some(found) = slid_section::curves(&f.surface, body, near) else {
            if through(tool, body, i, size) {
                return Err("a face of the tool goes through it in no simple curve");
            }
            continue;
        };
        for (curve, ridge) in found {
            // One that is an edge all round is known.
            let whole = |q: &Rim| match &curve {
                Curve::Circle(g, r) => q.edge.is_some() && q.round() && same_circle(&q.curve, *g, *r, near),
                _ => false,
            };
            if rims.iter().any(whole) {
                continue;
            }
            for (t, ends) in slid_section::within(tool, i, &curve, &feet, near)? {
                let (p, d) = curve.d1(0.5 * (t[0] + t[1]));
                // One that is an edge is known.
                let known = |q: &Rim| q.edge.is_some() && q.far(body, body.at(p)) <= 100. * near;
                if rims.iter().any(known) {
                    continue;
                }
                let n = f.surface.normal(f.surface.inverse(p)).ok_or("a face without a normal")?;
                let n = scale(n, if f.reversed { -1. } else { 1. });
                let into = unit(cross(n, d));
                let bend = |w: V| f.surface.point(f.surface.inverse(add(p, scale(w, 1e-3 * size))));
                let back = scale(into, -1.);
                let sides = [(i, 0, n, into, bend(into)), (i, 0, n, back, bend(back))];
                let mut rim = if ridge {
                    if f.reversed {
                        return Err("a hollow of the tool touches it");
                    }
                    touching(body, &curve, t, &sides, size)
                } else {
                    beside(body, &curve, t, &sides, &[], size)?
                };
                // Two that end at one place have one number for it.
                rim.v = [0, 1].map(|k| ends[k].map_or(usize::MAX, |q| q.id));
                rim.feet = ends;
                rims.push(rim);
            }
        }
    }
    Ok(())
}

/// Whether face `i` is on both sides of the surface.
fn through(tool: &Brep, body: &Flat, i: usize, size: f64) -> bool {
    let f = &tool.faces()[i];
    let d = trim::Domain::new(tool, i);
    const EVERY: usize = 24;
    let at = |j: usize, k: usize| d.lo[j] + (d.hi[j] - d.lo[j]) * (k as f64 + 0.5) / EVERY as f64;
    let inner = (0..EVERY * EVERY)
        .map(|k| [at(0, k % EVERY), at(1, k / EVERY)])
        .filter(|&uv| d.contains(tool, i, uv));
    let h: Vec<f64> = inner.map(|uv| body.height(f.surface.point(uv))).collect();
    h.iter().any(|h| *h > 1e-6 * size) && h.iter().any(|h| *h < -1e-6 * size)
}

fn settle(
    (tool, edge_of, face_of): Source,
    body: Flat,
    faces: Vec<usize>,
    rims: Vec<Rim>,
    steps: &[(f64, Motion, [f64; 2])],
    size: f64,
) -> Result<Slid, &'static str> {
    let first = &steps[0].1;
    let [x, y, z] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|e| first.vector(e));
    let r = [0, 1, 2].map(|i| [x[i], y[i], z[i]]);
    let space = Flat::new(body.surface.moved(&Rigid { r, t: first.point([0.; 3]) }));
    let mut lo = [f64::MAX; 2];
    let mut hi = [f64::MIN; 2];
    for rim in &rims {
        for k in 0..=64 {
            let p = body.at(rim.curve.point(rim.t[0] + (rim.t[1] - rim.t[0]) * k as f64 / 64.));
            for j in 0..2 {
                lo[j] = lo[j].min(p[j]);
                hi[j] = hi[j].max(p[j]);
            }
        }
    }
    let middle = [0, 1].map(|j| 0.5 * (lo[j] + hi[j]));
    let reach = 0.6 * (hi[0] - lo[0]).hypot(hi[1] - lo[1]) + 1e-6 * size;
    let mut steps = steps.to_vec();
    let at = body.point(middle);
    let rate = |m: Motion| {
        let w = Twist::body(m);
        let v = body.vector(at, w.velocity(at));
        // On a cylinder every point goes as far.
        let turn = if body.round.is_some() { 0. } else { norm(w.omega) };
        [v[0].hypot(v[1]), turn]
    };
    let mut last = rate(steps[0].1);
    for i in 1..steps.len() {
        let next = rate(steps[i].1);
        let h = steps[i].0 - steps[i - 1].0;
        let before = steps[i - 1].2;
        steps[i].2 = [0, 1].map(|k| before[k] + h * (1.1 * last[k].max(next[k])));
        last = next;
    }
    let turns = closed::lag(steps[steps.len() - 1].0, steps[0].0) == 0.;
    Ok(Slid {
        tool,
        edge_of,
        face_of,
        body,
        space,
        faces,
        rims,
        turnings: vec![],
        middle,
        reach,
        steps,
        turns,
    })
}

/// Whether an edge in the surface has one normal on both its faces all along,
/// and the surface has another.
fn drawn_on(tool: &Brep, body: &Flat, i: usize) -> bool {
    let e = &tool.edges()[i];
    let EdgeCurve::Curve(curve) = &e.curve else { return false };
    (0..=8).all(|k| {
        let u = e.t[0] + (e.t[1] - e.t[0]) * k as f64 / 8.;
        let up = body.normal(curve.point(u));
        let normals = tool.edge_uses(crate::topo::EdgeId::new(i)).iter().map(|side| {
            let f = tool.face(side.face);
            let uv = f.loops[side.lp][side.at].pcurve.at(u, e, &f.surface, tool.vertices());
            f.surface.normal(uv).map(|n| scale(n, if f.reversed { -1. } else { 1. }))
        });
        let Some(n) = normals.collect::<Option<Vec<V>>>() else { return false };
        n.len() == 2 && dot(n[0], n[1]) > 1. - 1e-9 && dot(n[0], up).abs() < 1. - 1e-6
    })
}

/// An edge in the surface, with what of the tool is beside it.
fn rim(
    tool: &Brep,
    body: &Flat,
    i: usize,
    faces: &[usize],
    shut: bool,
    size: f64,
) -> Result<Rim, &'static str> {
    let e = &tool.edges()[i];
    let EdgeCurve::Curve(curve) = &e.curve else { return Err("an edge without a curve") };
    let mid = 0.5 * (e.t[0] + e.t[1]);
    let (_, d) = curve.d1(mid);
    let mut ways = vec![];
    for (k, side) in tool.edge_uses(crate::topo::EdgeId::new(i)).iter().enumerate() {
        let f = tool.face(side.face);
        let c = &f.loops[side.lp][side.at];
        let uv = c.pcurve.at(mid, e, &f.surface, tool.vertices());
        let n = f.surface.normal(uv).ok_or("a face without a normal at its edge")?;
        let n = scale(n, if f.reversed { -1. } else { 1. });
        let into = unit(scale(cross(n, d), if c.reversed { -1. } else { 1. }));
        let p = curve.point(mid);
        let bend = f.surface.point(f.surface.inverse(add(p, scale(into, 1e-3 * size))));
        ways.push((side.face.index(), k, n, into, bend));
    }
    // The seam of a round face, which it touches the surface along.
    let round = |f: &crate::topo::Face| {
        !f.reversed && matches!(f.surface, Surface::Cylinder(..) | Surface::Torus(..))
    };
    let up = body.normal(curve.point(mid));
    let plane = matches!(body.surface, Surface::Plane(_));
    let touches = shut && plane && ways.len() == 2 && ways.iter().all(
        |w: &(usize, usize, V, V, V)| {
            !faces.contains(&w.0) && dot(w.2, up).abs() > 1. - 1e-9 && round(&tool.faces()[w.0])
        }
    );
    let mut rim = if touches {
        touching(body, curve, e.t, &ways, size)
    } else {
        beside(body, curve, e.t, &ways, faces, size)?
    };
    rim.edge = Some(i);
    rim.v = e.v.map(|v| v.index());
    Ok(rim)
}

/// A circle the face `i` crosses the surface in.
fn crossing(
    body: &Flat,
    i: usize,
    f: &crate::topo::Face,
    circle: Curve,
) -> Result<Rim, &'static str> {
    let t = [0., std::f64::consts::TAU];
    let (p, d) = circle.d1(0.5 * t[1]);
    let n = f.surface.normal(f.surface.inverse(p)).ok_or("a face without a normal")?;
    let n = scale(n, if f.reversed { -1. } else { 1. });
    let into = unit(cross(n, d));
    beside(body, &circle, t, &[(i, 0, n, into, p), (i, 0, n, scale(into, -1.), p)], &[], 1.)
}

fn same_circle(c: &Curve, g: Frame, r: f64, near: f64) -> bool {
    matches!(c, Curve::Circle(f, q) if (q - r).abs() <= near && norm(sub(f.o, g.o)) <= near)
}

/// Where a surface of revolution about the kept surface's own normal or axis,
/// or a plane across that, meets it.
pub(super) fn circles(s: &Surface, body: &Flat, near: f64) -> Vec<(Frame, f64)> {
    let f = *body.surface.frame();
    let g = *s.frame();
    if norm(cross(f.z, g.z)) > 1e-9 {
        return vec![];
    }
    let hand = dot(f.z, g.z).signum();
    // Its middle, on its own axis, and the radius there.
    let at = |h: f64, r: f64| (Frame::new(add(g.o, scale(g.z, h)), f.z, f.x), r);
    match (&body.surface, s) {
        (Surface::Cylinder(_, r), Surface::Plane(_)) => {
            let o = add(f.o, scale(f.z, dot(sub(g.o, f.o), f.z)));
            vec![(Frame::new(o, f.z, f.x), *r)]
        }
        (Surface::Plane(_), _) => {
            // The level of the plane up the surface's own axis.
            let h = -body.height(g.o) * hand;
            match s {
                Surface::Cylinder(_, r) => vec![at(h, *r)],
                Surface::Sphere(_, r) if h.abs() < r - near => vec![at(h, (r * r - h * h).sqrt())],
                Surface::Torus(_, a, r) if h.abs() < r - near => {
                    let w = (r * r - h * h).sqrt();
                    [a + w, a - w].into_iter().filter(|r| *r > near).map(|r| at(h, r)).collect()
                }
                Surface::Cone(..) => {
                    // From any point of it, by its own slope.
                    let (p, _, d) = s.d1([0., 0.]);
                    let up = dot(d, g.z);
                    if up.abs() < 1e-12 {
                        return vec![];
                    }
                    let q = add(p, scale(d, (h - dot(sub(p, g.o), g.z)) / up));
                    let r = norm(cross(sub(q, g.o), g.z));
                    if r > near { vec![at(h, r)] } else { vec![] }
                }
                _ => vec![],
            }
        }
        _ => vec![],
    }
}

/// How steep a face that leaves along the surface is taken to be: less than
/// any that does not.
const LEAN: f64 = 1e-3;

/// The image of a curve in the surface.
fn shape(body: &Flat, curve: &Curve, t: [f64; 2], size: f64) -> Shape {
    let [a, b] = t;
    let at = |u: f64| {
        let (p, d) = curve.d1(u);
        (body.at(p), body.vector(p, d))
    };
    let same = |a: P2, b: P2| body.short(sub2(a, b)).iter().all(|x| x.abs() < 1e-9 * size);
    let (p, d) = at(a);
    let line = (0..=8).all(|k| {
        let u = (b - a) * k as f64 / 8.;
        same(at(a + u).0, [p[0] + u * d[0], p[1] + u * d[1]])
    });
    match (curve, &body.surface) {
        _ if line => Shape::Line { a: p, d, from: a },
        (Curve::Circle(f, r), Surface::Plane(_)) => {
            let axes = [f.x, f.y].map(|x| body.vector(f.o, x));
            Shape::Arc { c: body.at(f.o), r: *r, left: left(axes[0], axes[1]) > 0., axes }
        }
        _ => {
            let n = 96;
            Shape::Free(
                (0..=n)
                    .map(|k| a + (b - a) * k as f64 / n as f64)
                    .map(|u| (u, at(u).0))
                    .collect()
            )
        }
    }
}

/// A curve the tool touches the surface along and no more, with the face to
/// each side of it.
fn touching(
    body: &Flat,
    curve: &Curve,
    t: [f64; 2],
    sides: &[(usize, usize, V, V, V)],
    size: f64,
) -> Rim {
    let (p, d) = curve.d1(0.5 * (t[0] + t[1]));
    let run = body.vector(p, d);
    let half = if dot(sides[0].2, body.normal(p)) > 0. { UNDER } else { OVER };
    let wall = |&(face, of, _, into, _): &(usize, usize, V, V, V)| {
        let lean = left(run, body.vector(p, into)).signum();
        Wall { face, side: half, lean, of, along: false }
    };
    let mut enters = [[0; 2]; 2];
    enters[half] = [1, 1];
    Rim {
        edge: None,
        curve: curve.clone(),
        t,
        v: [usize::MAX; 2],
        shape: shape(body, curve, t, size),
        beside: [[false; 2]; 2],
        enters,
        walls: sides.iter().map(wall).collect(),
        ridge: Some(half),
        feet: [None; 2],
    }
}

/// A curve in the surface, with what of the tool is beside it between two
/// faces, each by its number, the use of the edge, its outward normal at the
/// middle, the way into it from there, and a point of it a little that way.
fn beside(
    body: &Flat,
    curve: &Curve,
    t: [f64; 2],
    sides: &[(usize, usize, V, V, V)],
    faces: &[usize],
    size: f64,
) -> Result<Rim, &'static str> {
    let mid = 0.5 * (t[0] + t[1]);
    let shape = shape(body, curve, t, size);
    // A little way into each face, across the edge at its middle.
    let (p, d) = curve.d1(mid);
    let run = body.vector(p, d);
    let run = [run[0] / run[0].hypot(run[1]), run[1] / run[0].hypot(run[1])];
    let up = body.normal(p);
    let mut ways = vec![];
    let mut walls = vec![];
    let level = |q: V| dot(sub(q, p), up);
    for &(index, k, n, into, bend) in sides {
        let across = left(run, body.vector(p, into));
        // The angle from the edge's right, through under the surface, and
        // which way the material is of the face as the angle grows.
        let (rise, lean) = if faces.contains(&index) {
            (0., across.signum())
        } else {
            let mut rise = dot(into, up);
            let along = rise.abs() < 1e-9;
            // One that leaves along the surface bends away from it, to one
            // side, and only that is of account.
            if along {
                let off = level(bend);
                if off.abs() < 1e-12 * size {
                    return Err("a face of the tool lies along it at an edge");
                }
                rise = LEAN * off.signum();
            } else if rise.abs() < LEAN {
                return Err("a face of the tool all but touches it along an edge");
            }
            let (side, lean) = (usize::from(rise > 0.), across / rise.abs());
            walls.push(Wall { face: index, side, lean, of: k, along });
            (rise, across)
        };
        ways.push((rise, lean, n));
    }
    if ways.len() != 2 {
        return Err("an edge without two faces");
    }
    // Ways out from the edge by angle: 0 to its right, a quarter turn along
    // the normal, a half to its left. The material lies between the faces.
    let angle = |w: &(f64, f64, V)| w.0.atan2(-w.1).rem_euclid(std::f64::consts::TAU);
    let right = unit(cross(d, up));
    let of = |w: &(f64, f64, V)| (
        angle(w),
        dot(w.2, sub(scale(up, angle(w).cos()), scale(right, angle(w).sin()))) < 0.,
    );
    // `true` where the material begins as the angle grows.
    let mut turns = [of(&ways[0]), of(&ways[1])];
    turns.sort_by(|a, b| a.0.total_cmp(&b.0));
    if turns[0].1 == turns[1].1 {
        return Err("an edge whose faces do not hold the tool between them");
    }
    let solid = |x: f64| {
        let x = x.rem_euclid(std::f64::consts::TAU);
        // Of the last face passed.
        if x > turns[1].0 { turns[1].1 } else if x > turns[0].0 { turns[0].1 } else { turns[1].1 }
    };
    let flat = 1e-6;
    let pi = std::f64::consts::PI;
    let beside = [
        [solid(pi + flat), solid(2. * pi - flat)],
        [solid(pi - flat), solid(flat)],
    ];
    // A point under the surface that crosses from the left to the right goes
    // by the half turn below, from pi to 2 pi, and one over it from pi to 0.
    let within = |lo: f64, hi: f64, begins: bool| {
        turns.iter().filter(|t| t.0 > lo + flat && t.0 < hi - flat && t.1 == begins).count() as i32
    };
    let enters = [
        [within(pi, 2. * pi, true), within(pi, 2. * pi, false)],
        [within(0., pi, false), within(0., pi, true)],
    ];
    Ok(Rim {
        edge: None,
        curve: curve.clone(),
        t,
        v: [usize::MAX; 2],
        shape,
        beside,
        enters,
        walls,
        ridge: None,
        feet: [None; 2],
    })
}

/// One crossing of a rim on a way through the tool.
struct Pass {
    /// Where on the way.
    at: f64,
    rim: usize,
    /// Whether it comes from the edge's left.
    left: bool,
}

/// A way of a point through the figures: where it is, and how it goes.
trait Way {
    fn at(&self, i: usize) -> (f64, P2, P2);
    fn between(&self, x: f64) -> Option<(P2, P2)>;
}

struct Carried<'a, 'b> {
    slid: &'a Slid,
    path: &'b Trajectory,
    p: V,
}
impl Carried<'_, '_> {
    fn read(&self, m: Motion) -> (P2, P2) {
        let q = m.inverse().point(self.p);
        let v = Twist::body(m).velocity(q);
        let b = &self.slid.body;
        (b.at(q), b.vector(q, scale(v, -1.)))
    }
}
impl Way for Carried<'_, '_> {
    fn at(&self, i: usize) -> (f64, P2, P2) {
        let (t, m, _) = self.slid.steps[i];
        let (q, v) = self.read(m);
        (t, q, v)
    }
    fn between(&self, x: f64) -> Option<(P2, P2)> {
        self.path.at(x).ok().map(|m| self.read(m))
    }
}

/// A straight way out of the figures.
struct Straight {
    from: P2,
    way: P2,
    step: f64,
}
impl Way for Straight {
    fn at(&self, i: usize) -> (f64, P2, P2) {
        let x = i as f64 * self.step;
        (x, [self.from[0] + x * self.way[0], self.from[1] + x * self.way[1]], self.way)
    }
    fn between(&self, x: f64) -> Option<(P2, P2)> {
        Some(([self.from[0] + x * self.way[0], self.from[1] + x * self.way[1]], self.way))
    }
}

impl Slid {
    /// The crossings of one rim over a step of a way, found by its signed
    /// distance and the rate of that: one where the sign changes, and two or
    /// none where it comes nearer and goes away again.
    fn passes(
        &self,
        way: &dyn Way,
        r: usize,
        a: (f64, P2, P2),
        b: (f64, P2, P2),
        out: &mut Vec<Pass>,
    ) {
        let (rim, flat) = (&self.rims[r], &self.body);
        let read = |q: P2, v: P2| {
            let (f, u, run) = rim.off(flat, q);
            (f, left(run, v), u)
        };
        let far = flat.round.map_or(f64::MAX, |l| 0.25 * l);
        let (fa, fb) = (read(a.1, a.2), read(b.1, b.2));
        if fa.0.abs() > far || fb.0.abs() > far {
            return;
        }
        let mut found = |mut lo: (f64, f64), mut hi: (f64, f64)| {
            // The sign changes from one to the other.
            let from = lo.1 > 0.;
            let mut x = lo.0 + (hi.0 - lo.0) * lo.1 / (lo.1 - hi.1);
            let mut u = f64::NAN;
            for _ in 0..60 {
                let Some((q, v)) = way.between(x) else { return };
                let (f, d, at) = read(q, v);
                u = at;
                if (f > 0.) == from { lo = (x, f) } else { hi = (x, f) }
                if f.abs() < 1e-13 * self.reach
                    || hi.0 - lo.0 <= 4. * f64::EPSILON * hi.0.abs().max(lo.0.abs()) {
                    break;
                }
                let next = x - f / d;
                x = if next > lo.0 && next < hi.0 { next } else { 0.5 * (lo.0 + hi.0) };
            }
            if rim.on(u) {
                out.push(Pass { at: x, rim: r, left: from });
            }
        };
        let (l, h) = ((a.0, fa.0), (b.0, fb.0));
        if (fa.0 > 0.) != (fb.0 > 0.) {
            found(l, h);
            return;
        }
        let side = if fa.0 > 0. { 1. } else { -1. };
        if side * fa.1 >= 0. || side * fb.1 <= 0. {
            return;
        }
        // The nearest it comes, where the rate changes sign.
        let (mut x0, mut x1) = (a.0, b.0);
        let (mut d0, mut d1) = (side * fa.1, side * fb.1);
        for _ in 0..60 {
            let x = (x0 - (x1 - x0) * d0 / (d1 - d0)).clamp(
                x0 + 0.05 * (x1 - x0),
                x1 - 0.05 * (x1 - x0),
            );
            let Some((q, v)) = way.between(x) else { return };
            let (f, d, _) = read(q, v);
            if side * f <= 0. {
                found(l, (x, f));
                found((x, f), h);
                return;
            }
            // Too far to come down to it any more.
            if side * f > (-d0).max(d1) * (x1 - x0) || x1 - x0 < 1e-12 * (b.0 - a.0) {
                return;
            }
            if side * d < 0. { (x0, d0) = (x, side * d) } else { (x1, d1) = (x, side * d) }
        }
    }

    fn far(&self, q: P2) -> f64 {
        // Nothing is nearer than the disc about them all.
        let w = self.body.short(sub2(q, self.middle));
        let out = w[0].hypot(w[1]) - self.reach;
        if out > 0.1 * self.reach {
            return out;
        }
        self.rims.iter().map(|r| r.far(&self.body, q)).fold(f64::MAX, f64::min)
    }

    /// Whether the tool is just under and just over a point of the surface.
    fn within(&self, q: P2) -> [bool; 2] {
        // Along a cylinder, and any way at all on a plane.
        let way = if self.body.round.is_some() { [0., 1.] } else { [0.836_147_9, 0.548_498_3] };
        let line = Straight { from: q, way, step: self.reach / 48. };
        let w = self.body.short(sub2(q, self.middle));
        let last = ((w[0].hypot(w[1]) + self.reach) / line.step).ceil() as usize + 1;
        let mut i = 0;
        while i < last {
            let a = line.at(i);
            let n = (self.far(a.1) / line.step).floor() as usize;
            if n > 0 {
                i += n;
                continue;
            }
            let b = line.at(i + 1);
            let mut found = vec![];
            (0..self.rims.len()).for_each(|r| self.passes(&line, r, a, b, &mut found));
            if let Some(p) = found.iter().min_by(|a, b| a.at.total_cmp(&b.at)) {
                let rim = &self.rims[p.rim];
                return rim.beside.map(|b| b[usize::from(!p.left)]);
            }
            i += 1;
        }
        [false; 2]
    }

    /// How often the tool comes over a point of the surface. One it stands
    /// over from the first counts once, but on a circle of times, where it has
    /// come there or never leaves.
    pub fn count(&self, path: &Trajectory, p: V) -> Cover {
        let way = Carried { slid: self, path, p };
        let mut a = way.at(0);
        let first = self.within(a.1);
        let mut n = first.map(|x| i32::from(x && !self.turns));
        let mut i = 0;
        let last = self.steps.len() - 1;
        let mut found = vec![];
        while i < last {
            let d = self.far(a.1);
            let w = self.body.short(sub2(a.1, self.middle));
            let arm = w[0].hypot(w[1]) + d;
            let gone = |j: usize| {
                let (x, y) = (self.steps[i].2, self.steps[j].2);
                y[0] - x[0] + arm * (y[1] - x[1])
            };
            // As far on as it can go and not come to an edge.
            let (mut lo, mut hi) = (i, last + 1);
            let mut step = 1;
            while lo + step <= last && gone(lo + step) < d {
                lo += step;
                step *= 2;
            }
            hi = hi.min(lo + step);
            while hi - lo > 1 {
                let mid = (lo + hi) / 2;
                if gone(mid) < d { lo = mid } else { hi = mid }
            }
            if lo > i {
                i = lo;
                a = way.at(i);
                continue;
            }
            let b = way.at(i + 1);
            found.clear();
            (0..self.rims.len()).for_each(|r| self.passes(&way, r, a, b, &mut found));
            for p in &found {
                let e = self.rims[p.rim].enters;
                (0..2).for_each(|k| n[k] += e[k][usize::from(!p.left)]);
            }
            (a, i) = (b, i + 1);
        }
        Cover { times: n, ever: [0, 1].map(|k| first[k] || n[k] > 0) }
    }
}

impl Cover {
    /// Which way the solid's boundary faces there: along the normal, against
    /// it, or not at all.
    pub fn faces(self) -> i32 {
        i32::from(self.ever[UNDER]) - i32::from(self.ever[OVER])
    }
    /// The degree on the way through from the half `from` to the other. It is
    /// nought where the tool never leaves, as it is outside, and the boundary
    /// between those two is gone through as a sheet with one stretch behind it.
    fn degrees(self, from: usize) -> Vec<i32> {
        let always = |k: usize| self.ever[k] && self.times[k] == 0;
        let to = 1 - from;
        let mut out = vec![self.times[from]];
        if always(from) != always(to) {
            out.push(1);
        }
        out.push(self.times[to]);
        out
    }
}

impl Slid {
    fn turned(&self, path: &Trajectory) -> Vec<(usize, f64)> {
        let tool = &self.tool;
        let ends: BTreeSet<usize> =
            self.rims.iter().filter(|r| !r.round()).flat_map(|r| r.v).collect();
        let mut out = vec![];
        for (i, e) in tool.edges().iter().enumerate() {
            let EdgeCurve::Curve(c) = &e.curve else { continue };
            if self.rims.iter().any(|r| r.edge == Some(i)) {
                continue;
            }
            for k in (0..2).filter(|&k| ends.contains(&e.v[k].index())) {
                let (p, d) = c.d1(e.t[k]);
                if dot(self.body.normal(p), d).abs() > 1e-9 * norm(d) {
                    continue;
                }
                let way = self.body.vector(p, d);
                let read =
                    |m: Motion| left(self.body.vector(p, Twist::body(m).velocity(p)), way) > 0.;
                for w in self.steps.windows(2) {
                    let up = read(w[0].1);
                    if up == read(w[1].1) {
                        continue;
                    }
                    let (mut lo, mut hi) = (w[0].0, w[1].0);
                    while hi - lo > 1e-15 {
                        let mid = 0.5 * (lo + hi);
                        let Ok(m) = path.at(mid) else { break };
                        if mid <= lo || mid >= hi {
                            break;
                        }
                        if read(m) == up { lo = mid } else { hi = mid }
                    }
                    out.push((e.v[k].index(), 0.5 * (lo + hi)));
                }
            }
        }
        // Every edge there may turn at one instant.
        out.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        out.dedup_by(|a, b| a.0 == b.0 && (a.1 - b.1).abs() < 1e-9);
        out
    }
}

impl Envelope<'_> {
    /// Whether a source lies in a kept surface, and has no sheet itself.
    pub(super) fn lies(&self, g: Generator) -> bool {
        match g {
            Generator::Edge(i) => self.lying[0][i],
            Generator::Face(i) | Generator::Start(i) | Generator::End(i) => self.lying[1][i],
            _ => false,
        }
    }

    /// Whether a point of a face is where that touches a kept surface that has
    /// a sheet. It is a contact there at every instant, and the sheet is that
    /// surface, not the face's.
    pub(super) fn touches(&self, i: usize, p: V, n: V) -> bool {
        self.slid.iter().any(|s| {
            let mut walls = s.rims.iter().flat_map(|r| &r.walls);
            let along = walls.any(|w| s.face_of[w.face] == i && w.along);
            along && s.body.height(p).abs() < 1e-9 * self.size
                && norm(cross(s.body.normal(p), n)) < 1e-7 * norm(n)
        })
    }

    /// How a ridge of face `j` runs at a place that is on one, where every
    /// contact is of the kept surface it touches there.
    pub(super) fn ridge(&self, j: usize, p: V) -> Option<V> {
        let near = 1e-7 * self.size;
        self.slid.iter().filter(|s| s.body.height(p).abs() < near).find_map(|s| {
            let q = s.body.at(p);
            let on = |r: &&Rim| r.ridge.is_some() && r.walls.iter().any(|w| w.face == j) && r.far(&s.body, q) < near;
            let r = s.rims.iter().find(on)?;
            normalised(r.d1(&s.body, r.off(&s.body, q).1).1)
        })
    }

    /// The crossings of a line with the kept surfaces, each as often as the
    /// degree changes there.
    pub(super) fn slid_events(&self, line: Line, hits: &mut Vec<Hit>) {
        for (k, s) in self.slid.iter().enumerate() {
            for x in s.space.met(line.origin, line.dir) {
                let p = add(line.origin, scale(line.dir, x));
                let n = s.space.normal(p);
                let up = dot(n, line.dir) > 0.;
                let [u, v] = s.space.surface.inverse(p);
                let degrees = s.count(self.path, p).degrees(if up { UNDER } else { OVER });
                for w in degrees.windows(2) {
                    // Towards where it is less.
                    let normal = if (w[0] > w[1]) == up { n } else { scale(n, -1.) };
                    let hit = Hit {
                        generator: Generator::Slid(k),
                        args: [u, v, 0.],
                        normal,
                        point: p,
                        distance: x,
                    };
                    hits.extend(vec![hit; w[0].abs_diff(w[1]) as usize]);
                }
            }
        }
    }
}

impl Flat {
    /// Where a line crosses the surface.
    fn met(&self, p: V, d: V) -> Vec<f64> {
        let f = self.surface.frame();
        let ([x, y, z], [a, b, c]) = (f.local(p), f.dir_local(d));
        match self.surface {
            Surface::Cylinder(_, r) => {
                let (e, g, h) = (a * a + b * b, x * a + y * b, x * x + y * y - r * r);
                let root = g * g - e * h;
                if e < 1e-24 || root <= 0. {
                    return vec![];
                }
                let q = -(g + g.signum() * root.sqrt());
                let mut both = [q / e, h / q];
                both.sort_by(f64::total_cmp);
                both.to_vec()
            }
            _ if c.abs() > 1e-12 => vec![-z / c],
            _ => vec![],
        }
    }
}
