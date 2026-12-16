//! Sharp and uniformly rounded convex polyhedra under two relative
//! rotations. Build native faces under a strict clearance bound.
//! For rounded boxes also try a checked continuation graph and, at
//! a requested fit tolerance, a fitted fallback.
//! Preserve exposed planes, cylinders and spheres at both ends when
//! possible. The fallback charts use a cubical atlas. Both constructions
//! assign a single edge to each shared seam.
mod caps;
mod contact;
pub use contact::{RoundedEnvelope, RoundedPanel, RoundedProfile, RoundedCrossing, RoundedTrim, RoundedPoint, RoundedSection};
mod field;
mod polytope;
use crate::geom::{Curve, Frame, Surface};
use crate::nurbs::{interpolate_grid, BSpline};
use crate::space::{add, cross, dot, norm, scale, sub, unit};
use crate::topo::{Brep, Face, Pcurve};
use crate::trajectory::Trajectory;
use crate::util::{meter, par};
use crate::V;
use field::{Core, Field};
use std::sync::Arc;

const CORNERS: [[f64; 2]; 4] = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];

#[derive(Clone, Copy)]
enum Spine {
    Moving,
    Fixed(Frame),
    Ring(Frame, f64),
}

impl Spine {
    // Try a circle coaxial with the observer through the mean
    // meridian of the centre path. Only a circle inside the swept
    // volume with an empty axis can seed a periodic chart.
    fn ring(path: &Trajectory, [a, b]: [f64; 2], field: &Field, size: f64) -> Option<Self> {
        let Trajectory::Relative { observer, .. } = path else { return None };
        let screw = observer.screw()?;
        let mut f = Frame::about(screw.origin, screw.axis);
        let (mut height, mut radius) = (0., 0.);
        for i in 0..32 {
            let t = a + (b - a) * (i as f64 + 0.5) / 32.;
            let [x, y, z] = f.local(path.at(t).ok()?.point(field.core.frame.o));
            height += z / 32.;
            radius += (x * x + y * y).sqrt() / 32.;
        }
        f.o = f.at([0., 0., height]);
        if radius < size * 0.5 || field.at(f.o, 0.)?.0 <= 0. {
            return None;
        }
        let ring = Self::Ring(f, radius);
        for i in 0..128 {
            let o = ring.section(i as f64 / 128.)?.o;
            if field.at(o, 0.)?.0 >= 0. {
                return None;
            }
        }
        Some(ring)
    }

    fn section(self, turn: f64) -> Option<Frame> {
        let Self::Ring(f, radius) = self else { return None };
        let (s, c) = crate::util::fmath::sin_cos(std::f64::consts::TAU * turn);
        let o = f.at([c * radius, s * radius, 0.]);
        Some(Frame::new(o, f.dir([-s, c, 0.]), f.z))
    }
}

struct Atlas<'a> {
    spine: Spine,
    field: Field,
    path: &'a Trajectory,
    roll: [f64; 2],
    axis: V,
    size: f64,
    error: f64,
}

impl Atlas<'_> {
    // A tight bend may turn the moving frame back through the inner
    // wall. Estimate a common viewpoint from visible supporting planes.
    // These are only a placement heuristic. The fit is independently
    // checked against the continuous field.
    fn viewpoint(&self) -> Option<Frame> {
        let core = &self.field.core;
        let mut planes = Vec::new();
        let [a, b] = self.roll;
        let mut center = [0.; 3];
        for i in 0..=16 {
            let m = self.path.at(a + (b - a) * i as f64 / 16.).ok()?;
            center = add(center, scale(m.point(core.frame.o), 1. / 17.));
            for index in 0..125 {
                // Each coordinate is either free on the inner box
                // (-1,0,1) or on one of the two offset supports (±2).
                let ijk = [1, 5, 25].map(|s| (index / s % 5) as f64 - 2.);
                let n = ijk.map(|x| if x.abs() == 2. { x * 0.5 } else { 0. });
                if n == [0.; 3] {
                    continue;
                }
                let q = [0, 1, 2].map(|j| ijk[j].clamp(-1., 1.) * core.half[j]);
                let p = core.frame.at(add(q, scale(unit(n), core.radius)));
                let normal = m.vector(core.frame.dir(unit(n)));
                let x = m.point(p);
                if self.field.at(x, self.error)?.0 >= -self.error {
                    planes.push((x, normal));
                }
            }
        }
        for margin in [0.2, 0.1, 0.05, 0.02] {
            for _ in 0..12 {
                let mut moved = false;
                for &(x, n) in &planes {
                    let d = margin * self.size - dot(sub(x, center), n);
                    if d > self.error {
                        center = sub(center, scale(n, d));
                        moved = true;
                    }
                }
                if !moved {
                    break;
                }
            }
            if planes.iter().all(|&(x, n)| dot(sub(x, center), n) > 0.9 * margin * self.size) {
                break;
            }
        }
        let m = self.path.at((a + b) / 2.).ok()?;
        (self.field.at(center, 0.)?.0 < 0.)
            .then(|| Frame::new(center, m.vector(core.frame.z), m.vector(core.frame.x)))
    }

    // w selects a point of the spine. On the sides the transverse
    // direction is on the rim of a square. At w=±1 the same rays
    // extend over that square, closing the two end caps.
    fn ray(&self, [u, v, w]: V) -> Option<(V, V)> {
        match self.spine {
            Spine::Fixed(f) => return Some((f.o, unit(f.dir([u, v, w])))),
            Spine::Ring(..) => {
                let f = self.spine.section(w)?;
                return Some((f.o, unit(f.dir([u, v, 0.]))));
            }
            Spine::Moving => {}
        }
        let [a, b] = self.roll;
        let m = self.path.at(a + (b - a) * (w + 1.) / 2.).ok()?;
        let c = self.field.core.frame.o;
        let z = unit(m.velocity(c));
        if !(norm(cross(z, self.axis)) > 0.1) {
            return None;
        }
        let f = Frame::new(m.point(c), z, self.axis);
        Some((f.o, unit(f.dir([u, v, w]))))
    }

    fn exit(&self, coord: V) -> Option<V> {
        let (o, d) = self.ray(coord)?;
        let hi = match self.spine {
            Spine::Moving => 1.3 * self.size,
            Spine::Fixed(..) => 2. * self.size,
            Spine::Ring(_, r) => r.min(1.3 * self.size),
        };
        self.trace(o, d, hi)
    }

    fn trace(&self, o: V, d: V, mut hi: f64) -> Option<V> {
        let mut lo = 0.;
        let mut t = hi;
        for _ in 0..28 {
            let p = add(o, scale(d, t));
            let (gap, w, time) = self.field.witness(p, self.error)?;
            if gap.abs() <= self.error {
                // The field brackets the visible sheet. Use its analytic
                // contact when the normal foot stays inside that bracket.
                return Some(self.field.foot(p, time, gap).filter(|q| norm(sub(q.point, p)) <= 2. * self.error)
                    .map_or(p, |q| q.point));
            }
            if gap < 0. {
                if t == hi {
                    return None;
                }
                lo = t;
            } else {
                hi = t;
                let next = t - gap * norm(w) / dot(w, d);
                if next > lo && next < t {
                    t = next;
                    continue;
                }
            }
            t = (lo + hi) * 0.5;
        }
        None
    }

    fn fit(&self, n: [usize; 3], limit: f64, eps: f64) -> Option<Brep> {
        meter::go_on().ok()?;
        let mut shell = super::sew::Shell::default();
        let mut seen = [false; 256];
        let params = n.map(|k| (0..=k).map(|i| i as f64 / k as f64).collect::<Vec<_>>());
        let ring = matches!(self.spine, Spine::Ring(..));
        let (quarters, walls) = if ring { (4, 2) } else { (1, 3) };
        for quarter in 0..quarters {
            for k in 0..walls {
                for positive in [false, true] {
                    meter::go_on().ok()?;
                    let (i, j) = if positive { ((k + 1) % 3, (k + 2) % 3) } else { ((k + 2) % 3, (k + 1) % 3) };
                    let (us, vs) = (&params[i], &params[j]);
                    let coord = |u: f64, v: f64| {
                        let mut q = [if positive { 1. } else { -1. }; 3];
                        q[i] = 2. * u - 1.;
                        q[j] = 2. * v - 1.;
                        if ring {
                            q[2] = (quarter as f64 + (1. + q[2]) / 2.) / 4.;
                        }
                        q
                    };
                    let net = interpolate_grid(us, vs, 3, |a, b| {
                        self.exit(coord(us[a], vs[b])).unwrap_or([f64::NAN; 3])
                    })?;
                    let surface = Surface::BSpline(Frame::WORLD, Arc::new(net));
                    // Check between the interpolation sites, including
                    // seams, and reject folds in the fitted charts.
                    let checks = par::indices(2 * n[i] + 1, |a| {
                        for b in 0..=2 * n[j] {
                            if a % 2 == 0 && b % 2 == 0 {
                                continue;
                            }
                            let u = a as f64 / (2 * n[i]) as f64;
                            let v = b as f64 / (2 * n[j]) as f64;
                            let (p, du, dv) = surface.d1([u, v]);
                            let (gap, _) = self.field.at(p, limit)?;
                            if gap.abs() > limit - self.error || dot(cross(du, dv), self.ray(coord(u, v))?.1) <= 0.
                            {
                                if crate::debug() {
                                    eprintln!("rounded: chart {k} {positive} at {u} {v}, gap {gap}")
                                }
                                return None;
                            }
                        }
                        Some(())
                    });
                    if checks.contains(&None) {
                        return None;
                    }
                    let uv = CORNERS;
                    // The last quarter wraps onto the first by identity.
                    let corners = uv.map(|[u, v]| {
                        let id = (usize::from(positive) << k) | ((u as usize) << i) | ((v as usize) << j);
                        (id + 4 * quarter) % 16
                    });
                    sew(&mut shell, &mut seen, corners, surface)?;
                }
            }
        }
        let body = shell.finish(true).ok()?;
        body.check(eps).ok()?;
        self.validate(body, limit, eps)
    }

    fn validate(&self, body: Brep, limit: f64, eps: f64) -> Option<Brep> {
        // Check both sides of the result as well. A surface residual
        // alone cannot detect an entire missing lobe or a filled hole.
        let field = |p| self.field.at(p, limit).map_or(f64::NAN, |q| q.0);
        crate::swept::fitted::automatic::validate(&body, body.bounds(), &field, limit, eps, 8).ok()?;
        Some(body)
    }
}

// The increasing parameter direction owns each seam. Two adjacent
// faces share its endpoint keys and cubic control polygon exactly.
fn sew(
    shell: &mut super::sew::Shell,
    seen: &mut [bool; 256],
    corners: [usize; 4],
    surface: Surface,
) -> Option<()> {
    let Surface::BSpline(_, net) = &surface else { unreachable!() };
    let mut cycle = Vec::new();
    let uv = CORNERS;
    for edge in 0..4 {
        let next = (edge + 1) % 4;
        let walk = [corners[edge], corners[next]];
        let reversed = edge >= 2;
        let indices = if reversed { [next, edge] } else { [edge, next] };
        let ends = indices.map(|x| corners[x]);
        let id = ends[0] * 16 + ends[1];
        if !seen[id] {
            let (knots, poles) = if edge % 2 == 0 {
                let col = if edge == 0 { 0 } else { net.poles[0].len() - 1 };
                (net.uknots.clone(), net.poles.iter().map(|row| row[col]).collect())
            } else {
                (net.vknots.clone(), net.poles[if edge == 1 { net.poles.len() - 1 } else { 0 }].clone())
            };
            let curve = Curve::BSpline(Arc::new(BSpline::new(3, knots, poles).ok()?));
            let points = indices.map(|x| surface.point(uv[x]));
            shell.seam(id, ends, curve, [0., 1.], |x| {
                let p = points[usize::from(x == ends[1])];
                (p, p)
            });
            seen[id] = true;
        }
        let [a, b] = indices.map(|x| uv[x]);
        cycle.push(shell.image(id, walk, reversed, Pcurve::Line { a, b }).ok()?);
    }
    shell.editor.face(Face { surface, reversed: false, loops: vec![cycle], name: Default::default() });
    Some(())
}

pub(in crate::swept) fn build(tool: &Brep, path: &Trajectory, roll: [f64; 2], tol: f64, eps: f64) -> Option<Brep> {
    let core = Core::read(tool, eps)?;
    let size = 2. * (core.radius + core.half.into_iter().fold(0., f64::max));
    // Do not use a coarse tolerance to erase a small round. Conversely
    // a near-machine tolerance belongs to the exact solver, outside the
    // bounded grid trials below.
    let limit = tol.min(0.005 * size).min(core.radius / 5.);
    if limit < size * 0.0005 {
        return None;
    }
    let Trajectory::Relative { observer, .. } = path else { return None };
    let axis = unit(observer.screw()?.axis);
    let error = limit / 64.;
    let field = Field::new(core, path, roll, error)?;
    let ring = Spine::ring(path, roll, &field, size);
    let mut atlas = Atlas { field, path, roll, axis, size, error, spine: ring.unwrap_or(Spine::Moving) };
    if ring.is_some() {
        for n in [40, 64, 88] {
            if let Some(body) = atlas.fit([n, n, n * 2], limit, eps) {
                return Some(body);
            }
        }
        return None;
    }
    if let Some(body) = caps::fit(&atlas, limit, eps) {
        return Some(body);
    }
    for n in [20, 32, 48, 72, 96] {
        if let Some(body) = atlas.fit([n, n, 2 * n], limit, eps) {
            return Some(body);
        }
    }
    atlas.spine = Spine::Fixed(atlas.viewpoint()?);
    for n in [48, 80, 120, 160] {
        if let Some(body) = atlas.fit([n; 3], limit, eps) {
            return Some(body);
        }
    }
    None
}

pub(in crate::swept) fn native(tool:&Brep,path:&Trajectory,roll:[f64;2],eps:f64)->Option<Brep>{
    contact::native::solid::build(tool,path,roll,eps).or_else(|| {
        if let Some(env) = RoundedEnvelope::new(tool,path,roll,eps) {
            contact::trimmed(&env,tool,eps)
        } else {
            contact::trimmed_polyhedron(tool,path,roll,eps)
        }
    })
}
