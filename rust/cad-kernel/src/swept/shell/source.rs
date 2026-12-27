//! The moving source's contact equation g(u,v,t) = N . velocity.
use super::rolled::{Beat, Rolled};
use crate::{
    geom::{Frame, Surface},
    swept::degree::Domain,
    topo::Brep,
    trajectory::{Pose, Trajectory, Twist},
    util::space::*,
    V,
};
use std::f64::consts::PI;

pub struct Source<'a> {
    pub tool: &'a Brep,
    pub path: &'a Trajectory,
    /// Periods of each face, with closed splines read round.
    pub periods: Vec<[Option<f64>; 2]>,
    domains: Vec<Domain<'a>>,
    /// A path that is only a rule for evaluating it, read once.
    rolled: Option<Rolled>,
    /// The surfaces the motion keeps, each a sheet of its own.
    pub kept: Vec<Surface>,
    /// How each face touches a kept plane along an edge of it, if it does.
    touching: Vec<Option<Touching>>,
}

/// A face that touches a plane the motion keeps all along a curve. Its normal
/// there is the plane's, across every velocity, and the contact equation is
/// nought along the curve at every instant: it is a product, of what the
/// normal has in the plane, which is nought there, and of the way that points
/// in it by the velocity. The second is the equation of the face's sheet up to
/// the curve and on it.
enum Touching {
    /// A cylinder along the plane: the way across it, times its radius.
    Flat(V),
    /// A ring that lies flat: the way out from its axis, times this.
    Ring(Frame, f64),
}

impl Touching {
    fn new(f: &Surface, n: V, domain: &Domain) -> Option<Self> {
        // It has to end at the curve, and lie to one side of it.
        let one_side = |at: &dyn Fn(f64) -> f64, k: usize| {
            let (lo, hi) = (domain.lo[k], domain.hi[k]);
            let (ends, side) = ([at(lo), at(hi)], at(0.5 * (lo + hi)));
            let ends_there = ends.iter().any(|x| x.abs() < 1e-7);
            let one = ends.iter().all(|x| x * side > -1e-7);
            (hi - lo < PI + 1e-6 && ends_there && one).then(|| side.signum())
        };
        match *f {
            Surface::Cylinder(g, r) if dot(g.z, n).abs() < 1e-12 => {
                let across = unit(cross(n, g.z));
                let at = |u: f64| dot(across, add(scale(g.x, u.cos()), scale(g.y, u.sin())));
                let side = one_side(&at, 0)?;
                Some(Touching::Flat(scale(across, r * side)))
            }
            Surface::Torus(g, big, r) if norm(cross(g.z, n)) < 1e-12 => {
                let side = one_side(&f64::cos, 1)?;
                Some(Touching::Ring(g, big * r * side))
            }
            _ => None,
        }
    }
    /// The way at a place of the face, and its rates along both arguments.
    fn way(&self, [u, _]: [f64; 2]) -> [V; 3] {
        match self {
            Touching::Flat(w) => [*w, [0.; 3], [0.; 3]],
            Touching::Ring(f, k) => {
                let (s, c) = u.sin_cos();
                [
                    scale(add(scale(f.x, c), scale(f.y, s)), *k),
                    scale(sub(scale(f.y, c), scale(f.x, s)), *k),
                    [0.; 3],
                ]
            }
        }
    }
}

impl<'a> Source<'a> {
    pub fn new(tool: &'a Brep, path: &'a Trajectory) -> Self {
        let periods = tool
            .faces()
            .iter()
            .map(|f| match &f.surface {
                s @ Surface::BSpline(..) => closed(s),
                s => s.periods(),
            })
            .collect();
        let domains = crate::util::par::indices(tool.faces().len(), |i| Domain::new(tool, i));
        let rolled = matches!(path, Trajectory::General(_)).then(|| Rolled::new(path, tool.size()));
        let kept = crate::swept::degree::kept_surfaces(tool, path);
        let across = crate::swept::degree::kept_across(tool, path);
        let touching = tool.faces().iter().zip(&domains);
        let touching = touching.map(|(f, d)| Touching::new(&f.surface, across?, d)).collect();
        Self { tool, path, periods, domains, rolled, kept, touching }
    }
    /// Where the tool is at `t` and how it moves there.
    pub fn beat(&self, t: f64) -> Option<(Pose, Twist)> {
        if let Some(Beat { pose, twist, .. }) = self.rolled.as_ref().and_then(|r| r.at(t)) {
            return Some((pose, twist));
        }
        let m = self.path.at(t).ok()?;
        let [x, y, z] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|e| m.vector(e));
        let r = [0, 1, 2].map(|i| [x[i], y[i], z[i]]);
        Some((Pose { r, p: m.point([0.; 3]) }, Twist::body(m)))
    }
    /// Whether a face reaches to `u` and `v`, or to next to them: its surface
    /// goes on beyond its edges.
    pub fn on(&self, face: usize, [u, v, _]: V) -> bool {
        let around = |x: f64, p: Option<f64>| p.map_or(vec![x], |p| vec![x, x - p, x + p]);
        let [p, q] = self.periods[face];
        around(u, p).iter().any(|&u| around(v, q).iter().any(|&v| {
            let d = &self.domains[face];
            d.contains(self.tool, face, [u, v]) || !d.beyond(self.tool, face, [u, v])
        }))
    }
}

/// A point of a moving face with the contact residual and gradient.
pub struct Jet {
    pub world: V,
    /// World tangents along u, v and t.
    pub tangents: [V; 3],
    pub g: f64,
    pub grad: V,
}

/// The width of a spline surface's closed directions. The trace runs
/// on across such a seam.
pub fn closed(s: &Surface) -> [Option<f64>; 2] {
    let Surface::BSpline(_, n) = s else { return [None, None] };
    let (a, b) = ([n.uknots[n.du], n.uknots[n.uknots.len() - 1 - n.du]], [n.vknots[n.dv], n.vknots[n.vknots.len() - 1 - n.dv]]);
    let meets = |p: V, q: V| distance(p, q) < 1e-7;
    let s = |k: usize| (0..=8).map(move |i| i as f64 / 8. * 0.98 + 0.01).map(move |f| (k, f));
    let u = s(0).all(|(_, f)| {
        let v = b[0] + f * (b[1] - b[0]);
        meets(n.d1(a[0], v).0, n.d1(a[1], v).0)
    });
    let v = s(1).all(|(_, f)| {
        let u = a[0] + f * (a[1] - a[0]);
        meets(n.d1(u, b[0]).0, n.d1(u, b[1]).0)
    });
    [u.then(|| a[1] - a[0]), v.then(|| b[1] - b[0])]
}

/// A parameter brought back to a closed spline's own domain.
fn home(x: f64, knots: &[f64], degree: usize, period: Option<f64>) -> f64 {
    let (lo, hi) = (knots[degree], knots[knots.len() - 1 - degree]);
    match period {
        Some(p) if x < lo || x > hi => lo + (x - lo).rem_euclid(p),
        _ => x,
    }
}

pub fn second(s: &Surface, period: [Option<f64>; 2], [u, v]: [f64; 2]) -> Option<[V; 6]> {
    if let Surface::BSpline(_, net) = s {
        let (u, v) = (home(u, &net.uknots, net.du, period[0]), home(v, &net.vknots, net.dv, period[1]));
        return Some(net.d2_continued(u, v));
    }
    crate::swept::degree::derivatives(s, [u, v])
}

impl Source<'_> {
    pub fn jet(&self, face: usize, [u, v, t]: V) -> Option<Jet> {
        let [p, a, b, aa, ab, bb] = second(&self.tool.faces()[face].surface, self.periods[face], [u, v])?;
        let (m, w, rate) = match self.rolled.as_ref().and_then(|r| r.at(t)) {
            Some(x) => (x.pose, x.twist, x.rate.velocity(p)),
            None => {
                let (m, w) = self.beat(t)?;
                (m, w, self.path.body_velocity_rate(t, p)?)
            }
        };
        let vel = w.velocity(p);
        if let Some(x) = &self.touching[face] {
            let [n, nu, nv] = x.way([u, v]);
            return Some(Jet {
                world: m.point(p),
                tangents: [m.vector(a), m.vector(b), m.vector(vel)],
                g: dot(n, vel),
                grad: [
                    dot(nu, vel) + dot(n, cross(w.omega, a)),
                    dot(nv, vel) + dot(n, cross(w.omega, b)),
                    dot(n, rate),
                ],
            });
        }
        let n = cross(a, b);
        let du = dot(add(cross(aa, b), cross(a, ab)), vel) + dot(n, cross(w.omega, a));
        let dv = dot(add(cross(ab, b), cross(a, bb)), vel) + dot(n, cross(w.omega, b));
        let dt = dot(n, rate);
        Some(Jet {
            world: m.point(p),
            tangents: [m.vector(a), m.vector(b), m.vector(vel)],
            g: dot(n, vel),
            grad: [du, dv, dt],
        })
    }
}
