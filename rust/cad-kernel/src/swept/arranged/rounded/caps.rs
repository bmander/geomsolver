//! Keep an exposed patch of each posed end on its original supports.
//! In the local travelling frame, +z points along the dominant box
//! axis. The cap is the planar rectangle plus the part of its four
//! rounds and four spherical corners within angle alpha of its normal.
use super::*;
use crate::nurbs::interpolate;
use crate::topo::{Coedge, EdgeCurve, EdgeId, Editor, VertexId};
use crate::trajectory::Motion;
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};

struct Profile {
    frame: Frame,
    half: V,
    radius: f64,
    angle: f64,
}

const SIDE: [V; 4] = [[1., 0., 0.], [0., 1., 0.], [-1., 0., 0.], [0., -1., 0.]];
const Z: V = [0., 0., 1.];

impl Profile {
    fn read(a: &Atlas) -> Option<Self> {
        let c = &a.field.core;
        let [lo, hi] = a.roll;
        let ends = [a.path.at(lo).ok()?, a.path.at(hi).ok()?];
        let along = ends.map(|m| c.frame.dir_local(m.inverse().vector(unit(m.velocity(c.frame.o)))));
        let score = |i: usize| along[0][i] * along[1][i];
        let k = (0..3).max_by(|&i, &j| score(i).total_cmp(&score(j)))?;
        if !(score(k) > 0.) {
            return None;
        }
        let dirs = [c.frame.x, c.frame.y, c.frame.z];
        let frame = Frame::new(c.frame.o, scale(dirs[k], along[0][k].signum()), dirs[(k + 1) % 3]);
        let half = [1, 2, 0].map(|i| c.half[(i + k) % 3]);
        let mut profile = Self { frame, half, radius: c.radius, angle: 0. };

        // Forward point acceleration bound, with the two roles
        // exchanged from the inverse-point bound in field.rs.
        let Trajectory::Relative { source, observer } = a.path else { return None };
        let (s, b) = (source.screw()?, observer.screw()?);
        let acc = (s.ratio.abs() + b.ratio.abs()).powi(2) * (norm(sub(frame.o, s.origin)) + norm(half))
            + b.ratio.powi(2) * norm(sub(s.origin, b.origin));
        let steps = 128;
        let dt = (hi - lo) / steps as f64;
        let poses = (0..=steps).map(|i| a.path.at(lo + dt * i as f64).ok()).collect::<Option<Vec<_>>>()?;
        for degrees in [75_f64, 60., 45., 30., 15.] {
            profile.angle = degrees.to_radians();
            if profile.exposed(&poses, ends[0], -1., acc * dt * dt)
                && profile.exposed(&poses, ends[1], 1., acc * dt * dt)
            {
                return Some(profile);
            }
        }
        None
    }

    fn exposed(&self, poses: &[Motion], end: Motion, sign: f64, bend: f64) -> bool {
        let [x, y, z] = self.half;
        let (s, c) = crate::util::fmath::sin_cos(self.angle);
        let f = self.frame;
        let back = end.inverse();
        // Query in the endpoint frame with positive height outward.
        let local = |m: Motion, p| {
            let [a, b, h] = f.local(back.point(m.point(f.at(p))));
            [a, b, sign * h]
        };
        // For every cap normal n, moving core support must stay behind
        // the final support. The spherical offset cancels. Maximise the
        // transverse projection over the cone by clamping x and y.
        let support = |m| {
            (0..8)
                .map(|i| {
                    let [a, b, h] =
                        local(m, [0, 1, 2].map(|k| if i & (1 << k) == 0 { self.half[k] } else { -self.half[k] }));
                    let d = norm([(a.abs() - x).max(0.), (b.abs() - y).max(0.), 0.]);
                    (h - z) * c + d * s
                })
                .fold(f64::NEG_INFINITY, f64::max)
        };
        let mut prev = if sign < 0. { 0. } else { support(poses[0]) };
        let mut p = local(poses[0], [0.; 3]);
        for (i, &m) in poses.iter().enumerate().skip(1) {
            let next = if sign > 0. && i + 1 == poses.len() { 0. } else { support(m) };
            let q = local(m, [0.; 3]);
            // At fraction t between poses the projection can exceed
            // its chord by at most bend*t*(1-t)/2. Either prove the
            // support inequality (RoundedSweep.capInterval) or
            // separate the whole cap by distance.
            if !(prev <= 0. && next <= 0. && prev + next + bend / 2. <= 0.) {
                let lo = [-x - self.radius * s, -y - self.radius * s, z + self.radius * c];
                let hi = [-lo[0], -lo[1], z + self.radius];
                let gap = [0, 1, 2].map(|k| (lo[k] - p[k].max(q[k])).max(p[k].min(q[k]) - hi[k]).max(0.));
                if norm(gap) <= norm(self.half) + self.radius + bend / 8. {
                    return false;
                }
            }
            p = q;
            prev = next;
        }
        true
    }

    fn corner(&self, i: usize) -> V {
        let d = add(SIDE[i], SIDE[(i + 1) % 4]);
        [self.half[0] * d[0], self.half[1] * d[1], 0.]
    }

    // Eight rim segments in counterclockwise order. The circular
    // ones use the rational quadratic parameter of a quarter circle.
    fn rim(&self, j: usize, t: f64, w: f64) -> (V, f64) {
        let i = j / 2;
        let a = self.corner(i);
        let (s, c) = crate::util::fmath::sin_cos(self.angle);
        let h = scale(Z, w * (self.half[2] + self.radius * c));
        let r = self.radius * s;
        if j % 2 == 0 {
            let p = add(scale(self.corner((i + 3) % 4), 1. - t), scale(a, t));
            (add(add(h, p), scale(SIDE[i], r)), 1.)
        } else {
            let m = 2. * FRAC_1_SQRT_2 * t * (1. - t);
            let (l, k) = ((1. - t).powi(2), t * t);
            let weight = l + m + k;
            let dir = add(scale(SIDE[i], l + m), scale(SIDE[(i + 1) % 4], m + k));
            (add(add(h, a), scale(dir, r / weight)), weight)
        }
    }
}

// A straight edge or a circular arc is built only once. The side
// splines inherit the rim's parameter, including its rational weights.
#[derive(Default)]
struct Skin {
    out: Editor,
    edges: BTreeMap<[VertexId; 2], EdgeId>,
}

impl Skin {
    fn edge(&mut self, a: VertexId, b: VertexId, curve: Curve, end: f64) {
        let id = self.out.edge(EdgeCurve::Curve(curve), [0., end], [a, b]);
        self.edges.insert([a, b], id);
    }

    fn line(&mut self, a: VertexId, b: VertexId) {
        let p = self.out[a].p;
        let d = sub(self.out[b].p, p);
        self.edge(a, b, Curve::Line { p, d: unit(d) }, norm(d));
    }

    fn face(&mut self, surface: Surface, vertices: &[VertexId], reversed: bool) -> Option<()> {
        let mut cycle = Vec::new();
        for i in 0..vertices.len() {
            let j = (i + 1) % vertices.len();
            let (a, b) = (vertices[i], vertices[j]);
            let (edge, rev) = if let Some(&id) = self.edges.get(&[a, b]) {
                (id, false)
            } else {
                (*self.edges.get(&[b, a])?, true)
            };
            let [a, b] = if matches!(surface, Surface::BSpline(..)) {
                if rev {
                    [CORNERS[j], CORNERS[i]]
                } else {
                    [CORNERS[i], CORNERS[j]]
                }
            } else {
                self.out[edge].v.map(|id| surface.inverse(self.out[id].p))
            };
            let pcurve = if matches!(surface, Surface::Sphere(..)) {
                Pcurve::Inverse { a, b }
            } else {
                Pcurve::Line { a, b }
            };
            cycle.push(Coedge { edge, reversed: rev != reversed, pcurve });
        }
        if reversed {
            cycle.reverse()
        }
        self.out.face(Face { surface, reversed: false, loops: vec![cycle], name: Default::default() });
        Some(())
    }

    fn cap(&mut self, p: &Profile, m: Motion, sign: f64) -> Option<[VertexId; 8]> {
        let point = |x| m.point(p.frame.at(x));
        let dir = |x| m.vector(p.frame.dir(x));
        let r = p.radius;
        let normal = dir(scale(Z, sign));
        let side = SIDE.map(dir);
        let cores = [0, 1, 2, 3].map(|i| point(add(p.corner(i), scale(Z, p.half[2] * sign))));
        let flat = cores.map(|o| self.out.vertex(add(o, scale(normal, r))));
        let rim = std::array::from_fn(|j| self.out.vertex(point(p.rim(j, 0., sign).0)));
        let (s, c) = crate::util::fmath::sin_cos(p.angle);
        for i in 0..4 {
            let prev = (i + 3) % 4;
            let j = 2 * i;
            self.line(flat[prev], flat[i]);
            self.line(rim[j], rim[j + 1]);
            for (k, v) in [(prev, j), (i, j + 1)] {
                let f = Frame::new(cores[k], cross(normal, side[i]), normal);
                self.edge(flat[k], rim[v], Curve::Circle(f, r), p.angle);
            }
            let o = add(cores[i], scale(normal, c * r));
            let f = Frame::new(o, cross(side[i], side[(i + 1) % 4]), side[i]);
            let arc = crate::nurbs::arc(&f, r * s, [0., FRAC_PI_2]);
            self.edge(rim[j + 1], rim[(j + 2) % 8], Curve::BSpline(Arc::new(arc)), FRAC_PI_2);
        }
        let reverse = sign < 0.;
        self.face(Surface::Plane(Frame::new(self.out[flat[0]].p, normal, side[0])), &flat, reverse)?;
        for i in 0..4 {
            let j = 2 * i;
            let prev = (i + 3) % 4;
            // Keep the inverse images away from the periodic seam and
            // both sphere poles, including at the apex of each octant.
            let f = Frame::new(cores[prev], cross(normal, side[i]), scale(normal, -1.));
            self.face(Surface::Cylinder(f, r), &[flat[i], flat[prev], rim[j], rim[j + 1]], reverse)?;
            let next = side[(i + 1) % 4];
            let f = Frame::new(cores[i], sub(side[i], next), scale(add(normal, add(side[i], next)), -1.));
            self.face(Surface::Sphere(f, r), &[flat[i], rim[j + 1], rim[(j + 2) % 8]], reverse)?;
        }
        Some(rim)
    }
}

impl Profile {
    fn build(&self, a: &Atlas, n: usize, limit: f64, eps: f64) -> Option<Brep> {
        let [lo, hi] = a.roll;
        let mut skin = Skin::default();
        let start = skin.cap(self, a.path.at(lo).ok()?, -1.)?;
        let end = skin.cap(self, a.path.at(hi).ok()?, 1.)?;
        let params = |m: usize| (0..=m).map(|i| i as f64 / m as f64).collect::<Vec<_>>();
        let vs = params(6 * n);
        let frames = vs.iter().map(|&v| a.path.at(lo + (hi - lo) * v).ok()).collect::<Option<Vec<_>>>()?;
        let mut sheets = Vec::new();
        for j in 0..8 {
            meter::go_on().ok()?;
            let us = params(if j % 2 == 0 { n } else { n / 2 });
            let mut net = interpolate_grid(&us, &vs, 3, |i, k| {
                let m = frames[k];
                let (q, weight) = self.rim(j, us[i], 2. * vs[k] - 1.);
                let x = if k == 0 || k + 1 == vs.len() {
                    m.point(self.frame.at(q))
                } else {
                    let o = m.point(self.frame.o);
                    let d = unit(m.vector(self.frame.dir(q)));
                    a.trace(o, d, 1.5 * a.size).unwrap_or([f64::NAN; 3])
                };
                scale(x, weight)
            })?;
            if j % 2 == 1 {
                // Interpolate in homogeneous space. At both ends the
                // numerator and denominator are quadratic in u, hence
                // reproduced exactly by the cubic spline space.
                let ws = us.iter().map(|&u| [self.rim(j, u, 0.).1; 3]).collect::<Vec<_>>();
                let weights = interpolate(&ws, &us, 3)?;
                let mut rows = Vec::new();
                for (row, w) in net.poles.iter_mut().zip(weights.poles) {
                    for p in row.iter_mut() {
                        *p = scale(*p, 1. / w[0]);
                    }
                    rows.push(vec![w[0]; row.len()]);
                }
                net = net.with_weights(Some(rows));
            }
            let surface = Surface::BSpline(Frame::WORLD, Arc::new(net));
            let checks = par::indices(2 * us.len() - 1, |i| {
                for k in 0..2 * vs.len() - 1 {
                    let uv = [i as f64 / (2 * us.len() - 2) as f64, k as f64 / (2 * vs.len() - 2) as f64];
                    let (x, du, dv) = surface.d1(uv);
                    let (gap, w) = a.field.at(x, limit)?;
                    if gap.abs() > limit - a.error || dot(cross(du, dv), w) <= 0. {
                        return None;
                    }
                }
                Some(())
            });
            if checks.contains(&None) {
                return None;
            }
            let Surface::BSpline(_, net) = &surface else { unreachable!() };
            let rail = BSpline::new(3, net.vknots.clone(), net.poles[0].clone()).ok()?;
            skin.edge(start[j], end[j], Curve::BSpline(Arc::new(rail)), 1.);
            sheets.push(surface);
        }
        for (j, s) in sheets.into_iter().enumerate() {
            let k = (j + 1) % 8;
            skin.face(s, &[start[j], start[k], end[k], end[j]], false)?;
        }
        skin.out.certify_single_shell().ok()?;
        let body = skin.out.finish();
        body.check(eps).ok()?;
        a.validate(body, limit, eps)
    }
}

pub(super) fn fit(atlas: &Atlas, limit: f64, eps: f64) -> Option<Brep> {
    let p = Profile::read(atlas)?;
    // Longitudinal motion accounts for most of the curvature. Keep
    // the same longitudinal knots on all eight strips.
    for n in [12, 20, 28, 48] {
        if let Some(body) = p.build(atlas, n, limit, eps) {
            return Some(body);
        }
    }
    None
}
