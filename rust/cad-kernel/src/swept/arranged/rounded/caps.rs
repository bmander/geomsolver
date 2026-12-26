//! Keep an exposed patch of each posed end on its original supports.
//! In the local travelling frame, +z points along the dominant box
//! axis. Start with a central rectangle and rounds up to angle alpha.
//! Where both ends permit it, continue over the remaining round and
//! onto the adjacent flat and the cylinder between two exposed flats.
use crate::util::fmath::Det;
use super::*;
use crate::nurbs::interpolate;
use crate::topo::{Coedge, EdgeCurve, EdgeId, Editor, VertexId};
use crate::trajectory::Motion;
use std::collections::BTreeMap;
use std::f64::consts::FRAC_PI_2;
mod visibility;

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
        let Trajectory::Relative { source, observer } = a.path else {
            return None;
        };
        let (s, b) = (source.screw()?, observer.screw()?);
        let acc = (s.ratio.abs() + b.ratio.abs()).dpowi(2) * (norm(sub(frame.o, s.origin)) + norm(half))
            + b.ratio.dpowi(2) * norm(sub(s.origin, b.origin));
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
}

// One straight or rational quadratic segment of the common rim.
// The endpoint segments share weights, including on oblique trims.
#[derive(Clone, Copy)]
struct Rim {
    a: V,
    b: V,
    mid: V,
    weight: f64,
}

impl Rim {
    fn line(a: V, b: V) -> Self {
        Self { a, b, mid: scale(add(a, b), 0.5), weight: 1. }
    }
    fn arc(o: V, r: f64, u: V, v: V) -> Self {
        let w = ((1. + dot(u, v)) * 0.5).sqrt();
        Self {
            a: add(o, scale(u, r)),
            b: add(o, scale(v, r)),
            mid: add(o, scale(add(u, v), r / (2. * w * w))),
            weight: w,
        }
    }
    fn at(self, t: f64) -> (V, f64) {
        let m = 2. * self.weight * t * (1. - t);
        let (l, k) = ((1. - t).dpowi(2), t * t);
        let w = l + m + k;
        (scale(add(add(scale(self.a, l), scale(self.b, k)), scale(self.mid, m)), 1. / w), w)
    }
}

impl Profile {
    fn rim(&self, sign: f64, depth: [f64; 4]) -> Vec<Rim> {
        let z = self.half[2];
        let top = scale(Z, sign * z);
        let (s, c) = crate::util::fmath::sin_cos(self.angle);
        let outer = |i: usize| {
            if depth[i] > 0. {
                SIDE[i]
            } else {
                add(scale(SIDE[i], s), scale(Z, c * sign))
            }
        };
        let r = self.radius;
        let d = |i: usize| add(sub(top, scale(Z, sign * depth[i])), scale(outer(i), r));
        let mut rim = vec![];
        for i in 0..4 {
            let k = (i + 1) % 4;
            let a = self.corner(i);
            rim.push(Rim::line(add(self.corner((i + 3) % 4), d(i)), add(a, d(i))));
            let h = depth[i].min(depth[k]);
            let b = add(a, sub(top, scale(Z, sign * h)));
            let arc = if depth[i] == 0. && depth[k] == 0. {
                Rim::arc(add(b, scale(Z, sign * r * c)), r * s, SIDE[i], SIDE[k])
            } else {
                Rim::arc(b, r, outer(i), outer(k))
            };
            // The middle pole stays at the shallower depth. Hence the
            // ruling length is deep + (shallow-deep) sin(theta),
            // with theta measured from the deeper flat. This is an
            // affine lift of a quarter circle, exactly on the cylinder.
            if h > 0. {
                let mut curve = arc;
                curve.a = add(a, d(i));
                curve.b = add(a, d(k));
                rim.push(curve);
                continue;
            }
            if depth[i] > h {
                rim.push(Rim::line(add(a, d(i)), arc.a));
            }
            rim.push(arc);
            if depth[k] > h {
                rim.push(Rim::line(arc.b, add(a, d(k))));
            }
        }
        rim
    }
}

// A straight edge or a conic arc is built only once. The side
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
            let (edge, rev) =
                if let Some(&id) = self.edges.get(&[a, b]) { (id, false) } else { (*self.edges.get(&[b, a])?, true) };
            let [a, b] = if matches!(surface, Surface::BSpline(..)) {
                if rev {
                    [CORNERS[j], CORNERS[i]]
                } else {
                    [CORNERS[i], CORNERS[j]]
                }
            } else {
                self.out[edge].v.map(|id| surface.inverse(self.out[id].p))
            };
            let pcurve = if matches!(surface, Surface::Sphere(..))
                || (matches!(surface, Surface::Cylinder(..))
                    && matches!(self.out[edge].curve, EdgeCurve::Curve(Curve::BSpline(..))))
            {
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

    fn cap(&mut self, p: &Profile, m: Motion, sign: f64, depth: [f64; 4], rim: &[Rim]) -> Option<Vec<VertexId>> {
        let point = |x| m.point(p.frame.at(x));
        let dir = |x| m.vector(p.frame.dir(x));
        let r = p.radius;
        let normal = dir(scale(Z, sign));
        let side = SIDE.map(dir);
        let cores = [0, 1, 2, 3].map(|i| point(add(p.corner(i), scale(Z, p.half[2] * sign))));
        let flat = cores.map(|o| self.out.vertex(add(o, scale(normal, r))));
        let ids: Vec<_> = rim.iter().map(|e| self.out.vertex(point(e.a))).collect();
        for (j, e) in rim.iter().enumerate() {
            let (a, b) = (ids[j], ids[(j + 1) % ids.len()]);
            if e.weight == 1. {
                self.line(a, b)
            } else {
                let arc = BSpline::of(
                    2,
                    vec![0., 0., 0., 1., 1., 1.],
                    vec![self.out[a].p, point(e.mid), self.out[b].p],
                    Some(vec![1., e.weight, 1.]),
                    false,
                );
                self.edge(a, b, Curve::BSpline(Arc::new(arc)), 1.);
            }
        }
        let reverse = sign < 0.;
        for i in 0..4 {
            self.line(flat[(i + 3) % 4], flat[i]);
        }
        self.face(Surface::Plane(Frame::new(self.out[flat[0]].p, normal, side[0])), &flat, reverse)?;

        // Each extended flat has two generators along its sides. Where
        // the next flat is absent the generator belongs to the rim.
        let mut j = 0;
        let mut shoulders = [[flat[0]; 2]; 4];
        let mut ends = [[flat[0]; 2]; 4];
        for i in 0..4 {
            let prev = (i + 3) % 4;
            let next = (i + 1) % 4;
            let [a, b] = [ids[j], ids[j + 1]];
            ends[i] = [a, b];
            let ext = depth[i] > 0.;
            let [x, y] = if ext {
                let x = if depth[prev] > 0. {
                    self.out.vertex(add(cores[prev], scale(side[i], r)))
                } else {
                    ids[(j + ids.len() - 1) % ids.len()]
                };
                let y = if depth[next] > 0. {
                    self.out.vertex(add(cores[i], scale(side[i], r)))
                } else {
                    ids[(j + 2) % ids.len()]
                };
                if depth[prev] > 0. {
                    self.line(x, a)
                }
                if depth[next] > 0. {
                    self.line(y, b)
                }
                self.line(x, y);
                self.face(Surface::Plane(Frame::new(self.out[x].p, side[i], normal)), &[y, x, a, b], reverse)?;
                [x, y]
            } else {
                [a, b]
            };
            shoulders[i] = [x, y];
            for (k, v) in [(prev, x), (i, y)] {
                let f = Frame::new(cores[k], cross(normal, side[i]), normal);
                self.edge(flat[k], v, Curve::Circle(f, r), if ext { FRAC_PI_2 } else { p.angle });
            }
            let f = Frame::new(cores[prev], cross(normal, side[i]), scale(normal, -1.));
            self.face(Surface::Cylinder(f, r), &[flat[i], flat[prev], x, y], reverse)?;
            j += if ext == (depth[next] > 0.) { 2 } else { 3 };
        }
        for i in 0..4 {
            let k = (i + 1) % 4;
            let (x, y) = (shoulders[i][1], shoulders[k][0]);
            let axis = cross(side[i], side[k]);
            if depth[i] > 0. && depth[k] > 0. {
                self.edge(x, y, Curve::Circle(Frame::new(cores[i], axis, side[i]), r), FRAC_PI_2);
                let f = Frame::new(cores[i], axis, scale(side[i], -1.));
                self.face(Surface::Cylinder(f, r), &[y, x, ends[i][1], ends[k][0]], reverse)?;
            }
            let f = Frame::new(cores[i], sub(side[i], side[k]), scale(add(normal, add(side[i], side[k])), -1.));
            self.face(Surface::Sphere(f, r), &[flat[i], x, y], reverse)?;
        }
        Some(ids)
    }
}

struct Bands {
    from: Vec<Rim>,
    to: Vec<Rim>,
    bias: V,
    depth: [[f64; 4]; 2],
}

impl Bands {
    fn new(p: &Profile, depth: [[f64; 4]; 2]) -> Self {
        let bias = (0..4).filter(|&i| depth[0][i] > 0.).fold([0.; 3], |v, i| add(v, SIDE[i]));
        Self { from: p.rim(-1., depth[0]), to: p.rim(1., depth[1]), bias, depth }
    }

    // Longitudinal rim segments have constant azimuth. Fan their
    // rays towards the unextended side inside the chart. These are
    // placement heuristics only. Both analytic rims remain fixed.
    fn shift(&self, l: V, h: V, size: f64) -> V {
        let tangent = unit(cross(Z, add(l, h)));
        scale(tangent, dot(self.bias, tangent) * (0.1 * (l[2] - h[2]) - 0.15 * size))
    }

    fn opens(&self, a: &Atlas, f: Frame) -> Option<bool> {
        // A ray must leave a longitudinal generator on the side away
        // from the preserved flat. The derivative of its unknown
        // distance drops out on projection onto the transverse tangent.
        // Check the ends of each generator before trying any grid size.
        let [lo, hi] = a.roll;
        let poses = [a.path.at(lo).ok()?, a.path.at(hi).ok()?];
        for (u, v) in self.from.iter().zip(&self.to) {
            if u.a[2] == u.b[2] || u.weight != 1. {
                continue;
            }
            let tangent = f.dir(scale(cross(Z, u.a), (u.a[2] - u.b[2]).signum()));
            for (l, h) in [(u.a, v.a), (u.b, v.b)] {
                let transverse = scale(self.shift(l, h, a.size), 4.);
                for (m, q, sign) in [(poses[0], l, 1.), (poses[1], h, -1.)] {
                    let vel = scale(m.velocity(f.at(q)), sign * (hi - lo));
                    let change = add(vel, m.vector(f.dir(transverse)));
                    if dot(change, m.vector(tangent)) <= 0. {
                        return Some(false);
                    }
                }
            }
        }
        Some(true)
    }
}

impl Profile {
    fn build(&self, a: &Atlas, bands: &Bands, n: usize, limit: f64, eps: f64) -> Option<Brep> {
        let [lo, hi] = a.roll;
        let mut skin = Skin::default();
        let Bands { from, to, depth, .. } = bands;
        let start = skin.cap(self, a.path.at(lo).ok()?, -1., depth[0], from)?;
        let end = skin.cap(self, a.path.at(hi).ok()?, 1., depth[1], to)?;
        let params = |m: usize| (0..=m).map(|i| i as f64 / m as f64).collect::<Vec<_>>();
        let vs = params(6 * n);
        let frames = vs.iter().map(|&v| a.path.at(lo + (hi - lo) * v).ok()).collect::<Option<Vec<_>>>()?;
        let mut sheets = Vec::new();
        for j in 0..from.len() {
            meter::go_on().ok()?;
            let us = params(if from[j].weight == 1. { n } else { n / 2 });
            let mut net = interpolate_grid(&us, &vs, 3, |i, k| {
                let m = frames[k];
                let v = vs[k];
                let (l, weight) = from[j].at(us[i]);
                let (h, _) = to[j].at(us[i]);
                let q = add(add(scale(l, 1. - v), scale(h, v)), scale(bands.shift(l, h, a.size), 4. * v * (1. - v)));
                let x = if k == 0 || k + 1 == vs.len() {
                    m.point(self.frame.at(q))
                } else {
                    let o = m.point(self.frame.o);
                    let d = unit(m.vector(self.frame.dir(q)));
                    a.trace(o, d, 1.5 * a.size).unwrap_or([f64::NAN; 3])
                };
                scale(x, weight)
            })?;
            if from[j].weight != 1. {
                // Interpolate in homogeneous space. At both ends the
                // numerator and denominator are quadratic in u, hence
                // reproduced exactly by the cubic spline space.
                let ws = us.iter().map(|&u| [from[j].at(u).1; 3]).collect::<Vec<_>>();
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
            let k = (j + 1) % from.len();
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
    // Keep the same longitudinal knots on all strips.
    for depth in visibility::extensions(atlas, &p).into_iter().chain([[[0.; 4]; 2]]) {
        let bands = Bands::new(&p, depth);
        if !bands.opens(atlas, p.frame)? {
            continue;
        }
        for n in [12, 20, 28, 48] {
            if let Some(body) = p.build(atlas, &bands, n, limit, eps) {
                return Some(body);
            }
        }
    }
    None
}
