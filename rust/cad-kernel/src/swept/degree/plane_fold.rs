//! A crossing can end very near the coedge between two pieces of
//! a plane. Follow its second visit across the split to the one-sided
//! fold of a tangent profile. At the fold, the two times coincide and
//! the usual intersection Jacobian loses rank.
use super::*;
use Generator::Face;
use SeamKind::{Crossing, Smooth};

struct Return {
    profile: usize,
    plane: usize,
    n: V,
    pivot: usize,
    fixed: f64,
}

impl Envelope<'_> {
    pub(super) fn plane_returns(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let free = (0..paths.len() * 2)
            .flat_map(|i| [EndUse::at(i, 0), EndUse::at(i, 1)])
            .filter(|u| net.ends[u.arc][u.last as usize].is_none())
            .collect::<Vec<_>>();
        for &tip in &free {
            let loose = |u: EndUse| net.ends[u.arc][u.last as usize].is_none();
            if !loose(tip) {
                continue;
            }
            let x = end_seam(paths, tip);
            let [Face(adjacent), Face(profile)] = x.sides.map(|h| h.generator) else {
                continue;
            };
            if x.kind != Crossing
                || !matches!(self.tool.faces()[adjacent].surface, Surface::Plane(_))
            {
                continue;
            }
            let mut choices = Vec::new();
            for &first in &free {
                if !loose(first) {
                    continue;
                }
                let a = end_seam(paths, first);
                if a.kind != Smooth
                    || a.sides[1].generator != Face(adjacent)
                    || norm(sub(x.point, a.point)) > reach
                {
                    continue;
                }
                for &last in &free {
                    if !loose(last) {
                        continue;
                    }
                    let b = end_seam(paths, last);
                    if b.kind != Smooth
                        || b.sides.map(|h| h.generator) != [Face(profile), a.sides[0].generator]
                        || norm(sub(x.point, b.point)) > reach
                    {
                        continue;
                    }
                    let Some((joint, fold, path)) = self.plane_link(a, b, x, reach) else {
                        continue;
                    };
                    // The profile contact can overshoot the fold. For the other
                    // two paths require forward continuation to the split.
                    let forward = |u: EndUse, s: Seam| {
                        let delta = sub(joint.point, s.point);
                        dot(delta, s.tangent) * (if u.last { 1. } else { -1. }) > 0.98 * norm(delta)
                    };
                    if (forward(first, a)
                        || norm(sub(joint.point, a.point)) < self.source_threshold())
                        && (forward(tip, x)
                            || norm(sub(joint.point, x.point)) < self.source_threshold())
                    {
                        choices.push((first, last, joint, fold, path));
                    }
                }
            }
            if choices.len() != 1 {
                continue;
            }
            let (first, last, joint, fold, path) = choices.pop().unwrap();
            let id = paths.len();
            let mut vertices = net.vertices.clone();
            vertices.push((joint, vec![first, tip, EndUse::at(2 * id + 1, 1)]));
            vertices.push((fold, vec![last, EndUse::at(2 * id, 0)]));
            paths.push(path);
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next
            } else {
                paths.pop();
            }
        }
        net
    }

    // An overdetermined fan may have consumed BOTH ends of a short
    // return at one vertex. Undo only that fan, restore the preceding
    // independent stations and refit the split and fold separately.
    // Also handle a short return with only its fold already assigned.
    pub(super) fn refit_plane(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        for i in 0..paths.len() {
            let p = &paths[i];
            if p[0].kind != Crossing || !p[0].sides.iter().all(|h| matches!(h.generator, Face(_))) {
                continue;
            }
            let [a, b] = net.ends[i];
            let v = match (a, b) {
                (Some(v), Some(w)) if v == w && p.len() == 2 => v,
                (Some(v), None) | (None, Some(v))
                    if net.vertices[v].1.len() == 2
                        && norm(sub(p[0].point, p.last().unwrap().point)) < reach * 2. =>
                {
                    v
                }
                _ => continue,
            };
            if !net.vertices[v].1.iter().any(|u| {
                paths[u.arc][0].kind == Smooth
                    && paths[u.arc][0]
                        .sides
                        .iter()
                        .all(|h| p[0].sides.iter().any(|q| q.generator == h.generator))
            }) {
                continue;
            }
            let mut vertices = net.vertices.clone();
            vertices.remove(v);
            let Ok(open) = Network::assemble(paths, vertices) else {
                continue;
            };
            let mut trial = paths.clone();
            if a == b {
                for u in &net.vertices[v].1 {
                    if u.arc != i && trial[u.arc].len() > 2 {
                        let q = &mut trial[u.arc];
                        let k = if u.last { q.len() - 1 } else { 0 };
                        q.remove(k);
                    }
                }
            }
            let next = self.plane_returns(&mut trial, open, reach * 4.);
            if trial.len() != paths.len() + 1 || next.vertices.len() != net.vertices.len() + 1 {
                continue;
            }
            let new = trial.pop().unwrap();
            if norm(sub(new[0].point, p[0].point)) > reach * 4.
                || !p[0]
                    .sides
                    .iter()
                    .all(|h| new[0].sides.iter().any(|q| q.generator == h.generator))
                || next.ends[i] != [None, None]
            {
                continue;
            }
            let mut vertices = next.vertices;
            for (_, fan) in &mut vertices {
                for u in fan {
                    if u.arc == paths.len() {
                        u.arc = i;
                    }
                }
            }
            trial[i] = new;
            let Ok(next) = Network::assemble(&trial, vertices) else {
                continue;
            };
            if next.ends.iter().flatten().filter(|q| q.is_none()).count()
                <= net.ends.iter().flatten().filter(|q| q.is_none()).count()
                && next.clipped(&trial).is_ok()
            {
                *paths = trial;
                net = next;
            }
        }
        net
    }
    fn plane_link(
        &self,
        a: Seam,
        b: Seam,
        x: Seam,
        reach: f64,
    ) -> Option<(Junction, Junction, Vec<Seam>)> {
        let [Face(plane), Face(adjacent)] = a.sides.map(|s| s.generator) else {
            return None;
        };
        let Face(profile) = b.sides[0].generator else {
            return None;
        };
        let surface = |i: usize| &self.tool.faces()[i].surface;
        let (Surface::Plane(f), Surface::Plane(g)) = (surface(plane), surface(adjacent)) else {
            return None;
        };
        let n = f.z;
        if norm(cross(n, g.z)) > 1e-12
            || dot(n, sub(f.o, g.o)).abs() > self.tol
            || dot(a.sides[0].normal, a.sides[1].normal) < 0.999999
        {
            return None;
        }
        let c = Seam {
            sides: [a.sides[0], x.sides[1]],
            ..x
        };
        let fold = self.junction(&[b, c], 2. * reach)?;
        let tip = x.sides[1];
        let sep = x.sides[0].args[2] - tip.args[2];
        let span = self.span[1] - self.span[0];
        if !(1e-6 * span..1e-2 * span).contains(&sep.abs()) {
            return None;
        }
        // Restrict this chart to profiles tangent on a parameter boundary.
        // Check the tangent-plane identity again at every station.
        let d = &self.domains[profile];
        let (pivot, fixed) =
            (0..2)
                .flat_map(|i| [(i, d.lo[i]), (i, d.hi[i])])
                .find(|&(i, v)| {
                    (b.sides[0].args[i] - v).abs() < 1e-10 * (d.hi[i] - d.lo[i])
                        && (fold.sectors[0].args[i] - v).abs() < 1e-7 * (d.hi[i] - d.lo[i])
                })?;
        let r = Return {
            profile,
            plane,
            n,
            pivot,
            fixed,
        };
        let q = [tip.args[1 - pivot], tip.args[2], 0.];
        let p = self
            .path
            .at(a.sides[0].args[2])
            .ok()?
            .inverse()
            .point(a.point);
        let curve = self.tool.faces()[plane]
            .loops
            .iter()
            .flatten()
            .filter(|c| {
                self.tool
                    .edge_uses(c.edge)
                    .iter()
                    .any(|s| s.face.index() == adjacent)
            })
            .map(|c| self.tool.edge(c.edge))
            .filter_map(|e| Some((e, boundary::nearest(e, p)?.1)))
            .min_by(|a, b| a.1.total_cmp(&b.1))?
            .0;
        let dist = |s: Seam| {
            let m = self.path.at(s.sides[0].args[2]).ok()?;
            let p = m.inverse().point(s.point);
            let (u, _) = boundary::nearest(curve, p)?;
            let EdgeCurve::Curve(c) = &curve.curve else {
                return None;
            };
            let (v, w) = c.d1(u);
            Some(dot(sub(p, v), normalised(cross(n, w))?))
        };
        let seed = r.station(self, q, sep)?;
        if norm(sub(seed.point, x.point)) > reach * 0.05 {
            return None;
        }
        let prev = dist(seed)?;
        // Bracket the source split. The other endpoint is the limiting
        // visit on the smooth coedge, so its plane witness is known.
        let limit = Seam {
            point: fold.point,
            sides: [fold.sectors[1], fold.sectors[0]],
            ..seed
        };
        if prev * dist(limit)? >= 0. {
            return None;
        }
        let mut lo = 0.;
        let mut hi = sep;
        for _ in 0..34 {
            let h = 0.5 * (lo + hi);
            let s = r.station(self, q, h)?;
            if dist(s)? * prev > 0. {
                hi = h
            } else {
                lo = h
            }
        }
        let at = r.station(self, q, hi)?;
        let m = self.path.at(at.sides[0].args[2]).ok()?;
        let uv = surface(adjacent).inverse(m.inverse().point(at.point));
        let adj = Hit {
            args: [uv[0], uv[1], at.sides[0].args[2]],
            point: m.point(surface(adjacent).point(uv)),
            generator: Face(adjacent),
            ..at.sides[0]
        };
        let bridge = Seam {
            sides: [at.sides[1], at.sides[0]],
            ..at
        };
        let edge = Seam {
            sides: [at.sides[0], adj],
            kind: Smooth,
            ..at
        };
        let turn = Seam {
            sides: [adj, at.sides[1]],
            ..at
        };
        // The coedge brackets a plane split, so use its scalar
        // equation if the three-sheet Jacobian loses rank. Check
        // coincidence with the bounded curve, not its tangent line.
        let joint = self.junction(&[edge, turn, bridge], reach).or_else(|| {
            let (_, off) = boundary::nearest(curve, m.inverse().point(at.point))?;
            let sectors = vec![at.sides[0], adj, at.sides[1]];
            let gap = sectors
                .iter()
                .map(|h| norm(sub(at.point, h.point)))
                .fold(dist(at)?.abs(), f64::max);
            (off <= self.source_threshold() && gap <= self.tol * 100.).then_some(Junction {
                point: at.point,
                sectors,
                gap,
            })
        })?;
        if norm(sub(joint.point, at.point)) > self.source_threshold() * 2.
            || norm(sub(fold.point, joint.point)) > 2. * reach
            || norm(sub(joint.point, x.point)) > reach
        {
            return None;
        }
        let mut path = Vec::new();
        for k in 1..6 {
            let s = r.station(self, q, hi * k as f64 / 6.)?;
            let [u, v, _] = s.sides[0].args;
            if !self.domains[plane].contains(self.tool, plane, [u, v]) {
                return None;
            }
            if ![self.tol * 5000., self.tol * 500., self.tol * 50000.]
                .into_iter()
                .any(|w| self.visible_join_in(s, w).ok().flatten().is_some())
            {
                return None;
            }
            path.push(s);
        }
        path.insert(
            0,
            Seam {
                point: fold.point,
                sides: [fold.sectors[1], fold.sectors[0]],
                ..path[0]
            },
        );
        path.push(Seam {
            point: joint.point,
            sides: [joint.sectors[0], joint.sectors[2]],
            ..at
        });
        let axis = normalised(sub(joint.point, fold.point))?;
        for s in &mut path {
            if dot(s.tangent, axis) < 0. {
                s.tangent = scale(s.tangent, -1.)
            }
        }
        for pair in path.windows(2) {
            let delta = normalised(sub(pair[1].point, pair[0].point))?;
            if pair.iter().any(|s| dot(delta, s.tangent) < 0.99) {
                return None;
            }
        }
        Some((joint, fold, path))
    }
}
impl Return {
    // Let h be the time between visits. Scale the transverse profile
    // distance by h² and subtract the trapezoidal normal-speed integral
    // before dividing by h³ (planeReturnBalance in ContactDegree.lean).
    // Quadrature is only a predictor. Require the original point and
    // normal-speed equations to hold independently at both visits.
    fn station(&self, env: &Envelope<'_>, mut q: V, h: f64) -> Option<Seam> {
        let face = &env.tool.faces()[self.profile];
        let plane = &env.tool.faces()[self.plane].surface;
        let n = self.n;
        let span = env.span[1] - env.span[0];
        let domain = &env.domains[self.profile];
        let width = |i: usize| domain.hi[i] - domain.lo[i];
        let coord = |u: f64, s: f64| {
            if self.pivot == 1 {
                [u, self.fixed + s]
            } else {
                [self.fixed + s, u]
            }
        };
        let eval = |[u, t, w]: V| {
            let lo = env.path.at(t).ok()?;
            let hi = env.path.at(t + h).ok()?;
            let dv = h * h * w;
            let uv = coord(u, dv);
            let (p, a, b) = face.surface.d1(uv);
            let y = lo.point(p);
            let z = hi.inverse().point(y);
            let m = cross(a, b);
            let m = scale(m, 1. / dot(n, m));
            let vel = Twist::body(lo).velocity(p);
            let g = |f: f64| {
                let r = env.path.at(t + f * h).ok()?;
                let x = r.inverse().point(y);
                Some(dot(n, Twist::body(r).velocity(x)))
            };
            let g0 = dot(n, vel);
            let g1 = dot(n, Twist::body(hi).velocity(z));
            let c = dot(sub(n, m), vel);
            let (_, du, dv_mid) = face.surface.d1(coord(u, 0.5 * dv));
            let height = dv * dot(n, [du, dv_mid][self.pivot]);
            let error = (4. * (g(0.25)? + g(0.75)?) + 2. * g(0.5)? - 5. * (g0 + g1)) / 12.;
            let res = [
                dot(m, vel),
                (g1 - g0 + c) / h,
                (error + c * 0.5 - height / h) / (h * h),
            ];
            Some((res, y, z, uv))
        };
        for _ in 0..12 {
            let (res, y, z, uv) = eval(q)?;
            let speed = env.size / span;
            if res[0].abs() < speed * 2e-10
                && res[1].abs() < speed * 2e-6 / span
                && res[2].abs() < speed * 2e-3 / (span * span)
            {
                let t = q[1];
                let boundary = coord(q[0], 0.);
                if dot(n, sub(face.surface.point(boundary), plane.point([0.; 2]))).abs() > env.tol
                    || norm(cross(n, face.surface.normal(boundary)?)) > 1e-9
                    || !domain.contains(env.tool, self.profile, uv)
                {
                    return None;
                }
                let make = |index: usize, uv: Uv, t: f64| {
                    if !(env.span[0]..=env.span[1]).contains(&t) {
                        return None;
                    }
                    let f = &env.tool.faces()[index];
                    let m = env.path.at(t).ok()?;
                    let p = f.surface.point(uv);
                    let local = f.surface.normal(uv)?;
                    if dot(local, Twist::body(m).velocity(p)).abs() > speed * 1e-8 {
                        return None;
                    }
                    let normal = scale(m.vector(local), if f.reversed { -1. } else { 1. });
                    Some(Hit {
                        generator: Face(index),
                        args: [uv[0], uv[1], t],
                        normal,
                        point: m.point(p),
                        distance: 0.,
                    })
                };
                let a = make(self.plane, plane.inverse(z), t + h)?;
                let b = make(self.profile, uv, t)?;
                if norm(sub(a.point, b.point)) > env.tol * 100. {
                    return None;
                }
                let tangent = normalised(cross(a.normal, b.normal))?;
                return Some(Seam {
                    kind: Crossing,
                    sides: [a, b],
                    tangent,
                    point: y,
                });
            }
            let mut cols = [[0.; 3]; 3];
            for j in 0..3 {
                let step = [
                    1e-6 * width(1 - self.pivot),
                    1e-6 * span,
                    0.05 * width(self.pivot) / (span * span),
                ][j];
                let mut d = [0.; 3];
                d[j] = step;
                cols[j] = scale(sub(eval(add(q, d))?.0, eval(sub(q, d))?.0), 0.5 / step);
            }
            let [a, b, c] = cols;
            let det = dot(a, cross(b, c));
            let delta = scale(
                [
                    dot(res, cross(b, c)),
                    dot(res, cross(c, a)),
                    dot(res, cross(a, b)),
                ],
                1. / det,
            );
            q = sub(q, delta);
            if !q.iter().all(|x| x.is_finite()) {
                return None;
            }
        }
        None
    }
}

#[test]
fn plane_return_at_a_quarter_round() {
    use crate::{
        build::{
            self,
            ProfileEdge::{Arc, Line},
        },
        geom::Frame,
    };
    let z = [0., 0., 1.];
    let tangent = [0., 1., 0.];
    let left = [-1., 1., 0.];
    let base = [-1., 0., 0.];
    let right = [1., 0., 0.];
    let tool = build::prism(
        &build::Profile {
            origin: base,
            normal: z,
            names: vec![],
            loops: vec![vec![
                Line { a: base, b: right },
                Arc {
                    frame: Frame::new([0.; 3], z, right),
                    r: 1.,
                    span: Some([0., std::f64::consts::FRAC_PI_2]),
                },
                Line {
                    a: tangent,
                    b: left,
                },
                Line { a: left, b: base },
            ]],
        },
        -1.,
        1.,
    )
    .unwrap();
    let find = |c: fn(&Surface) -> bool| tool.faces().iter().position(|f| c(&f.surface)).unwrap();
    let plane =
        find(|s| matches!(s,Surface::Plane(f) if (f.o[1]-1.).abs()<1e-10 && f.z[1].abs()>0.999));
    let profile = find(|s| matches!(s, Surface::Cylinder(..)));
    // In a frame rotated by half a radian the pivot translates as
    // (s,-s³,0), s=t-1/2, and the profile turns by s about X.
    // Plane contact gives Z=-3(s+h)² to leading order. Integrating
    // over the two visits gives s=-2h/3 and x=h² on the cylinder.
    let (sin, cos) = 0.5f64.sin_cos();
    let controls = [
        (-0.5, 0.125),
        (-1. / 6., -0.125),
        (1. / 6., 0.125),
        (0.5, -0.125),
    ]
    .map(|(x, y)| [x, y * cos, y * sin]);
    let path = Trajectory::bezier_tumble(tangent, controls, right).unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
    let surface = &tool.faces()[profile].surface;
    let [fixed, u] = surface.inverse(tangent);
    let r = Return {
        profile,
        plane,
        n: tangent,
        pivot: 0,
        fixed,
    };
    for h in [0.002, 0.0002, 0.00002] {
        let s = r.station(&env, [u, 0.5, 0.], h).unwrap();
        let [a, b] = s.sides;
        let p = surface.point([b.args[0], b.args[1]]);
        assert!(norm(sub(a.point, b.point)) < 1e-10);
        assert!(((b.args[2] - 0.5) / h + 2. / 3.).abs() < 0.002);
        assert!((p[0] / (h * h) - 1.).abs() < 0.01);
    }

    // The smooth trace went past the fold while the independent
    // crossing stopped short. Retain a bracket on the actual coedge.
    let id = tool.faces()[plane]
        .loops
        .iter()
        .flatten()
        .find(|c| {
            tool.edge_uses(c.edge)
                .iter()
                .any(|u| u.face.index() == profile)
        })
        .unwrap()
        .edge;
    let edge = env.edges.iter().position(|&v| v == id).unwrap();
    let station = boundary::nearest(tool.edge(id), tangent).unwrap().0;
    let smooth = |s: f64| {
        let t = 0.5 + s;
        let point = path.at(t).unwrap().point(tangent);
        let mut q = env
            .coedge_contact(edge, station, t, plane, Some(profile), Some(point))
            .unwrap()
            .unwrap();
        if q.tangent[0] > 0. {
            q.tangent = scale(q.tangent, -1.);
        }
        q
    };
    let crossing = |h: f64| {
        let mut q = r.station(&env, [u, 0.5, 0.], h).unwrap();
        if q.tangent[0] < 0. {
            q.tangent = scale(q.tangent, -1.);
        }
        q
    };
    let mut paths = vec![
        vec![crossing(0.003), crossing(0.002)],
        vec![smooth(0.005), smooth(-0.008)],
    ];
    let cut =
        |paths: &[Vec<Seam>]| env.smooth_cut(paths, EndUse::at(1, 0), EndUse::at(3, 0), 0.002);
    let (joint, _, _) = cut(&paths).unwrap();
    assert!(norm(sub(joint.point, path.at(0.5).unwrap().point(tangent))) < 1e-7);
    paths[1][0] = smooth(-0.001);
    assert!(cut(&paths).is_none());
}
