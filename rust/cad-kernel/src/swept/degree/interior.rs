//! Continue two independent contact visits in their product space.
//! See InteriorContinuation.lean for the reduced differential.
use super::*;
use Generator::Face;
use SeamKind::{Crossing, Smooth};

struct Rate {
    basis: [f64; 2],
    velocity: [f64; 2],
    fold: f64,
    slope: f64,
}
impl Rate {
    fn lift(&self, r: f64, t: f64) -> V {
        [
            self.basis[0] * r - self.velocity[0] * t,
            self.basis[1] * r - self.velocity[1] * t,
            t,
        ]
    }
}

impl Envelope<'_> {
    fn contact_rate(&self, h: Hit, axis: V) -> Option<Rate> {
        let Face(i) = h.generator else { return None };
        let m = self.pose(h.args[2])?;
        let (_, a, b, w, grad) = self.contact(i, h.args, m)?;
        let n = cross(a, b);
        let coords = |v| {
            [
                dot(cross(v, b), n) / dot(n, n),
                dot(cross(a, v), n) / dot(n, n),
            ]
        };
        let basis = coords(m.inverse().vector(axis));
        let velocity = coords(w);
        let flow = |[u, v]: [f64; 2]| grad[0] * u + grad[1] * v;
        Some(Rate {
            basis,
            velocity,
            fold: flow(velocity) - grad[2],
            slope: flow(basis),
        })
    }

    fn interior_station(
        &self,
        mut seed: Seam,
        p: V,
        axis: V,
        time: Option<(usize, f64)>,
    ) -> Option<Seam> {
        let dir = normalised(cross(seed.sides[0].normal, seed.sides[1].normal))?;
        let a = self.contact_rate(seed.sides[0], dir)?;
        let b = self.contact_rate(seed.sides[1], dir)?;
        // Cofactors of the two reduced constraint rows. No individual
        // division by a fold factor is needed, even at zero spatial rate.
        let r = a.fold * b.fold;
        let t = [a.slope * b.fold, b.slope * a.fold];
        let step = match time {
            Some((i, target)) => (target - seed.sides[i].args[2]) / t[i],
            None => dot(sub(p, seed.point), axis) / (r * dot(dir, axis)),
        };
        if !step.is_finite() {
            return None;
        }
        for (i, q) in [a, b].iter().enumerate() {
            let h = &mut seed.sides[i];
            h.args = add(h.args, q.lift(step * r, step * t[i]));
            if !h.args.iter().all(|x| x.is_finite()) {
                return None;
            }
        }
        self.contact_station(seed, p, axis, time)
    }

    // A trimmed spline can have a topological seam without declaring a
    // period. Restart on its opposite side only along paired copies of
    // the same source edge, with corresponding pcurve parameters.
    fn across_cut(&self, prev: Seam, other: Seam, p: V, plane: V) -> Option<Seam> {
        use crate::topo::Pcurve;
        for k in 0..2 {
            let hit = prev.sides[k];
            let Face(i) = hit.generator else { continue };
            let f = &self.tool.faces()[i];
            if !matches!(f.surface, Surface::BSpline(..)) {
                continue;
            }
            let dom = &self.domains[i];
            for axis in 0..2 {
                let (lo, hi) = (dom.lo[axis], dom.hi[axis]);
                let delta = hit.args[axis] - other.sides[k].args[axis];
                if delta.abs() <= 0.5 * (hi - lo) {
                    continue;
                }
                let j = 1 - axis;
                let v = hit.args[j];
                let paired = f.loops.iter().flatten().any(|c| {
                    let Pcurve::Line { a, b } = c.pcurve else {
                        return false;
                    };
                    if a[axis] != lo
                        || b[axis] != lo
                        || !(a[j].min(b[j])..=a[j].max(b[j])).contains(&v)
                    {
                        return false;
                    }
                    f.loops.iter().flatten().any(|z| {
                        let Pcurve::Line { a: x, b: y } = z.pcurve else {
                            return false;
                        };
                        c.edge == z.edge
                            && c.reversed != z.reversed
                            && x[axis] == hi
                            && y[axis] == hi
                            && a[j] == x[j]
                            && b[j] == y[j]
                    })
                });
                if !paired {
                    continue;
                }
                let uv = |x| if axis == 0 { [x, v] } else { [v, x] };
                if norm(sub(f.surface.point(uv(lo)), f.surface.point(uv(hi))))
                    > self.source_threshold()
                    || norm(sub(f.surface.normal(uv(lo))?, f.surface.normal(uv(hi))?)) > 1e-6
                {
                    continue;
                }
                let mut sides = prev.sides;
                sides[k].args[axis] = if delta < 0. { hi } else { lo };
                if let Some(q) = self.untrimmed_crossing(sides, p, plane) {
                    return Some(q);
                }
            }
        }
        None
    }

    // Approach the same middle section independently from both ends.
    // Do not use either end to initialise the opposite half of a walk.
    fn interior_arc(&self, a: Seam, b: Seam) -> Option<Vec<Seam>> {
        let delta = sub(b.point, a.point);
        let len = norm(delta);
        let axis = normalised(delta)?;
        let faces = a.sides.iter().all(|h| matches!(h.generator, Face(_)));
        let span = self.span[1] - self.span[0];
        let diff = |s: Seam| s.sides[0].args[2] - s.sides[1].args[2];
        if a.kind == Crossing && diff(a) * diff(b) <= 0. {
            return None;
        }
        let times = [0, 1].map(|i| b.sides[i].args[2] - a.sides[i].args[2]);
        let pivot = usize::from(times[1].abs() > times[0].abs());
        let try_time_section =
            faces && a.kind == Crossing && times[pivot].abs() * self.size > 0.1 * len * span;
        let n = ((len / (self.size * 0.0005)).ceil() as usize).clamp(4, 48);
        let walk = |from: Seam, sign: f64, use_time: bool| -> Option<Vec<Seam>> {
            let mut prev = from;
            let mut arc = Vec::new();
            for k in 1..=n {
                let f = if sign > 0. { k } else { 2 * n - k } as f64 / (2 * n) as f64;
                let p = add(a.point, scale(delta, f));
                let mut q = match a.kind {
                    Smooth => {
                        let mut q = self.smooth(prev.sides, p).ok()??;
                        for _ in 0..6 {
                            let e = dot(axis, sub(p, q.point));
                            if e.abs() < self.tol {
                                break;
                            }
                            q = self
                                .smooth(
                                    q.sides,
                                    add(q.point, scale(q.tangent, e / dot(axis, q.tangent))),
                                )
                                .ok()??;
                        }
                        q
                    }
                    Crossing => {
                        let q = if faces {
                            let time = use_time
                                .then_some((pivot, a.sides[pivot].args[2] + f * times[pivot]));
                            self.interior_station(prev, p, axis, time)?
                        } else {
                            let plane = scale(
                                axis,
                                dot(cross(prev.sides[0].normal, prev.sides[1].normal), axis)
                                    .signum(),
                            );
                            self.untrimmed_crossing(prev.sides, p, plane).or_else(|| {
                                self.across_cut(prev, if sign > 0. { b } else { a }, p, plane)
                            })?
                        };
                        if diff(q) * diff(a) <= 0. {
                            return None;
                        }
                        self.visible_crossing(q, q.tangent, None).ok()??
                    }
                    _ => return None,
                };
                let d = sub(q.point, prev.point);
                if dot(d, axis) * sign <= 0.
                    || norm(d) > len / (n as f64)
                    || norm(sub(q.point, p)) > 0.1 * len
                    || dot(q.tangent, axis).abs() < 0.90
                {
                    return None;
                }
                for i in 0..2 {
                    let h = q.sides[i];
                    if h.generator != a.sides[i].generator
                        || dot(h.normal, prev.sides[i].normal) < 0.95
                        || (h.args[2] - a.sides[i].args[2] - f * times[i]).abs()
                            > 0.1 * times[i].abs() + 1e-5 * span
                    {
                        return None;
                    }
                }
                q.tangent = scale(q.tangent, dot(q.tangent, axis).signum());
                arc.push(q);
                prev = q;
            }
            Some(arc)
        };
        for time in [true, false] {
            if time && !try_time_section {
                continue;
            }
            let Some(mut l) = walk(a, 1., time) else {
                continue;
            };
            let Some(mut r) = walk(b, -1., time) else {
                continue;
            };
            let (x, y) = (*l.last()?, r.pop()?);
            if norm(sub(x.point, y.point)) > self.source_threshold()
                || dot(x.tangent, y.tangent) < 0.999
                || (0..2).any(|i| {
                    let (u, v) = (x.sides[i], y.sides[i]);
                    (u.args[2] - v.args[2]).abs() > 1e-7 * span
                        || dot(u.normal, v.normal) < 0.999999
                        || norm(sub(u.point, v.point)) > self.source_threshold()
                })
            {
                continue;
            }
            l.extend(r.into_iter().rev());
            return Some(l);
        }
        None
    }

    // A change of visit ordering across a smooth source edge can
    // enclose a visible strip of single-time contact. Find the two
    // folds independently. A sign change alone never sews a corner.
    fn fold_strip(&self, a: Seam, b: Seam, reach: f64) -> Option<(Junction, Vec<Seam>, Junction)> {
        let [Face(i), Face(j)] = a.sides.map(|h| h.generator) else {
            return None;
        };
        let mut common = self.tool.faces()[i]
            .loops
            .iter()
            .flatten()
            .filter(|c| self.material_coedge(c.edge, j).is_some());
        let id = common.next()?.edge;
        if common.next().is_some() {
            return None;
        }
        let e = self.tool.edge(id);
        let coedge = |p: V, t: f64| -> Option<Seam> {
            let body = self.pose(t)?.inverse().point(p);
            let u = boundary::nearest(e, body)?.0;
            self.restrict_contact(id.index(), u, t, i, Some(j), p)
                .ok()?
        };
        let end = |s: Seam, dir: V| {
            if s.kind == Smooth {
                return Some(Junction {
                    point: s.point,
                    sectors: s.sides.to_vec(),
                    gap: norm(sub(s.sides[0].point, s.sides[1].point)),
                });
            }
            let mut q: Seam = coedge(s.point, s.sides[0].args[2])?;
            q.sides.swap(0, 1);
            let corner = self.junction(&[s, q], reach)?;
            let advance = sub(corner.point, s.point);
            if norm(advance) > reach || dot(advance, dir) < 0.8 * norm(advance) {
                return None;
            }
            Some(corner)
        };
        let axis = normalised(sub(b.point, a.point))?;
        let l = end(a, axis)?;
        let r = end(b, scale(axis, -1.))?;
        let chord = sub(r.point, l.point);
        if dot(chord, axis) <= self.source_threshold() * 16. {
            return None;
        }
        let seam = |j: &Junction| Seam {
            kind: Smooth,
            point: j.point,
            tangent: axis,
            sides: [j.sectors[0], j.sectors[1]],
        };
        let mut path = vec![seam(&l)];
        let n = ((norm(chord) / (self.size * 0.0003)).ceil() as usize).clamp(12, 96);
        for k in 1..n {
            let f = k as f64 / n as f64;
            let p = add(l.point, scale(chord, f));
            let t = l.sectors[0].args[2] * (1. - f) + r.sectors[0].args[2] * f;
            let q: Seam = coedge(p, t)?;
            if dot(q.tangent, axis).abs() < 0.9
                || norm(sub(q.point, p)) > 0.1 * norm(chord)
                || dot(sub(q.point, path.last()?.point), axis) <= 0.
                || (q.sides[0].args[2] - t).abs() > 0.001 * (self.span[1] - self.span[0])
            {
                return None;
            }
            self.visible_join(q).ok()??;
            path.push(q);
        }
        if dot(sub(r.point, path.last()?.point), axis) <= 0. {
            return None;
        }
        path.push(seam(&r));
        order::direct(&mut path)?;
        Some((l, path, r))
    }

    pub(super) fn continue_interior(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Result<Network, KernelError> {
        // Compare visits only within one pair of source charts. The
        // two traces can list those charts in either order. A self-
        // intersection on one chart needs a separate visit ordering.
        let mut pairs = std::collections::BTreeMap::new();
        for k in 0..paths.len() * 2 {
            let u = EndUse::at(k, 0);
            if net.ends[u.arc][u.last as usize].is_some() {
                continue;
            }
            let s = end_seam(paths, u);
            if !matches!(s.kind, Crossing | Smooth) {
                continue;
            }
            let mut key = s.sides.map(|h| h.generator);
            if key[0] == key[1]
                || !key.iter().any(|g| matches!(g, Face(_)))
                || key
                    .iter()
                    .any(|g| !matches!(g, Face(_) | Generator::Edge(_)))
            {
                continue;
            }
            key.sort();
            pairs.entry(key).or_insert_with(Vec::new).push(u);
        }
        let mut degrees = vec![0; paths.len() * 2];
        let mut matches = Vec::new();
        let mut strips = Vec::new();
        for tips in pairs.values() {
            for (k, &u) in tips.iter().enumerate() {
                let a = end_seam(paths, u);
                for &tip in &tips[..k] {
                    let mut v = tip;
                    if a.sides[0].generator != end_seam(paths, v).sides[0].generator {
                        v = v.other();
                    }
                    let b = end_seam(paths, v);

                    let d = sub(b.point, a.point);
                    let len = norm(d);
                    let toward =
                        |u: EndUse, s: Seam| dot(d, s.tangent) * if u.last { 1. } else { -1. };
                    if len > self.size * 0.04
                        || len < 16. * self.source_threshold()
                        || toward(u, a) < 0.95 * len
                        || toward(v, b) > -0.95 * len
                    {
                        continue;
                    }
                    if u.arc == v.arc {
                        continue;
                    }
                    if a.kind != b.kind
                        || a.kind == Crossing
                            && (a.sides[0].args[2] - a.sides[1].args[2])
                                * (b.sides[0].args[2] - b.sides[1].args[2])
                                < 0.
                    {
                        if let Some(strip) = self.fold_strip(a, b, reach) {
                            degrees[u.end()] += 1;
                            degrees[v.end()] += 1;
                            strips.push((u, v, strip));
                        }
                    } else if let Some(path) = self.interior_arc(a, b) {
                        degrees[u.end()] += 1;
                        degrees[v.end()] += 1;
                        matches.push((u, v, path));
                    }
                }
            }
        }
        // Count candidates before any mutation. If either end has
        // multiple solutions leave the choice to the global network.
        for (u, v, (l, path, r)) in strips {
            if degrees[u.end()] != 1 || degrees[v.end()] != 1 {
                continue;
            }
            let mut vertices = net.vertices.clone();
            if end_seam(paths, u).kind != end_seam(paths, v).kind {
                // Extend the existing smooth arc up to the solved fold.
                let (tip, corner, mut add) = if end_seam(paths, u).kind == Smooth {
                    (u, r, path[1..].to_vec())
                } else {
                    (v, l, path[..path.len() - 1].iter().rev().copied().collect())
                };
                vertices.push((corner, vec![u, v.other()]));
                if let Ok(next) = Network::assemble(paths, vertices) {
                    extend_path(paths, tip, &mut add);
                    net = next;
                }
                continue;
            }
            // Two folds delimit a new smooth arc with opposite uses.
            let first = EndUse::at(2 * paths.len(), 0);
            vertices.push((l, vec![u, first.other()]));
            vertices.push((r, vec![first.opposite(), v.other()]));
            paths.push(path);
            if let Ok(next) = Network::assemble(paths, vertices) {
                if let Ok(clipped) = next.clipped(paths) {
                    *paths = clipped;
                    net = next;
                    continue;
                }
            }
            paths.pop();
        }
        for (u, v, arc) in matches {
            if degrees[u.end()] != 1 || degrees[v.end()] != 1 {
                continue;
            }
            let n = arc.len() / 2;
            let mid = arc[n];
            let mut vertices = net.vertices.clone();
            vertices.push((
                Junction {
                    sectors: mid.sides.to_vec(),
                    point: mid.point,
                    gap: norm(sub(mid.sides[0].point, mid.sides[1].point)),
                },
                vec![u, v.other()],
            ));
            let Ok(next) = Network::assemble(paths, vertices) else {
                continue;
            };
            for (z, mut part) in [
                (u, arc[..=n].to_vec()),
                (v, arc[n..].iter().rev().copied().collect()),
            ] {
                extend_path(paths, z, &mut part);
            }
            net = next;
        }
        Ok(net)
    }
}

pub(super) fn extend_path(paths: &mut [Vec<Seam>], z: EndUse, part: &mut Vec<Seam>) {
    if dot(end_seam(paths, z).tangent, part[0].tangent) < 0. {
        for q in part.iter_mut() {
            q.tangent = scale(q.tangent, -1.);
        }
    }
    if z.side == 1 {
        for q in part.iter_mut() {
            q.sides.swap(0, 1);
        }
    }
    if z.last {
        paths[z.arc].append(part);
    } else {
        paths[z.arc].splice(0..0, part.drain(..).rev());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Translate a unit sphere by C(s) = (s-s³, (s²+s³)/2, -3s²+2s³).
    // At s=0 and 1 the two contacts at (0,1,0) have normals Y and Z.
    // The first fold factor |C'|² - N.C'' vanishes, but the second
    // is 17/4. The projected tangent X has slope 1 on the first.
    #[test]
    fn time_section_continues_through_a_one_sided_fold() {
        let tool = crate::build::sphere([0.; 3], [1., 2., 3.], 1.).unwrap();
        let c = |s: f64| {
            [
                s - s.powi(3),
                0.5 * s * s * (1. + s),
                s * s * (-3. + 2. * s),
            ]
        };
        let v = |s: f64| [1. - 3. * s * s, s + 1.5 * s * s, 6. * s * (s - 1.)];
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [
                c(-0.5),
                add(c(-0.5), scale(v(-0.5), 2. / 3.)),
                sub(c(1.5), scale(v(1.5), 2. / 3.)),
                c(1.5),
            ],
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
        let point = [0., 1., 0.];
        let hit = |normal, t| {
            let [u, v] = tool.faces()[0].surface.inverse(normal);
            Hit {
                generator: Face(0),
                args: [u, v, t],
                point,
                normal,
                distance: 0.,
            }
        };
        let axis = [1., 0., 0.];
        let mut seam = Seam {
            point,
            tangent: axis,
            kind: Crossing,
            sides: [hit(point, 0.25), hit([0., 0., 1.], 0.75)],
        };
        assert!(env.contact_rate(seam.sides[0], axis).unwrap().fold.abs() < 1e-10);
        assert!(env.contact_rate(seam.sides[1], axis).unwrap().fold.abs() > 1.);
        for pivot in [0, 1] {
            for dt in [-0.001, 0.001] {
                let t = 0.25 + dt;
                let q = env
                    .interior_station(seam, point, axis, Some((pivot, t)))
                    .unwrap();
                assert!((q.sides[pivot].args[2] - t).abs() < 1e-10);
                assert!((q.sides[1 - pivot].args[2] - 0.75).abs() < 1e-4);
                assert!(norm(sub(q.point, point)) < 1e-4);
                assert!(norm(sub(q.sides[0].point, q.sides[1].point)) < 1e-9);
                for h in q.sides {
                    let s = 2. * h.args[2] - 0.5;
                    assert!((norm(sub(q.point, c(s))) - 1.).abs() < 1e-9);
                    assert!(dot(v(s), h.normal).abs() < 1e-9);
                }
            }
            seam.sides.swap(0, 1);
        }
    }

    // Reduced from a rounded lip. Two tangent profile arcs have
    // opposite signed curvatures. Their independent visits swap order
    // across an exposed interval on the common circle.
    #[test]
    fn crossing_visits_exchange_across_two_folds() {
        use crate::{
            build::{
                self,
                ProfileEdge::{Arc, Line},
            },
            geom::Frame,
        };
        use std::f64::consts::{FRAC_PI_2, PI, TAU};
        let z: f64 = 44.71201909779003;
        let b = 3.3194925045195283;
        let r = 0.3;
        let o = [-4., 0., z];
        let up = [0., 0., 1.];
        let left = [0., -1., 0.];
        let a = [b - 4. - r, 0., z];
        let c = [3.2 + r - 4., 0., 45.3];
        let top = [-4., 0., 45.3];
        let angle = (45.3 - z).atan2(b - 3.2);
        let profile = build::Profile {
            origin: o,
            normal: left,
            names: vec![],
            loops: vec![vec![
                Line { a: o, b: a },
                Arc {
                    frame: Frame::new([b - 4., 0., z], [0., 1., 0.], [-1., 0., 0.]),
                    r,
                    span: Some([0., angle]),
                },
                Arc {
                    frame: Frame::new([-0.8, 0., 45.3], left, [1., 0., 0.]),
                    r,
                    span: Some([-angle, 0.]),
                },
                Line { a: c, b: top },
                Line { a: top, b: o },
            ]],
        };
        let tool = build::revolve(&profile, o, up, TAU).unwrap();
        let path = Trajectory::bezier_tumble(
            [0., 0., 15.],
            [
                [0., 0., 15.],
                [80., 0., 15.],
                [120., 80., 75.],
                [200., 80., 75.],
            ],
            [TAU, PI, FRAC_PI_2],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 96).unwrap();
        let face = |radius: f64| {
            tool.faces()
                .iter()
                .position(
                    |f| matches!(f.surface,Surface::Torus(_,big,_) if (big-radius).abs()<1e-9),
                )
                .unwrap()
        };
        let hit = |i: usize, args: V| {
            let f = &tool.faces()[i];
            let [u, v, t] = args;
            let m = path.at(t).unwrap();
            let normal = scale(
                m.vector(f.surface.normal([u, v]).unwrap()),
                if f.reversed { -1. } else { 1. },
            );
            Hit {
                generator: Face(i),
                normal,
                args,
                point: m.point(f.surface.point([u, v])),
                distance: 0.,
            }
        };
        let seed = |x: V, y: V| {
            let sides = [hit(face(b), x), hit(face(3.2), y)];
            let point = sides[0].point;
            let tangent = unit(cross(sides[0].normal, sides[1].normal));
            let s = Seam {
                kind: Crossing,
                point,
                tangent,
                sides,
            };
            // Full-precision visits from the measured trace. Near the
            // coedge the second contact is only nanoradians inside.
            assert!(norm(sub(point, sides[1].point)) < 1e-9, "{s:?}");
            for h in sides {
                let m = path.at(h.args[2]).unwrap();
                assert!(
                    dot(h.normal, m.velocity(m.inverse().point(h.point))).abs() < 1e-8,
                    "{h:?}"
                );
            }
            s
        };
        let first = seed(
            [5.06072576447108, 1.7713383781322933, 0.22946755279506548],
            [5.060769529134797, -1.3703015913056644, 0.22946667131272983],
        );
        let last = seed(
            [4.921923772749433, 1.7714261925199395, 0.23461100957734307],
            [4.921780092512941, -1.3703015285563727, 0.23461401311967653],
        );
        let (l, p, r) = env.fold_strip(first, last, 0.01).unwrap();
        assert!(p
            .iter()
            .all(|s| s.kind == Smooth && (s.sides[0].args[2] - s.sides[1].args[2]).abs() < 1e-8));
        assert!(norm(sub(l.point, r.point)) > 0.35);
        for end in [l, r] {
            let h = end.sectors[0];
            assert!(end.gap < 1e-7);
            assert!(env.fold_factor(face(b), h.args).unwrap().0.abs() < 1e-3);
        }
    }
}
