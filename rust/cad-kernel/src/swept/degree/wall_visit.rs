//! Independent returns across an inherited orbit and a smooth join.
//! The moving edge can visit a point twice with a contact in between.
//! Keep the visits separate until their material parameters coalesce.
use super::*;
use Generator::{Edge, Face};
use SeamKind::{Boundary, Crossing, Smooth, Tangent};

fn seam(a: Hit, b: Hit, kind: SeamKind) -> Seam {
    Seam {
        point: a.point,
        sides: [a, b],
        kind,
        tangent: cross(a.normal, b.normal),
    }
}
fn pair(a: Hit, b: Hit) -> Seam {
    seam(a, b, Crossing)
}
fn fan(a: Hit, b: Hit, c: Hit) -> [Seam; 3] {
    [pair(a, b), pair(b, c), pair(c, a)]
}
fn triple(j: &Junction) -> Option<[Hit; 3]> {
    j.sectors.as_slice().try_into().ok()
}
fn only<T>(mut it: impl Iterator<Item = T>) -> Option<T> {
    let x = it.next()?;
    it.next().is_none().then_some(x)
}

// Two zero-speed curves through a simple edge singularity have four
// rays. Their transverse speeds label the two retained quadrants.
// WallVisit.quadrant pairs the lower material side of the first
// curve to the higher side of the second for this incidence pattern.
fn opposite_quadrants([a, b]: [f64; 2], [c, d]: [f64; 2]) -> bool {
    [a, b, c, d].into_iter().all(|x| x.is_finite() && x != 0.)
        && a.signum() != b.signum()
        && c.signum() != d.signum()
        && a.signum() != d.signum()
}

// In the local fan names below X and Z are the adjacent edge walls.
// Y and W are distinct returns of Z. F and G are contacts meeting
// at a smooth join, P is the face shared by the two source edges.
// The labels describe visits, not globally distinct generators.
struct Visit {
    orbit: Junction,
    left: Junction,
    split: Junction,
    cover: Junction,
    right: Junction,
    other: Junction,
    corner: Junction,
}

impl Envelope<'_> {
    fn fixed_contact(&self, e: usize, f: usize, u: f64, t: f64) -> Option<Seam> {
        self.section_contact(e, [u, t], f, None, None, Some([1., 0., 0.]))
            .ok()?
    }
    fn visit_events(&self, a: Seam, b: Seam, reach: f64) -> Option<Visit> {
        let orbit = self.junction(&[a, pair(a.sides[1], b.sides[0]), b], reach)?;
        let [x, y, z] = triple(&orbit)?;
        let [Edge(i), Edge(j)] = [x.generator, y.generator] else {
            return None;
        };
        let e = self.tool.edge(self.edges[i]);
        let r = self.tool.edge(self.edges[j]);
        let vid = |e: &crate::topo::Edge, h: Hit| {
            e.v[usize::from((e.t[0] - h.args[0]).abs() > (e.t[1] - h.args[0]).abs())]
        };
        let v = vid(e, x);
        if v != vid(r, z) {
            return None;
        }
        let far = |i: usize, j: usize| {
            only(
                self.tool
                    .edge_uses(self.edges[i])
                    .iter()
                    .map(|u| u.face.index())
                    .filter(|&f| self.material_coedge(self.edges[j], f).is_none()),
            )
        };
        let g = far(i, j)?;
        let f = far(j, i)?;
        let c = only(
            self.tool.faces()[f]
                .loops
                .iter()
                .flatten()
                .filter_map(|co| {
                    let e = self.tool.edge(co.edge);
                    (e.v.contains(&v) && self.material_coedge(co.edge, g).is_some())
                        .then_some(co.edge)
                }),
        )?;
        let side = self.tool.edge(c);
        let u = side.t[usize::from(side.v[0] != v)];
        let h = self.fixed_contact(j, f, z.args[0], z.args[2])?;
        let l = self.fixed_contact(i, g, x.args[0], x.args[2])?;
        let sectors = vec![h.sides[0], h.sides[1], l.sides[1], l.sides[0]];
        let p = h.point;
        let mut gap: f64 = 0.;
        for s in &sectors {
            gap = gap.max(norm(sub(s.point, p)));
            if dot(s.normal, h.sides[1].normal) < 0.999999
                || (s.args[2] - h.sides[1].args[2]).abs() > 1e-9 * (self.span[1] - self.span[0])
            {
                return None;
            }
        }
        let corner = Junction {
            point: p,
            sectors,
            gap,
        };
        let axis = normalised(sub(p, orbit.point))?;
        let near = self
            .section_contact(
                j,
                [z.args[0], z.args[2]],
                f,
                None,
                Some(orbit.point),
                Some(axis),
            )
            .ok()??;
        let left = self.junction(
            &[pair(y, near.sides[0]), near, pair(near.sides[1], y)],
            reach,
        )?;
        let sw = self
            .section_contact(
                c.index(),
                [u, h.sides[1].args[2]],
                f,
                Some(g),
                None,
                Some(axis),
            )
            .ok()??;
        let limit = 2. * norm(sub(p, orbit.point));
        let split = self.junction(&[sw, pair(sw.sides[1], y), pair(y, sw.sides[0])], limit)?;
        let [_, gg, yy] = triple(&split)?;
        let cover = self.visit_cover(gg, yy, axis, limit)?;
        let [gg, _, w] = triple(&cover)?;
        let near = self
            .section_contact(
                i,
                [x.args[0], gg.args[2]],
                g,
                None,
                Some(cover.point),
                Some(axis),
            )
            .ok()??;
        let right = self.junction(
            &[pair(w, near.sides[0]), near, pair(near.sides[1], w)],
            limit,
        )?;
        let [w, xx, _] = triple(&right)?;
        let t = xx.args[2];
        let m = self.pose(t)?;
        let vertex = self.tool.vertex(v).p;
        let zz = self.rim_witness(j, z.args[0], t, m, vertex)?;
        let xx = self.rim_witness(i, x.args[0], t, m, vertex)?;
        let other = self.junction(&[pair(xx, w), pair(w, zz), seam(zz, xx, Boundary)], reach)?;
        Some(Visit {
            orbit,
            left,
            split,
            cover,
            right,
            other,
            corner,
        })
    }
    fn visit_seed(&self, mut h: Hit) -> Option<Hit> {
        let seed = index::Seed::local(self, h.generator)?;
        for k in 0..3 {
            h.args[k] = h.args[k].clamp(seed.lo[k], seed.hi[k]);
        }
        Some(h)
    }
    // Extend the crossing beyond the smooth join. A third wall hit
    // in an outward section supplies a seed only. Require a three-way
    // root, the opposite time order and the exterior half-branch.
    fn visit_cover(&self, g: Hit, y: Hit, d: V, limit: f64) -> Option<Junction> {
        let mut sides = [self.visit_seed(g)?, y];
        let axis = scale(d, dot(cross(g.normal, y.normal), d).signum());
        for k in 1..=64 {
            let point = add(g.point, scale(d, k as f64 / 64. * limit));
            let q = self.untrimmed_crossing(sides, point, axis)?;
            sides = q.sides;
            let [a, b] = sides;
            let n = normalised(add(a.normal, b.normal))?;
            for h in self.events(q.point, n).ok()? {
                if h.generator != y.generator
                    || h.distance.abs() > limit / 32.
                    || dot(n, h.normal) < 0.1
                    || (h.args[2] - a.args[2]) * (b.args[2] - a.args[2]) >= 0.
                {
                    continue;
                }
                if let Some(j) = self.junction(&fan(a, b, h), limit / 4.) {
                    let [f, u, v] = triple(&j)?;
                    if dot(coupled::exterior(coupled::pair(f, u)?, v)?, d) < -0.9
                        && dot(sub(j.point, g.point), d) > 0.
                    {
                        return Some(j);
                    }
                }
            }
        }
        None
    }
    fn visit_speed(&self, q: Seam, face: usize) -> Option<f64> {
        let h = q.sides[0];
        let Edge(i) = h.generator else {
            return None;
        };
        let [u, _, t] = h.args;
        let id = self.edges[i];
        let e = self.tool.edge(id);
        let co = self.material_coedge(id, face)?;
        let f = &self.tool.faces()[face];
        let uv = co.pcurve.at(u, e, &f.surface, self.tool.vertices());
        let w = Twist::body(self.pose(t)?).velocity(e.point(u, self.tool.vertices()));
        Some(dot(f.surface.normal(uv)?, w) * if f.reversed { -1. } else { 1. })
    }
    // Locate rank losses on the inherited tangency. Its own speed
    // vanishes throughout, so bracket the other speed in material
    // coordinates and reject parallel incident normals.
    fn visit_ranks(&self, rail: &[Seam], j: usize, p: usize, f: usize) -> Option<Vec<Seam>> {
        let e = self.tool.edge(self.edges[j]);
        let mut roots = vec![];
        for pair in rail.windows(2) {
            let [a, b] = [pair[0], pair[1]];
            let mut l = a.sides[0].args[0];
            let mut r = b.sides[0].args[0];
            let first = self.visit_speed(a, f)?;
            if first * self.visit_speed(b, f)? > 0. {
                continue;
            }
            let mut root = a;
            for _ in 0..54 {
                let u = (l + r) * 0.5;
                if u == l || u == r {
                    break;
                }
                root = self.fixed_contact(j, p, u, root.sides[0].args[2])?;
                if self.visit_speed(root, f)? * first > 0. {
                    l = u;
                } else {
                    r = u;
                }
            }
            let [u, _, t] = root.sides[0].args;
            let EdgeCurve::Curve(c) = &e.curve else {
                return None;
            };
            let (x, d) = c.d1(u);
            let w = Twist::body(self.pose(t)?).velocity(x);
            let mate = self.fixed_contact(j, f, u, t)?;
            if norm(cross(d, w)) > 1e-9 * norm(w) * norm(d)
                || norm(sub(mate.point, root.point)) > self.source_threshold()
                || dot(mate.sides[1].normal, root.sides[1].normal).abs() > 0.99
            {
                return None;
            }
            roots.push(root);
        }
        Some(roots)
    }

    // A fixed material section can pass through a turning point
    // in world space. Extrapolate the free coordinates, then solve
    // both original wall charts and check the order of the visits.
    fn visit_return(&self, start: [Hit; 2], root: Seam) -> Option<Vec<Seam>> {
        let [a, b] = start;
        let Edge(j) = a.generator else {
            return None;
        };
        let end = root.sides[0];
        let u = end.args[0];
        if (u - a.args[0]) * (u - b.args[0]) >= 0. {
            return None;
        }
        let n = 128;
        let mut arc = vec![pair(a, b)];
        let mut x = [a.args[2], b.args[0], b.args[2]];
        let mut prev = x;
        for k in 1..n {
            let f = k as f64 / n as f64;
            let v = a.args[0] + (u - a.args[0]) * f;
            let guess = add(x, sub(x, prev));
            let q = self.edge_section([j, j], v, guess)?;
            let [l, r] = q.sides;
            if (l.args[2] - r.args[2]) * (x[0] - x[2]) <= 0.
                || (r.args[0] - u) * (b.args[0] - u) <= 0.
                || (r.args[0] - x[1]) * (u - b.args[0]) <= 0.
            {
                return None;
            }
            prev = x;
            x = [l.args[2], r.args[0], r.args[2]];
            arc.push(q);
        }
        let tail = *arc.last()?;
        let limit = self.pinch(tail, norm(sub(b.point, root.point)))?;
        if norm(sub(limit.point, root.point)) > self.source_threshold() {
            return None;
        }
        arc.push(pair(end, end));
        order::direct(&mut arc)?;
        Some(arc)
    }
    fn visit_arc(&self, start: [Hit; 2], end: [Hit; 2]) -> Option<Vec<Seam>> {
        let [a, b] = start;
        let delta = sub(end[0].point, a.point);
        let axis = normalised(delta)?;
        let axis = scale(axis, dot(axis, cross(a.normal, b.normal)).signum());
        let n = 32;
        let mut arc = vec![pair(a, b)];
        for k in 1..n {
            let r = k as f64 / n as f64;
            let p = add(a.point, scale(delta, r));
            let q = if let [Edge(j), Edge(i)] = start.map(|h| h.generator) {
                let [l, m] = arc.last()?.sides;
                let mut q = self.edge_section(
                    [i, j],
                    b.args[0] + (end[1].args[0] - b.args[0]) * r,
                    [m.args[2], l.args[0], l.args[2]],
                )?;
                q.sides.swap(0, 1);
                q
            } else {
                let [l, m] = arc.last()?.sides;
                self.untrimmed_crossing([self.visit_seed(l)?, self.visit_seed(m)?], p, axis)?
            };
            arc.push(q);
        }
        arc.push(pair(end[0], end[1]));
        for w in arc.windows(2) {
            let [l, r] = w[1].sides;
            if norm(sub(w[1].point, w[0].point)) > 1.1 * norm(delta) / n as f64
                || (l.args[2] - r.args[2]) * (a.args[2] - b.args[2]) <= 0.
                || dot(cross(l.normal, r.normal), axis) < 1e-6
            {
                return None;
            }
        }
        order::direct(&mut arc)?;
        Some(arc)
    }
    // Trace the inherited coedge with its own parameter. Neither
    // time nor a world coordinate needs to be monotone on this trim.
    fn visit_tangent(&self, start: [Hit; 2], end: [Hit; 2]) -> Option<Vec<Seam>> {
        let [Edge(i), Face(f)] = start.map(|h| h.generator) else {
            return None;
        };
        let mut arc = vec![seam(start[0], start[1], Tangent)];
        for k in 1..32 {
            let [u, _, t] = start[0].args;
            let du = end[0].args[0] - u;
            let r = k as f64 / 32.;
            let q = self.fixed_contact(i, f, u + r * du, t + r * (end[0].args[2] - t))?;
            if self.contact_theta(q.sides[1])? <= 0. {
                return None;
            }
            arc.push(q);
        }
        arc.push(seam(end[0], end[1], Tangent));
        order::direct(&mut arc)?;
        Some(arc)
    }

    fn visit_patch(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        uses: [EndUse; 3],
        v: Visit,
        reach: f64,
    ) -> Option<(Vec<Vec<Seam>>, Network)> {
        let [a, b, tan] = uses;
        let [x, y, z] = triple(&v.orbit)?;
        let [yl, zl, fl] = triple(&v.left)?;
        let [fs, gs, ys] = triple(&v.split)?;
        let [gm, ym, wm] = triple(&v.cover)?;
        let [wr, xr, gr] = triple(&v.right)?;
        let [xo, wo, zo] = triple(&v.other)?;
        let [zh, fh, gh, xh] = v.corner.sectors[..] else {
            return None;
        };
        let rail = multi_visit::towards(paths, tan);
        let [Edge(j), Face(p)] = rail[0].sides.map(|s| s.generator) else {
            return None;
        };
        let Face(f) = fl.generator else {
            return None;
        };
        let ranks = self.visit_ranks(&rail, j, p, f)?;
        let [r1, r2, r3] = ranks[..] else {
            return None;
        };
        let u = |q: Seam| q.sides[0].args[0];
        let sign = (u(*rail.last()?) - u(rail[0])).signum();
        if !rail.windows(2).all(|w| sign * (u(w[1]) - u(w[0])) > 0.)
            || sign * (u(r3) - zl.args[0]) <= 0.
            || sign * (zh.args[0] - u(r3)) <= 0.
        {
            return None;
        }
        let mate = self.fixed_contact(j, f, u(r3), r3.sides[0].args[2])?;
        // Sample both transverse signs on the source curves themselves.
        let step = (u(r3) - zl.args[0]).abs().min((zh.args[0] - u(r3)).abs()) * 0.25;
        let signs = |a, b| {
            let at = |dir: f64| {
                self.visit_speed(
                    self.fixed_contact(j, a, u(r3) + dir * step, r3.sides[0].args[2])?,
                    b,
                )
            };
            Some([at(-1.)?, at(1.)?])
        };
        if !opposite_quadrants(signs(p, f)?, signs(f, p)?) {
            return None;
        }
        let mut out = paths.to_vec();
        let mut stars = net.vertices.clone();
        let mut checks = Vec::new();
        for (id, end) in [(a, pair(x, y)), (b, seam(z, x, Boundary))] {
            let mut arm = multi_visit::towards(paths, id);
            let tip = *arm.last()?;
            let extra = if tip.kind == Crossing {
                let mut patch =
                    self.visit_arc([tip.sides[1], tip.sides[0]], [end.sides[1], end.sides[0]])?;
                if dot(tip.tangent, patch[0].tangent) < 0.98 {
                    return None;
                }
                patch.remove(0);
                for q in &mut patch {
                    q.sides.swap(0, 1);
                }
                patch
            } else {
                self.wall_extension(tip, EndUse::at(1, 0), end, reach)?
            };
            checks.extend_from_slice(&extra[..extra.len() - 1]);
            arm.extend(extra);
            out[id.arc] = multi_visit::restore(arm, id)?;
        }
        // Split the existing tangent into four uses. Preserve its
        // remote vertices even if it was originally traced backwards.
        let mut sections = vec![];
        let mut part = vec![];
        let mut next = 0;
        for q in rail {
            if next < 3 && sign * (u(q) - u(ranks[next])) >= 0. {
                let r = ranks[next];
                part.push(r);
                sections.push(part);
                part = vec![r];
                next += 1;
                if u(q) == u(r) {
                    continue;
                }
            }
            part.push(q);
        }
        sections.push(part);
        let mut cuts = vec![];
        for (k, mut path) in sections.into_iter().enumerate() {
            if path.len() < 2 {
                return None;
            }
            if k > 0 {
                path[0].tangent = normalised(sub(path[1].point, path[0].point))?;
            }
            if k < 3 {
                let n = path.len();
                path[n - 1].tangent = normalised(sub(path[n - 1].point, path[n - 2].point))?;
            }
            let id = if k == 0 { tan.arc } else { out.len() };
            let mut tip = tan;
            tip.arc = id;
            cuts.push(tip);
            if !tan.last {
                path.reverse();
                for s in &mut path {
                    s.tangent = scale(s.tangent, -1.);
                }
            }
            if tan.side == 1 {
                for s in &mut path {
                    s.sides.swap(0, 1);
                }
            }
            if k == 0 {
                out[id] = path;
            } else {
                out.push(path);
            }
        }
        for (_, fan) in &mut stars {
            for old in fan {
                if old.end() == tan.end() {
                    old.arc = cuts[3].arc;
                }
            }
        }
        let mut add_arc = |arc: Vec<Seam>| {
            let u = EndUse::at(2 * out.len(), 0);
            checks.extend_from_slice(&arc[1..arc.len() - 1]);
            out.push(arc);
            u
        };
        let jk = add_arc(self.visit_arc([y, z], [yl, zl])?);
        let kl = add_arc(self.visit_arc([fl, yl], [fs, ys])?);
        let lm = add_arc(self.visit_arc([gs, ys], [gm, ym])?);
        let mn = add_arc(self.visit_arc([gm, wm], [gr, wr])?);
        let no = add_arc(self.visit_arc([wr, xr], [wo, xo])?);
        let m1 = add_arc(self.visit_return([ym, wm], r1)?);
        let o2 = add_arc(self.visit_return([zo, wo], r2)?);
        let k3 = add_arc(self.visit_tangent([zl, fl], mate.sides)?);
        let h3 = add_arc(self.visit_tangent([zh, fh], mate.sides)?);
        let nh = add_arc(self.visit_tangent([xr, gr], [xh, gh])?);
        let inherited = |s: Seam, t: Seam| {
            let mut path = vec![s];
            let d = sub(t.point, s.point);
            let axis = normalised(d)?;
            let transition = if s.kind == Smooth {
                Some(self.transition_edge(s)?)
            } else {
                None
            };
            for k in 1..32 {
                let point = add(s.point, scale(d, k as f64 / 32.));
                let q = if let Some((c, u)) = transition {
                    let Face(g) = gh.generator else {
                        return None;
                    };
                    self.section_contact(
                        c.index(),
                        [u, fh.args[2]],
                        f,
                        Some(g),
                        Some(point),
                        Some(axis),
                    )
                    .ok()??
                } else {
                    self.untrimmed_boundary(s.sides, point).ok()??
                };
                path.push(q);
            }
            path.push(t);
            order::direct(&mut path)?;
            Some(path)
        };
        let hl = add_arc(inherited(seam(fh, gh, Smooth), seam(fs, gs, Smooth))?);
        let ho = add_arc(inherited(seam(xh, zh, Boundary), seam(xo, zo, Boundary))?);
        let rank = |r: Seam| {
            let [wall, face] = r.sides;
            Junction {
                point: r.point,
                sectors: vec![wall, wall, face],
                gap: norm(sub(wall.point, face.point)),
            }
        };
        let [wall, plane] = r3.sides;
        let pivot = Junction {
            point: r3.point,
            sectors: vec![plane, wall, mate.sides[1], wall],
            gap: norm(sub(mate.point, r3.point)),
        };
        let added = [
            (v.orbit, vec![a, jk, b]),
            (v.left, vec![jk.opposite(), k3, kl]),
            (v.split, vec![hl.opposite(), lm, kl.opposite().other()]),
            (v.cover, vec![lm.opposite(), m1, mn.other()]),
            (v.right, vec![no, nh, mn.opposite()]),
            (
                v.other,
                vec![no.opposite().other(), o2.other(), ho.opposite().other()],
            ),
            (v.corner, vec![h3, hl, nh.opposite().other(), ho]),
            (
                rank(r1),
                vec![m1.opposite(), cuts[1].opposite(), cuts[0].other()],
            ),
            (
                rank(r2),
                vec![o2.opposite().other(), cuts[2].opposite(), cuts[1].other()],
            ),
            (
                pivot,
                vec![
                    cuts[2].other(),
                    h3.opposite(),
                    k3.opposite().other(),
                    cuts[3].opposite(),
                ],
            ),
        ];
        for (j, fan) in &added {
            if j.gap > self.source_threshold() {
                return None;
            }
            for (k, &u) in fan.iter().enumerate() {
                let q = end_seam(&out, u);
                if norm(sub(j.point, q.point)) > self.source_threshold()
                    || q.sides.map(|s| s.generator)
                        != [
                            j.sectors[k].generator,
                            j.sectors[(k + 1) % fan.len()].generator,
                        ]
                {
                    return None;
                }
            }
        }
        stars.extend(added);
        let candidate = Network::assemble(&out, stars).ok()?;
        candidate.clipped(&out).ok()?;
        if !crate::util::par::map_in_order(&checks, |&q| self.wall_exposed(q))
            .into_iter()
            .all(|v| v)
        {
            return None;
        }
        Some((out, candidate))
    }
    pub(super) fn wall_visits(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let mut open = vec![];
        for (k, v) in net.ends.iter().flatten().enumerate() {
            if v.is_none() {
                for side in 0..2 {
                    open.push(EndUse::at(k, side));
                }
            }
        }
        for &a in &open {
            if net.ends[a.arc][a.last as usize].is_some() {
                continue;
            }
            let q = end_seam(paths, a);
            let [Edge(i), Edge(j)] = q.sides.map(|h| h.generator) else {
                continue;
            };
            if q.kind != Crossing || i == j {
                continue;
            }
            let Some(b) = only(open.iter().copied().filter(|&b| {
                let s = end_seam(paths, b);
                net.ends[b.arc][b.last as usize].is_none()
                    && s.kind == Boundary
                    && s.sides.map(|h| h.generator) == [Edge(j), Edge(i)]
                    && norm(sub(q.point, s.point)) <= reach
            })) else {
                continue;
            };
            let s = end_seam(paths, b);
            if open.iter().copied().any(|other| {
                if other == a || net.ends[other.arc][other.last as usize].is_some() {
                    return false;
                }
                let r = end_seam(paths, other);
                r.kind == Crossing
                    && r.sides.map(|h| h.generator) == [Edge(i), Edge(j)]
                    && norm(sub(r.point, s.point)) <= reach
            }) {
                continue;
            }
            if (q.sides[0].args[2] - s.sides[1].args[2]).abs()
                >= (q.sides[1].args[2] - s.sides[0].args[2]).abs()
            {
                continue;
            }
            let Some(v) = self.visit_events(q, s, reach) else {
                continue;
            };
            let z = v.orbit.sectors[2];
            let e = self.tool.edge(self.edges[j]);
            let other = e.t[usize::from((z.args[0] - e.t[0]).abs() < (z.args[0] - e.t[1]).abs())];
            let Some(tan) = only(paths.iter().enumerate().filter_map(|(idx, p)| {
                if p[0].kind != Tangent {
                    return None;
                }
                let side = p[0].sides.iter().position(|h| h.generator == Edge(j))?;
                let Face(f) = p[0].sides[1 - side].generator else {
                    return None;
                };
                self.material_coedge(self.edges[i], f)?;
                let last = (p[0].sides[side].args[0] - z.args[0]).abs()
                    > (p.last()?.sides[side].args[0] - z.args[0]).abs();
                let u = EndUse {
                    arc: idx,
                    side,
                    last,
                };
                let tol = (e.t[1] - e.t[0]) * 1e-8;
                ((end_seam(paths, u).sides[0].args[0] - z.args[0]).abs() < tol
                    && (end_seam(paths, u.opposite()).sides[0].args[0] - other).abs() < tol)
                    .then_some(u)
            })) else {
                continue;
            };
            if let Some((out, n)) = self.visit_patch(paths, &net, [a, b, tan], v, reach) {
                *paths = out;
                net = n;
            }
        }
        net
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn four_ray_order_survives_parameter_or_motion_reversal() {
        for s in [-1., 1.] {
            assert!(opposite_quadrants([s, -s], [2. * s, -3. * s]));
            assert!(!opposite_quadrants([s, -s], [-2. * s, 3. * s]));
            assert!(!opposite_quadrants([s, s], [s, -s]));
            assert!(!opposite_quadrants([s, -s], [s, 0.]));
            assert!(!opposite_quadrants([s, -s], [f64::NAN, -s]));
        }
    }
}
