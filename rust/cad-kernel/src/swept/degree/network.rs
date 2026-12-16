//! Pair incident seam ends by source and time, then follow each
//! sector to the next coedge. A distance query supplies candidates
//! only. Each sewn corner needs a full-rank simultaneous solution.
use super::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EndUse {
    pub arc: usize,
    pub last: bool,
    pub side: usize,
}
impl EndUse {
    fn end(self) -> usize {
        self.arc * 2 + self.last as usize
    }
    fn at(end: usize, side: usize) -> Self {
        Self {
            arc: end / 2,
            last: end % 2 == 1,
            side,
        }
    }
    fn opposite(self) -> Self {
        Self {
            last: !self.last,
            ..self
        }
    }
    fn other(self) -> Self {
        Self {
            side: 1 - self.side,
            ..self
        }
    }
}

/// Directed uses depart from their recorded end along the indicated
/// side of an arc. Each arc has exactly two uses in the network.
#[derive(Clone, Debug)]
pub struct Wire {
    pub generator: Generator,
    pub closed: bool,
    pub uses: Vec<EndUse>,
}

#[derive(Debug)]
pub struct Network {
    /// A junction and its incident arc ends in sector order.
    pub vertices: Vec<(Junction, Vec<EndUse>)>,
    /// Each seam's vertex at its first and last station, if resolved.
    pub ends: Vec<[Option<usize>; 2]>,
    pub wires: Vec<Wire>,
}

fn end_seam(paths: &[Vec<Seam>], u: EndUse) -> Seam {
    let arc = &paths[u.arc];
    let mut s = arc[if u.last { arc.len() - 1 } else { 0 }];
    if u.side == 1 {
        s.sides.swap(0, 1)
    }
    s
}

/// Proximity is not transitive. Find candidate neighbours of each
/// individual station and never weld a chain by transitive closure.
fn neighbours(paths: &[Vec<Seam>], reach: f64) -> Vec<Vec<usize>> {
    let n = 2 * paths.len();
    let point = |id| end_seam(paths, EndUse::at(id, 0)).point;
    let mut by_x = (0..n).collect::<Vec<_>>();
    by_x.sort_by(|&a, &b| point(a)[0].total_cmp(&point(b)[0]));
    let mut near = vec![Vec::new(); n];
    for (i, &a) in by_x.iter().enumerate() {
        let p = point(a);
        for &b in &by_x[i + 1..] {
            let q = point(b);
            if q[0] - p[0] > reach {
                break;
            }
            if norm(sub(p, q)) <= reach {
                near[a].push(b);
                near[b].push(a);
            }
        }
    }
    near
}

struct FanSearch<'a, 'b> {
    env: &'a Envelope<'b>,
    paths: &'a [Vec<Seam>],
    reach: f64,
    budget: usize,
    found: Vec<(f64, Junction, Vec<EndUse>)>,
}
impl FanSearch<'_, '_> {
    fn visit(&mut self, fan: &mut Vec<EndUse>, choices: &[usize]) {
        if self.budget == 0 {
            return;
        }
        self.budget -= 1;
        let last = end_seam(self.paths, *fan.last().unwrap()).sides[1];
        let first = end_seam(self.paths, fan[0]).sides[0];
        if fan.len() >= 3 && last.generator == first.generator {
            let seams = fan
                .iter()
                .map(|&u| end_seam(self.paths, u))
                .collect::<Vec<_>>();
            if let Some(j) = self.env.junction(&seams, self.reach) {
                let mut score: f64 = 0.;
                for (i, s) in seams.iter().enumerate() {
                    let a = j.sectors[i];
                    let b = j.sectors[(i + 1) % seams.len()];
                    let d = norm(sub(j.point, s.point));
                    // Avoid silently switching to a different visit
                    // of a returning branch on the same generator.
                    for (q, h) in s.sides.iter().zip([a, b]) {
                        let dt =
                            (h.args[2] - q.args[2]).abs() / (self.env.span[1] - self.env.span[0]);
                        if dt > 0.01 || dot(q.normal, h.normal) < 0.8 {
                            return;
                        }
                        score = score.max(d + dt * self.env.size);
                    }
                }
                self.found.push((score, j, fan.clone()));
            }
        }
        if fan.len() >= 8 {
            return;
        }
        for &e in choices {
            if e <= fan[0].end() || fan.iter().any(|u| u.end() == e) {
                continue;
            }
            for side in 0..2 {
                let u = EndUse::at(e, side);
                let other = end_seam(self.paths, u).sides[0];
                if last.generator != other.generator
                    || (last.args[2] - other.args[2]).abs()
                        > (self.env.span[1] - self.env.span[0]) * 0.02
                {
                    continue;
                }
                fan.push(u);
                self.visit(fan, choices);
                fan.pop();
            }
        }
    }
}

impl Envelope<'_> {
    /// Assemble analytic trim paths. Incomplete walks stay open and
    /// are never closed by a straight segment or a coordinate weld.
    pub fn sew(&self, paths: &[Vec<Seam>], reach: f64) -> Result<Network, KernelError> {
        self.sew_with_returns(paths, reach, reach)
    }

    /// Permit a separate search radius for the limiting event of a
    /// crossing and an incident tangent arc. The residual tolerance
    /// is independent of both search radii.
    pub fn sew_with_returns(
        &self,
        paths: &[Vec<Seam>],
        reach: f64,
        return_reach: f64,
    ) -> Result<Network, KernelError> {
        if !(reach > 0. && reach.is_finite() && return_reach > 0. && return_reach.is_finite())
            || paths.iter().any(|p| {
                p.len() < 2
                    || p.iter()
                        .any(|s| s.sides.map(|h| h.generator) != p[0].sides.map(|h| h.generator))
            })
        {
            return Err(KernelError::failed(
                "need regular, consistently labelled trim arcs and positive junction reach",
            ));
        }
        let mut search = FanSearch {
            env: self,
            paths,
            reach,
            budget: 0,
            found: Vec::new(),
        };
        // Cut a regular closed contact at a single material station.
        // Both uses return to that station in their own source domain.
        for (i, p) in paths.iter().enumerate() {
            let s = p[0];
            if s.point == p.last().unwrap().point && self.circuit_end(p) == Some(p.len() - 1) {
                let gap = norm(sub(s.sides[0].point, s.sides[1].point));
                let j = Junction {
                    point: s.point,
                    sectors: s.sides.to_vec(),
                    gap,
                };
                search
                    .found
                    .push((0., j, vec![EndUse::at(2 * i, 0), EndUse::at(2 * i + 1, 1)]));
            }
        }
        for (i, candidates) in neighbours(paths, reach).iter().enumerate() {
            if candidates.is_empty() {
                let end = EndUse::at(i, 0);
                let s = end_seam(paths, end);
                if let Some(j) = self.pinch(s, reach) {
                    search
                        .found
                        .push((norm(sub(s.point, j.point)), j, vec![end]));
                }
            }
            if candidates.len() >= 2 {
                // Keep highly coincident or duplicate starts from causing
                // factorial work. An unproved corner simply stays open.
                search.budget = 256;
                search.visit(&mut vec![EndUse::at(i, 0)], candidates);
            }
        }
        search.found.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut vertices = Vec::new();
        let mut ends = vec![[None; 2]; paths.len()];
        let mut next = vec![[None; 2]; paths.len() * 2];
        for (_, junction, fan) in search.found {
            if fan.iter().any(|u| ends[u.arc][u.last as usize].is_some()) {
                continue;
            }
            for (i, &a) in fan.iter().enumerate() {
                let b = fan[(i + 1) % fan.len()];
                next[a.end()][1 - a.side] = Some(b);
                next[b.end()][b.side] = Some(a.other());
                ends[a.arc][a.last as usize] = Some(vertices.len());
            }
            vertices.push((junction, fan));
        }
        // Near a fold the visibility test can stop well past the
        // singularity on one trace and just short on the other. Search
        // for a two-sector return only after regular corners. Require
        // opposite directions and the same two inverse visits.
        for (i, candidates) in neighbours(paths, return_reach).iter().enumerate() {
            if ends[i / 2][i % 2].is_some() {
                continue;
            }
            let a = EndUse::at(i, 0);
            let s = end_seam(paths, a);
            if s.kind != SeamKind::Crossing {
                continue;
            }
            for &j in candidates {
                if j / 2 == i / 2 || ends[j / 2][j % 2].is_some() {
                    continue;
                }
                let mut b = EndUse::at(j, 0);
                let mut q = end_seam(paths, b);
                if q.kind != SeamKind::Tangent {
                    continue;
                }
                if q.sides[0].generator == s.sides[0].generator {
                    b = b.other();
                    q = end_seam(paths, b);
                }
                let dir = if a.last == b.last { 1. } else { -1. };
                if dir * dot(s.tangent, q.tangent) > -0.98
                    || (0..2).any(|k| {
                        s.sides[k].generator != q.sides[1 - k].generator
                            || (s.sides[k].args[2] - q.sides[1 - k].args[2]).abs()
                                > (self.span[1] - self.span[0]) * 0.01
                    })
                {
                    continue;
                }
                let Some(joint) = self.junction(&[s, q], return_reach) else {
                    continue;
                };
                let continues = |u: EndUse, tip: Seam| {
                    let sign = if u.last { 1. } else { -1. };
                    let delta = sub(joint.point, tip.point);
                    let far = end_seam(paths, u.opposite());
                    let projection = sign * dot(delta, tip.tangent);
                    projection.abs() >= 0.98 * norm(delta)
                        && (projection >= 0.
                            || sign * dot(sub(joint.point, far.point), tip.tangent) > 0.)
                };
                if !continues(a, s) || !continues(b, q) {
                    continue;
                }
                next[i][1] = Some(b);
                next[j][b.side] = Some(a.other());
                next[i][0] = Some(b.other());
                next[j][1 - b.side] = Some(a);
                ends[i / 2][i % 2] = Some(vertices.len());
                ends[j / 2][j % 2] = Some(vertices.len());
                vertices.push((joint, vec![a, b]));
                break;
            }
        }
        let mut wires = Vec::new();
        let mut visited = vec![[false; 2]; paths.len()];
        // First start from every loose end. The remaining components
        // have degree two, so the second pass finds precisely cycles.
        for open in [true, false] {
            for (e, links) in next.iter().enumerate() {
                for (side, link) in links.iter().enumerate() {
                    if open != link.is_none() || visited[e / 2][side] {
                        continue;
                    }
                    let start = EndUse::at(e, side);
                    let mut u = start;
                    let mut uses = Vec::new();
                    let closed = loop {
                        if visited[u.arc][u.side] {
                            if u != start {
                                return Err(KernelError::failed("inconsistent trim incidence"));
                            }
                            break true;
                        }
                        visited[u.arc][u.side] = true;
                        uses.push(u);
                        let Some(v) = next[u.opposite().end()][u.side] else {
                            break false;
                        };
                        u = v;
                    };
                    wires.push(Wire {
                        generator: end_seam(paths, start).sides[0].generator,
                        uses,
                        closed,
                    })
                }
            }
        }
        orient(&mut wires, paths.len())?;
        Ok(Network {
            vertices,
            ends,
            wires,
        })
    }
}

impl Envelope<'_> {
    /// Find a departing, exposed branch at an otherwise unpaired
    /// corner with two incident arcs. A and B, B and C require C and
    /// A to complete the fan. Try both a shared-time constraint (when
    /// the source entities permit it) and an independent intersection.
    pub fn departures(&self, paths: &[Vec<Seam>], net: &Network, reach: f64) -> Vec<Seam> {
        if paths.len() != net.ends.len() || paths.iter().any(|p| p.len() < 2) {
            return Vec::new();
        }
        let loose = |i: usize| net.ends[i / 2][i % 2].is_none();
        let near = neighbours(paths, reach);
        // Each pair is independent. Gather in the original endpoint
        // order so that worker scheduling cannot reorder the candidates.
        crate::util::par::indices(near.len(), |i| {
            let mut starts = Vec::new();
            if !loose(i) {
                return starts;
            }
            for &j in &near[i] {
                if j <= i || !loose(j) || i / 2 == j / 2 {
                    continue;
                }
                for r in 0..2 {
                    for s in 0..2 {
                        let a = end_seam(paths, EndUse::at(i, r));
                        let b = end_seam(paths, EndUse::at(j, s));
                        if a.sides[1].generator != b.sides[0].generator {
                            continue;
                        }
                        let [l, h] = [b.sides[1], a.sides[0]];
                        let shared = match (l.generator, h.generator) {
                            (Generator::Face(i), Generator::Face(j)) if i != j => SeamKind::Smooth,
                            (Generator::Edge(_), Generator::Face(_))
                            | (Generator::Face(_), Generator::Edge(_)) => SeamKind::Tangent,
                            (Generator::Face(_), _) | (_, Generator::Face(_)) => SeamKind::Cap,
                            _ => SeamKind::Boundary,
                        };
                        for kind in [shared, SeamKind::Crossing] {
                            if kind == SeamKind::Cap
                                && !matches!((l.generator,h.generator),
                                (Generator::Start(i)|Generator::End(i),Generator::Face(j))|
                                (Generator::Face(i),Generator::Start(j)|Generator::End(j)) if i==j)
                            {
                                continue;
                            }
                            let c = Seam {
                                point: scale(add(a.point, b.point), 0.5),
                                tangent: [0.; 3],
                                sides: [l, h],
                                kind,
                            };
                            let Some(q) = self.junction(&[a, b, c], reach) else {
                                continue;
                            };
                            let sides = [q.sectors[2], q.sectors[0]];
                            if let Some(start) = self.depart(sides, q.point, kind, reach) {
                                starts.push(start);
                                break;
                            }
                        }
                    }
                }
            }
            starts
        })
        .into_iter()
        .flatten()
        .collect()
    }
    fn depart(&self, [a, b]: [Hit; 2], p: V, kind: SeamKind, reach: f64) -> Option<Seam> {
        let dirs = if kind == SeamKind::Crossing {
            vec![normalised(cross(a.normal, b.normal))?]
        } else {
            vec![[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
        };
        for dir in dirs {
            for k in [0.5, -0.5, 0.05, -0.05] {
                let x = add(p, scale(dir, k * reach));
                let found = match kind {
                    SeamKind::Crossing => self.intersect([a, b], x),
                    SeamKind::Cap => self.cap_contact(
                        if matches!(a.generator, Generator::Face(_)) {
                            b
                        } else {
                            a
                        },
                        x,
                    ),
                    SeamKind::Boundary => self.boundary([a, b], x),
                    SeamKind::Smooth => self.smooth([a, b], x),
                    SeamKind::Tangent => {
                        if matches!(a.generator, Generator::Edge(_)) {
                            self.join(a, b, x)
                        } else {
                            self.join(b, a, x)
                        }
                    }
                };
                if let Ok(Some(q)) = found {
                    let dist = norm(sub(p, q.point));
                    if dist > reach * 0.01 && dist < reach {
                        return Some(q);
                    }
                }
            }
        }
        None
    }
}

impl Envelope<'_> {
    // Recover the third sector where only one incoming seam was traced.
    // The third generator can be buried on this side of a vertex, so
    // use the *untrimmed* degree events to propose it. Require both a
    // joint solution and a visible continuation before accepting an arc.
    pub fn reveal(&self, s: Seam, reach: f64) -> Vec<Seam> {
        use Generator::*;
        use SeamKind::*;
        let [a, b] = s.sides;
        let shared = |a: Generator, b: Generator| match (a, b) {
            (Face(i), Face(j)) if i != j => Some(Smooth),
            (Edge(_), Face(_)) | (Face(_), Edge(_)) => Some(Tangent),
            (Face(i), Start(j) | End(j)) | (Start(i) | End(i), Face(j)) if i == j => Some(Cap),
            (Start(_), Start(_))
            | (End(_), End(_))
            | (Start(_) | End(_), Edge(_))
            | (Edge(_), Start(_) | End(_))
            | (Edge(_), Edge(_))
                if a != b =>
            {
                Some(Boundary)
            }
            _ => None,
        };
        let d = unit(add(a.normal, b.normal));
        let mut candidates = Vec::<Hit>::new();
        let same = |a: Hit, b: Hit| {
            a.generator == b.generator
                && (a.args[2] - b.args[2]).abs() <= 0.00025 * (self.span[1] - self.span[0])
        };
        for (k, dir) in [d, a.normal, b.normal].into_iter().enumerate() {
            let side = cross(dir, s.tangent);
            for (u, v) in [(0., 0.), (0.45, 0.23), (-0.45, -0.23)] {
                if k != 0 && dot(d, dir) > 0.995 {
                    continue;
                }
                let p = add(
                    s.point,
                    scale(add(scale(s.tangent, u), scale(side, v)), reach),
                );
                if let Ok(hits) = self.search(p, dir, 1) {
                    for c in hits {
                        if norm(sub(c.point, s.point)) > reach * 2.
                            || same(c, a)
                            || same(c, b)
                            || candidates.iter().any(|&h| same(c, h))
                        {
                            continue;
                        }
                        candidates.push(c)
                    }
                }
            }
        }
        for side in [a, b] {
            self.incident(side, reach * 2., |h| {
                if !same(h, a) && !same(h, b) && !candidates.iter().any(|&v| same(h, v)) {
                    candidates.push(h)
                }
            });
        }
        let mut found = Vec::new();
        for c in candidates {
            let pair = |u: Hit, v: Hit| {
                [shared(u.generator, v.generator), Some(Crossing)]
                    .into_iter()
                    .flatten()
            };
            for l in pair(b, c) {
                for r in pair(c, a) {
                    if s.kind != Crossing
                        && (l == Crossing) != (r == Crossing)
                        && !matches!((l, r), (Crossing, Boundary) | (Boundary, Crossing))
                    {
                        continue;
                    }
                    let left = Seam {
                        kind: l,
                        point: c.point,
                        sides: [b, c],
                        tangent: s.tangent,
                    };
                    let right = Seam {
                        kind: r,
                        point: c.point,
                        sides: [c, a],
                        tangent: s.tangent,
                    };
                    let Some(q) = self.junction(&[s, left, right], reach * 2.) else {
                        continue;
                    };
                    if norm(sub(q.point, s.point)) > reach {
                        continue;
                    }
                    if [a, b, c].iter().zip(&q.sectors).any(|(u, v)| {
                        (u.args[2] - v.args[2]).abs() > 0.01 * (self.span[1] - self.span[0])
                            || dot(u.normal, v.normal) < 0.5
                    }) {
                        continue;
                    }
                    for (i, kind) in [(1, l), (2, r)] {
                        let sides = [q.sectors[i], q.sectors[(i + 1) % 3]];
                        if let Some(q) = self.depart(sides, q.point, kind, reach) {
                            found.push(q)
                        }
                    }
                }
            }
        }
        found
    }
}

// Each component admits two global choices. This fixes relative
// orientation only, leaving the outward choice to the face builder.
fn orient(wires: &mut [Wire], n: usize) -> Result<(), KernelError> {
    let mut owner = vec![[(0, false); 2]; n];
    for (i, w) in wires.iter().enumerate() {
        for u in &w.uses {
            owner[u.arc][u.side] = (i, u.last)
        }
    }
    let mut flip = vec![None; wires.len()];
    for start in 0..wires.len() {
        if flip[start].is_some() {
            continue;
        }
        flip[start] = Some(false);
        let mut stack = vec![start];
        while let Some(i) = stack.pop() {
            for u in &wires[i].uses {
                let (j, last) = owner[u.arc][1 - u.side];
                let reverse = flip[i].unwrap() ^ (u.last == last);
                match flip[j] {
                    Some(k) if k != reverse => {
                        return Err(KernelError::failed("non-orientable trim component"))
                    }
                    None => {
                        flip[j] = Some(reverse);
                        stack.push(j)
                    }
                    _ => {}
                }
            }
        }
    }
    for (w, k) in wires.iter_mut().zip(flip) {
        if k == Some(true) {
            w.uses.reverse();
            for u in &mut w.uses {
                u.last = !u.last;
            }
        }
    }
    Ok(())
}

impl Envelope<'_> {
    // A thin sector may never win at one of the probe positions.
    // Seed it directly from source incidence before trying remote
    // intersections. These witnesses are starts, not accepted contacts.
    fn incident(&self, h: Hit, r: f64, mut push: impl FnMut(Hit)) {
        use Generator::*;
        let t = h.args[2];
        let Ok(m) = self.path.at(t) else { return };
        let p = m.inverse().point(h.point);
        let w = Twist::body(m);
        let mut visit = |id: crate::topo::EdgeId, u: f64| {
            let e = self.tool.edge(id);
            let EdgeCurve::Curve(c) = &e.curve else {
                return;
            };
            let (q, v) = c.d1(u);
            if let Some(mut n) = normalised(cross(v, w.velocity(q))) {
                let flow = self.edge_flow(id.index(), u, w, q);
                if let Some([left, right]) = flow {
                    if left < right {
                        n = scale(n, -1.)
                    }
                }
                push(Hit {
                    generator: Edge(id.index()),
                    normal: m.vector(n),
                    args: [u, 0., t],
                    point: m.point(q),
                    distance: 0.,
                });
            }
            for side in self.tool.edge_uses(id) {
                let i = side.face.index();
                let f = self.tool.face(side.face);
                let uv =
                    f.loops[side.lp][side.at]
                        .pcurve
                        .at(u, e, &f.surface, self.tool.vertices());
                let Some(n) = f.surface.normal(uv) else {
                    continue;
                };
                let a = Hit {
                    generator: Face(i),
                    normal: m.vector(scale(n, if f.reversed { -1. } else { 1. })),
                    args: [uv[0], uv[1], t],
                    point: m.point(f.surface.point(uv)),
                    distance: 0.,
                };
                push(a);
                for (g, time) in [(Start(i), self.span[0]), (End(i), self.span[1])] {
                    if (t - time).abs() < 0.001 * (self.span[1] - self.span[0]) {
                        push(Hit {
                            generator: g,
                            args: [uv[0], uv[1], time],
                            ..a
                        });
                    }
                }
            }
        };
        match h.generator {
            Edge(i) => {
                let Some(&id) = self.edges.get(i) else { return };
                visit(id, h.args[0]);
                for v in self.tool.edge(id).v {
                    if norm(sub(p, self.tool.vertex(v).p)) > r {
                        continue;
                    }
                    for &e in &self.edges {
                        let edge = self.tool.edge(e);
                        if let Some(k) = edge.v.iter().position(|&j| j == v) {
                            visit(e, edge.t[k])
                        }
                    }
                }
            }
            Start(i) | End(i) | Face(i) => {
                let Some(f) = self.tool.faces().get(i) else {
                    return;
                };
                for c in f.loops.iter().flatten() {
                    if let Some((u, d)) = boundary::nearest(self.tool.edge(c.edge), p) {
                        if d <= r {
                            visit(c.edge, u)
                        }
                    }
                }
            }
            _ => {}
        }
    }
}

impl Network {
    /// Replace both ends of each sewn arc by their common vertices,
    /// retaining the two independent inverse images. Terminal tangents
    /// are one-sided trace estimates, including at singular vertices.
    /// Open ends remain unchanged. Pass the same paths used for sewing.
    pub fn clipped(&self, paths: &[Vec<Seam>]) -> Result<Vec<Vec<Seam>>, KernelError> {
        let bad = || KernelError::failed("incompatible paths and trim network");
        if paths.len() != self.ends.len() || paths.iter().any(|p| p.len() < 2) {
            return Err(bad());
        }
        let mut out = paths.to_vec();
        for (id, (v, fan)) in self.vertices.iter().enumerate() {
            if fan.len() != v.sectors.len() {
                return Err(bad());
            }
            for (k, u) in fan.iter().enumerate() {
                let p = out.get_mut(u.arc).ok_or_else(bad)?;
                if self.ends[u.arc][u.last as usize] != Some(id) {
                    return Err(bad());
                }
                let mut sides = [v.sectors[k], v.sectors[(k + 1) % fan.len()]];
                if u.side == 1 {
                    sides.swap(0, 1)
                }
                if sides.map(|h| h.generator) != p[0].sides.map(|h| h.generator) {
                    return Err(bad());
                }
                // Trim a small overshoot, even when one continuation
                // step spanned several closely spaced source splits.
                if !u.last {
                    p.reverse()
                }
                let sign = if u.last { 1. } else { -1. };
                let tip = *p.last().unwrap();
                while p.len() > 2 {
                    let q = p[p.len() - 2];
                    if sign * dot(sub(v.point, q.point), q.tangent) > 0. {
                        break;
                    }
                    p.pop();
                }
                *p.last_mut().unwrap() = Seam {
                    sides,
                    point: v.point,
                    ..tip
                };
                if !u.last {
                    p.reverse()
                }
            }
        }
        Ok(out)
    }
}
