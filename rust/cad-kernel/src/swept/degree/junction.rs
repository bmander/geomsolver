//! Simultaneous refinement of a junction of regular trim curves.
//! Each sector keeps its own (u,v,t), allowing the very same surface
//! to return at a different time. Equal times are imposed only for
//! incidence inherited from the original tool.
use super::*;
use crate::{geom::Curve, topo::EdgeId};
use crate::util::linalg::{min_norm_solve, Mat};
use Generator::*;

#[derive(Clone, Debug)]
pub struct Junction {
    pub point: V,
    /// One source witness per sector, in the order of the input fan.
    pub sectors: Vec<Hit>,
    /// Maximum distance from a witness to the shared point.
    pub gap: f64,
}

impl Junction {
    /// The corner of two sectors at one station of a seam.
    pub(super) fn at(s: Seam) -> Self {
        let gap = norm(sub(s.sides[0].point, s.sides[1].point));
        Self {
            point: s.point,
            sectors: s.sides.to_vec(),
            gap,
        }
    }
}

#[derive(Clone, Copy)]
enum Tie {
    Independent,
    SameTime,
    Vertex(f64, f64),
    Curve(EdgeId, usize),
}

struct System {
    cols: usize,
    rows: Vec<f64>,
    residual: Vec<f64>,
}

impl System {
    fn row(&mut self, f: f64, terms: &[(usize, f64)]) {
        let offset = self.rows.len();
        self.rows.resize(offset + self.cols, 0.);
        self.residual.push(f);
        for &(i, k) in terms {
            self.rows[offset + i] += k
        }
    }
    fn solve(mut self) -> Option<Vec<f64>> {
        let n = self.cols;
        if self.residual.len() < n {
            return None;
        }
        let mut d = vec![0.; n];
        for row in self.rows.chunks_exact(n) {
            for i in 0..n {
                d[i] += row[i] * row[i];
            }
        }
        for k in &mut d {
            if *k <= 0. || !k.is_finite() {
                return None;
            }
            *k = 1. / k.sqrt()
        }
        for row in self.rows.chunks_exact_mut(n) {
            for i in 0..n {
                row[i] *= d[i]
            }
        }
        let (mut correction, rank) = min_norm_solve(
            &Mat::from_vec(self.residual.len(), n, self.rows),
            &self.residual,
            1e-10,
        );
        if rank != n {
            return None;
        }
        for i in 0..n {
            correction[i] *= d[i]
        }
        Some(correction)
    }
}

// At a cusp the same edge sheet can occur twice with opposite
// orientations. Each crossing returns to a boundary between the
// same two generators. Both visits then coalesce on that edge.
fn paired_return(fan: &[Seam], sectors: &[Hit]) -> Option<usize> {
    use SeamKind::{Boundary, Crossing};
    let [a, b, c, d] = fan else { return None };
    if !matches!(
        [a.kind, b.kind, c.kind, d.kind],
        [Boundary, Crossing, Boundary, Crossing] | [Crossing, Boundary, Crossing, Boundary]
    ) {
        return None;
    }
    (0..2).find(|&i| {
        let (a, c) = (sectors[i], sectors[i + 2]);
        let (b, d) = (sectors[1 - i].generator, sectors[3 - i].generator);
        matches!(a.generator, Edge(_))
            && a.generator == c.generator
            && dot(a.normal, c.normal) < -0.8
            && b != d
            && matches!(
                (b, d),
                (Start(_), Start(_)) | (End(_), End(_)) | (Edge(_), Edge(_))
            )
    })
}

fn face(g: Generator) -> Option<usize> {
    match g {
        Start(i) | End(i) | Face(i) => Some(i),
        _ => None,
    }
}
fn offset(i: usize) -> usize {
    3 + 3 * i
}

/// A corner on a kept surface. Its outline is solved for in the surface, to
/// its corners, so that what else comes there ends where that says.
fn kept_corner(fan: &[Seam], reach: f64) -> Option<Junction> {
    let on = |s: &Seam| s.sides.iter().any(|h| matches!(h.generator, Slid(_)));
    let point = fan.iter().find(|s| on(s))?.point;
    let near = |s: &Seam| norm(sub(s.point, point)) <= if on(s) { 1e-6 * reach.max(1.) } else { reach };
    if fan.len() < 3 || !fan.iter().all(near) {
        return None;
    }
    let n = fan.len();
    let sectors: Vec<Hit> = (0..n)
        .map(|i| {
            let (own, before) = (&fan[i], &fan[(i + n - 1) % n]);
            if on(own) || !on(before) { own.sides[0] } else { before.sides[1] }
        })
        .collect();
    let gap = sectors.iter().map(|h| norm(sub(h.point, point))).fold(0., f64::max);
    Some(Junction { point, sectors, gap })
}

impl Envelope<'_> {
    /// `kept_corner`, every sheet read where the corner is. A trim that comes
    /// to it along the surface stops a little short of it or beyond, and what
    /// it says of its sheets is of that place.
    fn on_kept_corner(&self, fan: &[Seam], reach: f64) -> Option<Junction> {
        let (mut j, times) = match kept_corner(fan, reach) {
            Some(j) => {
                let times = fan.iter()
                    .filter(|s| s.sides.iter().any(|h| matches!(h.generator, Slid(_))))
                    .flat_map(|s| s.sides)
                    .filter(|h| !matches!(h.generator, Slid(_)))
                    .map(|h| h.args[2]);
                (j, times.collect::<Vec<f64>>())
            }
            None => self.known_corner(fan, reach)?,
        };
        let known = |h: &Hit| norm(sub(h.point, j.point)) < 1e-9 * self.size;
        let sectors: Vec<Hit> = j.sectors.iter().map(|h| {
            if known(h) || matches!(h.generator, Slid(_) | Knot(..)) {
                return *h;
            }
            let near = |a: &&f64, b: &&f64| {
                lag(**a, h.args[2]).abs().total_cmp(&lag(**b, h.args[2]).abs())
            };
            let there = times.iter().min_by(near).and_then(|&t| self.sheet_at(h, j.point, t));
            there.unwrap_or(*h)
        }).collect();
        j.sectors = sectors;
        j.gap = j.sectors.iter().map(|h| norm(sub(h.point, j.point))).fold(0., f64::max);
        Some(j)
    }

    /// The same where nothing of the surface is of the boundary, at a place
    /// that is known for all that.
    fn known_corner(&self, fan: &[Seam], reach: f64) -> Option<(Junction, Vec<f64>)> {
        if fan.len() < 3 {
            return None;
        }
        let span = self.span[1] - self.span[0];
        let near = |p: V, t: f64| fan.iter().all(|s| {
            norm(sub(s.point, p)) <= reach
                && s.sides.iter().all(|h| lag(h.args[2], t).abs() < 0.01 * span)
        });
        let n = fan.len();
        let off = |p: V| fan.iter().map(|s| norm(sub(s.point, p))).fold(0., f64::max);
        let mut all: Vec<&(V, f64)> = self.known.iter().filter(|x| near(x.0, x.1)).collect();
        all.sort_by(|a, b| off(a.0).total_cmp(&off(b.0)));
        all.into_iter().find_map(|&(point, t)| {
            let sectors: Option<Vec<Hit>> = (0..n).map(|i| {
                // Every sheet there has to be one of what stands on that end.
                let h = fan[i].sides[0];
                (h.generator == fan[(i + n - 1) % n].sides[1].generator)
                    .then(|| self.sheet_at(&h, point, t))?
            }).collect();
            Some((Junction { point, sectors: sectors?, gap: 0. }, vec![t]))
        })
    }

    /// The place of a sheet that is at `p` at the time `t`, beside another.
    pub(super) fn sheet_at(&self, h: &Hit, p: V, t: f64) -> Option<Hit> {
        // A cap is of one instant.
        let cap = match h.generator {
            Start(_) => Some(self.span[0]),
            End(_) => Some(self.span[1]),
            _ => None,
        };
        if cap.is_some_and(|c| lag(c, t).abs() > 1e-9) {
            return None;
        }
        let m = self.pose(t)?;
        let q = m.inverse().point(p);
        let (args, on, n) = match h.generator {
            Edge(i) => {
                let e = self.tool.edge(self.edges[i]);
                let EdgeCurve::Curve(c) = &e.curve else { return None };
                // A corner of the surface is one of the tool's.
                let ends = e.t.map(|u| norm(sub(c.point(u), q)));
                let u = e.t[usize::from(ends[1] < ends[0])];
                (([u, 0., t]), c.point(u), None)
            }
            Face(i) | Start(i) | End(i) => {
                let s = &self.tool.faces()[i].surface;
                let mut uv = s.inverse(q);
                for (k, p) in s.periods().into_iter().enumerate() {
                    if let Some(p) = p {
                        uv[k] -= p * ((uv[k] - h.args[k]) / p).round();
                    }
                }
                ([uv[0], uv[1], t], s.point(uv), s.normal(uv))
            }
            _ => return None,
        };
        if norm(sub(on, q)) > 1e-7 * self.size {
            return None;
        }
        let normal = n.and_then(|n| normalised(m.vector(n))).map_or(h.normal, |n| {
            if dot(n, h.normal) < 0. { scale(n, -1.) } else { n }
        });
        Some(Hit { args, point: m.point(on), normal, ..*h })
    }

    // Evaluate the actual disagreement before applying the motion.
    // A poor fit of the swept sheets alone cannot enlarge this bound.
    /// How far the edges that meet at a corner may be off its faces.
    fn allowed_at(&self, ties: &[Tie], sectors: &[Hit]) -> f64 {
        let tied = ties.iter().map(|t| if let Tie::Curve(id, _) = *t { self.allowed(id) } else { 0. });
        tied.fold(self.allowed_of(sectors), f64::max)
    }

    fn source_gap(&self, ties: &[Tie], sectors: &[Hit], x: &[f64]) -> Option<f64> {
        let mut gap: f64 = 0.;
        for (i, tie) in ties.iter().enumerate() {
            let j = (i + 1) % ties.len();
            match *tie {
                Tie::Vertex(a, b) => {
                    let [Edge(l), Edge(r)] = [sectors[i].generator, sectors[j].generator] else {
                        return None;
                    };
                    let point = |k: usize, t: f64| {
                        self.tool.edge(self.edges[k]).point(t, self.tool.vertices())
                    };
                    gap = gap.max(norm(sub(point(l, a), point(r, b))));
                }
                Tie::Curve(id, k) => {
                    let e = self.tool.edge(id);
                    let u = x[k].clamp(e.t[0], e.t[1]);
                    let p = e.point(u, self.tool.vertices());
                    for h in [sectors[i], sectors[j]] {
                        if let Some(fi) = face(h.generator) {
                            let f = &self.tool.faces()[fi];
                            let pc = &self.material_coedge(id, fi)?.pcurve;
                            let uv = pc.at(u, e, &f.surface, self.tool.vertices());
                            gap = gap.max(norm(sub(p, f.surface.point(uv))));
                        }
                    }
                }
                Tie::Independent | Tie::SameTime => {}
            }
        }
        Some(gap)
    }

    fn tie(&self, seam: Seam, x: &mut Vec<f64>, i: usize, j: usize) -> Option<Tie> {
        if seam.kind == SeamKind::Crossing {
            return Some(Tie::Independent);
        }
        let [a, b] = seam.sides;
        match (a.generator, b.generator) {
            (Edge(k), Edge(l)) => {
                let e = self.tool.edge(*self.edges.get(k)?);
                let f = self.tool.edge(*self.edges.get(l)?);
                let q = self.path.at(a.args[2]).ok()?.inverse().point(seam.point);
                let vertex =
                    e.v.into_iter()
                        .filter(|v| f.v.contains(v))
                        .min_by(|&v, &w| {
                            let dist = |u| norm(sub(self.tool.vertex(u).p, q));
                            dist(v).total_cmp(&dist(w))
                        })?;
                Some(Tie::Vertex(
                    e.t[usize::from(e.v[0] != vertex)],
                    f.t[usize::from(f.v[0] != vertex)],
                ))
            }
            (Edge(k), _) => Some(Tie::Curve(*self.edges.get(k)?, offset(i))),
            (_, Edge(k)) => Some(Tie::Curve(*self.edges.get(k)?, offset(j))),
            (l, r) => {
                let (l, r) = (face(l)?, face(r)?);
                if l == r {
                    return Some(Tie::SameTime);
                }
                let q = self.path.at(a.args[2]).ok()?.inverse().point(seam.point);
                let (id, u, _) = self
                    .tool
                    .faces()
                    .get(l)?
                    .loops
                    .iter()
                    .flatten()
                    .filter_map(|c| {
                        if self.material_coedge(c.edge, r).is_none() {
                            return None;
                        }
                        let e = self.tool.edge(c.edge);
                        let (u, d) = boundary::nearest(e, q)?;
                        Some((c.edge, u, d))
                    })
                    .min_by(|a, b| a.2.total_cmp(&b.2))?;
                x.push(u);
                Some(Tie::Curve(id, x.len() - 1))
            }
        }
    }

    // A second visit of a contact sheet can converge to the time
    // of the incident edge. For a regular swept edge the two distinct
    // inverse images then coalesce along (-alpha, -beta, 1).
    // Differentiating contact in this null direction gives -K.
    // K itself is analytical. Only its Newton row uses differences.
    pub(super) fn fold_factor(&self, j: usize, q: V) -> Option<(f64, V)> {
        let (_, a, b, w, d) = self.contact(j, q, self.path.at(q[2]).ok()?)?;
        let n = cross(a, b);
        let da = dot(cross(w, b), n);
        let db = dot(cross(a, w), n);
        Some((
            (da * d[0] + db * d[1]) / dot(n, n) - d[2],
            [norm(a), norm(b), self.size / (self.span[1] - self.span[0])],
        ))
    }

    fn fold_row(&self, j: usize, x: V, k: usize, sys: &mut System) -> Option<()> {
        let eval = |q| self.fold_factor(j, q);
        let (value, lengths) = eval(x)?;
        let mut grad = [0.; 3];
        for r in 0..3 {
            let h = 1e-6 * self.size / lengths[r];
            let mut lo = x;
            let mut hi = x;
            lo[r] -= h;
            hi[r] += h;
            if r == 2 {
                lo[r] = self.held(lo[r]);
                hi[r] = self.held(hi[r]);
            }
            grad[r] = (eval(hi)?.0 - eval(lo)?.0) / (hi[r] - lo[r]);
        }
        let scale = 1. / norm(std::array::from_fn(|r| grad[r] / lengths[r]));
        sys.row(
            value * scale,
            &[
                (k, grad[0] * scale),
                (k + 1, grad[1] * scale),
                (k + 2, grad[2] * scale),
            ],
        );
        Some(())
    }

    // A C1 source surface can have a corner on its contact curve.
    // Both limits share the same normal, but the derivative of g uses
    // the second fundamental form and can jump at a repeated knot.
    fn contact_break(&self, fan: &[Seam]) -> Option<(usize, usize, f64)> {
        if fan.len() != 2
            || fan[0].kind != fan[1].kind
            || !matches!(fan[0].kind, SeamKind::Cap | SeamKind::Tangent)
        {
            return None;
        }
        let i = fan[0]
            .sides
            .iter()
            .position(|h| matches!(h.generator, Face(_)))?;
        let a = fan[0].sides[i];
        let b = fan[1].sides[1 - i];
        let Face(j) = a.generator else { return None };
        if b.generator != a.generator || dot(a.normal, b.normal) < 0.999 {
            return None;
        }
        let Surface::BSpline(_, net) = &self.tool.faces().get(j)?.surface else {
            return None;
        };
        let mut found = None;
        for (axis, (knots, degree)) in [(&net.uknots, net.du), (&net.vknots, net.dv)]
            .into_iter()
            .enumerate()
        {
            let (u, v) = (a.args[axis], b.args[axis]);
            let start = knots.partition_point(|&k| k <= u.min(v));
            let stop = knots.partition_point(|&k| k < u.max(v));
            if start < stop {
                if found.is_some() || stop - start + 1 != degree || knots[start] != knots[stop - 1]
                {
                    return None;
                }
                found = Some((i, axis, knots[start]));
            }
        }
        found
    }

    /// Refine a candidate junction inside a ball of radius `reach`.
    /// The input is a cyclic fan of incident seams. Side 1 of each
    /// seam must match side 0 of the next, including the closing pair.
    /// Reject rank loss, incompatible source incidence or large gaps.
    pub fn junction(&self, fan: &[Seam], reach: f64) -> Option<Junction> {
        self.junction_on(fan, reach, None)
    }

    /// `junction`, a returning intersection's fold taken on the side `one`
    /// of the smooth join it ends on.
    fn junction_on(&self, fan: &[Seam], reach: f64, one: Option<usize>) -> Option<Junction> {
        let count = fan.len();
        if !(2..=32).contains(&count) || !(reach > 0. && reach.is_finite()) {
            return None;
        }
        if let Some(j) = self.on_kept_corner(fan, reach) {
            return Some(j);
        }
        let whole;
        let fan = if self.turns() {
            whole = self.on_one_turn(fan);
            &whole[..]
        } else {
            fan
        };
        // Two independent contact sheets can meet the common source
        // edge at the same time. Opposite signs of the time difference
        // bracket that event. The edge constraint selects the point on
        // their intersection without imposing a fold on either face.
        let exchange = count == 2
            && fan.iter().all(|s| s.kind == SeamKind::Crossing)
            && matches!(fan[0].sides.map(|h|h.generator),[Face(i),Face(j)] if i!=j)
            && {
                let delta = |s: Seam| lag(s.sides[0].args[2], s.sides[1].args[2]);
                // The second seam is in reverse sector order.
                delta(fan[0]) * delta(fan[1]) > 0.
            };
        // At a C1 join the two one-sided second fundamental forms
        // need not agree. A returning intersection can terminate on
        // the coedge where just one of the two contact sheets folds.
        // Require a unique bracket and impose that sheet's fold row.
        let mut transition = None;
        if count == 2
            && fan.iter().any(|s| s.kind == SeamKind::Smooth)
            && fan.iter().any(|s| s.kind == SeamKind::Crossing)
        {
            for i in 0..2 {
                let a = fan[i].sides[0];
                let b = fan[1 - i].sides[1];
                let Face(j) = a.generator else { return None };
                if a.generator != b.generator {
                    return None;
                }
                let lo = self.fold_factor(j, a.args)?.0;
                let hi = self.fold_factor(j, b.args)?.0;
                if lo * hi <= 0. && one.is_none_or(|k| k == i) && transition.replace(i).is_some() {
                    return self.pinched_on_join(fan, reach);
                }
            }
        }
        let knot = self.contact_break(fan);
        if count == 2
            && transition.is_none()
            && knot.is_none()
            && !exchange
            && !(fan.iter().any(|s| s.kind == SeamKind::Crossing)
                && match fan[0].sides.map(|h| h.generator) {
                    [Edge(_), Face(_)] | [Face(_), Edge(_)] => {
                        fan.iter().any(|s| s.kind == SeamKind::Tangent)
                    }
                    [Face(i), Start(j) | End(j)] | [Start(j) | End(j), Face(i)] if i == j => {
                        fan.iter().any(|s| s.kind == SeamKind::Cap)
                    }
                    [Edge(i), Edge(j)] if i != j => {
                        fan.iter().any(|s| s.kind == SeamKind::Boundary)
                    }
                    _ => false,
                })
        {
            return None;
        }
        let center = scale(
            fan.iter().fold([0.; 3], |x, s| add(x, s.point)),
            1. / count as f64,
        );
        let mut x = center.to_vec();
        let mut sectors = Vec::new();
        for (i, s) in fan.iter().enumerate() {
            let a = s.sides[0];
            let b = fan[(i + count - 1) % count].sides[1];
            if a.generator != b.generator || norm(sub(s.point, center)) > reach {
                return None;
            }
            // An independent inverse may be a full period away
            // from the coordinate used by the incoming coedge.
            // Choose its lift before linearising the incidence.
            let mut args = a.args;
            if s.kind == SeamKind::Crossing
                && fan[(i + count - 1) % count].kind != SeamKind::Crossing
            {
                if let Some(j) = face(a.generator) {
                    let periods = self.tool.faces().get(j)?.surface.periods();
                    for (k, p) in periods.into_iter().enumerate() {
                        if let Some(period) = p {
                            args[k] += ((b.args[k] - args[k]) / period).round() * period;
                        }
                    }
                }
            }
            x.extend(args);
            sectors.push(a);
        }
        let mut ties = fan
            .iter()
            .enumerate()
            .map(|(i, &s)| {
                let incidence = if exchange && i == 0 {
                    Seam {
                        kind: SeamKind::Boundary,
                        ..s
                    }
                } else {
                    s
                };
                self.tie(incidence, &mut x, i, (i + 1) % count)
            })
            .collect::<Option<Vec<_>>>()?;
        // A single returning seam in the fan has both times tied by
        // the other incidences. At the limiting equal-time event
        // the difference quotient supplies a missing normal equation.
        let incident = |j: usize, g: Generator| {
            let Edge(k) = g else { return false };
            self.edges
                .get(k)
                .is_some_and(|id| self.tool.edge_uses(*id).iter().any(|s| s.face.index() == j))
        };
        let paired = paired_return(fan, &sectors);
        let collapse = paired.is_some()
            || ties
                .iter()
                .filter(|q| matches!(q, Tie::Independent))
                .count()
                == 1;
        // Select one representative of every chain of smooth
        // contacts. This is invariant under rotation and reversal
        // of the proposed cyclic order.
        let mut anchor: Vec<_> = sectors.iter().map(|s| s.generator).collect();
        for _ in 0..count {
            for i in 0..count {
                if fan[i].kind == SeamKind::Smooth {
                    let j = (i + 1) % count;
                    anchor[i] = anchor[i].min(anchor[j]);
                    anchor[j] = anchor[i];
                }
            }
        }
        let unit_time = self.size / (self.span[1] - self.span[0]);
        let tolerance = crate::geom::tolerance(self.size);
        for _ in 0..18 {
            let mut sys = System {
                cols: x.len(),
                rows: Vec::new(),
                residual: Vec::new(),
            };
            let point = [x[0], x[1], x[2]];
            if norm(sub(point, center)) > reach {
                return None;
            }
            let mut lengths = Vec::new();
            let mut gap: f64 = 0.;
            let mut check_speed = Vec::new();
            for (i, s) in sectors.iter_mut().enumerate() {
                let k = offset(i);
                // Fixed chart coordinates have a singleton domain.
                // Even a tiny QR residual here would make the witness
                // unusable for subsequent continuation. Evaluate all
                // equations and the final gap on the exact chart.
                match s.generator {
                    Start(_) => x[k + 2] = self.span[0],
                    End(_) => x[k + 2] = self.span[1],
                    Edge(_) => x[k + 1] = 0.,
                    _ => {}
                }
                let (u, v, t) = (x[k], x[k + 1], x[k + 2]);
                let m = self.path.at(t).ok()?;
                s.args = [u, v, t];
                let (p, a, b, w) = match s.generator {
                    Slid(_) => return None,
                    Edge(j) => {
                        let e = self.tool.edge(*self.edges.get(j)?);
                        let EdgeCurve::Curve(c) = &e.curve else {
                            return None;
                        };
                        let (p, a) = c.d1(u);
                        sys.row(v, &[(k + 1, 1.)]);
                        (p, a, [0.; 3], Twist::body(m).velocity(p))
                    }
                    Face(j) | Start(j) | End(j)
                        if matches!(s.generator, Face(_))
                            || (collapse
                                && ((matches!(ties[i], Tie::Independent)
                                    && incident(j, fan[i].sides[1].generator))
                                    || (matches!(
                                        ties[(i + count - 1) % count],
                                        Tie::Independent
                                    ) && incident(
                                        j,
                                        fan[(i + count - 1) % count].sides[0].generator,
                                    )))) =>
                    {
                        if !matches!(s.generator, Face(_)) {
                            let end = usize::from(matches!(s.generator, End(_)));
                            sys.row((t - self.span[end]) * unit_time, &[(k + 2, unit_time)]);
                        }
                        if j >= self.domains.len() {
                            return None;
                        }
                        let (p, a, b, w, d) = self.contact(j, s.args, m)?;
                        if let Some((sector, axis, value)) = knot {
                            if sector == i {
                                let weight = norm([a, b][axis]);
                                sys.row(weight * (x[k + axis] - value), &[(k + axis, weight)]);
                            }
                        } else if count == 2
                            && !exchange
                            && matches!(s.generator, Face(_))
                            && transition.is_none_or(|k| i == k)
                        {
                            self.fold_row(j, s.args, k, &mut sys)?;
                        }
                        let n = cross(a, b);
                        // Scale a speed residual by its derivative in model
                        // units. A full time interval would overweight
                        // curvature on a small fillet.
                        let weight = 1.
                            / (d[0].abs() / norm(a))
                                .max(d[1].abs() / norm(b))
                                .max(d[2].abs() / unit_time)
                                .max(norm(n) / (self.span[1] - self.span[0]));
                        // Along a smooth split the incident patches share the
                        // same contact condition. As for restrict_contact, solve
                        // it on one patch and check the other normal separately.
                        let redundant = transition.map_or(anchor[i] != s.generator, |k| i != k);
                        if redundant {
                            if !(dot(n, w).abs() <= 1e-6 * norm(n) * norm(w)) {
                                check_speed.push(i);
                            }
                        } else {
                            sys.row(
                                dot(n, w) * weight,
                                &[
                                    (k, d[0] * weight),
                                    (k + 1, d[1] * weight),
                                    (k + 2, d[2] * weight),
                                ],
                            );
                        }
                        (p, a, b, w)
                    }
                    Start(j) | End(j) => {
                        let end = usize::from(matches!(s.generator, End(_)));
                        sys.row((t - self.span[end]) * unit_time, &[(k + 2, unit_time)]);
                        let (p, a, b) = self.tool.faces().get(j)?.surface.d1([u, v]);
                        (p, a, b, Twist::body(m).velocity(p))
                    }
                    Knot(..) | Face(_) => return None,
                };
                let [a, b, w] = [a, b, w].map(|q| m.vector(q));
                let n = normalised(cross(a, if matches!(s.generator, Edge(_)) { w } else { b }))?;
                s.normal = scale(n, if dot(n, s.normal) > 0. { 1. } else { -1. });
                s.point = m.point(p);
                s.distance = 0.;
                gap = gap.max(norm(sub(s.point, point)));
                lengths.push([norm(a), norm(b)]);
                for j in 0..3 {
                    sys.row(
                        s.point[j] - point[j],
                        &[(k, a[j]), (k + 1, b[j]), (k + 2, w[j]), (j, -1.)],
                    );
                }
            }
            if let Some(i) = paired {
                let (l, r) = (offset(i), offset(i + 2));
                for (d, weight) in [(0, lengths[i][0]), (2, unit_time)] {
                    sys.row(
                        (x[l + d] - x[r + d]) * weight,
                        &[(l + d, weight), (r + d, -weight)],
                    );
                }
            }
            for (i, &tie) in ties.iter().enumerate() {
                let j = (i + 1) % count;
                let l = offset(i);
                let r = offset(j);
                if matches!(tie, Tie::Independent) {
                    // A face of the corner with both edges on it has their
                    // tangents in its plane, and its contact has said this.
                    // Of edges fitted to it, it would be said otherwise.
                    let said = sectors.iter().any(|h| {
                        matches!(h.generator, Face(f) if [i, j].iter().all(|&k| incident(f, sectors[k].generator)))
                    });
                    if collapse && !said {
                        if let (Edge(a), Edge(b)) = (sectors[i].generator, sectors[j].generator) {
                            let EdgeCurve::Curve(c) = &self.tool.edge(self.edges[a]).curve else {
                                return None;
                            };
                            let EdgeCurve::Curve(d) = &self.tool.edge(self.edges[b]).curve else {
                                return None;
                            };
                            let (p, u, uu) = c.d2(x[l]);
                            let (_, v, vv) = d.d2(x[r]);
                            let w = Twist::body(self.path.at(x[l + 2]).ok()?);
                            let vel = w.velocity(p);
                            let n = cross(u, v);
                            let rate = self.path.body_velocity_rate(x[l + 2], p)?;
                            let k = (self.span[1] - self.span[0]) / norm(n);
                            sys.row(
                                k * dot(n, vel),
                                &[
                                    (l, k * (dot(cross(uu, v), vel) + dot(n, cross(w.omega, u)))),
                                    (r, k * dot(cross(u, vv), vel)),
                                    (l + 2, k * dot(n, rate)),
                                ],
                            );
                        }
                    }
                    continue;
                }
                sys.row(
                    (x[l + 2] - x[r + 2]) * unit_time,
                    &[(l + 2, unit_time), (r + 2, -unit_time)],
                );
                match tie {
                    Tie::Vertex(a, b) => {
                        for (k, value) in [(i, a), (j, b)] {
                            let w = lengths[k][0];
                            sys.row((x[offset(k)] - value) * w, &[(offset(k), w)]);
                        }
                    }
                    Tie::Curve(id, at) => {
                        let e = self.tool.edge(id);
                        let t = x[at].clamp(e.t[0], e.t[1]);
                        for k in [i, j] {
                            let Some(fi) = face(sectors[k].generator) else {
                                continue;
                            };
                            let f = &self.tool.faces()[fi];
                            let pc = &self.material_coedge(id, fi)?.pcurve;
                            let uv = pc.at(t, e, &f.surface, self.tool.vertices());
                            let rate = pc.derivative(t, e, &f.surface, self.tool.vertices());
                            for h in 0..2 {
                                let w = lengths[k][h];
                                let col = offset(k) + h;
                                // Incident coedges can use opposite lifts of
                                // the same periodic chart, either side of its
                                // seam. Linearize on the lift nearest the
                                // current iterate. The derivative is unchanged
                                // and the 3D checks still apply.
                                let mut d = x[col] - uv[h];
                                if let Some(period) = f.surface.periods()[h] {
                                    d = lifted_difference(d, period);
                                }
                                sys.row(d * w, &[(col, w), (at, -w * rate[h])]);
                            }
                        }
                    }
                    _ => {}
                }
            }
            if !sys.residual.iter().all(|v| v.is_finite()) {
                return None;
            }
            let max = sys.residual.iter().map(|v| v.abs()).fold(0., f64::max);
            let step = sys.solve()?;
            let allowed = self.allowed_at(&ties, &sectors);
            let threshold = self.source_threshold().max(allowed);
            if max.max(gap) <= threshold
                && step[..3].iter().all(|v| v.abs() < self.tol * 100.)
            {
                if max.max(gap) > tolerance {
                    let inherited = self.source_gap(&ties, &sectors, &x)?;
                    if inherited > allowed || max.max(gap) > inherited + tolerance {
                        return None;
                    }
                }
                // Use the same restricted contact test at a junction as
                // on its incident arc. Re-solve at the fitted edge parameter
                // and require both lifts to reach this very junction.
                let supported = |i: usize| -> Option<()> {
                    let Tie::Curve(id, at) = ties[i] else {
                        return None;
                    };
                    if self.allowed(id) <= 0. {
                        return None;
                    }
                    let j = (i + 1) % count;
                    let mut pair = [sectors[i], sectors[j]];
                    if transition.map_or(anchor[j] == pair[1].generator, |k| j == k) {
                        pair.swap(0, 1);
                    }
                    let [Face(l), Face(r)] = pair.map(|h| h.generator) else {
                        return None;
                    };
                    // Of three smooth faces two are not the one the
                    // contact is solved on, and neither is at rest here.
                    if transition.is_none() && pair.iter().all(|h| h.generator != anchor[i]) {
                        return self.supported_by_both(id, point, pair);
                    }
                    let edge = self.tool.edge(id);
                    let u = x[at].clamp(edge.t[0], edge.t[1]);
                    let q = self
                        .coedge_contact(id.index(), u, pair[0].args[2], l, Some(r), None)
                        .ok()??;
                    let tol = self.threshold(id);
                    (norm(sub(q.point, point)) <= tol
                        && q.sides.iter().zip(pair).all(|(h, s)| {
                            norm(sub(h.point, s.point)) <= tol
                                && lag(h.args[2], s.args[2]).abs() * unit_time <= tol
                        }))
                    .then_some(())
                };
                for i in 0..count {
                    if fan[i].kind != SeamKind::Smooth {
                        continue;
                    }
                    let j = (i + 1) % count;
                    if check_speed.contains(&i)
                        || check_speed.contains(&j)
                        || norm(sub(sectors[i].normal, sectors[j].normal)) > 1e-6
                    {
                        supported(i)?;
                        check_speed.retain(|&k| k != i && k != j);
                    }
                }
                if !check_speed.is_empty() {
                    return None;
                }
                for i in 0..sectors.len() {
                    let s = sectors[i];
                    if norm(sub(s.point, fan[i].point)) > reach {
                        return None;
                    }
                    if !self.during(s.args[2]) {
                        return None;
                    }
                    if let Some(fi) = face(s.generator) {
                        let constrained = (0..count).any(|k| {
                            let j = (k + 1) % count;
                            matches!(ties[k], Tie::Curve(..))
                                && [k, j].iter().any(|&k| {
                                    face(sectors[k].generator) == Some(fi)
                                        && (k == i
                                            || ((k + 1) % count == i
                                                && matches!(ties[k], Tie::SameTime))
                                            || ((i + 1) % count == k
                                                && matches!(ties[i], Tie::SameTime)))
                                })
                        });
                        if !constrained
                            && !self.domains[fi].contains(self.tool, fi, [s.args[0], s.args[1]])
                        {
                            // An independent visit can converge on the excluded
                            // side of a periodic cut. Recheck the equivalent
                            // parameter against the actual trims and position.
                            let mut q = s.args;
                            self.unwrap_face(fi, &mut q);
                            let domain = &self.domains[fi];
                            let surface = &self.tool.faces()[fi].surface;
                            for (axis, period) in surface.periods().into_iter().enumerate() {
                                if let Some(period) = period {
                                    let lo = domain.lo[axis];
                                    if q[axis] == lo + period {
                                        q[axis] = lo;
                                    }
                                }
                            }
                            let uv = [q[0], q[1]];
                            if !domain.contains(self.tool, fi, uv)
                                || norm(sub(
                                    surface.point(uv),
                                    surface.point([s.args[0], s.args[1]]),
                                )) > self.tol
                            {
                                return None;
                            }
                            sectors[i].args = q;
                        }
                    }
                    if let Edge(j) = s.generator {
                        let e = self.tool.edge(self.edges[j]);
                        if !(e.t[0]..=e.t[1]).contains(&s.args[0]) {
                            return None;
                        }
                    }
                }
                for tie in &ties {
                    if let Tie::Curve(id, k) = *tie {
                        let e = self.tool.edge(id);
                        if !(e.t[0]..=e.t[1]).contains(&x[k]) {
                            return None;
                        }
                    }
                }
                return Some(Junction {
                    point,
                    sectors,
                    gap,
                });
            }
            for (value, d) in x.iter_mut().zip(step) {
                *value -= d;
                if !value.is_finite() {
                    return None;
                }
            }
            for (i, s) in sectors.iter().enumerate() {
                let k = offset(i);
                x[k + 2] = self.held(x[k + 2]);
                if let Edge(j) = s.generator {
                    let e = self.tool.edge(self.edges[j]);
                    x[k] = x[k].clamp(e.t[0], e.t[1]);
                }
            }
            // A Newton correction can cross an artificial split of a
            // shared cap edge. Reselect the bounded coedge at the
            // corrected point before clamping the curve parameter.
            for (i, tie) in ties.iter_mut().enumerate() {
                if let Tie::Curve(id, k) = *tie {
                    if k >= offset(count) && matches!(sectors[i].generator, Start(_) | End(_)) {
                        let e = self.tool.edge(id);
                        if !(e.t[0]..=e.t[1]).contains(&x[k]) {
                            let mut s = fan[i];
                            s.point = [x[0], x[1], x[2]];
                            let mut params = Vec::new();
                            if let Some(Tie::Curve(new, _)) =
                                self.tie(s, &mut params, i, (i + 1) % count)
                            {
                                if new != id {
                                    x[k] = params[0];
                                    *tie = Tie::Curve(new, k);
                                    continue;
                                }
                            }
                        }
                    }
                    let e = self.tool.edge(id);
                    x[k] = x[k].clamp(e.t[0], e.t[1]);
                }
            }
        }
        None
    }
}

impl Envelope<'_> {
    /// An intersection of two sheets of one smooth surface that ends on a
    /// join of its patches. Both patches fold there, at one place, and so
    /// near the pinch the intersection's two visits come to that no arc is
    /// left between.
    fn pinched_on_join(&self, fan: &[Seam], reach: f64) -> Option<Junction> {
        let [a, b] = [0, 1].map(|k| self.junction_on(fan, reach, Some(k)));
        let (a, b) = (a?, b?);
        let near = self.shortest_pinch(false);
        if norm(sub(a.point, b.point)) > near {
            return None;
        }
        let s = fan.iter().find(|s| s.kind == SeamKind::Crossing)?;
        let pinch = (0..2).find_map(|k| {
            // Both visits read on one of the patches.
            let Face(j) = s.sides[k].generator else { return None };
            let mut s = *s;
            let h = s.sides[1 - k];
            let from = s.sides[k].args;
            let surface = &self.tool.faces()[j].surface;
            let q = self.pose(h.args[2])?.inverse().point(h.point);
            let uv = solve::foot_beside(surface, q, from);
            if norm(sub(surface.point(uv), q)) > self.source_threshold() {
                return None;
            }
            s.sides[1 - k] = Hit { generator: Face(j), args: [uv[0], uv[1], h.args[2]], ..h };
            self.pinch(s, reach)
        })?;
        (norm(sub(pinch.point, a.point)) <= near).then_some(a)
    }

    /// For a self-contact of a moving face use the coalescing
    /// double-root equations below.
    /// The two inverse images of a self-intersection of X(u,t) can
    /// coalesce at a pinch point. Solve X_u × X_t = 0 in body space.
    /// The normal has three components but just two independent
    /// equations. Require both pivots and both approaching branches.
    pub fn pinch(&self, s: Seam, reach: f64) -> Option<Junction> {
        if let Face(i) = s.sides[0].generator {
            return self.face_pinch(s, i, reach, false);
        }
        let [a, b] = s.sides;
        let Edge(i) = a.generator else { return None };
        if s.kind != SeamKind::Crossing
            || b.generator != a.generator
            || !reach.is_finite()
            || reach <= 0.
        {
            return None;
        }
        let e = self.tool.edge(*self.edges.get(i)?);
        let mut l = a.args[0];
        let r = b.args[0];
        let period = e.t[1] - e.t[0];
        if e.closed() {
            l -= period * ((l - r) / period).round()
        }
        let t0 = a.args[2];
        let t1 = beside(b.args[2], t0);
        let (v, t, point) = self.along_itself(i, (l + r) * 0.5, (t0 + t1) * 0.5)?;
        // The way that nothing moves on has always some time in it, and there
        // no change of u.
        if norm(sub(point, s.point)) > reach || (t0 - t) * (t1 - t) > 0. {
            return None;
        }
        let mut hit = a;
        hit.point = point;
        hit.args = [v, 0., t];
        hit.distance = 0.;
        Some(Junction { point, sectors: vec![hit], gap: 0. })
    }

    /// Where and when a moving edge goes along itself, from near there: its
    /// place on the edge, the time, and the point.
    pub(in crate::swept::degree) fn along_itself(&self, i: usize, mut u: f64, mut t: f64) -> Option<(f64, f64, V)> {
        let e = self.tool.edge(*self.edges.get(i)?);
        let EdgeCurve::Curve(c) = &e.curve else {
            return None;
        };
        for _ in 0..16 {
            let v = solve::unwrap_edge(e, u);
            if !(e.t[0]..=e.t[1]).contains(&v) || !self.during(t) {
                return None;
            }
            let (p, tan, second) = c.d2(v);
            let m = self.path.at(t).ok()?;
            let twist = Twist::body(m);
            let w = twist.velocity(p);
            let n = cross(tan, w);
            let du = add(cross(second, w), cross(tan, cross(twist.omega, tan)));
            let dt = cross(tan, self.path.body_velocity_rate(t, p)?);
            let pivot = cross(du, dt);
            if !(norm(pivot) > 1e-9 * norm(du) * norm(dt)) {
                return None;
            }
            // Of the speeds the velocity is a sum of. It is nothing itself
            // where the edge meets the axis the tool turns about.
            let speed = norm(twist.v0) + norm(twist.omega) * norm(p);
            if norm(n) < 1e-11 * norm(tan) * speed {
                return Some((v, t, m.point(p)));
            }
            u -= dot(cross(n, dt), pivot) / dot(pivot, pivot);
            t -= dot(cross(du, n), pivot) / dot(pivot, pivot);
        }
        None
    }
}

/// The knots and the degree of a surface along either parameter, where it has
/// any: a net's, or those of the spline that is turned or drawn along.
fn knots(s: &Surface) -> [Option<(&[f64], usize)>; 2] {
    match s {
        Surface::BSpline(_, n) => [Some((&n.uknots, n.du)), Some((&n.vknots, n.dv))],
        Surface::Revolution(_, c) => [None, spline(c)],
        Surface::Extrusion(_, c) => [spline(c), None],
        _ => [None, None],
    }
}

fn spline(c: &Curve) -> Option<(&[f64], usize)> {
    match c {
        Curve::BSpline(b) => Some((&b.knots, b.degree)),
        _ => None,
    }
}

/// The furthest apart two visits that draw together are looked for, of the
/// motion. They part as the root of the way from where they are one, which a
/// slow stretch of a motion makes long. What proves it is what is solved for:
/// between the two in time, near them, and the way their crossing runs.
const FAR_VISITS: f64 = 0.1;

impl Envelope<'_> {
    // A double contact can shrink onto a C1 knot from opposite
    // spans. The fold need only vanish on one side. Fix the knot
    // coordinate and solve g = fold = 0 on that one-sided jet.
    pub(super) fn knot_pinch(&self, i: usize, s: Seam, reach: f64) -> Option<Junction> {
        self.solve_knot_pinch(i, s, reach, 1)
    }

    // At C2 both one-sided solutions must agree. A single zero of
    // the fold does not imply that the two sheets meet visibly.
    pub(super) fn solve_knot_pinch(
        &self,
        i: usize,
        s: Seam,
        reach: f64,
        continuity: usize,
    ) -> Option<Junction> {
        let [a, b] = s.sides;
        let mut bracket = None;
        let both = knots(&self.tool.faces()[i].surface).into_iter().enumerate();
        for (axis, (knots, degree)) in both.filter_map(|(axis, k)| Some((axis, k?))) {
            let u = a.args[axis];
            let v = b.args[axis];
            let start = knots.partition_point(|&k| k <= u.min(v));
            let end = knots.partition_point(|&k| k < u.max(v));
            if start < end {
                if bracket.is_some()
                    || end - start + continuity != degree
                    || knots[start] != knots[end - 1]
                {
                    return None;
                }
                bracket = Some((axis, knots[start]));
            }
        }
        let (axis, knot) = bracket?;
        let span = self.span[1] - self.span[0];
        let tol = crate::geom::tolerance(self.size);
        let solve = |h: Hit| -> Option<Junction> {
            let mut q = h.args;
            q[axis] = if q[axis] < knot {
                knot.next_down()
            } else {
                knot.next_up()
            };
            let free = 1 - axis;
            for _ in 0..12 {
                if !self.during(q[2]) {
                    return None;
                }
                let m = self.path.at(q[2]).ok()?;
                let (_, du, dv, w, g) = self.contact(i, q, m)?;
                let n = cross(du, dv);
                let (fold, lengths) = self.fold_factor(i, q)?;
                let diff = |k: usize| -> Option<f64> {
                    let step = 1e-6 * self.size / lengths[k];
                    let mut lo = q;
                    let mut hi = q;
                    lo[k] -= step;
                    hi[k] += step;
                    if k == 2 && !(self.during(lo[k]) && self.during(hi[k])) {
                        return None;
                    }
                    Some((self.fold_factor(i, hi)?.0 - self.fold_factor(i, lo)?.0) / (2. * step))
                };
                let (x, t) = (diff(free)?, diff(2)?);
                let det = g[free] * t - g[2] * x;
                if !(det.abs() > 1e-9 * (g[free].abs() * t.abs() + g[2].abs() * x.abs())) {
                    return None;
                }
                let speed = dot(n, w);
                let dx = (speed * t - fold * g[2]) / det;
                let dt = (fold * g[free] - speed * x) / det;
                if dx.abs() * lengths[free] + dt.abs() * lengths[2] < tol * 0.05
                    && speed.abs() * span < tol * norm(n)
                {
                    q[axis] = knot;
                    let (p, u, v, w, _) = self.contact(i, q, m)?;
                    let point = m.point(p);
                    let normal = normalised(cross(u, v))?;
                    if dot(normal, w).abs() * span > tol
                        || norm(sub(point, s.point)) > reach
                        || !self.domains[i].contains(self.tool, i, [q[0], q[1]])
                    {
                        return None;
                    }
                    let normal = scale(
                        m.vector(normal),
                        if self.tool.faces()[i].reversed {
                            -1.
                        } else {
                            1.
                        },
                    );
                    if [a, b].iter().any(|side| dot(normal, side.normal) < 0.999) {
                        return None;
                    }
                    return Some(Junction {
                        sectors: vec![Hit {
                            point,
                            args: q,
                            normal,
                            ..h
                        }],
                        point,
                        gap: 0.,
                    });
                }
                q[free] -= dx;
                q[2] -= dt;
            }
            None
        };
        let mut opts = [a, b].into_iter().filter_map(solve);
        let root = opts.next()?;
        if continuity == 2 {
            let other = opts.next()?;
            if norm(sub(root.point, other.point)) > tol
                || lag(root.sectors[0].args[2], other.sectors[0].args[2]).abs() * self.size
                    > tol * span
            {
                return None;
            }
            Some(root)
        } else {
            opts.next().is_none().then_some(root)
        }
    }

    // At the end of a regular double contact on a single smooth
    // sheet the two double roots in trajectory time merge. Solve
    // g = Dg = D²g = 0, where D transports an inverse visit at fixed
    // world position. Use the analytical contact and fold for the
    // first two rows. Check stability of the last row at two scales.
    pub(super) fn face_pinch(&self, s: Seam, i: usize, reach: f64, wide: bool) -> Option<Junction> {
        let [a, b] = s.sides;
        if s.kind != SeamKind::Crossing
            || a.generator != b.generator
            || i >= self.domains.len()
            || !(reach > 0. && reach.is_finite())
            || dot(a.normal, b.normal) < 0.98
        {
            return None;
        }
        let span = self.span[1] - self.span[0];
        let dt = lag(a.args[2], b.args[2]).abs();
        if dt == 0. || dt > FAR_VISITS * span {
            return None;
        }
        let mid = scale(add(a.args, b.args), 0.5);
        let eval = |q: V| {
            if !self.during(q[2]) {
                return None;
            }
            let (p, u, v, w, d) = self.contact(i, q, self.path.at(q[2]).ok()?)?;
            let n = cross(u, v);
            let area = norm(n);
            if !(area > 1e-10 * norm(u) * norm(v)) {
                return None;
            }
            let dir = [
                -dot(cross(w, v), n) / (area * area),
                -dot(cross(u, w), n) / (area * area),
                1.,
            ];
            Some((
                dot(w, n) / area,
                dot(d, dir) / area,
                dir,
                [norm(u), norm(v), norm(w).max(self.size / span)],
                p,
            ))
        };
        let solve = |mut x: V, factor: f64, iterations: usize| -> Option<V> {
            for _ in 0..iterations {
                let (_, _, _, lengths, _) = eval(x)?;
                let h = factor * self.size;
                let residual = |q: V| -> Option<V> {
                    let (g, fold, dir, _, _) = eval(q)?;
                    let step = h / lengths[2];
                    let diff = |r| -> Option<f64> {
                        Some(
                            (eval(add(q, scale(dir, r)))?.1 - eval(sub(q, scale(dir, r)))?.1)
                                / (2. * r),
                        )
                    };
                    // Differentiating the area factor adds only a
                    // multiple of the fold row at the simultaneous root.
                    let rate = (4. * diff(step * 0.5)? - diff(step)?) / 3.;
                    Some([g, fold, rate])
                };
                let f = residual(x)?;
                let mut jac = [[0.; 3]; 3];
                for k in 0..3 {
                    let mut dq = [0.; 3];
                    dq[k] = h / lengths[k];
                    let col = scale(sub(residual(add(x, dq))?, residual(sub(x, dq))?), 0.5 / h);
                    for l in 0..3 {
                        jac[l][k] = col[l]
                    }
                }
                let [l, m, n] = jac;
                let det = dot(l, cross(m, n));
                if !(det.abs() > 1e-9 * norm(l) * norm(m) * norm(n)) {
                    return None;
                }
                let delta = scale(
                    add(
                        add(scale(cross(m, n), f[0]), scale(cross(n, l), f[1])),
                        scale(cross(l, m), f[2]),
                    ),
                    1. / det,
                );
                if !delta.iter().all(|v| v.is_finite()) {
                    return None;
                }
                for k in 0..3 {
                    x[k] -= delta[k] / lengths[k]
                }
                if (x[2] - mid[2]).abs() > dt * 0.5 {
                    return None;
                }
                if norm(delta) < crate::geom::tolerance(self.size) * 0.05 {
                    return Some(x);
                }
            }
            None
        };
        // Cancellation limits very short steps on tightly spaced
        // spline knots. Accept only agreement at adjacent scales.
        let tol = crate::geom::tolerance(self.size);
        let check = |factor, iterations| {
            let first = solve(mid, factor, iterations)?;
            let x = solve(first, factor * 0.5, iterations)?;
            let (g, _, _, lengths, p) = eval(x)?;
            let stable: V = std::array::from_fn(|k| (x[k] - first[k]) * lengths[k]);
            (norm(stable) <= tol && g.abs() * span <= tol).then_some((x, p))
        };
        // Near a triple root the differentiated fold can spend several
        // iterations at the roundoff floor. Retry with a longer budget,
        // including one larger stencil to reduce cancellation. Keep the
        // same residual, two-scale agreement and geometric checks.
        let (x, p) = if wide {
            [1e-4, 8e-5, 6e-5, 4e-5, 2e-5]
                .into_iter()
                .find_map(|factor| check(factor, 48))
        } else {
            [4e-6, 2e-6, 1e-6]
                .into_iter()
                .find_map(|factor| check(factor, 14))
                .or_else(|| {
                    [8e-6, 4e-6, 2e-6, 1e-6]
                        .into_iter()
                        .find_map(|factor| check(factor, 48))
                })
        }?;
        if !self.domains[i].contains(self.tool, i, [x[0], x[1]]) {
            return None;
        }
        let point = self.path.at(x[2]).ok()?.point(p);
        let dist = norm(sub(point, s.point));
        if dist > reach || dot(sub(point, s.point), s.tangent).abs() < 0.98 * dist {
            return None;
        }
        Some(Junction {
            point,
            sectors: vec![Hit {
                point,
                args: x,
                distance: 0.,
                ..a
            }],
            gap: 0.,
        })
    }
}

fn lifted_difference(d: f64, period: f64) -> f64 {
    d - period * (d / period).round()
}

#[test]
fn cap_residual_is_local_across_a_periodic_cut() {
    let p = std::f64::consts::TAU;
    for k in [-2., -1., 0., 1., 2.] {
        for d in [-0.001, 0., 0.001] {
            assert!((lifted_difference(d + k * p, p) - d).abs() < 1e-14);
        }
    }
}
