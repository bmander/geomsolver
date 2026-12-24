//! Cover the regular stationary equations on the source charts,
//! independently of the sampled solver. See lean/CriticalIsolation.lean.
use super::*;
use std::collections::{HashMap, VecDeque};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CriticalStop {
    Unsupported,
    Budget,
    Resolution,
}

#[derive(Clone, Copy, Debug)]
pub struct CriticalRegion {
    pub face: usize,
    pub side: Option<(usize, usize)>,
    /// Face u,v or edge r. For a coedge, covers every possible UV
    /// lift under the source contract, even when none can be bounded.
    pub source: [Span; 2],
    /// Same oriented angular coordinate as CriticalEvent::trace_angle.
    pub trace_angle: Option<(usize, f64)>,
    pub time: Span,
    pub reason: CriticalStop,
}

#[derive(Default, Debug)]
pub struct CriticalCover {
    /// Roots on support charts, before numerical trim or visibility tests.
    pub events: Vec<CriticalEvent>,
    pub pending: Vec<CriticalRegion>,
    /// Additional roots certified in local neighborhoods of pending tiles.
    /// These certificates do not discharge the tiles.
    pub local: usize,
    pub tested: usize,
    pub excluded: usize,
    pub charts: usize,
    /// Oriented inverse trims with an angular trace chart.
    pub traced: usize,
    pub traced_complete: usize,
    /// Charts where affine dependence precludes a nondegenerate
    /// critical point. Persistent tangencies require a separate test.
    pub affine: usize,
    pub complete: usize,
}

impl CriticalCover {
    /// Necessary time windows for regular events on this face or
    /// oriented edge use. Include all pending regions, even budget stops.
    pub fn windows(&self, face: usize, side: Option<(usize, usize)>) -> Vec<Span> {
        let mut all: Vec<_> = self
            .events
            .iter()
            .filter(|e| (e.face, e.side) == (face, side))
            .map(|e| e.within[3])
            .chain(
                self.pending
                    .iter()
                    .filter(|p| (p.face, p.side) == (face, side))
                    .map(|p| p.time),
            )
            .collect();
        all.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut merged: Vec<Span> = Vec::new();
        for span in all {
            if let Some(last) = merged.last_mut().filter(|x| x[1] >= span[0]) {
                last[1] = last[1].max(span[1]);
            } else {
                merged.push(span)
            }
        }
        merged
    }
}

// RᵀR' is skew. Read a rigid velocity field once per time slab,
// including a centered mean-value enclosure to reduce cancellation.
#[derive(Clone, Copy)]
struct Flow {
    origin: I3,
    translation: I3,
    spin: I3,
}

impl Flow {
    fn read(path: &dyn Path, t: Span) -> Option<Self> {
        let span = iv(t);
        let mid = Iv::point(span.mid());
        let dt = span - mid;
        let m = Pose::from(path.motion_jet(span.0?)?);
        let c = Pose::from(path.motion_jet(mid.0?)?);
        let column = |a: [I3; 3], k: usize| a.map(|row| row[k]);
        // Center about the same material origin even when the motion
        // evaluator chooses a new pivot for a shorter interval.
        let start = c.velocity(m.origin);
        let translation = [0, 1, 2].map(|i| {
            let r = column(m.r, i);
            let slope = dot3(column(m.dr, i), m.dc) + dot3(r, m.ddc);
            dot3(r, m.dc).meet(dot3(column(c.r, i), start) + dt * slope)
        });
        let spin = [0, 1, 2].map(|i| {
            let (j, k) = ((i + 2) % 3, (i + 1) % 3);
            let r = column(m.r, j);
            let v = column(m.dr, k);
            let slope = dot3(column(m.dr, j), v) + dot3(r, column(m.ddr, k));
            let at = dot3(column(c.r, j), column(c.dr, k));
            dot3(r, v).meet(at + dt * slope)
        });
        Some(Self {
            origin: m.origin,
            translation,
            spin,
        })
    }
}

struct Filter {
    p: I3,
    n: I3,
    derivatives: [(I3, I3); 2],
    count: usize,
}

impl Filter {
    fn possible(&self, m: &Flow) -> bool {
        let w = add3(m.translation, cross3(m.spin, sub3(self.p, m.origin)));
        dot3(self.n, w).has_zero()
            && self.derivatives[..self.count]
                .iter()
                .all(|&(q, dn)| (dot3(dn, w) + dot3(self.n, cross3(m.spin, q))).has_zero())
    }
}

type Domain = [Span; 2];
type Lift = (Domain, Option<[Iv; 2]>);

impl Chart<'_, '_> {
    // A wide tile may resist contraction even at a regular root.
    // Use corner signs only to propose smaller uniqueness boxes.
    // Never use a missed sign change or a local proof to discard a tile.
    fn probe(
        &self,
        index: &SectionIndex,
        tile: &CriticalRegion,
        report: &mut CriticalReport,
        limit: usize,
    ) -> Option<()> {
        let surface = &self.env.tool.faces()[self.i].surface;
        let [a, b] = tile.time;
        let [lo, hi] = self.env.span;
        let n = (256. * ((b - a) / (hi - lo))).ceil().clamp(1., 32.) as usize;
        let times = nodes(tile.time, vec![], n)
            .into_iter()
            .map(|t| Some((t, Twist::body(self.env.path.at(t).ok()?))))
            .collect::<Option<Vec<_>>>()?;
        let [[u, v], [x, y]] = tile.source;
        if let Some(trace) = &self.trace {
            // Angular coordinates are unrelated to the native march
            // parameter. Use the enclosed contact rows as sign hints.
            // The midpoint may be off the branch. It has no proof role.
            let sample = |r| {
                let (_, q) = self.filter(index, [[r, r], [0.; 2]])?;
                let (v, dn) = q.derivatives[0];
                Some(Sample {
                    p: q.p.map(Iv::mid),
                    n: q.n.map(Iv::mid),
                    rows: [(v.map(Iv::mid), dn.map(Iv::mid)), ([0.; 3], [0.; 3])],
                })
            };
            let r = iv([u, v]).mid();
            let side = self.edge()?;
            let (uv, ..) = index.trace_range(trace, self.i, side, [r, r])?;
            scan([&sample(u)?, &sample(v)?], &times, |t| {
                if report.starts >= limit {
                    return;
                }
                let before = report.events.len();
                self.start(report, [uv[0].mid(), uv[1].mid(), r, t]);
                if let Some(hit) = report.events.get(before) {
                    let lift = index.trace_range(trace, self.i, side, hit.within[2]);
                    if !lift.is_some_and(|(q, ..)| {
                        (0..2)
                            .all(|k| q[k].lo() <= hit.within[k][1] && hit.within[k][0] <= q[k].hi())
                    }) {
                        report.events.pop();
                    }
                }
            });
            return Some(());
        }
        let seed = if self.side.is_some() {
            let r = iv([u, v]).mid();
            let ([a, b], _) = self.lift(r);
            [a, b, r]
        } else {
            [iv([u, v]).mid(), iv([x, y]).mid(), 0.]
        };
        let start = |t| {
            if report.starts < limit {
                self.start(report, [seed[0], seed[1], seed[2], t])
            }
        };
        if self.side.is_some() {
            let sample = |r| {
                let (uv, tangent) = self.lift(r);
                Sample::new(surface, uv, Some(tangent))
            };
            scan([&sample(u)?, &sample(v)?], &times, start)
        } else {
            let sample = |i, j| Sample::new(surface, [i, j], None);
            scan(
                [
                    &sample(u, x)?,
                    &sample(u, y)?,
                    &sample(v, x)?,
                    &sample(v, y)?,
                ],
                &times,
                start,
            )
        }
        Some(())
    }

    // Lift an edge interval and enclose a direction on the trim.
    // For inverse trims the two partials are computed below from
    // the normal equations, without assuming a zero source gap.
    fn lift_range(&self, index: &SectionIndex, d: Domain) -> Option<Lift> {
        let Some(side) = self.edge() else {
            return Some((d, None));
        };
        let e = self.env.tool.edge(side.edge);
        let r = d[0];
        let (uv, dir) = match &side.pcurve {
            Pcurve::Inverse { .. } => (index.inverse_range(self.i, side, r)?, None),
            Pcurve::Line { a, b } => {
                let [lo, hi] = e.t.map(Iv::point);
                let dir = [0, 1].map(|k| (Iv::point(b[k]) - Iv::point(a[k])) / (hi - lo));
                let uv = [0, 1].map(|k| {
                    let x = Iv::point(a[k]) + (iv(r) - lo) * dir[k];
                    x.meet(Iv::new(a[k], b[k]))
                });
                (uv, Some(dir))
            }
            Pcurve::Curve(c) => {
                let q = c.enclose([r]);
                if !q.proved {
                    return None;
                }
                ([q.at[0], q.at[1]], Some([q.d[0][0], q.d[0][1]]))
            }
        };
        Some(([uv[0].bounds()?, uv[1].bounds()?], dir))
    }

    fn filter(&self, index: &SectionIndex, d: Domain) -> Option<(Box3, Filter)> {
        let (uv, dir, space) = if let Some(trace) = &self.trace {
            let (uv, p, v) = index.trace_range(trace, self.i, self.edge()?, d[0])?;
            ([uv[0].bounds()?, uv[1].bounds()?], None, Some((p, v)))
        } else {
            let (uv, dir) = self.lift_range(index, d)?;
            (uv, dir, None)
        };
        let r = if self.side.is_some() { d[0] } else { [-1., 1.] };
        let s = &self.env.tool.faces()[self.i].surface;
        let p = s.enclose(uv);
        if !p.proved || !p.bounded() {
            return None;
        }
        let [a, b] = p.d;
        let [aa, ab, bb] = second(s, [uv[0], uv[1], r], &p)?;
        let n = cross3(a, b);
        let nu = add3(cross3(aa, b), cross3(a, ab));
        let nv = add3(cross3(ab, b), cross3(a, bb));
        let mut f = Filter {
            p: p.at,
            n,
            derivatives: [(a, nu), (b, nv)],
            count: 2,
        };
        if let Some(side) = self.edge() {
            let [x, y] = if let Some(dir) = dir {
                dir
            } else {
                let EdgeCurve::Curve(c) = &self.env.tool.edge(side.edge).curve else {
                    return None;
                };
                let (position, velocity) = if let Some(jet) = space {
                    jet
                } else {
                    let q = c.enclose([r]);
                    if !q.proved {
                        return None;
                    }
                    (q.at, q.d[0])
                };
                let gap = sub3(p.at, position);
                let h = |x, y, z| dot3(x, y) + dot3(z, gap);
                let mixed = h(a, b, ab);
                let g = [h(a, a, aa), mixed, -dot3(a, velocity)];
                let h = [mixed, h(b, b, bb), -dot3(b, velocity)];
                let [x, y, _] = cross3(g, h);
                [x, y]
            };
            let along = |u, v| add3(scale3(u, x), scale3(v, y));
            f.derivatives[0] = (along(a, b), along(nu, nv));
            f.count = 1;
        }
        Some(([uv[0], uv[1], r], f))
    }
}

enum Verdict {
    Off,
    Root(CriticalEvent),
    Split,
}

fn expand([a, b]: Span) -> Span {
    let h = (b - a) * 0.1 + 1e-12 * (1. + a.abs() + b.abs());
    [a - h, b + h]
}

impl Chart<'_, '_> {
    pub(super) fn smooth(&self, x: Box4) -> bool {
        let s = &self.env.tool.faces()[self.i].surface;
        if x[3][0] < self.env.span[0] || x[3][1] > self.env.span[1] {
            return false;
        }
        for i in 0..2 {
            if let (Some(q), Surface::BSpline(_, net)) = (self.fixed(i), s) {
                if net.domain()[i].contains(&q) {
                    continue;
                }
            }
            if !s.breaks(i, x[i]).is_empty() {
                return false;
            }
        }
        if let Some(side) = self.edge() {
            let e = self.env.tool.edge(side.edge);
            if let Some(t) = &self.trace {
                return t.span[0] <= x[2][0] && x[2][1] <= t.span[1];
            }
            if x[2][0] < e.t[0] || x[2][1] > e.t[1] {
                return false;
            }
            match &side.pcurve {
                Pcurve::Line { .. } => true,
                Pcurve::Curve(c) => c.breaks(x[2]).is_empty(),
                Pcurve::Inverse { .. } => {
                    matches!(&e.curve,EdgeCurve::Curve(c) if c.breaks(x[2]).is_empty())
                }
            }
        } else {
            let d = &self.env.domains[self.i];
            (0..2).all(|k| d.lo[k] <= x[k][0] && x[k][1] <= d.hi[k])
        }
    }

    // Enlarge before testing so roots on internal split planes can
    // be isolated from either side. Never widen through a chart break.
    fn verify(&self, mut x: Box4) -> Option<Verdict> {
        let mut unique = None;
        let mut isolated = None;
        for _ in 0..6 {
            let q = self.read(x.map(iv))?;
            if q.value.iter().any(|v| !v.has_zero()) {
                return Some(Verdict::Off);
            }
            let (m, r) = isolate::about(&x);
            let residual = self.read(m.map(Iv::point))?.value;
            let (_, k) = isolate::image(m, r, residual, q.jac).ok()?;
            if (0..4).any(|i| k[i].hi() < x[i][0] || k[i].lo() > x[i][1]) {
                return Some(Verdict::Off);
            }
            let next = [0, 1, 2, 3].map(|i| [k[i].lo().max(x[i][0]), k[i].hi().min(x[i][1])]);
            let strict = (0..4).all(|i| next[i][0] > x[i][0] && next[i][1] < x[i][1]);
            if strict {
                let first = *unique.get_or_insert(x);
                let face = &self.env.tool.faces()[self.i];
                if let Some((kind, negative_theta)) = q.classify(self.side.is_some(), face.reversed)
                {
                    isolated = Some(Verdict::Root(CriticalEvent {
                        face: self.i,
                        side: self.side,
                        trace_angle: self.trace.as_ref().map(|t| (t.cylinder, t.sign)),
                        unique: first,
                        within: next,
                        kind,
                        negative_theta,
                    }));
                    if next[3][1] - next[3][0] < 1e-9 * (self.env.span[1] - self.env.span[0]) {
                        break;
                    }
                }
            } else if !(0..4).any(|i| {
                (i != 2 || self.side.is_some())
                    && next[i][1] - next[i][0] < 0.7 * (x[i][1] - x[i][0])
            }) {
                break;
            }
            // Every old root lies in the intersection. Re-inflate
            // only inside the old smooth box. A later uniqueness
            // result is local to this contracted region.
            x = [0, 1, 2, 3].map(|i| {
                let [a, b] = expand(next[i]);
                [a.max(x[i][0]), b.min(x[i][1])]
            });
        }
        isolated
    }
}

struct Task {
    d: Domain,
    times: Vec<Span>,
    depth: usize,
}

struct Search<'s, 'e, 'a> {
    index: &'s SectionIndex<'e, 'a>,
    flows: HashMap<[u64; 2], Option<Flow>>,
    times: Vec<Span>,
    out: CriticalCover,
}

impl Search<'_, '_, '_> {
    fn search(&mut self, chart: Chart, domains: Vec<Domain>, limit: usize) {
        let out = &mut self.out;
        out.charts += 1;
        let i = chart.i;
        let side = chart.side;
        let s = &chart.env.tool.faces()[i].surface;
        let plane = matches!(s, Surface::Plane(_));
        let mut unsupported = false;
        let affine = if let Some(c) = chart.edge() {
            let e = chart.env.tool.edge(c.edge);
            unsupported = chart.trace.is_none()
                && matches!(c.pcurve, Pcurve::Inverse { .. })
                && matches!(
                    e.curve,
                    EdgeCurve::Curve(Curve::Traced(_)) | EdgeCurve::Degenerate
                );
            (plane && c.pcurve.straight(e, s))
                || (matches!(s, Surface::Cylinder(..) | Surface::Extrusion(..))
                    && matches!(c.pcurve,Pcurve::Line{a,b} if a[0]==b[0]))
        } else {
            plane
        };
        if affine {
            out.affine += 1;
            return;
        }
        out.traced += usize::from(chart.trace.is_some());
        let first = out.events.len();
        let before = out.pending.len();
        let mut todo: VecDeque<_> = domains
            .into_iter()
            .map(|d| Task {
                d,
                times: self.times.clone(),
                depth: 0,
            })
            .collect();
        let mut remaining = limit;
        // Reserve most of the work for inexpensive exclusions. One
        // interval Newton attempt needs several third-order Taylor jets.
        let mut attempts = limit.div_ceil(96);
        while let Some(Task { d, times, depth }) = todo.pop_front() {
            let mut defer = |spans: Vec<Span>, reason| {
                // Adjacent time siblings with the same source footprint
                // and stop reason give a single pending obligation.
                let mut spans = spans.into_iter().peekable();
                while let Some(mut time) = spans.next() {
                    while let Some(t) = spans.next_if(|t| t[0] == time[1]) {
                        time[1] = t[1];
                    }
                    out.pending.push(CriticalRegion {
                        face: i,
                        side,
                        source: d,
                        trace_angle: chart.trace.as_ref().map(|t| (t.cylinder, t.sign)),
                        time,
                        reason,
                    })
                }
            };
            if unsupported {
                defer(vec![chart.env.span], CriticalStop::Unsupported);
                continue;
            }
            if times.len() > remaining {
                defer(times, CriticalStop::Budget);
                continue;
            }
            let prepared = chart.filter(self.index, d);
            let mut survivors = Vec::new();
            let stride = if side.is_some() { 1 } else { 2 };
            let test = depth >= stride * 4 && times.len() <= 12;
            for t in times {
                remaining -= 1;
                out.tested += 1;
                if let Some((args, f)) = &prepared {
                    let key = t.map(f64::to_bits);
                    if self.flows.len() >= 65536 {
                        self.flows.clear()
                    }
                    let flow = self
                        .flows
                        .entry(key)
                        .or_insert_with(|| Flow::read(self.index.path, t));
                    if flow.as_ref().is_some_and(|m| !f.possible(m)) {
                        out.excluded += 1;
                        continue;
                    }
                    if test && attempts > 0 {
                        let expanded = [args[0], args[1], args[2], t].map(expand);
                        if !chart.smooth(expanded) {
                            survivors.push(t);
                            continue;
                        }
                        attempts -= 1;
                        match chart.verify(expanded).unwrap_or(Verdict::Split) {
                            Verdict::Off => {
                                out.excluded += 1;
                                continue;
                            }
                            Verdict::Root(hit) => {
                                if !out.events[first..].iter().any(|q| q.same_root(&hit)) {
                                    out.events.push(hit)
                                }
                                continue;
                            }
                            Verdict::Split => {}
                        }
                    }
                }
                survivors.push(t)
            }
            if survivors.is_empty() {
                continue;
            }
            let k = depth % stride;
            let [a, b] = d[k];
            let m = iv(d[k]).mid();
            if depth >= stride * 18 || !(a < m && m < b) {
                defer(survivors, CriticalStop::Resolution);
                continue;
            }
            // Bisect time once per spatial sweep. On a long trim
            // with many possible visits, split r first every other round.
            let split_time = stride == 2 || survivors.len() <= 6 || depth % 2 == 0;
            let mut children = Vec::new();
            for t in survivors {
                let mid = iv(t).mid();
                if split_time
                    && prepared.is_some()
                    && depth % stride == stride - 1
                    && depth >= stride
                    && t[0] < mid
                    && mid < t[1]
                {
                    children.extend([[t[0], mid], [mid, t[1]]]);
                } else {
                    children.push(t)
                }
            }
            let mut lo = d;
            lo[k][1] = m;
            let mut hi = d;
            hi[k][0] = m;
            todo.push_back(Task {
                d: lo,
                times: children.clone(),
                depth: depth + 1,
            });
            todo.push_back(Task {
                d: hi,
                times: children,
                depth: depth + 1,
            });
        }
        if before == out.pending.len() {
            out.traced_complete += usize::from(chart.trace.is_some());
            out.complete += 1
        } else if !unsupported && limit > 0 {
            let mut local = CriticalReport::default();
            let starts = limit.div_ceil(96);
            for tile in out.pending[before..].iter().take(limit) {
                if local.starts >= starts {
                    break;
                }
                chart.probe(self.index, tile, &mut local, starts);
            }
            for hit in local.events {
                if !out.events[first..].iter().any(|q| q.same_root(&hit)) {
                    out.events.push(hit);
                    out.local += 1;
                }
            }
        }
    }
}

impl SectionIndex<'_, '_> {
    /// Isolate nondegenerate stationary values of time on smooth
    /// supports. No sampled hints. Each face and oriented coedge has
    /// its own source-time box budget. See CriticalIsolation.md.
    pub fn isolate_critical_times(
        &self,
        bins: usize,
        budget: usize,
    ) -> Result<CriticalCover, KernelError> {
        if !(1..=1024).contains(&bins) {
            return Err(KernelError::failed("invalid critical time bins"));
        }
        let env = self.env;
        let mut search = Search {
            index: self,
            flows: HashMap::new(),
            times: nodes(env.span, vec![], bins)
                .windows(2)
                .map(|w| [w[0], w[1]])
                .collect(),
            out: CriticalCover::default(),
        };
        for (i, face) in env.tool.faces().iter().enumerate() {
            let chart = Chart {
                env,
                i,
                side: None,
                trace: None,
            };
            let domains = self
                .domains
                .get(&Face(i))
                .ok_or_else(|| KernelError::failed("missing face domain"))?;
            search.search(
                chart,
                domains.iter().map(|d| [d[0], d[1]]).collect(),
                budget,
            );
            for (l, wire) in face.loops.iter().enumerate() {
                for (j, side) in wire.iter().enumerate() {
                    let chart = Chart {
                        env,
                        i,
                        side: Some((l, j)),
                        trace: self.angular_trace(side),
                    };
                    let span = chart
                        .trace
                        .as_ref()
                        .map_or(env.tool.edge(side.edge).t, |t| t.span);
                    search.search(chart, vec![[span, [0.; 2]]], budget);
                }
            }
        }
        Ok(search.out)
    }
}
