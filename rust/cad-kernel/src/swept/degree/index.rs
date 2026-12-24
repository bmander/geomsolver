use super::*;
#[derive(Clone, Copy)]
pub(super) struct Seed {
    pub g: Generator,
    pub center: usize,
    pub lo: V,
    pub hi: V,
    bounds: Bounds,
}

#[derive(Clone, Copy)]
struct Bounds {
    lo: V,
    hi: V,
}
impl Bounds {
    fn new() -> Self {
        Self {
            lo: [f64::INFINITY; 3],
            hi: [f64::NEG_INFINITY; 3],
        }
    }
    fn add(&mut self, x: V) {
        for k in 0..3 {
            self.lo[k] = self.lo[k].min(x[k]);
            self.hi[k] = self.hi[k].max(x[k]);
        }
    }
    fn grow(&mut self, d: f64) {
        self.lo = self.lo.map(|x| x - d);
        self.hi = self.hi.map(|x| x + d)
    }
    // Intersect the slabs with the requested half-line. A negative
    // infinite start preserves the full line for ordinary sections.
    fn intersects(&self, l: Line, mut a: f64) -> bool {
        let mut b = f64::INFINITY;
        for k in 0..3 {
            if l.dir[k] == 0. {
                if !(self.lo[k]..=self.hi[k]).contains(&l.origin[k]) {
                    return false;
                }
                continue;
            }
            let parameter = |x: f64| {
                if l.inverse[k].is_finite() {
                    (x - l.origin[k]) * l.inverse[k]
                } else {
                    (x - l.origin[k]) / l.dir[k]
                }
            };
            let u = parameter(self.lo[k]);
            let v = parameter(self.hi[k]);
            a = a.max(u.min(v));
            b = b.min(u.max(v));
            if a > b {
                return false;
            }
        }
        true
    }
}

struct Node {
    bounds: Bounds,
    end: usize,
    first: usize,
    count: usize,
}
#[derive(Default)]
pub(super) struct Index {
    nodes: Vec<Node>,
    seeds: Vec<Seed>,
    // One record per source interval, shared by every time slab.
    pub first: Vec<(V, V, V)>,
    // Only active face slabs need the contact velocity and gradient.
    // Their position and partials are shared across time in first.
    pub contacts: Vec<(usize, V, V)>,
}
impl Index {
    pub fn visit<'a>(&'a self, line: Line, low: f64, mut f: impl FnMut(usize, &'a Seed)) {
        let mut i = 0;
        while let Some(n) = self.nodes.get(i) {
            if !n.bounds.intersects(line, low) {
                i = n.end;
                continue;
            }
            for (j, s) in self.seeds[n.first..n.first + n.count].iter().enumerate() {
                if s.bounds.intersects(line, low) {
                    f(n.first + j, s)
                }
            }
            i += 1;
        }
    }
    fn tree(&mut self, first: usize, count: usize) {
        let mut bounds = Bounds::new();
        for s in &self.seeds[first..first + count] {
            bounds.add(s.bounds.lo);
            bounds.add(s.bounds.hi)
        }
        let i = self.nodes.len();
        self.nodes.push(Node {
            bounds,
            end: i + 1,
            first,
            count,
        });
        if count > 8 {
            let d = sub(bounds.hi, bounds.lo);
            let k = (0..3).max_by(|&i, &j| d[i].total_cmp(&d[j])).unwrap();
            let center = |s: &Seed| s.bounds.lo[k] + s.bounds.hi[k];
            self.seeds[first..first + count]
                .select_nth_unstable_by(count / 2, |a, b| center(a).total_cmp(&center(b)));
            self.tree(first, count / 2);
            self.tree(first + count / 2, count - count / 2);
            self.nodes[i].count = 0;
            self.nodes[i].end = self.nodes.len();
        }
    }
    pub fn build(env: &Envelope, n: usize) -> Result<Self, KernelError> {
        let [a, b] = env.span;
        let poses = (0..=n)
            .map(|j| {
                let t = a + (b - a) * j as f64 / n as f64;
                env.path.at(t).map(|m| (t, m, Twist::body(m)))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let size = env.size;
        let mut index = Self::default();
        let mut builder = Builder {
            poses: &poses,
            seeds: &mut index.seeds,
            first: &mut index.first,
            contacts: &mut index.contacts,
            env,
            size,
        };
        for (i, f) in env.tool.faces().iter().enumerate() {
            let dom = &env.domains[i];
            let [u, v] = [0, 1].map(|k| {
                let mut values = vec![dom.lo[k]];
                values.extend(f.surface.breaks(k, [dom.lo[k], dom.hi[k]]));
                values.push(dom.hi[k]);
                values
            });
            for (axis, knots, other) in [(0, &u, &v), (1, &v, &u)] {
                for &t in knots.iter().skip(1).take(knots.len() - 2) {
                    for pair in other.windows(2) {
                        builder.knot(&f.surface, i, axis, t, pair[0], pair[1], 0);
                    }
                }
            }
            for x in u.windows(2) {
                for y in v.windows(2) {
                    builder.face(&f.surface, i, [x[0], y[0]], [x[1], y[1]], 0)
                }
            }
        }
        for (i, &id) in env.edges.iter().enumerate() {
            let e = env.tool.edge(id);
            if let EdgeCurve::Curve(c) = &e.curve {
                let mut breaks = vec![e.t[0]];
                breaks.extend(c.breaks(e.t));
                breaks.push(e.t[1]);
                for w in breaks.windows(2) {
                    builder.edge(env, c, i, w[0], w[1], 0)
                }
            }
        }
        index.tree(0, index.seeds.len());
        Ok(index)
    }
}
struct Builder<'a, 'tool> {
    poses: &'a [(f64, Motion, Twist)],
    seeds: &'a mut Vec<Seed>,
    first: &'a mut Vec<(V, V, V)>,
    contacts: &'a mut Vec<(usize, V, V)>,
    env: &'a Envelope<'tool>,
    size: f64,
}
impl Builder<'_, '_> {
    fn face(&mut self, s: &Surface, i: usize, l: Uv, h: Uv, depth: usize) {
        if l[0] >= h[0] || l[1] >= h[1] {
            return;
        }
        let mid = [0, 1].map(|k| 0.5 * (l[k] + h[k]));
        let sample = |uv| {
            let (p, u, v) = s.d1(uv);
            (p, normalised(cross(u, v)).unwrap_or([0.; 3]))
        };
        let samples = [l, [h[0], l[1]], [l[0], h[1]], h, mid].map(sample);
        let length = |a: usize, b: usize| {
            norm(sub(samples[a].0, samples[b].0)) * 15. / self.size
                + norm(sub(samples[a].1, samples[b].1)) * 3.
        };
        let width = [0, 1].map(|k| {
            let mut a = mid;
            let mut b = mid;
            a[k] = l[k];
            b[k] = h[k];
            let score = |s: (V, V)| {
                norm(sub(s.0, samples[4].0)) * 15. / self.size + norm(sub(s.1, samples[4].1)) * 3.
            };
            (score(sample(a)) + score(sample(b)))
                .max(length(0, 1 << k))
                .max(length(3, 3 ^ (1 << k)))
        });
        let k = usize::from(width[1] > width[0]);
        if depth < 15 && (width[k] > 1. || (0..4).any(|j| length(j, 4) > 1.5)) {
            let mut a = h;
            a[k] = mid[k];
            let mut b = l;
            b[k] = mid[k];
            self.face(s, i, l, a, depth + 1);
            self.face(s, i, b, h, depth + 1);
            return;
        }
        let center = self.first.len();
        self.first.push(s.d1(mid));
        for end in [false, true] {
            let (t, m, _) = self.poses[if end { self.poses.len() - 1 } else { 0 }];
            let mut bounds = Bounds::new();
            for (p, _) in samples {
                bounds.add(m.point(p))
            }
            bounds.grow(self.size * 0.002);
            self.seeds.push(Seed {
                center,
                g: if end {
                    Generator::End(i)
                } else {
                    Generator::Start(i)
                },
                lo: [l[0], l[1], t],
                hi: [h[0], h[1], t],
                bounds,
            });
        }
        // A rational second-order evaluator may round differently
        // from d1. Keep its own first three entries for face solves.
        let midpoint = solve::derivatives(s, mid).map(|jet| {
            let [p, a, b, ..] = jet;
            let i = self.first.len();
            self.first.push((p, a, b));
            (i, jet)
        });
        for (slab, w) in self.poses.windows(2).enumerate() {
            let mut pos = false;
            let mut neg = false;
            for (_, _, tw) in w {
                for (p, n) in samples {
                    let g = dot(n, tw.velocity(p));
                    pos |= g >= 0.;
                    neg |= g <= 0.;
                }
            }
            if pos && neg {
                let mut bounds = Bounds::new();
                for &(_, m, _) in w {
                    for (p, _) in samples {
                        bounds.add(m.point(p))
                    }
                }
                bounds.grow(self.size * 0.002);
                // The contact row does not depend on the probing line.
                // Reuse it only at the exact center of this space-time cell.
                let (t, m) = self.env.poses[slab];
                let center = midpoint
                    .and_then(|(spatial, jet)| {
                        let (_, _, _, vel, grad) = self.env.contact_at(jet, t, m)?;
                        let id = self.contacts.len();
                        self.contacts.push((spatial, vel, grad));
                        Some(id)
                    })
                    .unwrap_or(usize::MAX);
                self.seeds.push(Seed {
                    center,
                    g: Generator::Face(i),
                    lo: [l[0], l[1], w[0].0],
                    hi: [h[0], h[1], w[1].0],
                    bounds,
                });
            }
        }
    }

    // A repeated knot can carry a crease inside a single source face.
    fn knot(&mut self, s: &Surface, i: usize, k: usize, t: f64, l: f64, h: f64, depth: usize) {
        if l >= h {
            return;
        }
        let mid = 0.5 * (l + h);
        let points = [l, mid, h].map(|u| {
            let at = |x| if k == 0 { [x, u] } else { [u, x] };
            let a = s.normal(at(t.next_down())).unwrap_or([0.; 3]);
            let b = s.normal(at(t.next_up())).unwrap_or([0.; 3]);
            (s.point(at(t)), a, b)
        });
        if points.iter().all(|&(_, a, b)| norm(sub(a, b)) < 1e-9) {
            return;
        }
        if depth < 10
            && (norm(sub(points[0].0, points[2].0)) > self.size / 20.
                || norm(sub(points[0].1, points[2].1)) > 0.2)
        {
            self.knot(s, i, k, t, l, mid, depth + 1);
            self.knot(s, i, k, t, mid, h, depth + 1);
            return;
        }
        // The fixed knot leaves one free source parameter, as on an edge.
        let center = self.first.len();
        self.first
            .push(s.d1(if k == 0 { [t, mid] } else { [mid, t] }));
        for w in self.poses.windows(2) {
            let mut bounds = Bounds::new();
            for &(_, m, _) in w {
                for (p, _, _) in points {
                    bounds.add(m.point(p))
                }
            }
            bounds.grow(self.size * 0.003);
            self.seeds.push(Seed {
                center,
                g: Generator::Knot(i, k, t.to_bits()),
                lo: [l, 0., w[0].0],
                hi: [h, 0., w[1].0],
                bounds,
            });
        }
    }

    fn edge(
        &mut self,
        env: &Envelope,
        c: &crate::geom::Curve,
        i: usize,
        l: f64,
        h: f64,
        depth: usize,
    ) {
        if l >= h {
            return;
        }
        let mid = 0.5 * (l + h);
        let q = [l, mid, h].map(|u| c.d1(u));
        if depth < 8
            && (norm(sub(q[0].0, q[2].0)) > self.size / 18.
                || norm(sub(unit(q[0].1), unit(q[1].1))) > 0.18
                || norm(sub(unit(q[2].1), unit(q[1].1))) > 0.18)
        {
            self.edge(env, c, i, l, mid, depth + 1);
            self.edge(env, c, i, mid, h, depth + 1);
            return;
        }
        let ns = [l, mid, h].map(|u| {
            let id = env.edges[i];
            let mut ns = [[0.; 3]; 2];
            for side in env.tool.edge_uses(id) {
                let f = env.tool.face(side.face);
                let co = &f.loops[side.lp][side.at];
                let uv = co
                    .pcurve
                    .at(u, env.tool.edge(id), &f.surface, env.tool.vertices());
                ns[usize::from(co.reversed)] = scale(
                    f.surface.normal(uv).unwrap_or([0.; 3]),
                    if f.reversed { -1. } else { 1. },
                );
            }
            ns
        });
        let center = self.first.len();
        self.first.push((q[1].0, q[1].1, [0.; 3]));
        for w in self.poses.windows(2) {
            let mut pos = false;
            let mut neg = false;
            for (_, _, tw) in w {
                for k in 0..3 {
                    let vel = tw.velocity(q[k].0);
                    for normal in ns[k] {
                        let g = dot(normal, vel);
                        pos |= g > 0.;
                        neg |= g <= 0.;
                    }
                }
            }
            if pos && neg {
                let mut bounds = Bounds::new();
                for &(_, m, _) in w {
                    for (p, _) in q {
                        bounds.add(m.point(p))
                    }
                }
                bounds.grow(self.size * 0.001);
                self.seeds.push(Seed {
                    center,
                    g: Generator::Edge(i),
                    lo: [l, 0., w[0].0],
                    hi: [h, 0., w[1].0],
                    bounds,
                });
            }
        }
    }
}

impl Seed {
    // Local continuation uses the source domain, independent of the
    // subdivision that was used to find the original root.
    pub(super) fn local(env: &Envelope, g: Generator) -> Option<Self> {
        use Generator::*;
        let [mut a, mut b] = env.span;
        let (l, h) = match g {
            Edge(i) => {
                let [l, h] = env.tool.edge(*env.edges.get(i)?).t;
                ([l, 0.], [h, 0.])
            }
            Knot(i, k, _) if k < 2 => {
                let d = env.domains.get(i)?;
                ([d.lo[1 - k], 0.], [d.hi[1 - k], 0.])
            }
            Start(i) | End(i) | Face(i) => {
                if matches!(g, Start(_)) {
                    b = a
                }
                if matches!(g, End(_)) {
                    a = b
                }
                let d = env.domains.get(i)?;
                (d.lo, d.hi)
            }
            _ => return None,
        };
        Some(Self {
            g,
            center: usize::MAX,
            lo: [l[0], l[1], a],
            hi: [h[0], h[1], b],
            bounds: Bounds::new(),
        })
    }
}

impl Seed {
    pub(super) fn at(g: Generator, domain: [[f64; 2]; 3]) -> Self {
        Self {
            g,
            lo: domain.map(|x| x[0]),
            hi: domain.map(|x| x[1]),
            center: usize::MAX,
            bounds: Bounds::new(),
        }
    }
}
