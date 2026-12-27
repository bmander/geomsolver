//! Where a contact leaves its face, found on the source's own edges.
//!
//! The lines a trace starts from are a grid, and a loop of trims thinner
//! than its pitch lies between them unseen: a stroke of a letter cut into
//! a face the contact runs over. Such a loop always has a side where the
//! contact reaches an edge of its face, and there the contact equation
//! restricted to that edge, h(u, t) = N(u)·w(u, t), is zero. These curves
//! are found by the signs of h at stations along every edge, whatever is
//! traced already. See lean/ContactLeaves.lean for what stations a given
//! distance apart can still miss.
use super::*;
use std::collections::BTreeMap;
use Generator::*;

/// Stations along an edge, in model units. A stroke of this width in a
/// contact of radius r hides s²/8r: half a micrometre at r = 2.5 mm.
const APART: f64 = 0.1;

/// Cells of time the sign of h is read over. h is a source normal's
/// product with a velocity, which turns no faster than the motion does.
const CELLS: usize = 96;

impl Envelope<'_> {
    /// Exposed starts on contacts leaving their face that no path follows.
    pub(super) fn leaves(&self, paths: &[Vec<Seam>]) -> Vec<Seam> {
        let mut known = BTreeMap::<_, Vec<[&Seam; 2]>>::new();
        for w in paths.iter().flat_map(|p| p.windows(2)) {
            if matches!(w[0].kind, SeamKind::Tangent | SeamKind::Smooth) {
                known.entry(pair(&w[0])).or_default().push([&w[0], &w[1]]);
            }
        }
        let times = (0..=CELLS).map(|k| self.span[0] + (self.span[1] - self.span[0]) * k as f64 / CELLS as f64);
        let twists = times.map(|t| Some((t, Twist::body(self.path.at(t).ok()?)))).collect::<Option<Vec<_>>>();
        let Some(twists) = twists else { return vec![] };
        let Some(core) = Core::new(self) else { return vec![] };
        let found = crate::util::par::indices(self.edges.len(), |i| self.leaves_on(i, &twists, &known, &core));
        found.into_iter().flatten().collect()
    }

    fn leaves_on(
        &self,
        i: usize,
        twists: &[(f64, Twist)],
        known: &BTreeMap<[Generator; 2], Vec<[&Seam; 2]>>,
        core: &Core,
    ) -> Vec<Seam> {
        let e = self.tool.edge(self.edges[i]);
        let (EdgeCurve::Curve(c), None) = (&e.curve, self.twins[i]) else { return vec![] };
        let [a, b] = e.t;
        let rough = (0..8).map(|k| a + (b - a) * k as f64 / 8.);
        let length = rough.map(|u| norm(sub(c.point(u + (b - a) / 8.), c.point(u)))).sum::<f64>();
        let n = (length / APART).ceil().max(2.) as usize;
        let faces = self.tool.edge_uses(self.edges[i]).iter().map(|s| s.face.index()).collect::<Vec<_>>();
        // A join smooth but for a little is traced as one of its two faces.
        let mut both = [Face(faces[0]), Face(faces[1])];
        both.sort();
        let seen = |p: &[Generator; 2], s: &Seam| known.get(p).is_some_and(|k| k.iter().any(|w| follows(*w, s)));
        let fresh = |s: &Seam| {
            !seen(&pair(s), s)
                && !seen(&both, s)
                && matches!(self.visible_join(*s), Ok(Some(_)))
                && !self.covered(s)
                && !core.holds(s.point)
        };
        let mut out = vec![];
        for u in [a, b] {
            for (j, other, t) in self.leaving(i, u, twists) {
                out.extend(self.past_corner(i, u, t, j, other).into_iter().filter(fresh));
            }
        }
        // The branches the last station showed, so that one start is given
        // for each run of stations that see the same one.
        let mut last: Vec<(usize, f64)> = vec![];
        for k in 0..n {
            let u = a + (b - a) * (k as f64 + 0.5) / n as f64;
            let mut here = vec![];
            for (j, other, t) in self.leaving(i, u, twists) {
                if self.pose(t).is_none_or(|m| core.covers(m.point(c.point(u)))) {
                    continue;
                }
                let Ok(Some(s)) = self.coedge_contact(i, u, t, j, other, None) else { continue };
                let t = s.sides[0].args[2];
                if !fresh(&s) {
                    continue;
                }
                let near = (twists[1].0 - twists[0].0) * 2.;
                if !last.iter().any(|l| l.0 == j && (l.1 - t).abs() < near) {
                    out.push(s);
                }
                here.push((j, t));
            }
            last = here;
        }
        out
    }

    /// The contact of edge i that comes past its end u near the time t, a
    /// little way on from there. One that turns back within the distance
    /// between two stations is only found from the corner it turns at.
    fn past_corner(&self, i: usize, u: f64, t: f64, j: usize, other: Option<usize>) -> Option<Seam> {
        let s = self.coedge_contact(i, u, t, j, other, None).ok()??;
        [1., -1., 0.1, -0.1].into_iter().find_map(|k| {
            let on = add(s.point, scale(s.tangent, k * APART));
            let q = self.coedge_contact(i, u, s.sides[0].args[2], j, other, Some(on)).ok()??;
            (norm(sub(q.point, on)) < 0.5 * k.abs() * APART).then_some(q)
        })
    }

    /// Whether a whole line across the sweep, every crossing of it found,
    /// has no surface at this start. The exposure test looks outward with
    /// one start a cell, which can miss a sheet that lies over it.
    fn covered(&self, s: &Seam) -> bool {
        const OFF: f64 = 1e-4;
        let Some(d) = normalised(add(s.sides[0].normal, s.sides[1].normal)) else { return true };
        let across = scale(cross(d, s.tangent), OFF);
        [across, scale(across, -1.)].into_iter().any(|a| {
            self.section(add(s.point, a), d).is_ok_and(|hits| {
                !hits.iter().any(|h| h.distance.abs() < 10. * OFF && dot(h.normal, d) > 0.)
            })
        })
    }

    /// Whether a contact runs along an edge the tool is hollow at. The other
    /// face there covers it, so that it is no trim, however near to the
    /// boundary it is.
    pub(super) fn in_hollow(&self, s: &Seam) -> bool {
        let ([Hit { generator: Edge(i), args: [u, ..], .. }, Hit { generator: Face(_), .. }]
        | [Hit { generator: Face(_), .. }, Hit { generator: Edge(i), args: [u, ..], .. }]) = s.sides
        else {
            return false;
        };
        let id = self.edges[i];
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else { return false };
        let (_, d) = c.d1(u);
        let sides = self.tool.edge_uses(id).iter().filter_map(|s| {
            let f = self.tool.face(s.face);
            let c = &f.loops[s.lp][s.at];
            let uv = c.pcurve.at(u, e, &f.surface, self.tool.vertices());
            let n = scale(f.surface.normal(uv)?, if f.reversed { -1. } else { 1. });
            Some((n, unit(scale(cross(n, d), if c.reversed { -1. } else { 1. }))))
        });
        let [(_, inward), (n, _)] = sides.collect::<Vec<_>>()[..] else { return false };
        dot(n, inward) > 1e-3
    }

    /// The faces of edge i whose contact passes station u, and about when.
    /// None on a concave edge, where the other face covers the contact. On
    /// a smooth one the contact goes on into the other face.
    fn leaving(&self, i: usize, u: f64, twists: &[(f64, Twist)]) -> Vec<(usize, Option<usize>, f64)> {
        let id = self.edges[i];
        let e = self.tool.edge(id);
        let EdgeCurve::Curve(c) = &e.curve else { return vec![] };
        let (p, d) = c.d1(u);
        let sides = self.tool.edge_uses(id).iter().filter_map(|s| {
            let f = self.tool.face(s.face);
            let c = &f.loops[s.lp][s.at];
            let uv = c.pcurve.at(u, e, &f.surface, self.tool.vertices());
            let n = scale(f.surface.normal(uv)?, if f.reversed { -1. } else { 1. });
            Some((s.face.index(), n, scale(cross(n, d), if c.reversed { -1. } else { 1. })))
        });
        let sides = sides.collect::<Vec<_>>();
        let [(j, m, inward), (k, n, _)] = sides[..] else { return vec![] };
        let smooth = dot(m, n) > 1. - 1e-9;
        if !smooth && dot(n, inward) > 0. {
            return vec![];
        }
        let one = [(j, m, Some(k)), (k, n, None)];
        let mut out = vec![];
        for (j, n, k) in &one[..if smooth { 1 } else { 2 }] {
            let mut before = None;
            for (t, w) in twists {
                let h = dot(*n, w.velocity(p));
                if let Some((s, g)) = before {
                    if g * h <= 0. && g != h {
                        out.push((*j, k.filter(|_| smooth), s + (t - s) * g / (g - h)));
                    }
                }
                before = Some((*t, h));
            }
        }
        out
    }
}

/// The inside of the source on a lattice, and the poses it is asked at.
struct Core<'a> {
    source: &'a crate::swept::member::Solid,
    low: V,
    size: [usize; 3],
    /// How far each cell's centre is inside at least, or zero.
    deep: Vec<f64>,
    back: Vec<Motion>,
}

/// How far inside a start is hidden, in model units.
const HELD: f64 = 1e-3;

/// A cell of the lattice, in model units.
const CELL: f64 = 2.;

impl<'a> Core<'a> {
    fn new(env: &'a Envelope) -> Option<Self> {
        let source = env.meshed()?;
        let (low, high) = env.tool.bounds();
        let size = [0, 1, 2].map(|k| ((high[k] - low[k]) / CELL).ceil().max(1.) as usize);
        let deep = crate::util::par::indices(size[0] * size[1] * size[2], |i| {
            let at = [i % size[0], i / size[0] % size[1], i / size[0] / size[1]];
            let p = [0, 1, 2].map(|k| low[k] + (at[k] as f64 + 0.5) * CELL);
            let (d, inside) = source.signed_near(p);
            if inside { (d - source.sag).max(0.) } else { 0. }
        });
        let n = 4 * env.slabs.len();
        let times = (0..=n).map(|k| env.span[0] + (env.span[1] - env.span[0]) * k as f64 / n as f64);
        let back = times.map(|t| Some(env.pose(t)?.inverse())).collect::<Option<_>>()?;
        Some(Self { source, low, size, deep, back })
    }

    /// The same found from the source itself, for what the lattice is too
    /// coarse to say and lines through p have missed a crossing of.
    fn holds(&self, p: V) -> bool {
        self.back.iter().any(|m| self.source.holds(m.point(p), HELD))
    }

    /// Whether p is inside the source at one of the poses, and so inside
    /// the sweep: nearer a centre than that is to the source's boundary.
    fn covers(&self, p: V) -> bool {
        self.back.iter().any(|m| {
            let q = m.point(p);
            let at = [0, 1, 2].map(|k| ((q[k] - self.low[k]) / CELL).floor());
            if (0..3).any(|k| at[k] < 0. || at[k] >= self.size[k] as f64) {
                return false;
            }
            let c = [0, 1, 2].map(|k| self.low[k] + (at[k] + 0.5) * CELL);
            let [i, j, k] = at.map(|x| x as usize);
            let d = sub(q, c);
            let r = self.deep[i + self.size[0] * (j + self.size[1] * k)];
            r > 0. && dot(d, d) < r * r
        })
    }
}

fn pair(s: &Seam) -> [Generator; 2] {
    let mut p = s.sides.map(|h| h.generator);
    p.sort();
    p
}

/// Whether s is a station of the curve these two neighbours are on.
fn follows([a, b]: [&Seam; 2], s: &Seam) -> bool {
    let d = sub(b.point, a.point);
    let l = norm(d);
    let q = (dot(sub(s.point, a.point), d) / (l * l).max(1e-300)).clamp(0., 1.);
    let [ta, tb, t] = [a, b, s].map(|s| s.sides[0].args[2]);
    norm(sub(s.point, add(a.point, scale(d, q)))) < 0.1 * l + 1e-3
        && (ta + (tb - ta) * q - t).abs() < 0.2 * (tb - ta).abs() + 1e-3
}
