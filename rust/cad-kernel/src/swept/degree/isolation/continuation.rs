//! Continue the preconditioned equation through a parameter limit.
//! For an origin displacement p, the unique extension solves
//! w = T(clamp(w)) + A p. Only w in the parameter box is a root.
//! A crossing is an implicit graph obtained by fixing one component
//! of w and eliminating one component of p.
use super::*;

#[path = "singular.rs"]
mod singular;
pub use singular::{BoundaryEvent, EventBox, ProjectionTest};

#[path = "events.rs"]
mod events;
pub use events::{
    RunCut, RunEnd, SectionAtlas, SectionRow, SectionRun, SectionStrip, StripLink, StripSeam,
};

type Matrix = [I3; 3];

/// A parameter boundary of a continued support. The origin coordinate
/// named by axis is a function of the other two coordinates. A crossing
/// only describes this inequality. Other bounds may still clip it.
#[derive(Debug, Clone, Copy)]
pub struct Crossing {
    pub parameter: usize,
    pub upper: bool,
    pub axis: usize,
    pub increasing: bool,
    /// Enclosure of the crossing coordinate, possibly outside this leaf.
    pub position: Span,
}

/// A unique continued solution, subject to the support's enclosure
/// assumptions. It may leave and reenter the parameter domain.
#[derive(Clone, Debug)]
pub struct BoundaryBranch {
    cell: SearchBox,
    origin: V,
    base: I3,
    slope: Matrix,
    inverse: [V; 3],
    error: Matrix,
    n: usize,
    active: [u8; 3],
    pivot: [Option<usize>; 3],
}

fn magnitude(v: Iv) -> f64 {
    v.lo().abs().max(v.hi().abs())
}
// Find positive scales z with |E| z < z. With a pivot, also
// dominate the response of the eliminated row in every other row.
// Only outward interval inequalities authorize a certificate.
fn contracts(e: Matrix, pivot: Option<(usize, I3)>) -> bool {
    let mut m = e.map(|row| row.map(|v| Iv::point(magnitude(v))));
    if let Some((i, a)) = pivot {
        if a[i].has_zero() {
            return false;
        }
        for j in 0..3 {
            if i != j {
                let ratio = Iv::point(magnitude(a[j] / a[i]));
                m[j] = add3(m[j], scale3(m[i], ratio));
            }
        }
    }
    let mut z = [1.; 3];
    for _ in 0..16 {
        let r = m.map(|row| dot3(row, c3(z)).hi());
        if r.iter().any(|v| !v.is_finite()) {
            return false;
        }
        if (0..3).all(|i| r[i] < z[i]) {
            return true;
        }
        z = r.map(|v| 1. + v);
    }
    false
}

impl BoundaryBranch {
    pub fn support(&self) -> SearchBox {
        self.cell
    }

    /// Every potentially active parameter bound has a certified graph.
    pub fn graphed(&self) -> bool {
        self.cell.axes()[..self.n]
            .iter()
            .all(|&i| self.active[i] == 0 || self.pivot[i].is_some())
    }

    // All arrays use the public (u,v,t) order. An unused coordinate
    // is held fixed and contributes zero to the bounds.
    fn bend(&self, b: I3) -> I3 {
        let d = std::array::from_fn(|i| {
            let [l, h] = self.cell.args[i];
            let mid = 0.5 * (l + h);
            Iv::new(b[i].lo().clamp(l, h), b[i].hi().clamp(l, h)) - Iv::point(mid)
        });
        self.error.map(|r| dot3(r, d))
    }
    fn translated(&self, o: I3) -> I3 {
        let p = sub3(o, c3(self.origin));
        add3(self.base, self.slope.map(|r| dot3(r, p)))
    }
    fn enclosure(&self, o: I3) -> I3 {
        let base = self.translated(o);
        let mut b = self.cell.args.map(iv);
        for _ in 0..3 {
            b = add3(base, self.bend(b));
        }
        b
    }
    /// Enclose each certified boundary graph at the specified
    /// transverse coordinates. The input on the solved axis is ignored.
    pub fn crossings(&self, point: V) -> Vec<Crossing> {
        self.trace(point, None, 0)
    }

    // Recenter the same mean-value enclosure at the current clamped
    // interval. Changing Y here would change the continued branch.
    fn recenter(&self, sys: &Equations, b: I3, offset: I3) -> Option<I3> {
        let clipped: I3 = std::array::from_fn(|i| {
            let [l, h] = self.cell.args[i];
            Iv::new(b[i].lo().clamp(l, h), b[i].hi().clamp(l, h))
        });
        let center = clipped.map(Iv::mid);
        let (f, _) = sys.read(center.map(|v| [v, v]))?;
        let delta = sub3(clipped, c3(center));
        Some(std::array::from_fn(|i| {
            let step = (0..self.n).fold(Iv::point(0.), |q, l| q + f[l].times(self.inverse[i][l]));
            Iv::point(center[i]) - step + dot3(self.error[i], delta) + offset[i]
        }))
    }

    fn trace(&self, point: V, sys: Option<&Equations>, steps: usize) -> Vec<Crossing> {
        if !point.iter().all(|x| x.is_finite()) {
            return Vec::new();
        }
        self.trace_interval(c3(point), sys, steps)
    }

    fn trace_interval(&self, point: I3, sys: Option<&Equations>, steps: usize) -> Vec<Crossing> {
        if !point.iter().all(|x| x.0.is_some()) {
            return Vec::new();
        }
        let mut result = Vec::new();
        for &i in &self.cell.axes()[..self.n] {
            let Some(axis) = self.pivot[i] else { continue };
            let mut o = point;
            o[axis] = Iv::point(self.origin[axis]);
            let base = self.translated(o);
            let a = self.slope.map(|r| r[axis]);
            for side in 0..2 {
                if self.active[i] & (1 << side) == 0 {
                    continue;
                }
                let edge = Iv::point(self.cell.args[i][side]);
                let mut b = self.cell.args.map(iv);
                let mut t = Iv::ANY;
                for _ in 0..4 {
                    b[i] = edge;
                    let v = add3(base, self.bend(b));
                    t = (edge - v[i]) / a[i];
                    b = add3(v, scale3(a, t));
                }
                if let Some(sys) = sys {
                    let offset = self.slope.map(|r| dot3(r, sub3(o, c3(self.origin))));
                    for _ in 0..steps {
                        b[i] = edge;
                        let Some(v) = self.recenter(sys, b, offset) else {
                            break;
                        };
                        let next = (edge - v[i]) / a[i];
                        let lo = t.lo().max(next.lo());
                        let hi = t.hi().min(next.hi());
                        if lo > hi {
                            t = Iv::ANY;
                            break;
                        }
                        t = Iv::new(lo, hi);
                        b = add3(v, scale3(a, t));
                    }
                }
                let value = Iv::point(self.origin[axis]) + t;
                result.push(Crossing {
                    parameter: i,
                    upper: side == 1,
                    axis,
                    increasing: a[i].lo() > 0.,
                    position: [value.lo(), value.hi()],
                });
            }
        }
        result
    }
    // If an interval straddles a side, compare the origin with the
    // crossing graph instead. Strict comparisons keep ties pending.
    fn read(&self, o: V, report: &mut SectionReport) {
        let v = self.enclosure(c3(o));
        if self.decide(v, report) {
            return;
        }
        let cuts = self.crossings(o);
        let mut known = true;
        for &i in &self.cell.axes()[..self.n] {
            for upper in [false, true] {
                if if upper {
                    v[i].hi() < self.cell.args[i][1]
                } else {
                    v[i].lo() > self.cell.args[i][0]
                } {
                    continue;
                }
                let Some(c) = cuts.iter().find(|c| c.parameter == i && c.upper == upper) else {
                    known = false;
                    continue;
                };
                let above = if o[c.axis] > c.position[1] {
                    true
                } else if o[c.axis] < c.position[0] {
                    false
                } else {
                    known = false;
                    continue;
                };
                if (above == c.increasing) == upper {
                    return;
                }
            }
        }
        if known {
            let within = std::array::from_fn(|i| {
                [
                    self.cell.args[i][0].max(v[i].lo()),
                    self.cell.args[i][1].min(v[i].hi()),
                ]
            });
            report.roots.push(RootBox {
                unique: self.cell,
                within,
                hit: None,
            });
        } else {
            report.unresolved.push(self.cell);
        }
    }

    fn decide(&self, v: I3, report: &mut SectionReport) -> bool {
        let axes = self.cell.axes();
        if axes[..self.n]
            .iter()
            .any(|&i| v[i].hi() < self.cell.args[i][0] || v[i].lo() > self.cell.args[i][1])
        {
            return true;
        }
        if axes[..self.n]
            .iter()
            .all(|&i| v[i].lo() > self.cell.args[i][0] && v[i].hi() < self.cell.args[i][1])
        {
            report.roots.push(RootBox {
                unique: self.cell,
                within: v.map(|x| [x.lo(), x.hi()]),
                hit: None,
            });
            return true;
        }
        false
    }
}

impl Equations<'_, '_, '_> {
    fn continuation<const N: usize>(&self, lo: V, hi: V) -> Option<BoundaryBranch> {
        let axes = self.cell.axes();
        let x = std::array::from_fn(|i| self.cell.args[axes[i]]);
        let (m, _) = isolate::about::<N>(&x);
        let (range, j) = self.over(&x);
        if N == 3 && !range[2].has_zero() {
            return None;
        }
        let (y, k) = isolate::image(m, [Iv::point(0.); N], self.value(m), j).ok()?;
        let mut b = BoundaryBranch {
            cell: self.cell,
            origin: lo,
            base: c3(self.cell.args.map(|[l, _]| l)),
            slope: [zero(); 3],
            inverse: [[0.; 3]; 3],
            error: [zero(); 3],
            n: N,
            active: [0; 3],
            pivot: [None; 3],
        };
        for i in 0..N {
            let row = axes[i];
            b.base[row] = k[i];
            b.inverse[row][..N].copy_from_slice(&y[i]);
            for l in 0..N {
                let unit = if i == l { 1. } else { 0. };
                b.error[row][axes[l]] =
                    (0..N).fold(Iv::point(unit), |v, c| v - j[c][l].times(y[i][c]));
            }
            b.slope[row] = std::array::from_fn(|axis| {
                let mut unit = zero();
                unit[axis] = Iv::point(1.);
                let [s, t] = self.line.project(unit);
                s.times(y[i][0]) + t.times(y[i][1])
            });
        }
        if !contracts(b.error, None) {
            return None;
        }
        let v = b.enclosure(std::array::from_fn(|i| Iv::new(lo[i], hi[i])));
        for &i in &axes[..N] {
            let [l, h] = self.cell.args[i];
            b.active[i] = u8::from(v[i].lo() <= l) | (u8::from(v[i].hi() >= h) << 1);
            if b.active[i] != 0 {
                b.pivot[i] = (0..3)
                    .filter(|&a| {
                        lo[a] < hi[a] && contracts(b.error, Some((i, b.slope.map(|r| r[a]))))
                    })
                    .max_by(|&a, &c| magnitude(b.slope[i][a]).total_cmp(&magnitude(b.slope[i][c])));
            }
        }
        Some(b)
    }
}

/// An adaptive cover with regular pending boxes continued analytically.
/// A node's remaining unresolved boxes exclude its conditional branches.
/// Use at() for a conservative result at an individual origin.
pub struct BoundaryCover<'s, 'e, 'a> {
    tree: RegionCover<'s, 'e, 'a>,
    branches: Vec<Vec<BoundaryBranch>>,
}

impl<'s, 'e, 'a> RegionCover<'s, 'e, 'a> {
    /// Spend up to limit additional box tests on continuation.
    /// Failed contractions and unvisited boxes remain unresolved.
    pub fn continue_boundaries(mut self, limit: usize) -> BoundaryCover<'s, 'e, 'a> {
        let poses = Default::default();
        let end = self.tested.saturating_add(limit);
        let branches = (0..self.nodes.len())
            .map(|id| self.continue_node(id, &poses, end))
            .collect();
        BoundaryCover {
            tree: self,
            branches,
        }
    }
    fn continue_node(&mut self, id: usize, poses: &PoseCache, end: usize) -> Vec<BoundaryBranch> {
        let node = &mut self.nodes[id];
        let mut charts = Vec::new();
        let proj = Query::new(c3(node.lo), self.dir, None, &[]).projection;
        let skip = if id == 0 {
            self.index.deferred.len()
        } else {
            0
        };
        let mut report = SectionReport::default();
        for (n, cell) in std::mem::take(&mut node.unresolved).into_iter().enumerate() {
            if n >= skip && self.tested < end {
                self.tested += 1;
                node.tested += 1;
                let sys = Equations {
                    index: self.index,
                    line: &proj,
                    cell,
                    shared: true,
                    poses,
                };
                let chart = if cell.on_sheet || matches!(cell.generator, Face(_)) {
                    sys.continuation::<3>(node.lo, node.hi)
                } else {
                    sys.continuation::<2>(node.lo, node.hi)
                };
                if let Some(b) = chart {
                    let v = b.enclosure(std::array::from_fn(|i| Iv::new(node.lo[i], node.hi[i])));
                    if !b.decide(v, &mut report) {
                        charts.push(b);
                    }
                    continue;
                }
            }
            report.unresolved.push(cell);
        }
        node.unresolved = report.unresolved;
        node.roots.extend(report.roots);
        charts
    }
}

impl BoundaryCover<'_, '_, '_> {
    /// Subdivide only unresolved boxes and conditional branches lacking
    /// a crossing graph. A solved branch stays on its ancestor, so a
    /// descendant's branch list alone no longer describes the whole path.
    /// The limit counts additional subdivision and continuation tests.
    pub fn refine_events(&mut self, levels: usize, limit: usize) -> Result<(), KernelError> {
        let tree = &mut self.tree;
        let end = tree.tested.saturating_add(limit);
        let poses = Default::default();
        let mut start = 0;
        for _ in 0..levels {
            let stop = tree.nodes.len();
            if start == stop || tree.tested >= end {
                break;
            }
            for id in start..stop {
                let node = &tree.nodes[id];
                if node.split.is_some() {
                    continue;
                }
                let skip = if id == 0 {
                    tree.index.deferred.len()
                } else {
                    0
                };
                let mut pending = node.unresolved[skip..].to_vec();
                pending.extend(
                    self.branches[id]
                        .iter()
                        .filter(|b| !b.graphed())
                        .map(|b| b.cell),
                );
                if pending.is_empty() || pending.len() > (end - tree.tested) / 2 {
                    continue;
                }
                let Some(cut) = node.bisect(tree.dir) else {
                    continue;
                };
                let children = tree.index.children(
                    (node.lo, node.hi, tree.dir),
                    cut,
                    &pending,
                    &poses,
                    &mut tree.tested,
                    end,
                )?;
                let left = tree.nodes.len();
                tree.nodes[id].unresolved.truncate(skip);
                tree.nodes[id].split = Some((cut.0, left));
                self.branches[id].retain(BoundaryBranch::graphed);
                tree.nodes.extend(children);
                for child in left..left + 2 {
                    self.branches.push(tree.continue_node(child, &poses, end));
                }
            }
            start = stop;
        }
        Ok(())
    }

    pub fn nodes(&self) -> &[RegionNode] {
        self.tree.nodes()
    }
    pub fn branches(&self, id: usize) -> &[BoundaryBranch] {
        &self.branches[id]
    }
    pub fn tested(&self) -> usize {
        self.tree.tested()
    }
    /// Tighten crossing coordinates with up to steps new evaluations
    /// per graph. The specified point selects the transverse coordinates.
    pub fn trace(
        &self,
        node: usize,
        branch: usize,
        point: V,
        steps: usize,
    ) -> Option<Vec<Crossing>> {
        let b = self.branches.get(node)?.get(branch)?;
        let proj = Query::new(c3(b.origin), self.tree.dir, None, &[]).projection;
        let poses = Default::default();
        let sys = Equations {
            index: self.tree.index,
            line: &proj,
            cell: b.cell,
            shared: true,
            poses: &poses,
        };
        Some(b.trace(point, Some(&sys), steps))
    }
    pub fn at(&self, origin: V) -> Option<SectionReport> {
        self.tree.read(origin, |id, result| {
            for b in &self.branches[id] {
                b.read(origin, result);
            }
        })
    }
    pub fn refine_at(&self, origin: V, limit: usize) -> Option<SectionReport> {
        self.tree.finish(origin, self.at(origin)?, limit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    fn slide() -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]],
            [0.; 3],
        )
        .unwrap()
    }

    #[test]
    fn oblique_sphere_contact_enters_at_the_start_cap() {
        let ball = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = slide();
        let env = Envelope::new(&ball, &path, [0., 1.], 8).unwrap();
        let index = env.section_index(8).unwrap();
        let poses = Default::default();
        let u = std::f64::consts::FRAC_PI_2;
        let sign = ball.faces()[0].surface.point([u, 0.])[1].signum();
        // x = 3t at contact. The oblique line has x = origin_x + y/10.
        let start = |z: f64| -0.1 * sign * (1. - z * z).sqrt();
        let lo = [start(0.21) - 0.01, 0., 0.2];
        let hi = [start(0.21) + 0.01, 0., 0.22];
        let proj = Query::new(c3(lo), [0.1, 1., 0.], None, &[]).projection;
        let sys = Equations {
            index: &index,
            line: &proj,
            poses: &poses,
            shared: true,
            cell: SearchBox {
                generator: Face(0),
                on_sheet: false,
                args: [[u - 0.005, u + 0.005], [0.19, 0.24], [0., 0.01]],
            },
        };
        let b = sys.continuation::<3>(lo, hi).unwrap();
        assert!(b.graphed());
        for z in [0.2, 0.21, 0.22] {
            let edge = start(z);
            let trace = b.crossings([0., 0., z]);
            let cut = trace.iter().find(|t| t.parameter == 2 && !t.upper).unwrap();
            assert_eq!(cut.axis, 0);
            assert!(cut.increasing);
            assert!(
                cut.position[0] <= edge && edge <= cut.position[1],
                "{cut:?} expected {edge}"
            );
            assert!(cut.position[1] - cut.position[0] < 0.002);
            let precise = b.trace([0., 0., z], Some(&sys), 10);
            let [l, h] = precise
                .iter()
                .find(|t| t.parameter == 2 && !t.upper)
                .unwrap()
                .position;
            assert!(
                l <= edge && edge <= h && h - l < 1e-10,
                "[{l},{h}] expected {edge}"
            );
            for step in [-0.005, 0., 0.005] {
                let mut r = SectionReport::default();
                let solved = b.decide(b.enclosure(c3([edge + step, 0., z])), &mut r);
                assert_eq!(solved, step != 0.);
                assert_eq!(r.roots.len(), usize::from(step > 0.));
                if let Some(root) = r.roots.first() {
                    let [l, h] = root.within[2];
                    assert!((l..=h).contains(&(step / 3.)));
                }
            }
        }
    }

    #[test]
    fn singular_and_budget_stops_do_not_become_graphs() {
        let mut e = [zero(); 3];
        e[0][0] = Iv::point(1.);
        assert!(!contracts(e, None));
        e[0][0] = Iv::point(0.5);
        assert!(contracts(e, None));
        assert!(!contracts(e, Some((0, zero()))));
        let ball = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = slide();
        let env = Envelope::new(&ball, &path, [0., 1.], 8).unwrap();
        let index = env.section_index(8).unwrap();
        let lo = [-0.01, 0., 0.2];
        let hi = [0.01, 0., 0.22];
        let dir = [0., 1., 0.];
        let tree = index.isolate_adaptive(lo, hi, dir, 2, 5000).unwrap();
        let old = tree.at(lo).unwrap();
        assert!(!old.unresolved.is_empty());
        let before = tree.tested();
        let unchanged = tree.continue_boundaries(0);
        assert_eq!(unchanged.tested(), before);
        assert_eq!(
            unchanged.at(lo).unwrap().unresolved.len(),
            old.unresolved.len()
        );
        let follow = index
            .isolate_adaptive(lo, hi, dir, 2, 5000)
            .unwrap()
            .continue_boundaries(500);
        assert!(follow
            .nodes()
            .iter()
            .enumerate()
            .any(|(i, _)| !follow.branches(i).is_empty()));
        assert!(follow.at([2., 0., 0.2]).is_none());
        for o in [lo, hi] {
            let q = follow.refine_at(o, 5000).unwrap();
            let single = index.isolate(o, dir, 5000).unwrap();
            assert!(
                q.unresolved.is_empty() && single.unresolved.is_empty(),
                "{o:?} {:?} vs {:?}",
                q.unresolved,
                single.unresolved
            );
            assert_eq!(single.roots.len(), q.roots.len());
        }
        let on = follow.at([0., 0., 0.21]).unwrap();
        assert!(on.unresolved.iter().any(|c| c.generator == Face(0)));
    }
}
