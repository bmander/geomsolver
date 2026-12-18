//! One moving line origin, all other coordinates fixed. A conditional
//! root survives between its last entry and first exit. Preserve ties,
//! singularities and failed proofs explicitly rather than sampling them.
use super::*;
#[path = "atlas.rs"]
mod atlas;
pub use atlas::{SectionAtlas, SectionStrip, StripLink, StripSeam};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunCut {
    /// An origin region boundary (including either end of the row).
    Region,
    /// An internal search split of one smooth source rectangle.
    Split { parameter: usize, upper: bool },
    /// End of the source domain, motion interval or smooth knot span.
    /// This may still be clipped by the original source trims.
    Support { parameter: usize, upper: bool },
}

#[derive(Debug, Clone, Copy)]
pub struct RunEnd {
    /// Closed interval enclosing the selected origin coordinate.
    pub position: Span,
    pub cut: RunCut,
    /// Parameter enclosure of the root at this event.
    pub within: Box3,
    /// Index of the adjacent run in this row, when proved.
    pub neighbor: Option<usize>,
}

/// A single support root over a closed interval. Its exact lower
/// and upper endpoints are enclosed by `ends[0]` and `ends[1]`.
#[derive(Debug)]
pub struct SectionRun {
    pub support: SearchBox,
    pub ends: [RunEnd; 2],
}

#[derive(Debug, Default)]
pub struct SectionRow {
    pub runs: Vec<SectionRun>,
    /// Additional subdivision and continuation tests on this row.
    pub tested: usize,
    /// Origin ranges and supports for which runs may be missing.
    pub unresolved: Vec<(Span, SearchBox)>,
}

fn region(position: f64, within: Box3) -> RunEnd {
    RunEnd {
        position: [position; 2],
        cut: RunCut::Region,
        within,
        neighbor: None,
    }
}

fn contains(cell: SearchBox, inner: Box3) -> bool {
    cell.args
        .iter()
        .zip(inner)
        .all(|(&[l, h], [a, b])| l <= a && b <= h)
}

// Identify a shared origin endpoint by uniqueness in the larger box.
// At a parameter split use uniqueness of the *crossing* in that box,
// since the origin coordinate itself is then an unknown. Never use
// overlap of two enclosures as evidence of identity.
fn adjacent(left: &SectionRun, right: &SectionRun) -> bool {
    let (a, b) = (left.ends[1], right.ends[0]);
    let (x, y) = (left.support, right.support);
    if x.generator != y.generator
        || x.on_sheet != y.on_sheet
        || a.position[1] < b.position[0]
        || b.position[1] < a.position[0]
    {
        return false;
    }
    match (a.cut, b.cut) {
        (RunCut::Region, RunCut::Region) if a.position == b.position => {}
        (
            RunCut::Split {
                parameter: i,
                upper: u,
            },
            RunCut::Split {
                parameter: j,
                upper: v,
            },
        ) if i == j && u != v && x.args[i][u as usize] == y.args[j][v as usize] => {}
        _ => return false,
    }
    contains(x, b.within) || contains(y, a.within)
}

impl SectionRow {
    fn link(&mut self) {
        for r in &mut self.runs {
            for e in &mut r.ends {
                e.neighbor = None;
            }
        }
        // Index by exact origin plane or exact search cut. The two
        // parameter sides of a join necessarily face opposite ways.
        let key = |run: &SectionRun, end: RunEnd| {
            let (i, v) = match end.cut {
                RunCut::Region => (3, end.position[0]),
                RunCut::Split { parameter, upper } => {
                    (parameter, run.support.args[parameter][upper as usize])
                }
                RunCut::Support { .. } => return None,
            };
            Some((run.support.generator, i, limit_bits(v)))
        };
        let mut starts = BTreeMap::<_, Vec<usize>>::new();
        for (i, r) in self.runs.iter().enumerate() {
            if let Some(k) = key(r, r.ends[0]) {
                starts.entry(k).or_default().push(i);
            }
        }
        let mut pairs = Vec::new();
        let mut degree = vec![[0usize; 2]; self.runs.len()];
        for (i, r) in self.runs.iter().enumerate() {
            let Some(ids) = key(r, r.ends[1]).and_then(|k| starts.get(&k)) else {
                continue;
            };
            for &j in ids {
                if adjacent(r, &self.runs[j]) {
                    degree[i][1] += 1;
                    degree[j][0] += 1;
                    pairs.push((i, j));
                }
            }
        }
        for (i, j) in pairs {
            if degree[i][1] == 1 && degree[j][0] == 1 {
                self.runs[i].ends[1].neighbor = Some(j);
                self.runs[j].ends[0].neighbor = Some(i);
            }
        }
    }
}

impl BoundaryBranch {
    // Err means we cannot yet tell. Ok(None) proves absence.
    fn clip_row(
        &self,
        sys: &Equations,
        point: V,
        axis: usize,
        span: Span,
        steps: usize,
    ) -> Result<Option<SectionRun>, ()> {
        self.clip_strip(sys, c3(point), axis, span, steps)
    }

    fn clip_strip(
        &self,
        sys: &Equations,
        point: I3,
        axis: usize,
        span: Span,
        steps: usize,
    ) -> Result<Option<SectionRun>, ()> {
        let mut o = point;
        o[axis] = iv(span);
        let v = self.enclosure(o);
        let cell = self.cell;
        let axes = cell.axes();
        let mut row = self.clone();
        row.active = [0; 3];
        row.pivot = [None; 3];
        for &i in &axes[..self.n] {
            let [l, h] = cell.args[i];
            if v[i].hi() < l || v[i].lo() > h {
                return Ok(None);
            }
            row.active[i] = u8::from(v[i].lo() <= l) | (u8::from(v[i].hi() >= h) << 1);
            if row.active[i] != 0 {
                if self.pivot[i] != Some(axis)
                    && !contracts(self.error, Some((i, self.slope.map(|r| r[axis]))))
                {
                    return Err(());
                }
                row.pivot[i] = Some(axis);
            }
        }
        let mut ends = span.map(|p| region(p, cell.args));
        let mut tied = [false; 2];
        for c in row.trace_interval(point, Some(sys), steps) {
            let i = c.parameter;
            let val = cell.args[i][c.upper as usize];
            let cut = if sys
                .index
                .source_limits
                .contains(&(cell.generator, i, limit_bits(val)))
            {
                RunCut::Support {
                    parameter: i,
                    upper: c.upper,
                }
            } else {
                RunCut::Split {
                    parameter: i,
                    upper: c.upper,
                }
            };
            let side = usize::from(c.increasing == c.upper);
            let current = &mut ends[side];
            let [a, b] = c.position;
            let [l, h] = current.position;
            if (side == 0 && a > h) || (side == 1 && b < l) {
                current.position = c.position;
                current.cut = cut;
                tied[side] = false;
            } else if a <= h && b >= l {
                // Retain the interval maximum/minimum of tied candidates.
                current.position = if side == 0 {
                    [a.max(l), b.max(h)]
                } else {
                    [a.min(l), b.min(h)]
                };
                tied[side] = true;
            }
        }
        if ends[0].position[0] > ends[1].position[1] {
            return Ok(None);
        }
        if tied[0] || tied[1] || ends[0].position[1] >= ends[1].position[0] {
            return Err(());
        }
        for end in &mut ends {
            o[axis] = iv(end.position);
            let enclosure = self.enclosure(o);
            for &i in &axes[..self.n] {
                let [l, h] = cell.args[i];
                let a = l.max(enclosure[i].lo());
                let b = h.min(enclosure[i].hi());
                if a > b {
                    return Err(());
                }
                end.within[i] = [a, b];
            }
            if let RunCut::Split { parameter, upper } | RunCut::Support { parameter, upper } =
                end.cut
            {
                let val = cell.args[parameter][upper as usize];
                end.within[parameter] = [val; 2];
            }
        }
        Ok(Some(SectionRun {
            support: cell,
            ends,
        }))
    }
}

impl Equations<'_, '_, '_> {
    // Existence is already proved. Intersect the witness with its
    // Krawczyk image at the shared origin, without changing the domain
    // on which uniqueness was proved.
    pub(in crate::swept::degree::isolation) fn tighten<const N: usize>(&self, within: &mut Box3) {
        let axes = self.cell.axes();
        let x = std::array::from_fn(|i| within[axes[i]]);
        let Ok(Some(k)) = isolate::krawczyk::<N>(self, &x) else {
            return;
        };
        for i in 0..N {
            let z = &mut within[axes[i]];
            let l = z[0].max(k[i].lo());
            let h = z[1].min(k[i].hi());
            if l <= h {
                *z = [l, h];
            }
        }
    }
}

struct RowSearch<'s, 'e, 'a> {
    index: &'s SectionIndex<'e, 'a>,
    dir: V,
    point: V,
    axis: usize,
    poses: PoseCache,
    steps: usize,
}

impl RowSearch<'_, '_, '_> {
    // Restrict only failed boxes to the requested row. In one dimension
    // any graph must pivot on the scan coordinate. Recompute the bounds
    // on the smaller support boxes before bisecting the row again.
    fn refine(&self, row: &mut SectionRow, limit: usize) {
        let skip = self.index.deferred.len();
        let mut todo: std::collections::VecDeque<_> = row
            .unresolved
            .drain(skip..)
            .map(|(s, c)| (s, c, 0))
            .collect();
        let mut parts = Vec::new();
        let mut counts = ParallelReport::default();
        while let Some((span, cell, depth)) = todo.pop_front() {
            if row.tested >= limit {
                row.unresolved.push((span, cell));
                continue;
            }
            let mut lo = self.point;
            let mut hi = self.point;
            lo[self.axis] = span[0];
            hi[self.axis] = span[1];
            let mut q = Query::new(
                std::array::from_fn(|i| Iv::new(lo[i], hi[i])),
                self.dir,
                None,
                &[],
            );
            q.adaptive = true;
            let projection = q.projection;
            let eq = Equations {
                index: self.index,
                line: &projection,
                poses: &self.poses,
                cell,
                shared: true,
            };
            eq.refine(&mut q, limit - row.tested, &mut counts, &mut parts);
            compact(&mut parts, 0, &mut q.report.unresolved);
            parts.clear();
            row.tested += q.report.tested;
            row.runs.extend(q.report.roots.iter().map(|r| SectionRun {
                support: r.unique,
                ends: span.map(|p| region(p, r.within)),
            }));
            let anchor = Query::new(c3(lo), self.dir, None, &[]).projection;
            for cell in q.report.unresolved {
                if row.tested >= limit {
                    row.unresolved.push((span, cell));
                    continue;
                }
                let sys = Equations {
                    cell,
                    line: &anchor,
                    ..eq
                };
                row.tested += 1;
                let chart = if cell.on_sheet || matches!(cell.generator, Face(_)) {
                    sys.continuation::<3>(lo, hi)
                } else {
                    sys.continuation::<2>(lo, hi)
                };
                if let Some(b) = chart {
                    if let Ok(run) = b.clip_row(&sys, self.point, self.axis, span, self.steps) {
                        row.runs.extend(run);
                        continue;
                    }
                }
                let [a, b] = span;
                let mid = 0.5 * a + 0.5 * b;
                if depth < 12 && a < mid && mid < b {
                    todo.push_back(([a, mid], cell, depth + 1));
                    todo.push_back(([mid, b], cell, depth + 1));
                } else {
                    row.unresolved.push((span, cell));
                }
            }
        }
    }

    fn join(&self, row: &mut SectionRow, span: Span) {
        row.link();
        // Already linked pairs have a strict identity witness. Shrink
        // only unresolved interior ends and check mutual uniqueness again.
        for r in &mut row.runs {
            for end in &mut r.ends {
                if end.neighbor.is_some()
                    || end.cut != RunCut::Region
                    || span.contains(&end.position[0])
                {
                    continue;
                }
                let mut origin = self.point;
                origin[self.axis] = end.position[0];
                let proj = Query::new(c3(origin), self.dir, None, &[]).projection;
                let cell = r.support;
                let sys = Equations {
                    index: self.index,
                    line: &proj,
                    poses: &self.poses,
                    cell,
                    shared: true,
                };
                for _ in 0..self.steps.min(2) {
                    if cell.on_sheet || matches!(cell.generator, Face(_)) {
                        sys.tighten::<3>(&mut end.within)
                    } else {
                        sys.tighten::<2>(&mut end.within)
                    }
                }
            }
        }
        if self.steps > 0 {
            row.link();
        }
    }
}

impl BoundaryCover<'_, '_, '_> {
    /// Continue the roots along one origin coordinate. The other two
    /// coordinates are fixed. The varying coordinate in point is ignored.
    /// Only mutual, unique matches are linked. Unmatched ends inside the
    /// row remain open. The result describes untrimmed supports.
    pub fn row(&self, point: V, axis: usize, steps: usize) -> Option<SectionRow> {
        self.refine_row(point, axis, steps, 0)
    }

    /// As row(), with a budget for extra tests on unresolved portions.
    /// Steps bounds crossing recentering and endpoint refinement separately.
    pub fn refine_row(
        &self,
        point: V,
        axis: usize,
        steps: usize,
        limit: usize,
    ) -> Option<SectionRow> {
        let root = &self.tree.nodes[0];
        if axis >= 3
            || root.lo[axis] >= root.hi[axis]
            || !(0..3).all(|i| i == axis || (root.lo[i]..=root.hi[i]).contains(&point[i]))
        {
            return None;
        }
        let mut point = point;
        point[axis] = root.lo[axis];
        let mut row = SectionRow::default();
        let mut stack = vec![0];
        let poses = Default::default();
        while let Some(id) = stack.pop() {
            let n = &self.tree.nodes[id];
            let span = [n.lo[axis], n.hi[axis]];
            row.unresolved
                .extend(n.unresolved.iter().map(|&cell| (span, cell)));
            row.runs.extend(n.roots.iter().map(|r| SectionRun {
                support: r.unique,
                ends: span.map(|p| region(p, r.within)),
            }));
            let proj = Query::new(c3(n.lo), self.tree.dir, None, &[]).projection;
            for b in &self.branches[id] {
                let sys = Equations {
                    index: self.tree.index,
                    line: &proj,
                    poses: &poses,
                    cell: b.cell,
                    shared: true,
                };
                match b.clip_row(&sys, point, axis, span, steps) {
                    Ok(Some(run)) => row.runs.push(run),
                    Ok(None) => {}
                    Err(()) => row.unresolved.push((span, b.cell)),
                }
            }
            if let Some((k, left)) = n.split {
                if k == axis {
                    stack.push(left + 1);
                    stack.push(left);
                } else {
                    stack.push(left + usize::from(point[k] >= self.tree.nodes[left].hi[k]));
                }
            }
        }
        let search = RowSearch {
            index: self.tree.index,
            dir: self.tree.dir,
            point,
            axis,
            steps,
            poses,
        };
        if limit > 0 {
            search.refine(&mut row, limit);
        }
        search.join(&mut row, [root.lo[axis], root.hi[axis]]);
        Some(row)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    #[test]
    fn sphere_transfers_through_an_origin_plane_and_a_time_split() {
        let ball = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]],
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&ball, &path, [0., 1.], 8).unwrap();
        let index = env.section_index(8).unwrap();
        let u = std::f64::consts::FRAC_PI_2;
        // t = x/3 on this contact branch. Restrict to one longitude.
        let make = |lo: f64, hi: f64| {
            let mut n = RegionNode::new([lo, 0., 0.2], [hi, 0., 0.22], SectionReport::default());
            for t in [[0.49, 0.5], [0.5, 0.51]] {
                n.unresolved.push(SearchBox {
                    generator: Face(0),
                    on_sheet: false,
                    args: [[u - 0.005, u + 0.005], [0.19, 0.24], t],
                });
            }
            n
        };
        let tree = |mid| {
            let mut n = make(1.49, 1.51);
            n.unresolved.clear();
            n.split = Some((0, 1));
            RegionCover {
                index: &index,
                dir: [0., 1., 0.],
                nodes: vec![n, make(1.49, mid), make(mid, 1.51)],
                tested: 0,
            }
        };
        let p = [0., 0., 0.21];
        let cover = tree(1.495).continue_boundaries(4);
        assert!(cover.row(p, 3, 5).is_none());
        assert!(cover.row(p, 1, 5).is_none());
        assert!(cover.row([0., 0., 1.], 0, 5).is_none());
        let row = cover.row(p, 0, 6).unwrap();
        assert!(row.unresolved.is_empty(), "{row:?}");
        assert_eq!(row.runs.len(), 3, "{row:?}");
        let mid = &row.runs[1];
        assert_eq!(mid.ends[0].cut, RunCut::Region);
        assert_eq!(mid.ends[0].neighbor, Some(0));
        assert_eq!(
            mid.ends[1].cut,
            RunCut::Split {
                parameter: 2,
                upper: true
            }
        );
        assert_eq!(mid.ends[1].neighbor, Some(2));
        assert_eq!(row.runs[2].ends[0].neighbor, Some(1));
        let [a, b] = mid.ends[1].position;
        assert!(a <= 1.5 && 1.5 <= b && b - a < 1e-10);
        // A simultaneous search-plane and parameter crossing is a tie.
        assert!(!tree(1.5)
            .continue_boundaries(4)
            .row(p, 0, 6)
            .unwrap()
            .unresolved
            .is_empty());
        let mut cover = tree(1.495).continue_boundaries(0);
        let count = cover.row(p, 0, 0).unwrap().unresolved.len();
        cover.refine_events(4, 0).unwrap();
        assert_eq!(cover.row(p, 0, 0).unwrap().unresolved.len(), count);
        cover.refine_events(3, 1000).unwrap();
        assert!(cover.nodes().len() > 3 && cover.tested() <= 1000);
        assert_eq!(
            cover.tested(),
            cover.nodes().iter().map(|n| n.tested).sum::<usize>()
        );
        for x in [1.49, 1.495, 1.497, 1.501, 1.51] {
            let q = cover.refine_at([x, 0., 0.21], 500).unwrap();
            assert!(q.unresolved.is_empty(), "{q:?}");
            assert_eq!(q.roots.len(), 1);
        }
    }

    #[test]
    fn support_limits_and_budget_stops_survive_row_refinement() {
        let ball = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]],
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&ball, &path, [0., 1.], 8).unwrap();
        let index = env.section_index(8).unwrap();
        let u = std::f64::consts::FRAC_PI_2;
        let sign = ball.faces()[0].surface.point([u, 0.])[1].signum();
        let x = -0.1 * sign * (1f64 - 0.21 * 0.21).sqrt();
        let p = [x, 0., 0.21];
        let mut n = RegionNode::new(
            [x - 0.01, 0., 0.2],
            [x + 0.01, 0., 0.22],
            SectionReport::default(),
        );
        n.unresolved.push(SearchBox {
            generator: Face(0),
            on_sheet: false,
            args: [[u - 0.005, u + 0.005], [0.19, 0.24], [0., 0.01]],
        });
        let tree = RegionCover {
            index: &index,
            dir: [0.1, 1., 0.],
            nodes: vec![n],
            tested: 0,
        };
        let cover = tree.continue_boundaries(0);
        let partial = cover.refine_row(p, 0, 6, 1).unwrap();
        assert!(partial.tested <= 1);
        assert!(!partial.unresolved.is_empty());
        let row = cover.refine_row(p, 0, 6, 100).unwrap();
        assert!(row.tested <= 100 && row.unresolved.is_empty(), "{row:?}");
        let e = row
            .runs
            .iter()
            .map(|r| r.ends[0])
            .find(|e| {
                e.cut
                    == RunCut::Support {
                        parameter: 2,
                        upper: false,
                    }
            })
            .unwrap();
        assert!(e.position[0] <= x && x <= e.position[1] && e.neighbor.is_none());
    }

    #[test]
    fn overlap_and_ambiguous_neighbors_do_not_prove_identity() {
        let run = |span: Span, x: Span| {
            let within = [x, [0.; 2], [0., 1.]];
            SectionRun {
                support: SearchBox {
                    generator: Edge(1),
                    on_sheet: false,
                    args: within,
                },
                ends: span.map(|s| region(s, within)),
            }
        };
        let mut row = SectionRow {
            runs: vec![run([0., 1.], [0., 2.]), run([1., 2.], [1., 3.])],
            unresolved: vec![],
            tested: 0,
        };
        row.link();
        assert_eq!(row.runs[0].ends[1].neighbor, None);
        row.runs[0].ends[1].within[0] = [1.2, 1.3];
        row.runs.push(run([1., 3.], [1., 4.]));
        row.link();
        assert!(row
            .runs
            .iter()
            .flat_map(|r| r.ends)
            .all(|e| e.neighbor.is_none()));
    }
}
