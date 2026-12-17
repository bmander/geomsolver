//! Binary subdivision in origin space. The subdivision inside a
//! parameter box is independent of that for every other support.
use super::*;

#[path = "view.rs"]
mod view;
pub use view::{ViewCheck, ViewIssue, ViewLink, ViewRegion, ViewReport};

#[path = "recovery.rs"]
mod recovery;

#[path = "selection.rs"]
mod selection;
pub use selection::{
    ArrangedRegion, CapArc, CapCycle, CapCycleIssue, CapTransition, CapVertex, ContactWall,
    DepthExchange, ExchangeLink, PeriodicSplit, RegionOrder, RegionVisit, SelectedRegion,
    SelectionIssue, VertexEnd, VertexKind, VertexTransition, WallAssembly, WallGap, WallIssue,
    WallJoinIssue, WallLink, WallRim, WallTile,
};

#[path = "continuation.rs"]
mod continuation;
pub use continuation::{
    BoundaryBranch, BoundaryCover, BoundaryEvent, Crossing, EventBox, ProjectionTest, RunCut,
    RunEnd, SectionAtlas, SectionRow, SectionRun, SectionStrip, StripLink, StripSeam,
};

/// All reports are incremental. Only the leaf's unresolved boxes
/// and the permanent deferrals at the root apply to a selected line.
#[derive(Debug)]
pub struct RegionNode {
    pub lo: V,
    pub hi: V,
    /// Branches introduced here, valid on the closed box of origins.
    pub roots: Vec<RootBox>,
    pub unresolved: Vec<SearchBox>,
    pub tested: usize,
    /// Split axis and index of the lower child. The upper child follows.
    pub split: Option<(usize, usize)>,
}

/// A closed cover of the requested origin region, rooted at node 0.
/// The branch bounds concern untrimmed supports. No numerical hits
/// are computed, including for a single origin selected with `at`.
pub struct RegionCover<'s, 'e, 'a> {
    index: &'s SectionIndex<'e, 'a>,
    dir: V,
    nodes: Vec<RegionNode>,
    tested: usize,
}

impl RegionCover<'_, '_, '_> {
    pub fn nodes(&self) -> &[RegionNode] {
        &self.nodes
    }
    pub fn tested(&self) -> usize {
        self.tested
    }

    /// Restrict the cover to a single origin, then search only its
    /// undecided parameter boxes. The limit and returned test count
    /// apply to new work. Inherited enclosures remain valid as-is.
    /// A nonempty unresolved list still means the audit is incomplete.
    /// Returns None for an origin outside this cover.
    pub fn refine_at(&self, origin: V, limit: usize) -> Option<SectionReport> {
        self.finish(origin, self.at(origin)?, limit)
    }

    fn finish(&self, origin: V, inherited: SectionReport, limit: usize) -> Option<SectionReport> {
        let mut q = Query::new(c3(origin), self.dir, None, &self.index.deferred);
        q.report.roots = inherited.roots;
        let poses = Default::default();
        let mut counts = ParallelReport::default();
        let projection = q.projection;
        // Permanent deferrals are stored first on the root and cannot
        // be resolved by restricting the line origin.
        for cell in inherited
            .unresolved
            .into_iter()
            .skip(self.index.deferred.len())
        {
            let sys = Equations {
                index: self.index,
                line: &projection,
                poses: &poses,
                cell,
                shared: false,
            };
            sys.route(std::slice::from_mut(&mut q), 1, limit, &mut counts);
        }
        Some(q.report)
    }

    /// Read the ancestor chain once. Either child covers a point on
    /// the shared plane. Pick the upper child there to avoid duplicates.
    /// The test count is the cost along this path, including shared work.
    pub fn at(&self, origin: V) -> Option<SectionReport> {
        self.read(origin, |_, _| {})
    }

    fn read(
        &self,
        origin: V,
        mut visit: impl FnMut(usize, &mut SectionReport),
    ) -> Option<SectionReport> {
        let mut id = 0;
        let mut node = &self.nodes[id];
        if !(0..3).all(|i| (node.lo[i]..=node.hi[i]).contains(&origin[i])) {
            return None;
        }
        let mut result = SectionReport::default();
        loop {
            result.roots.extend_from_slice(&node.roots);
            result.unresolved.extend_from_slice(&node.unresolved);
            result.tested += node.tested;
            visit(id, &mut result);
            let Some((axis, left)) = node.split else {
                return Some(result);
            };
            id = left + usize::from(origin[axis] >= self.nodes[left].hi[axis]);
            node = &self.nodes[id];
        }
    }
}

impl RegionNode {
    fn new(lo: V, hi: V, report: SectionReport) -> Self {
        Self {
            lo,
            hi,
            roots: report.roots,
            unresolved: report.unresolved,
            tested: report.tested,
            split: None,
        }
    }

    fn bisect(&self, dir: V) -> Option<(usize, f64)> {
        Self::bisect_box(self.lo, self.hi, dir)
    }

    fn bisect_box(lo: V, hi: V, dir: V) -> Option<(usize, f64)> {
        // Length of the origin displacement transverse to the lines,
        // up to a constant factor. Moving along a line cannot help.
        (0..3)
            .filter_map(|i| {
                let mid = lo[i] * 0.5 + hi[i] * 0.5;
                let span = (hi[i] - lo[i]) * dir[(i + 1) % 3].hypot(dir[(i + 2) % 3]);
                (span > 0. && lo[i] < mid && mid < hi[i]).then_some((i, mid, span))
            })
            .max_by(|a, b| a.2.total_cmp(&b.2))
            .map(|(i, m, _)| (i, m))
    }
}

// For a true root in x each projected displacement must satisfy
// x_l = e_l + y_l0 a + y_l1 b. Intersect successive necessary
// bounds, retaining the original displacements for strict inclusion.
pub(super) fn feasible<const N: usize>(
    x: &[Span; N],
    mut d: [Iv; 2],
    y: &[[f64; N]; N],
    k: &[Iv; N],
) -> bool {
    for l in 0..N {
        let rhs = iv(x[l]) - k[l];
        for i in 0..2 {
            if y[l][i] == 0. {
                continue;
            }
            let v = (rhs - d[1 - i].times(y[l][1 - i])) / Iv::point(y[l][i]);
            let lo = d[i].lo().max(v.lo());
            let hi = d[i].hi().min(v.hi());
            if lo > hi {
                return false;
            }
            d[i] = Iv::new(lo, hi);
        }
    }
    true
}

// Rejoin fragments only within a cell that has no accepted branches.
// A gap in ANY parameter can separate two distinct roots. Partition
// along these gaps before taking hulls. The resulting boxes are
// disjoint and each stays inside the original source rectangle.
fn compact(parts: &mut [SearchBox], axis: usize, out: &mut Vec<SearchBox>) {
    if parts.is_empty() {
        return;
    }
    if parts.len() == 1 || axis == 3 {
        let mut bound = parts[0];
        for b in &parts[1..] {
            for (span, [l, h]) in bound.args.iter_mut().zip(b.args) {
                span[0] = span[0].min(l);
                span[1] = span[1].max(h);
            }
        }
        out.push(bound);
        return;
    }
    parts.sort_unstable_by(|a, b| a.args[axis][0].total_cmp(&b.args[axis][0]));
    let mut start = 0;
    let mut hi = parts[0].args[axis][1];
    for i in 1..parts.len() {
        let [l, h] = parts[i].args[axis];
        if l > hi {
            compact(&mut parts[start..i], axis + 1, out);
            start = i;
        }
        hi = hi.max(h);
    }
    compact(&mut parts[start..], axis + 1, out);
}

impl Equations<'_, '_, '_> {
    fn refine(
        &self,
        q: &mut Query,
        limit: usize,
        counts: &mut ParallelReport,
        parts: &mut Vec<SearchBox>,
    ) {
        let start = q.report.unresolved.len();
        let n = q.report.roots.len();
        self.route(std::slice::from_mut(q), 1, limit, counts);
        let open = &mut q.report.unresolved;
        if n == q.report.roots.len() && start < open.len() {
            parts.extend(open.drain(start..));
        } else {
            // An accepted branch or empty slab ends the current run.
            compact(parts, 0, open);
            parts.clear();
        }
    }
}

impl<'e, 'a> SectionIndex<'e, 'a> {
    fn children(
        &self,
        (lo, hi, dir): (V, V, V),
        (axis, mid): (usize, f64),
        pending: &[SearchBox],
        poses: &PoseCache,
        tested: &mut usize,
        limit: usize,
    ) -> Result<Vec<RegionNode>, KernelError> {
        let mut counts = ParallelReport::default();
        let mut parts = Vec::new();
        let mut children = Vec::with_capacity(2);
        for upper in [false, true] {
            let (mut a, mut b) = (lo, hi);
            if upper {
                a[axis] = mid;
            } else {
                b[axis] = mid;
            }
            let mut child = Query::region(a, b, dir, &[])?;
            child.adaptive = true;
            let projection = child.projection;
            for &cell in pending {
                let sys = Equations {
                    index: self,
                    line: &projection,
                    poses,
                    cell,
                    shared: true,
                };
                sys.refine(&mut child, limit - *tested, &mut counts, &mut parts);
                compact(&mut parts, 0, &mut child.report.unresolved);
                parts.clear();
            }
            *tested += child.report.tested;
            children.push(RegionNode::new(a, b, child.report));
        }
        Ok(children)
    }

    /// Isolate support branches over a closed region, refining the
    /// origin box at most `depth` binary levels. `limit` is a single
    /// subdivision-test budget across the entire tree. Inspect the
    /// unresolved boxes even when the budget was sufficient.
    pub fn isolate_adaptive(
        &self,
        lo: V,
        hi: V,
        dir: V,
        depth: usize,
        limit: usize,
    ) -> Result<RegionCover<'_, 'e, 'a>, KernelError> {
        let mut q = Query::region(lo, hi, dir, &[])?;
        q.adaptive = true;
        let poses = Default::default();
        let mut counts = ParallelReport::default();
        let proj = q.projection;
        let mut ids = Vec::new();
        self.tree.query(|b| proj.intersects(b), |id| ids.push(id));
        ids.sort_unstable();
        let mut parts = Vec::new();
        for (pos, &id) in ids.iter().enumerate() {
            let cell = self.boxes[id];
            let sys = Equations {
                index: self,
                line: &proj,
                poses: &poses,
                cell,
                shared: true,
            };
            sys.refine(&mut q, limit, &mut counts, &mut parts);
            // Only adjacent time bins of one smooth source rectangle
            // can be joined. A knot or a gap must end the run.
            if !ids.get(pos + 1).is_some_and(|&next| {
                let b = self.boxes[next];
                cell.generator == b.generator
                    && cell.args[..2] == b.args[..2]
                    && cell.args[2][1] == b.args[2][0]
            }) {
                compact(&mut parts, 0, &mut q.report.unresolved);
                parts.clear();
            }
        }
        let mut tested = q.report.tested;
        let mut nodes = vec![RegionNode::new(lo, hi, q.report)];
        let mut start = 0;
        for _ in 0..depth {
            let end = nodes.len();
            if start == end {
                break;
            }
            for id in start..end {
                let node = &nodes[id];
                // Don't duplicate a large pending cover just to run
                // out of work before visiting both children.
                if node.unresolved.is_empty() || node.unresolved.len() > (limit - tested) / 2 {
                    continue;
                }
                let Some((axis, mid)) = node.bisect(dir) else {
                    continue;
                };
                let (lo, hi) = (node.lo, node.hi);
                let left = nodes.len();
                nodes[id].split = Some((axis, left));
                let pending = std::mem::take(&mut nodes[id].unresolved);
                nodes.extend(self.children(
                    (lo, hi, dir),
                    (axis, mid),
                    &pending,
                    &poses,
                    &mut tested,
                    limit,
                )?);
            }
            start = end;
        }
        // Enclosures absent from the BVH cannot be made reliable by
        // changing line origins. Retain these on every path exactly once.
        nodes[0]
            .unresolved
            .splice(..0, self.deferred.iter().copied());
        Ok(RegionCover {
            index: self,
            dir,
            nodes,
            tested,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    #[test]
    fn reverse_rows_use_one_common_displacement() {
        // Each row is feasible by itself. The required a is both
        // <= 0.2 and >= 0.7 after eliminating b in [0, 0.1].
        let x = [[0., 0.2], [0.8, 1.]];
        let y = [[1., 0.], [1., 1.]];
        let k = [Iv::point(0.); 2];
        assert!(!feasible(&x, [Iv::new(0., 1.), Iv::new(0., 0.1)], &y, &k));
        assert!(feasible(&x, [Iv::new(0., 1.), Iv::new(0., 1.)], &y, &k));
        let witness = [[-1., 0.], [1., -2.]];
        assert!(feasible(
            &[[1., 1.], [3., 3.]],
            [Iv::point(-1.), Iv::point(-2.)],
            &witness,
            &k
        ));
    }

    fn slide() -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]],
            [0.; 3],
        )
        .unwrap()
    }

    #[test]
    fn shared_time_cut_and_origin_cut_are_not_double_counted() {
        let b = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = slide();
        let env = Envelope::new(&b, &path, [0., 1.], 8).unwrap();
        let index = env.section_index(8).unwrap();
        let (lo, hi, dir) = ([1.49, 0., 0.21], [1.51, 0., 0.211], [0., 1., 0.]);
        let cover = index.isolate_adaptive(lo, hi, dir, 8, 20000).unwrap();
        assert!(cover.nodes().len() > 1);
        assert_eq!(
            cover.tested(),
            cover.nodes().iter().map(|n| n.tested).sum::<usize>()
        );
        for origin in [lo, hi, [1.5, 0., 0.2105]] {
            let result = cover.at(origin).unwrap();
            assert!(result.unresolved.is_empty(), "{result:?}");
            let roots = result
                .roots
                .iter()
                .filter(|q| q.unique.generator == Face(0))
                .collect::<Vec<_>>();
            assert_eq!(roots.len(), 2);
            for root in roots {
                assert!(root.hit.is_none());
                let [a, b] = root.within[2];
                assert!((a..=b).contains(&(origin[0] / 3.)));
            }
        }
        assert!(cover.refine_at([1.52, 0., 0.21], 100).is_none());
        assert_eq!(cover.refine_at(lo, 100).unwrap().tested, 0);
        let coarse = index.isolate_adaptive(lo, hi, dir, 0, 20000).unwrap();
        let midpoint = [1.5, 0., 0.2105];
        let before = coarse.at(midpoint).unwrap();
        assert!(!before.roots.is_empty() && !before.unresolved.is_empty());
        assert!(!coarse.refine_at(midpoint, 0).unwrap().unresolved.is_empty());
        let refined = coarse.refine_at(midpoint, 5000).unwrap();
        assert!(refined.unresolved.is_empty());
        assert!(refined.tested < before.tested);
        assert_eq!(refined.roots.len(), before.roots.len() + 2);
        assert!(cover.at([1.52, 0., 0.21]).is_none());
        assert!(cover.at([f64::NAN; 3]).is_none());
        assert!(index.isolate_adaptive(hi, lo, dir, 8, 100).is_err());
        for limit in [0, 1, 20, 100] {
            let cut = index
                .isolate_adaptive(lo, hi, dir, usize::MAX, limit)
                .unwrap();
            assert!(cut.tested() <= limit);
            for origin in [lo, hi] {
                let q = cut.at(origin).unwrap();
                assert!(
                    q.unresolved.iter().any(|s| s.generator == Face(0))
                        || q.roots
                            .iter()
                            .filter(|r| r.unique.generator == Face(0))
                            .count()
                            == 2
                );
            }
        }
    }

    #[test]
    fn regular_regions_stop_without_subdivision() {
        let b = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = slide();
        let env = Envelope::new(&b, &path, [0., 1.], 8).unwrap();
        let index = env.section_index(8).unwrap();
        let (lo, hi, dir) = ([1.32, 0., 0.2], [1.34, 0., 0.22], [0., 1., 0.]);
        let tree = index.isolate_adaptive(lo, hi, dir, 8, 5000).unwrap();
        assert_eq!(tree.nodes().len(), 1);
        assert!(tree.at(lo).unwrap().unresolved.is_empty());
        let point = index.isolate_adaptive(lo, lo, dir, 8, 5000).unwrap();
        assert_eq!(point.nodes().len(), 1);
        assert!(point.at(lo).unwrap().unresolved.is_empty());
    }
}
