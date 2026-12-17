//! Overlap checks between two independent line projections. Each
//! successful link covers the entire first visit. See ViewTransfer.lean.
use super::*;

#[path = "view_wall.rs"]
mod view_wall;
pub use view_wall::ViewWall;

/// New target-view support tests and results in source leaf order.
#[derive(Debug)]
pub struct ViewReport {
    pub tested: usize,
    pub regions: Vec<ViewRegion>,
    /// All positive-length internal cuts for a two-dimensional
    /// source rectangle. None for other source dimensions.
    pub walls: Option<Vec<ViewWall>>,
}

#[derive(Debug)]
pub struct ViewRegion {
    pub lo: V,
    pub hi: V,
    /// Failed source selections remain visible even when only exposed
    /// visits were requested.
    pub checks: Result<Vec<ViewCheck>, SelectionIssue>,
}

#[derive(Debug)]
pub struct ViewCheck {
    pub visit: RegionVisit,
    pub target: Result<ViewLink, ViewIssue>,
}

#[derive(Debug)]
pub struct ViewLink {
    /// Target origins on the coordinate plane through zero normal to
    /// the largest-magnitude component of the target direction.
    pub origins: Box3,
    pub visit: RegionVisit,
    /// Increasing ray parameter crosses the branch in opposite senses.
    pub reversed: bool,
    /// Counts proved by an exterior scan at this visit only. Other
    /// crossings on the target rectangle may still be unresolved.
    pub local: bool,
}

#[derive(Debug)]
pub enum ViewIssue {
    Budget,
    Enclosure,
    /// The target direction might be tangent somewhere on the visit.
    Transversality,
    Target(SelectionIssue),
    /// More than one branch can still own the preimage.
    Ambiguous,
    /// No corresponding preimage in a complete target selection.
    Missing,
    /// The two ordered stacks disagree after normalizing orientation.
    Counts {
        expected: [usize; 2],
        found: [usize; 2],
    },
}

fn footprint(
    index: &SectionIndex,
    origin: I3,
    dir: I3,
    v: RegionVisit,
    target: &Projection,
) -> Option<Box3> {
    let x = v.root.within;
    let p = source(index.env, v.root.unique.generator, x)?;
    let m = Pose::from(index.path.motion_jet(iv(x[2]).0?)?);
    let point = m.point(p.at);
    // Intersect the parameter evaluation with the line-depth identity.
    // Axis-aligned views keep the two unprojected coordinates tight.
    let den = dot3(dir, dir);
    if den.lo() <= 0. {
        return None;
    }
    let t = (iv(v.depth) - dot3(dir, origin)) / den;
    let line = add3(origin, scale3(dir, t));
    let exact = [0, 1, 2].map(|k| point[k].meet(line[k]));
    let k = target.k;
    let offset = exact[k] / target.dir[k];
    let mut projected = sub3(exact, scale3(target.dir, offset));
    projected[k] = Iv::point(0.);
    let [a, b, c] = projected;
    Some([a.bounds()?, b.bounds()?, c.bounds()?])
}

fn positive_area(
    index: &SectionIndex,
    line: &Projection,
    poses: &PoseCache,
    r: RootBox,
) -> Option<bool> {
    let sys = Equations {
        index,
        line,
        cell: r.unique,
        shared: true,
        poses,
    };
    let (_, [a, b, c]) = sys.read(r.within)?;
    // Append the fixed coordinate to the two projection rows for
    // caps, edges and knots. Its sign convention is common to both
    // projections. The extra pivot factor removes the ray scale sign.
    let row = r.unique.constraint(c);
    let area = dot3(a, cross3(b, row)) * line.dir[line.k];
    (!area.has_zero()).then(|| area.lo() > 0.)
}

fn possible(a: RootBox, cell: SearchBox, x: Box3) -> bool {
    a.unique.generator == cell.generator
        && a.unique.on_sheet == cell.on_sheet
        && (0..3).all(|i| a.within[i][0] <= x[i][1] && x[i][0] <= a.within[i][1])
}

fn identify(
    v: RegionVisit,
    stack: &[RegionVisit],
    reversed: bool,
) -> Result<RegionVisit, ViewIssue> {
    // The actual root is in the target stack at every mapped origin.
    // Rule out all competitors over the whole footprint, including
    // other visits of the same generator. Never use nearest depth.
    let mut matches = stack
        .iter()
        .filter(|q| possible(v.root, q.root.unique, q.root.within));
    let w = *matches.next().ok_or(ViewIssue::Missing)?;
    if matches.next().is_some() {
        return Err(ViewIssue::Ambiguous);
    }
    let expected = if reversed {
        [v.after, v.before]
    } else {
        [v.before, v.after]
    };
    let found = [w.before, w.after];
    if expected != found {
        return Err(ViewIssue::Counts { expected, found });
    }
    Ok(w)
}

// The complete target stack may be unavailable. Prove both counts at
// one identified root from either exterior instead. Never construct a
// partial SelectedRegion. See ViewTransfer.localScan.
#[derive(Default)]
struct Exterior {
    // Signed contributions in increasing depth, on each side.
    sums: [isize; 2],
    blocked: [bool; 2],
}

impl Exterior {
    fn add(&mut self, pivot: Span, other: Span, step: Option<bool>) -> Option<()> {
        let side = if other[1] < pivot[0] {
            0
        } else if pivot[1] < other[0] {
            1
        } else {
            return None;
        };
        if let Some(enter) = step {
            self.sums[side] += if enter { 1 } else { -1 };
        } else {
            self.blocked[side] = true;
        }
        Some(())
    }

    fn counts(&self, enter: bool) -> Option<[usize; 2]> {
        let step = if enter { 1 } else { -1 };
        let [left, right] = self.sums;
        let before = match self.blocked {
            [false, false] if left + step != -right => return None,
            [false, _] => left,
            [true, false] => -right - step,
            [true, true] => return None,
        };
        Some([before.try_into().ok()?, (before + step).try_into().ok()?])
    }
}

impl RegionCover<'_, '_, '_> {
    fn local_visit(&self, v: RegionVisit) -> Option<RegionVisit> {
        let [node] = self.nodes.as_slice() else {
            return None;
        };
        if !self.index.deferred.is_empty() || node.unresolved.len() > 64 {
            return None;
        }
        let query = Query::region(node.lo, node.hi, self.dir, &[]).ok()?;
        let line = &query.projection;
        let poses = Default::default();
        let equations = |cell| Equations {
            index: self.index,
            line,
            cell,
            shared: true,
            poses: &poses,
        };
        let mut owner = None;
        let mut rest = Vec::new();
        let unknown = |cell: SearchBox, x: Box3| {
            // Even a remote open box must be ruled out as an owner.
            if possible(v.root, cell, x) {
                return None;
            }
            let src = source(self.index.env, cell.generator, x)?;
            let m = Pose::from(self.index.path.motion_jet(iv(x[2]).0?)?);
            dot3(line.dir, m.point(src.at)).bounds()
        };
        for &cell in &node.unresolved {
            if !matches!(equations(cell).crossing(cell.args), Ok(None)) {
                // A uniform sign here still supplies no multiplicity.
                rest.push((unknown(cell, cell.args)?, None));
            }
        }
        for mut r in node.roots.iter().copied() {
            let eq = equations(r.unique);
            eq.restrict(&mut r);
            match eq.crossing(r.within) {
                Ok(None) => (),
                Ok(Some((enter, depth))) if possible(v.root, r.unique, r.within) => {
                    if owner.replace((r, enter, depth)).is_some() {
                        return None;
                    }
                }
                Ok(Some((enter, depth))) => rest.push((depth, Some(enter))),
                Err(_) => rest.push((unknown(r.unique, r.within)?, None)),
            }
        }
        let (root, enter, depth) = owner?;
        let mut scan = Exterior::default();
        for (other, step) in rest {
            scan.add(depth, other, step)?;
        }
        let [before, after] = scan.counts(enter)?;
        Some(RegionVisit {
            root,
            depth,
            before,
            after,
        })
    }
}

// On either sector and on its seam, a buried event has the same
// exterior visits. Retain their original counts. Deleting the hidden
// jumps and rescanning would change those counts.
fn exterior_visits(order: RegionOrder) -> Result<Vec<RegionVisit>, SelectionIssue> {
    let stack = match order {
        RegionOrder::Regular(stack) => stack,
        RegionOrder::Transition(t) if !t.exposed() => t.others,
        RegionOrder::Transition(t) => return Err(SelectionIssue::Support(t.contact)),
        RegionOrder::Vertex(t) if !t.exposed() => t.others,
        RegionOrder::Vertex(t) => return Err(SelectionIssue::Support(t.parts[0])),
        RegionOrder::Exchange(e) if !e.exposed() => e.lower,
        RegionOrder::Exchange(e) => {
            return Err(SelectionIssue::Depth(Box::new([
                e.lower[e.first].root,
                e.lower[e.first + 1].root,
            ])))
        }
    };
    Ok(stack.into_iter().filter(RegionVisit::exposed).collect())
}

fn retryable(checks: &[ViewCheck]) -> bool {
    let mut retry = false;
    for check in checks {
        match check.target {
            Ok(_) => (),
            Err(
                ViewIssue::Target(
                    SelectionIssue::Support(_)
                    | SelectionIssue::Flow(_)
                    | SelectionIssue::SourceTrim(_)
                    | SelectionIssue::Orientation(_)
                    | SelectionIssue::Depth(_),
                )
                | ViewIssue::Transversality,
            ) => retry = true,
            _ => return false,
        }
    }
    retry
}

struct ViewSearch {
    target: Projection,
    dir: V,
    poses: PoseCache,
    limit: usize,
    tested: usize,
}

impl ViewSearch {
    fn transfer(
        &mut self,
        index: &SectionIndex,
        from: &Projection,
        v: RegionVisit,
    ) -> Result<ViewLink, ViewIssue> {
        if self.tested >= self.limit {
            return Err(ViewIssue::Budget);
        }
        let a = positive_area(index, from, &self.poses, v.root).ok_or(ViewIssue::Transversality)?;
        let b = positive_area(index, &self.target, &self.poses, v.root)
            .ok_or(ViewIssue::Transversality)?;
        let origins =
            footprint(index, from.origin, from.dir, v, &self.target).ok_or(ViewIssue::Enclosure)?;
        let mut cover = index
            .isolate_adaptive(
                origins.map(|x| x[0]),
                origins.map(|x| x[1]),
                self.dir,
                0,
                self.limit - self.tested,
            )
            .map_err(|_| ViewIssue::Enclosure)?;
        self.tested += cover.tested();
        self.tested += cover.recover_support(self.limit - self.tested);
        let reversed = a != b;
        let (visit, local) = match cover.select_regions(0, 0).pop().unwrap().visits {
            Ok(stack) => (identify(v, &stack, reversed)?, false),
            Err(e @ (SelectionIssue::Unbalanced(_) | SelectionIssue::NegativeCoverage(_))) => {
                return Err(ViewIssue::Target(e))
            }
            Err(e) => {
                let w = cover.local_visit(v).ok_or(ViewIssue::Target(e))?;
                (identify(v, &[w], reversed)?, true)
            }
        };
        Ok(ViewLink {
            local,
            origins,
            visit,
            reversed,
        })
    }
}

impl RegionCover<'_, '_, '_> {
    /// Check regular source visits in another projection of the same
    /// sweep. Only exposed visits are requested when exposed_only is set.
    /// A single additional support-test budget is shared across the
    /// target searches. Count disagreement is not a fallback decision.
    pub fn cross_view(
        &self,
        dir: V,
        exposed_only: bool,
        limit: usize,
    ) -> Result<ViewReport, KernelError> {
        let cells = self.select_regions(0, 0).into_iter().map(|cell| {
            let stack = cell.visits.map(|mut stack| {
                if exposed_only {
                    stack.retain(RegionVisit::exposed);
                }
                stack
            });
            (cell.lo, cell.hi, stack)
        });
        self.transfer_regions(dir, limit, 0, cells)
    }

    /// Transfer exposed visits through buried source events. Allow
    /// up to `levels` bisections along each path of source ordering
    /// and again during projection. All target searches, including
    /// discarded parent attempts, share the same test limit.
    pub fn cross_exposed(
        &self,
        dir: V,
        levels: usize,
        limit: usize,
    ) -> Result<ViewReport, KernelError> {
        let cells = self.arrange_regions(levels, limit).into_iter().map(|cell| {
            let stack = match cell.order {
                Ok(order) => exterior_visits(order),
                Err(e @ (SelectionIssue::Unbalanced(_) | SelectionIssue::NegativeCoverage(_))) => {
                    Err(e)
                }
                Err(e) => self.bound_exterior(cell.lo, cell.hi).ok_or(e),
            };
            (cell.lo, cell.hi, stack)
        });
        self.transfer_regions(dir, limit, levels, cells)
    }

    fn transfer_regions(
        &self,
        dir: V,
        limit: usize,
        levels: usize,
        cells: impl Iterator<Item = (V, V, Result<Vec<RegionVisit>, SelectionIssue>)>,
    ) -> Result<ViewReport, KernelError> {
        let target = Query::region([0.; 3], [0.; 3], dir, &[])?.projection;
        let mut search = ViewSearch {
            target,
            dir,
            poses: Default::default(),
            limit,
            tested: 0,
        };
        let mut splits = limit;
        let mut regions = Vec::new();
        for (lo, hi, stack) in cells {
            let stack = match stack {
                Ok(stack) => stack,
                Err(e) => {
                    regions.push(ViewRegion {
                        lo,
                        hi,
                        checks: Err(e),
                    });
                    continue;
                }
            };
            let mut pending = vec![(lo, hi, levels)];
            while let Some((lo, hi, left)) = pending.pop() {
                let origin = [0, 1, 2].map(|k| Iv::new(lo[k], hi[k]));
                let from = Query::new(origin, self.dir, None, &[]).projection;
                let mut checks = Vec::with_capacity(stack.len());
                for mut visit in stack.iter().copied() {
                    if left < levels {
                        // The parent visit exists with these same counts
                        // everywhere. Only contract its enclosures.
                        let eq = Equations {
                            index: self.index,
                            line: &from,
                            poses: &search.poses,
                            shared: true,
                            cell: visit.root.unique,
                        };
                        eq.restrict(&mut visit.root);
                        if let Ok(Some((_, d))) = eq.crossing(visit.root.within) {
                            if let Some(tighter) = iv(visit.depth).meet(iv(d)).bounds() {
                                visit.depth = tighter;
                            }
                        }
                    }
                    checks.push(ViewCheck {
                        visit,
                        target: search.transfer(self.index, &from, visit),
                    });
                }
                if left > 0 && splits > 0 && search.tested < limit && retryable(&checks) {
                    if let Some((axis, mid)) = RegionNode::bisect_box(lo, hi, self.dir) {
                        let (mut a, mut b) = (lo, hi);
                        splits -= 1;
                        a[axis] = mid;
                        b[axis] = mid;
                        pending.push((a, hi, left - 1));
                        pending.push((lo, b, left - 1));
                        continue;
                    }
                }
                regions.push(ViewRegion {
                    lo,
                    hi,
                    checks: Ok(checks),
                });
            }
        }
        let walls = view_wall::walls(self, &regions, &search.poses);
        Ok(ViewReport {
            tested: search.tested,
            regions,
            walls,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    #[test]
    fn strict_gaps_and_consistent_nonnegative_counts_are_required() {
        let pivot = [1., 2.];
        let mut scan = Exterior::default();
        assert!(scan.add(pivot, [2., 3.], Some(false)).is_none());
        assert!(scan.add(pivot, [0., 1.], None).is_none());
        assert!(scan.add(pivot, [0., 3.], None).is_none());
        assert_eq!(scan.counts(true), None); // unbalanced
        scan.add(pivot, [3., 4.], None).unwrap();
        assert_eq!(scan.counts(false), None); // negative
        assert_eq!(scan.counts(true), Some([0, 1]));
        scan.add(pivot, [-1., 0.], None).unwrap();
        assert_eq!(scan.counts(true), None);
    }

    #[test]
    fn either_exterior_recovers_hidden_counts_without_claiming_a_full_stack() {
        let ball = |x| build::sphere([x, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0.).joined(&ball(4.));
        let path = slide();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let mut cover = index
            .isolate_adaptive(
                [0., 0.31, 0.17],
                [0., 0.3101, 0.1701],
                [1., 0., 0.],
                0,
                50000,
            )
            .unwrap();
        cover.recover_support(2000);
        let stack = cover.select_regions(0, 0).pop().unwrap().visits.unwrap();
        assert_eq!(stack.len(), 4);
        assert!(!stack[1].exposed());
        let forget = |node: &mut RegionNode, i: usize| {
            let root = stack[i].root;
            let n = node
                .roots
                .iter()
                .position(|r| {
                    r.unique.generator == root.unique.generator && r.unique.args == root.unique.args
                })
                .unwrap();
            let raw = node.roots.remove(n);
            node.unresolved.push(SearchBox {
                args: root.within,
                ..root.unique
            });
            raw
        };
        for i in [0, 3] {
            let raw = forget(&mut cover.nodes[0], i);
            assert!(cover.select_regions(0, 0).pop().unwrap().visits.is_err());
            assert!(cover.local_visit(stack[i]).is_none());
            let mut v = stack[1];
            v.before = 17;
            v.after = 18;
            let w = cover.local_visit(v).unwrap();
            assert_eq!([w.before, w.after], [1, 2]);
            assert!(matches!(
                identify(v, &[w], false),
                Err(ViewIssue::Counts { .. })
            ));
            cover.nodes[0].unresolved.pop();
            cover.nodes[0].roots.push(raw);
        }
        forget(&mut cover.nodes[0], 0);
        forget(&mut cover.nodes[0], 3);
        assert!(cover.local_visit(stack[1]).is_none());
        assert!(cover.local_visit(stack[2]).is_none());
    }

    #[test]
    fn split_wall_pairs_all_intervals_and_rejects_wrong_owner_and_counts() {
        let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = slide();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let ray = [0., 1., 0.];
        let lo = [1.31, 0., 0.47];
        let hi = [1.311, 0., 0.471];
        let cover = index.isolate_adaptive(lo, hi, ray, 0, 50000).unwrap();
        let mut cells = Vec::new();
        for (a, b) in [
            (lo, [1.3105, 0., 0.471]),
            ([1.3105, 0., 0.47], [1.311, 0., 0.4705]),
            ([1.3105, 0., 0.4705], hi),
        ] {
            let mut child = index.isolate_adaptive(a, b, ray, 0, 50000).unwrap();
            child.recover_support(2000);
            cells.push((a, b, child.select_regions(0, 0).pop().unwrap().visits));
        }
        let report = cover
            .transfer_regions([0., 0., 1.], 100000, 0, cells.into_iter())
            .unwrap();
        let walls = report.walls.unwrap();
        assert_eq!(walls.len(), 3);
        assert!(walls.iter().all(|w| w.matched));
        assert_eq!(walls.iter().filter(|w| w.regions[0] == 0).count(), 2);
        let mut regions = report.regions;
        let failures = |regions: &[ViewRegion]| {
            view_wall::walls(&cover, regions, &Default::default())
                .unwrap()
                .iter()
                .filter(|w| !w.matched)
                .count()
        };
        regions[0].checks.as_mut().unwrap()[0].visit.before += 1;
        assert_eq!(failures(&regions), 2);
        let pair = regions[0].checks.as_mut().unwrap();
        pair[0].visit.before -= 1;
        // Both roots have the same generator. Counts still agree
        // after substituting the wrong preimage.
        pair[0].visit.root = pair[1].visit.root;
        assert_eq!(failures(&regions), 2);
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
    fn two_views_identify_both_cylinder_walls_and_defer_the_axial_projection() {
        let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path = slide();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let mut cover = index
            .isolate_adaptive([1.31, 0., 0.47], [1.311, 0., 0.471], [0., 1., 0.], 0, 50000)
            .unwrap();
        cover.recover_support(2000);
        for dz in [1., -2.] {
            let report = cover.cross_view([0., 0., dz], true, 100_000).unwrap();
            let row = report.regions[0].checks.as_ref().unwrap();
            assert_eq!(row.len(), 2);
            for (i, q) in row.iter().enumerate() {
                let link = q.target.as_ref().unwrap();
                assert_eq!(link.visit.root.unique.generator, Face(0));
                assert_eq!(link.reversed, (i == 0) == (dz > 0.));
                assert_eq!(link.origins[2], [0.; 2]);
                for z in [0.47_f64, 0.471] {
                    let y = (1. - z * z).sqrt() * if i == 0 { -1. } else { 1. };
                    assert!(link.origins[1][0] <= y && y <= link.origins[1][1]);
                    // The second view must pick the positive-z visit on
                    // BOTH sides, even though both have the same generator.
                    assert!(link.visit.depth[0] <= dz * z && dz * z <= link.visit.depth[1]);
                }
            }
        }
        let tangent = cover.cross_view([1., 0., 0.], false, 1000).unwrap();
        assert_eq!(tangent.tested, 0);
        assert!(tangent.regions[0]
            .checks
            .as_ref()
            .unwrap()
            .iter()
            .all(|q| matches!(q.target, Err(ViewIssue::Transversality))));
    }

    #[test]
    fn cap_transfer_checks_hidden_counts_and_reversed_oblique_views() {
        let ball = |x| build::sphere([x, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0.).joined(&ball(4.));
        let path = slide();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let mut cover = index
            .isolate_adaptive(
                [0., 0.31, 0.17],
                [0., 0.3101, 0.1701],
                [1., 0., 0.],
                0,
                50000,
            )
            .unwrap();
        cover.recover_support(2000);
        for d in [[0., 1., 0.], [0., -2., 0.], [-1., 0., 0.], [0.1, 1., 0.17]] {
            let report = cover.cross_view(d, false, 200000).unwrap();
            let row = report.regions[0].checks.as_ref().unwrap();
            assert_eq!(row.len(), 4);
            for (i, q) in row.iter().enumerate() {
                let link = q
                    .target
                    .as_ref()
                    .unwrap_or_else(|e| panic!("{d:?} {i}: {e:?}"));
                assert_eq!(
                    q.visit.root.unique.generator,
                    link.visit.root.unique.generator
                );
                assert_eq!(link.visit.exposed(), i == 0 || i == 3);
                // L + 2s > 4, so both starts precede both ends.
                let s = (1_f64 - 0.31 * 0.31 - 0.17 * 0.17).sqrt();
                let nx = if i < 2 { -s } else { s };
                assert_eq!(
                    link.reversed,
                    nx * (nx * d[0] + 0.31 * d[1] + 0.17 * d[2]) < 0.
                );
            }
        }
        let empty = cover.cross_view([0., 1., 0.], true, 0).unwrap();
        let row = empty.regions[0].checks.as_ref().unwrap();
        assert_eq!(row.len(), 2);
        assert!(row
            .iter()
            .all(|q| matches!(q.target, Err(ViewIssue::Budget))));
        let v = row[0].visit;
        assert!(matches!(identify(v, &[], false), Err(ViewIssue::Missing)));
        assert!(matches!(
            identify(v, &[v, v], false),
            Err(ViewIssue::Ambiguous)
        ));
        assert!(matches!(
            identify(v, &[v], true),
            Err(ViewIssue::Counts { .. })
        ));
        let open = index
            .isolate_adaptive([0., 0.31, 0.17], [0., 0.3101, 0.1701], [1., 0., 0.], 0, 0)
            .unwrap();
        let report = open.cross_view([0., 1., 0.], true, 100).unwrap();
        assert!(matches!(
            report.regions[0].checks,
            Err(SelectionIssue::Support(_))
        ));
        assert_eq!(report.tested, 0);
    }
}
