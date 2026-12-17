//! Overlap checks between two independent line projections. Each
//! successful link covers the entire first visit. See ViewTransfer.lean.
use super::*;

/// New target-view support tests and results in source leaf order.
#[derive(Debug)]
pub struct ViewReport {
    pub tested: usize,
    pub regions: Vec<ViewRegion>,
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
    let row = match r.unique.generator {
        Face(_) => c,
        Start(_) | End(_) => c3([0., 0., 1.]),
        Edge(_) | Knot(..) => c3([0., 1., 0.]),
    };
    let area = dot3(a, cross3(b, row)) * line.dir[line.k];
    (!area.has_zero()).then(|| area.lo() > 0.)
}

fn identify(
    v: RegionVisit,
    stack: &[RegionVisit],
    reversed: bool,
) -> Result<RegionVisit, ViewIssue> {
    let possible = |q: &&RegionVisit| {
        let (a, b) = (v.root, q.root);
        a.unique.generator == b.unique.generator
            && a.unique.on_sheet == b.unique.on_sheet
            && (0..3).all(|i| a.within[i][0] <= b.within[i][1] && b.within[i][0] <= a.within[i][1])
    };
    // The actual root is in the target stack at every mapped origin.
    // Rule out all competitors over the whole footprint, including
    // other visits of the same generator. Never use nearest depth.
    let mut matches = stack.iter().filter(possible);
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
        let target = Query::region([0.; 3], [0.; 3], dir, &[])?.projection;
        let mut tested = 0;
        let poses = Default::default();
        let mut regions = Vec::new();
        for cell in self.select_regions(0, 0) {
            let origin = [0, 1, 2].map(|k| Iv::new(cell.lo[k], cell.hi[k]));
            let from = Query::new(origin, self.dir, None, &[]).projection;
            let mut transfer = |v: RegionVisit| -> Result<ViewLink, ViewIssue> {
                if tested >= limit {
                    return Err(ViewIssue::Budget);
                }
                let a = positive_area(self.index, &from, &poses, v.root)
                    .ok_or(ViewIssue::Transversality)?;
                let b = positive_area(self.index, &target, &poses, v.root)
                    .ok_or(ViewIssue::Transversality)?;
                let origins = footprint(self.index, origin, from.dir, v, &target)
                    .ok_or(ViewIssue::Enclosure)?;
                let mut cover = self
                    .index
                    .isolate_adaptive(
                        origins.map(|x| x[0]),
                        origins.map(|x| x[1]),
                        dir,
                        0,
                        limit - tested,
                    )
                    .map_err(|_| ViewIssue::Enclosure)?;
                tested += cover.tested();
                tested += cover.recover_support(limit - tested);
                let stack = cover
                    .select_regions(0, 0)
                    .pop()
                    .unwrap()
                    .visits
                    .map_err(ViewIssue::Target)?;
                let reversed = a != b;
                let visit = identify(v, &stack, reversed)?;
                Ok(ViewLink {
                    origins,
                    visit,
                    reversed,
                })
            };
            let checks = cell.visits.map(|stack| {
                stack
                    .into_iter()
                    .filter(|v| !exposed_only || v.exposed())
                    .map(|visit| ViewCheck {
                        visit,
                        target: transfer(visit),
                    })
                    .collect()
            });
            regions.push(ViewRegion {
                lo: cell.lo,
                hi: cell.hi,
                checks,
            });
        }
        Ok(ViewReport { tested, regions })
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
