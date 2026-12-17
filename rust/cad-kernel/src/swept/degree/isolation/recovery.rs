//! Complete regular branches split by artificial parameter cuts.
//! See lean/SupportRecovery.lean. All changes to a generator's cover
//! are committed together, except certified components strictly
//! separated from the remaining endpoint boxes.
use super::*;

#[path = "family.rs"]
mod family;

fn contains(outer: Box3, inner: Box3) -> bool {
    (0..3).all(|i| outer[i][0] <= inner[i][0] && inner[i][1] <= outer[i][1])
}
fn apart(a: Box3, b: Box3) -> bool {
    (0..3).any(|i| a[i][1] < b[i][0] || b[i][1] < a[i][0])
}
fn width(x: Span) -> f64 {
    x[1] - x[0]
}

struct Recovery<'a> {
    known: Vec<RootBox>,
    tested: &'a mut usize,
    limit: usize,
}

impl Recovery<'_> {
    fn add(&mut self, b: RootBox) -> bool {
        for a in &self.known {
            if contains(a.unique.args, b.within) || contains(b.unique.args, a.within) {
                return true;
            }
            if !apart(a.within, b.within) {
                return false;
            }
        }
        self.known.push(b);
        true
    }

    fn complete<const N: usize>(&mut self, eq: &Equations, domain: Box3) -> bool {
        let axes = eq.cell.axes();
        let bounds: [Span; N] = std::array::from_fn(|k| domain[axes[k]]);
        let mut todo = vec![(std::array::from_fn(|k| eq.cell.args[axes[k]]), 0)];
        'boxes: while let Some((mut x, level)) = todo.pop() {
            let mut image = None;
            for _ in 0..5 {
                if self
                    .known
                    .iter()
                    .any(|r| contains(r.unique.args, eq.lift(x)))
                {
                    continue 'boxes;
                }
                if *self.tested >= self.limit {
                    return false;
                }
                *self.tested += 1;
                match isolate::krawczyk::<N>(eq, &x) {
                    Ok(None) => continue 'boxes,
                    Err(()) => {
                        image = None;
                        break;
                    }
                    Ok(Some(k)) => {
                        let prev = x;
                        image = Some(k);
                        for i in 0..N {
                            x[i] = [x[i][0].max(k[i].lo()), x[i][1].min(k[i].hi())];
                            if x[i][0] > x[i][1] {
                                continue 'boxes;
                            }
                        }
                        if (0..N).all(|i| width(x[i]) >= 0.65 * width(prev[i])) {
                            break;
                        }
                    }
                }
            }
            if let Some(k) = image {
                // Recenter across artificial cuts. The parent chart,
                // including physical endpoints and nonsmooth knots, is fixed.
                let mut grown = x;
                for i in 0..N {
                    let l = x[i][0].min(k[i].lo());
                    let h = x[i][1].max(k[i].hi());
                    let extra =
                        ((h - l) * 0.25).max(l.abs().max(h.abs()).max(1.) * 128. * f64::EPSILON);
                    grown[i] = [(l - extra).max(bounds[i][0]), (h + extra).min(bounds[i][1])];
                }
                if *self.tested >= self.limit {
                    return false;
                }
                *self.tested += 1;
                match isolate::krawczyk::<N>(eq, &grown) {
                    Ok(None) => continue 'boxes,
                    Ok(Some(k))
                        if (0..N).all(|i| grown[i][0] < k[i].lo() && k[i].hi() < grown[i][1]) =>
                    {
                        let unique = SearchBox {
                            args: eq.lift(grown),
                            ..eq.cell
                        };
                        let within = eq.lift(k.map(|w| [w.lo(), w.hi()]));
                        if !self.add(RootBox {
                            unique,
                            within,
                            hit: None,
                        }) {
                            return false;
                        }
                        continue 'boxes;
                    }
                    _ => {}
                }
            }
            if level >= 10 {
                return false;
            }
            let Some((i, m, _)) = (0..N)
                .filter_map(|i| {
                    let m = iv(x[i]).mid();
                    (x[i][0] < m && m < x[i][1]).then(|| (i, m, width(x[i]) / width(bounds[i])))
                })
                .max_by(|a, b| a.2.total_cmp(&b.2))
            else {
                return false;
            };
            let mut y = x;
            x[i][1] = m;
            y[i][0] = m;
            todo.push((y, level + 1));
            todo.push((x, level + 1));
        }
        true
    }
}

// An edge may return to a line far from its vertex while a
// different visit is born at the endpoint. Group touching intervals
// before separating the interior from both endpoint components.
fn interior(pending: &[SearchBox], g: Generator, span: Span) -> Option<Span> {
    let mut intervals = vec![];
    for c in pending.iter().filter(|c| c.generator == g) {
        if c.on_sheet || intervals.len() >= 256 {
            return None;
        }
        intervals.push(c.args[0]);
    }
    intervals.sort_by(|a, b| a[0].total_cmp(&b[0]));
    intervals.dedup_by(|b, a| {
        if b[0] > a[1] {
            return false;
        }
        a[1] = a[1].max(b[1]);
        true
    });
    let left = usize::from(intervals.first()?[0] == span[0]);
    let right = intervals.len() - usize::from(intervals.last()?[1] == span[1]);
    if left >= right || (left == 0 && right == intervals.len()) {
        return None;
    }
    Some([intervals[left][0], intervals[right - 1][1]])
}

// A moving face differentiates S_u x S_v in its third equation.
// Expand each tensor coordinate only through knots where all
// second partials agree. A cap needs just the first partials.
// The original rectangles remain intact for events and cap links.
fn extend(knots: &[f64], p: usize, order: usize, limits: Span, [mut a, mut b]: Span) -> Span {
    let mut first = knots.partition_point(|&x| x < a);
    while limits[0] < a && first > 0 {
        let end = knots.partition_point(|&x| x <= a);
        if first == end || end - first + order > p {
            break;
        }
        a = knots[first - 1].max(limits[0]);
        first = knots.partition_point(|&x| x < a);
    }
    let mut end = knots.partition_point(|&x| x <= b);
    while b < limits[1] && end < knots.len() {
        let first = knots.partition_point(|&x| x < b);
        if first == end || end - first + order > p {
            break;
        }
        b = knots[end].min(limits[1]);
        end = knots.partition_point(|&x| x <= b);
    }
    [a, b]
}

fn chart(index: &SectionIndex, g: Generator, mut d: Box3) -> Box3 {
    let (i, order) = match g {
        Face(i) => (i, 2),
        Start(i) | End(i) => (i, 1),
        _ => return d,
    };
    let Surface::BSpline(_, n) = &index.env.tool.faces()[i].surface else {
        return d;
    };
    let trim = &index.env.domains[i];
    for (k, (knots, p)) in [(&n.uknots, n.du), (&n.vknots, n.dv)]
        .into_iter()
        .enumerate()
    {
        let [a, b] = n.domain()[k];
        d[k] = extend(
            knots,
            p,
            order,
            [a.max(trim.lo[k]), b.min(trim.hi[k])],
            d[k],
        );
    }
    d
}

// At a singleton on a knot every incident span must agree. Never
// choose a one-sided continuation by search order.
fn common_chart(index: &SectionIndex, cell: SearchBox, domains: &[Box3]) -> Option<Box3> {
    let mut charts = domains
        .iter()
        .filter(|&&b| contains(b, cell.args))
        .map(|&d| chart(index, cell.generator, d));
    let domain = charts.next()?;
    charts.all(|d| d == domain).then_some(domain)
}

impl RegionCover<'_, '_, '_> {
    /// Revisit incomplete leaves using at most `limit` additional
    /// interval tests across this cover. A recovered root may straddle
    /// search cuts, never a physical domain or smoothness boundary.
    /// Failures leave the original unresolved boxes in place.
    pub fn recover_support(&mut self, limit: usize) -> usize {
        if !self.index.deferred.is_empty() || limit == 0 {
            return 0;
        }
        let poses = Default::default();
        let mut tested = 0;
        let mut roots = Vec::new();
        let mut todo = vec![(0, 0)];
        while let Some((id, keep)) = todo.pop() {
            if tested >= limit {
                break;
            }
            let node = &mut self.nodes[id];
            roots.truncate(keep);
            roots.extend_from_slice(&node.roots);
            if let Some((_, left)) = node.split {
                todo.push((left + 1, roots.len()));
                todo.push((left, roots.len()));
                continue;
            }
            if node.unresolved.is_empty() {
                continue;
            }
            let start = tested;
            let line = Query::new(
                [0, 1, 2].map(|k| Iv::new(node.lo[k], node.hi[k])),
                self.dir,
                None,
                &[],
            )
            .projection;
            let generators: std::collections::BTreeSet<_> =
                node.unresolved.iter().map(|c| c.generator).collect();
            for g in generators {
                if tested >= limit {
                    break;
                }
                let Some(domains) = self.index.domains.get(&g) else {
                    continue;
                };
                let known: Vec<_> = roots
                    .iter()
                    .copied()
                    .filter(|r| r.unique.generator == g)
                    .collect();
                let n = known.len();
                let stop = limit.min(tested.saturating_add(256));
                let mut attempt = Recovery {
                    known,
                    tested: &mut tested,
                    limit: stop,
                };
                let mut core = None;
                loop {
                    let remove = |c: &SearchBox| {
                        c.generator == g
                            && core
                                .is_none_or(|[a, b]: Span| a <= c.args[0][0] && c.args[0][1] <= b)
                    };
                    let complete = node.unresolved.iter().filter(|c| remove(c)).all(|&cell| {
                        let Some(domain) = common_chart(self.index, cell, domains) else {
                            return false;
                        };
                        let sys = Equations {
                            index: self.index,
                            line: &line,
                            cell,
                            shared: true,
                            poses: &poses,
                        };
                        if cell.on_sheet || matches!(g, Face(_)) {
                            attempt.complete::<3>(&sys, domain)
                        } else {
                            attempt.complete::<2>(&sys, domain)
                        }
                    });
                    let complete = complete
                        || (core.is_none() && *attempt.tested < stop && {
                            attempt.known.truncate(n);
                            attempt.family(self.index, node, self.dir, g, &poses)
                        });
                    if complete {
                        let new = &attempt.known[n..];
                        // A grown inclusion box can cross the partition.
                        // Require its *root bound* to miss every retained
                        // fragment, even if the original seeds were apart.
                        if core.is_none()
                            || node
                                .unresolved
                                .iter()
                                .filter(|b| b.generator == g && !remove(b))
                                .all(|b| new.iter().all(|r| apart(r.within, b.args)))
                        {
                            node.roots.extend_from_slice(new);
                            node.unresolved.retain(|c| !remove(c));
                        }
                        break;
                    }
                    let Edge(i) = g else { break };
                    if core.is_some() || *attempt.tested >= stop {
                        break;
                    }
                    core = interior(
                        &node.unresolved,
                        g,
                        self.index.env.tool[self.index.env.edges[i]].t,
                    );
                    if core.is_none() {
                        break;
                    }
                    attempt.known.truncate(n);
                }
            }
            node.tested += tested - start;
        }
        self.tested += tested;
        tested
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{build, geom::Frame};

    fn translate() -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [[0.; 3], [1., 0., 0.], [2., 0., 0.], [3., 0., 0.]],
            [0.; 3],
        )
        .unwrap()
    }

    #[test]
    fn contact_needs_one_more_derivative_than_a_cap() {
        let k = [0., 0., 0., 0., 0.25, 0.5, 0.5, 0.75, 1., 1., 1., 1.];
        let limits = [0.1, 0.9];
        assert_eq!(extend(&k, 3, 2, limits, [0.1, 0.25]), [0.1, 0.5]);
        assert_eq!(extend(&k, 3, 2, limits, [0.75, 0.9]), [0.5, 0.9]);
        assert_eq!(extend(&k, 3, 1, limits, [0.25, 0.5]), limits);
        assert_eq!(extend(&k, 3, 1, limits, [0.5, 0.75]), limits);
    }

    #[test]
    fn interior_returns_are_separated_from_both_endpoint_chains() {
        let group = |a, b| SearchBox {
            generator: Edge(3),
            on_sheet: false,
            args: [[a, b], [0.; 2], [0., 1.]],
        };
        let mut pending = [
            group(6., 7.),
            group(2., 3.),
            group(5., 5.5),
            group(0., 2.),
            group(4., 5.),
            group(6.5, 8.),
        ];
        let find = |p: &[SearchBox]| interior(p, Edge(3), [0., 8.]);
        assert_eq!(find(&pending), Some([4., 5.5]));
        pending.reverse();
        assert_eq!(find(&pending), Some([4., 5.5]));
        pending[1] = group(3., 5.);
        assert_eq!(find(&pending), None);
    }

    #[test]
    fn simple_knots_allow_one_visit_across_a_whole_origin_box() {
        use crate::nurbs::BSpline;
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|v| [v, 0.6 * v, 0.4 * v]),
            [0.; 3],
        )
        .unwrap();
        // Same straight edges. Degree two with a simple knot is C1.
        // A double knot supplies only C0 from multiplicity alone.
        for double in [false, true] {
            let b = build::block([-1.; 3], [1.; 3]).unwrap();
            let mut edit = b.clone().edit();
            for id in b.edge_ids() {
                let edge = b.edge(id);
                let [a, b] = edge.v.map(|v| b[v].p);
                if a[2] == b[2] {
                    continue;
                }
                let mut knots = vec![0., 0., 0., 0.5, 1., 1., 1.];
                if double {
                    knots.insert(3, 0.5)
                }
                let poles = knots[1..knots.len() - 1]
                    .windows(2)
                    .map(|w| {
                        let t = (w[0] + w[1]) * 0.5;
                        [0, 1, 2].map(|k| a[k] + t * (b[k] - a[k]))
                    })
                    .collect();
                let spline = BSpline::of(2, knots, poles, None, false);
                edit.replace_edge(
                    id,
                    EdgeCurve::Curve(Curve::BSpline(spline.into())),
                    [0., 1.],
                    edge.v,
                );
            }
            let tool = edit.finish_checked(1e-8).unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
            let index = env.section_index(7).unwrap();
            let mut cover = index
                .isolate_adaptive(
                    [1.3299, 0., 0.1319],
                    [1.3301, 0., 0.1321],
                    [0., 1., 0.],
                    0,
                    50000,
                )
                .unwrap();
            assert!(!cover.nodes()[0].unresolved.is_empty());
            cover.recover_support(5000);
            let mut regions = cover.select_regions(0, 0);
            let result = regions.remove(0).visits;
            if double {
                assert!(!cover.nodes()[0].unresolved.is_empty());
                assert!(result.is_err());
            } else {
                let visits = result.unwrap();
                assert_eq!(visits.len(), 2);
                assert!(visits.iter().all(|v| v.exposed()));
                let [lo, hi] = visits[0].root.within[0];
                assert!(lo < 0.5 && 0.5 < hi);
            }
        }
    }

    #[test]
    fn regular_recovery_is_budgeted_and_keeps_both_cap_preimages() {
        let b = build::ball(&Frame::new([0.; 3], [0., 0., 1.], [0., 1., 0.]), 1.).unwrap();
        let path = translate();
        let env = Envelope::new(&b, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let mut cover = index
            .isolate_adaptive(
                [0., -0.8655, -0.0605],
                [0., -0.851125, -0.046125],
                [1., 0., 0.],
                0,
                30000,
            )
            .unwrap();
        let before = cover.nodes()[0].unresolved.len();
        assert!(before > 0);
        assert_eq!(cover.recover_support(0), 0);
        assert_eq!(cover.recover_support(1), 1);
        assert_eq!(cover.nodes()[0].unresolved.len(), before);
        let n = cover.tested();
        let work = cover.recover_support(2000);
        assert!(work > 0 && work <= 2000);
        assert_eq!(cover.tested(), n + work);
        assert!(cover.nodes()[0].unresolved.is_empty());
        assert_eq!(cover.recover_support(100), 0);
        for g in [Start(0), End(0)] {
            assert_eq!(
                cover.nodes()[0]
                    .roots
                    .iter()
                    .filter(|r| r.unique.generator == g)
                    .count(),
                2
            );
        }
        assert_eq!(
            cover.select_regions(0, 0)[0].visits.as_ref().unwrap().len(),
            2
        );
    }

    #[test]
    fn transverse_changes_preserve_the_complete_order_exchange_cycle() {
        // The two source meridians lie on the outer silhouette. The
        // projection is a rectangle, with no seam seeds or radial masks.
        let ball =
            |x| build::ball(&Frame::new([x, 0., 0.], [0., 0., 1.], [0., 1., 0.]), 1.).unwrap();
        let b = ball(0.).joined(&ball(4.));
        let path = translate();
        let env = Envelope::new(&b, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let mut cover = index
            .isolate_adaptive(
                [0., -0.923, -0.923],
                [0., 0.917, 0.917],
                [1., 0., 0.],
                12,
                1_500_000,
            )
            .unwrap();
        let extra = cover.recover_support(2_000_000);
        assert_eq!(
            cover.tested(),
            cover.nodes().iter().map(|n| n.tested).sum::<usize>()
        );
        let mut cells = cover.arrange_regions(8, 400_000);
        let mut arcs = 0;
        let mut pending = 0;
        let mut changes = 0;
        let mut swaps = 0;
        let mut first = None;
        for (i, r) in cells.iter().enumerate() {
            // The exact answer is used only to check the output.
            let radius = Iv::new(r.lo[1], r.hi[1]).square() + Iv::new(r.lo[2], r.hi[2]).square();
            let touches = radius.lo() <= 0.75 && radius.hi() >= 0.75;
            let Ok(RegionOrder::Exchange(x)) = &r.order else {
                assert!(!touches, "missing seam in {r:?}");
                pending += usize::from(r.order.is_err());
                continue;
            };
            first.get_or_insert(i);
            arcs += 1;
            assert!(touches && x.exposed());
            assert_eq!(x.first, 1);
            let a = x.lower.iter().filter(|v| v.exposed()).count();
            let b = x.upper.iter().filter(|v| v.exposed()).count();
            assert!(matches!((a, b), (4, 2) | (2, 4)));
            for (t, f) in x.ends.into_iter().zip(x.free_ends.unwrap()) {
                let residual = iv(t).square() + iv(f).square() - Iv::point(0.75);
                assert!(residual.has_zero(), "{t:?} {f:?}");
            }
            for link in x.neighbors {
                let to = link.expect("unmatched endpoint on interior circle");
                let Ok(RegionOrder::Exchange(y)) = &cells[to.region].order else {
                    panic!()
                };
                changes += usize::from(x.axis != y.axis);
                swaps += usize::from(to.swapped);
            }
        }
        let start = first.unwrap();
        let cycle = ArrangedRegion::exchange_cycle(&cells, start).unwrap();
        assert_eq!(cycle.len(), arcs);
        assert!(changes > 0 && swaps > 0);
        eprintln!("exchange circle: regions {} pending {pending} arcs {arcs} axis changes {} swaps {} tests {} recovery {extra}",cells.len(),changes/2,swaps/2,cover.tested());
        // The same two support identities return globally, even though
        // each chart can reverse the lower/upper naming convention.
        for step in &cycle {
            let Ok(RegionOrder::Exchange(c)) = &cells[step.region].order else {
                panic!()
            };
            let side = if step.swapped { &c.upper } else { &c.lower };
            let Ok(RegionOrder::Exchange(seed)) = &cells[start].order else {
                panic!()
            };
            for j in 0..2 {
                assert_eq!(
                    side[c.first + j].root.unique.generator,
                    seed.lower[seed.first + j].root.unique.generator
                );
            }
        }
        let Ok(RegionOrder::Exchange(c)) = &mut cells[start].order else {
            panic!()
        };
        let to = c.neighbors[1].take().unwrap();
        assert!(ArrangedRegion::exchange_cycle(&cells, start).is_none());
        // Make both links reciprocal but introduce an odd permutation.
        let Ok(RegionOrder::Exchange(c)) = &mut cells[start].order else {
            panic!()
        };
        c.neighbors[1] = Some(ExchangeLink {
            swapped: !to.swapped,
            ..to
        });
        let Ok(RegionOrder::Exchange(c)) = &mut cells[to.region].order else {
            panic!()
        };
        c.neighbors[to.end].as_mut().unwrap().swapped = !to.swapped;
        assert!(ArrangedRegion::exchange_cycle(&cells, start).is_none());
    }
}
