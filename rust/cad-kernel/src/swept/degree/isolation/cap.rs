//! A cap and a contact patch joined at one physical time limit.
//! See lean/CapTransition.lean. The trial boxes are heuristics.
//! Only inclusion, sign, containment and separation tests decide.
use super::*;

/// A single material crossing switches generator on a graph over one
/// origin coordinate. Inward speed is positive on the contact side,
/// negative on the cap side. Count the shared edge exactly once.
#[derive(Debug)]
pub struct CapTransition {
    /// Cap support over the entire region, active on the cap side.
    pub cap: RootBox,
    /// On the contact side, exactly one root inside this tube. On
    /// the other side there is none. The closed seam belongs to both.
    pub contact: SearchBox,
    pub axis: usize,
    pub free: usize,
    /// Range of the seam along the transverse origin coordinate.
    pub span: Span,
    /// Ranges on the low and high walls perpendicular to the free axis.
    pub ends: [Span; 2],
    /// True if the lower transverse side belongs to the cap.
    pub cap_below: bool,
    /// Neighboring region index on each free wall, if proved.
    pub neighbors: [Option<usize>; 2],
    /// Enclosure of the crossing depth over both pieces.
    pub depth: Span,
    /// Integer material counts on the two sides along the ray.
    pub before: usize,
    pub after: usize,
    /// All other ordered visits. Insert the switching visit at slot.
    pub others: Vec<RegionVisit>,
    pub slot: usize,
}
impl CapTransition {
    pub fn exposed(&self) -> bool {
        (self.before == 0) != (self.after == 0)
    }
}

fn contains(big: Box3, small: Box3) -> bool {
    (0..3).all(|k| big[k][0] <= small[k][0] && small[k][1] <= big[k][1])
}
fn separated(a: Box3, b: Box3) -> bool {
    (0..3).any(|k| a[k][1] < b[k][0] || b[k][1] < a[k][0])
}
fn signed(a: Iv, flip: bool) -> Iv {
    if flip {
        -a
    } else {
        a
    }
}

// The first two equations solve for UV as a function of both
// origin and time. The time interval is a parameter, never a
// variable of this two-dimensional inclusion test.
fn lift(sys: &Equations) -> Option<Box3> {
    let [u, v, t] = sys.cell.args;
    let image = isolate::krawczyk::<2>(sys, &[u, v]).ok()??;
    let mut x = [image[0].bounds()?, image[1].bounds()?, t];
    if !(0..2).all(|k| sys.cell.args[k][0] < x[k][0] && x[k][1] < sys.cell.args[k][1]) {
        return None;
    }
    for _ in 0..3 {
        sys.tighten::<2>(&mut x);
    }
    Some(x)
}

fn at_time(sys: &Equations, mut x: Box3, t: f64, flip: bool) -> Option<Iv> {
    let mut cell = sys.cell;
    cell.args[2] = [t; 2];
    x[2] = [t; 2];
    let sub = Equations { cell, ..*sys };
    for _ in 0..4 {
        sub.tighten::<2>(&mut x);
    }
    Some(signed(sub.read(x)?.0[2], flip))
}

// Apply interval Newton on a family of transverse fibers. Strict
// inclusion proves opposite endpoint signs on every fiber.
fn graph(
    sys: &Equations,
    cap: RootBox,
    flip: bool,
) -> Option<(usize, usize, Span, [Span; 2], bool)> {
    let line = sys.line;
    let k = line.k;
    if line.origin[k].lo() != line.origin[k].hi() {
        return None;
    }
    let (g, [a, b, c]) = sys.read(cap.within)?;
    let det = a[0] * b[1] - a[1] * b[0];
    if !g[2].has_zero() || det.has_zero() {
        return None;
    }
    for axis in [(k + 1) % 3, (k + 2) % 3] {
        let free = 3 - k - axis;
        let band = line.origin[axis];
        if band.lo() >= band.hi() || line.origin[free].lo() >= line.origin[free].hi() {
            continue;
        }
        let [x, y] = line.project(c3(std::array::from_fn(|j| if j == axis { 1. } else { 0. })));
        let slope = signed(
            (c[0] * (b[1] * x - a[1] * y) + c[1] * (a[0] * y - b[0] * x)) / det,
            flip,
        );
        let Some(cap_below) = positive(slope) else {
            continue;
        };
        let solve = |f: Iv, mut z: Iv| {
            for _ in 0..5 {
                let m = z.mid();
                let mut p = *line;
                p.origin[axis] = Iv::point(m);
                p.origin[free] = f;
                let sub = Equations { line: &p, ..*sys };
                let h = at_time(&sub, cap.within, cap.within[2][0], flip)?;
                let next = Iv::point(m) - h / slope;
                if z.hi() < next.lo() || next.hi() < z.lo() {
                    return None;
                }
                z = z.meet(next);
            }
            z.bounds()
        };
        let other = line.origin[free];
        let span = solve(other, band)?;
        if band.lo() < span[0] && span[1] < band.hi() {
            let ends = [
                solve(Iv::point(other.lo()), iv(span))?,
                solve(Iv::point(other.hi()), iv(span))?,
            ];
            return Some((axis, free, span, ends, cap_below));
        }
    }
    None
}

fn certify(sys: &Equations, cap: RootBox, roots: &[RootBox], at: usize) -> Option<CapTransition> {
    let Face(i) = sys.cell.generator else {
        return None;
    };
    let env = sys.index.env;
    let rev = env.tool.faces()[i].reversed;
    let end = matches!(cap.unique.generator, End(_));
    let flip = rev ^ end;
    let x = lift(sys)?;
    // The same cap root has already been proved inside the tube.
    // The strict inclusion provides its unique continuation in time.
    let (v, [a, b, c]) = sys.read(x)?;
    let area = a[0] * b[1] - a[1] * b[0];
    if area.has_zero() || !v[2].has_zero() {
        return None;
    }
    let det = dot3(a, cross3(b, c));
    // Reversing time for the end cap negates the speed as well.
    // The two signs cancel in the inward speed derivative.
    if signed(det / area, rev).hi() >= 0. {
        return None;
    }
    let enter = positive(det * sys.line.dir[sys.line.k])?;
    let far = x[2][usize::from(!end)];
    if at_time(sys, x, far, flip)?.hi() >= 0. {
        return None;
    }
    let uv = [iv(x[0]), iv(x[1])];
    if !clip(sys.index, i, uv, 0).or_else(|| clip(sys.index, i, uv, 1))? {
        return None;
    }
    let (axis, free, span, ends, cap_below) = graph(sys, cap, flip)?;
    let p = source(env, Face(i), x)?;
    let pose = Pose::from(sys.index.path.motion_jet(iv(x[2]).0?)?);
    let depth = dot3(sys.line.dir, pose.point(p.at)).bounds()?;

    // A strict slot for the entire tube keeps all other sheets in
    // their original order. Never use the cap's slope to compare
    // depths on the contact side.
    let mut stack = Vec::new();
    for (j, r) in roots.iter().enumerate() {
        if j == at {
            continue;
        }
        if r.unique.generator == Face(i) && !separated(r.within, sys.cell.args) {
            return None;
        }
        let sub = Equations {
            cell: r.unique,
            ..*sys
        };
        if let Some(other) = sub.visit(*r).ok()? {
            stack.push(other);
        }
    }
    depth::order(sys.index, sys.line, sys.poses, &mut stack).ok()?;
    let slot = stack.iter().take_while(|v| v.depth[1] < depth[0]).count();
    if stack[slot..].iter().any(|v| v.depth[0] <= depth[1]) {
        return None;
    }
    stack.insert(
        slot,
        Candidate {
            root: cap,
            depth,
            enter,
        },
    );
    let mut others = scan(stack).ok()?;
    let visit = others.remove(slot);
    Some(CapTransition {
        cap,
        contact: sys.cell,
        axis,
        free,
        span,
        ends,
        cap_below,
        neighbors: [None; 2],
        depth,
        before: visit.before,
        after: visit.after,
        others,
        slot,
    })
}

// All pending support boxes must belong to one physical face chart.
// A failure preserves the original pending domains on the cover.
pub(super) fn resolve(
    index: &SectionIndex,
    node: &RegionNode,
    dir: V,
    roots: &[RootBox],
) -> Option<CapTransition> {
    if !index.deferred.is_empty() {
        return None;
    }
    let mut pending = *node.unresolved.first()?;
    let Face(i) = pending.generator else {
        return None;
    };
    for b in &node.unresolved {
        if b.generator != Face(i) || b.on_sheet {
            return None;
        }
        for k in 0..3 {
            pending.args[k][0] = pending.args[k][0].min(b.args[k][0]);
            pending.args[k][1] = pending.args[k][1].max(b.args[k][1]);
        }
    }
    let proj = Query::region(node.lo, node.hi, dir, &[]).ok()?.projection;
    let poses = Default::default();
    for (at, mut cap) in roots.iter().copied().enumerate() {
        let end = match cap.unique.generator {
            Start(j) if j == i => false,
            End(j) if j == i => true,
            _ => continue,
        };
        let t = index.env.span[usize::from(end)];
        if pending.args[2][usize::from(end)] != t {
            continue;
        }
        let mut sys = Equations {
            index,
            line: &proj,
            cell: cap.unique,
            shared: true,
            poses: &poses,
        };
        sys.restrict(&mut cap);
        sys.cell = pending;
        if !sys.read(cap.within)?.0[2].has_zero() {
            continue;
        }
        let mut seed = pending.args;
        for k in 0..2 {
            seed[k] = iv(seed[k]).hull(iv(cap.within[k])).bounds()?;
        }
        let domain = *index
            .domains
            .get(&Face(i))?
            .iter()
            .find(|&&d| contains(d, seed))?;
        let w = seed[2][1] - seed[2][0];
        for factor in [1.5, 3., 6.] {
            let mut args = seed;
            let far = if end { t - 2. * w } else { t + 2. * w };
            if far <= domain[2][0] || far >= domain[2][1] {
                continue;
            }
            args[2][usize::from(!end)] = far;
            for k in 0..2 {
                let pad = (seed[k][1] - seed[k][0]) * factor;
                args[k] = [
                    (seed[k][0] - pad).max(domain[k][0]),
                    (seed[k][1] + pad).min(domain[k][1]),
                ];
            }
            if !contains(domain, args) || !contains(args, seed) {
                continue;
            }
            sys.cell.args = args;
            if let Some(joint) = certify(&sys, cap, roots, at) {
                return Some(joint);
            }
        }
    }
    None
}

// At the common free wall, put one exact seam point in the other
// region's cap uniqueness box. The cap root, time and zero speed
// then agree. Each transverse interval has just one such zero.
fn shares(index: &SectionIndex, dir: V, a: &ArrangedRegion, b: &ArrangedRegion) -> bool {
    let (Ok(RegionOrder::Transition(p)), Ok(RegionOrder::Transition(q))) = (&a.order, &b.order)
    else {
        return false;
    };
    if p.axis != q.axis
        || p.free != q.free
        || p.cap_below != q.cap_below
        || p.cap.unique.generator != q.cap.unique.generator
        || p.before != q.before
        || p.after != q.after
        || a.hi[p.free] != b.lo[q.free]
        || p.ends[1][0] > q.ends[0][1]
        || q.ends[0][0] > p.ends[1][1]
    {
        return false;
    }
    let poses = Default::default();
    let inside = |from: &CapTransition, to: &CapTransition, target: &ArrangedRegion, end: usize| {
        let [lo, hi] = from.ends[end];
        if !(target.lo[from.axis] < lo && hi < target.hi[from.axis]) {
            return false;
        }
        let mut origin = c3(target.lo);
        origin[from.axis] = Iv::new(lo, hi);
        origin[from.free] = Iv::point(a.hi[from.free]);
        let line = Query::new(origin, dir, None, &[]).projection;
        let mut root = from.cap;
        Equations {
            index,
            line: &line,
            cell: root.unique,
            shared: true,
            poses: &poses,
        }
        .restrict(&mut root);
        contains_lift(index, to.cap.unique, root.within)
    };
    inside(p, q, b, 1) || inside(q, p, a, 0)
}

// Only link reciprocal, unique mates in this arrangement. Leave
// changes of transverse axis or clipped ends for another chart.
pub(super) fn connect(index: &SectionIndex, dir: V, cells: &mut [ArrangedRegion]) {
    use std::collections::BTreeMap;
    let mut walls = BTreeMap::new();
    for (i, r) in cells.iter_mut().enumerate() {
        let Ok(RegionOrder::Transition(c)) = &mut r.order else {
            continue;
        };
        c.neighbors = [None; 2];
        let fixed = 3 - c.axis - c.free;
        for (end, at) in [r.lo[c.free], r.hi[c.free]].into_iter().enumerate() {
            let key = (
                c.axis,
                c.free,
                limit_bits(r.lo[fixed]),
                limit_bits(at),
                c.cap.unique.generator,
            );
            let sides = walls.entry(key).or_insert_with(|| [Vec::new(), Vec::new()]);
            sides[end].push(i);
        }
    }
    let mut matches = BTreeMap::new();
    for [lo, hi] in walls.values() {
        for &i in hi {
            for &j in lo {
                if shares(index, dir, &cells[i], &cells[j]) {
                    for (a, end, b) in [(i, 1, j), (j, 0, i)] {
                        matches
                            .entry((a, end))
                            .and_modify(|m| *m = None)
                            .or_insert(Some(b));
                    }
                }
            }
        }
    }
    for (&(i, end), &other) in &matches {
        let Some(j) = other else { continue };
        if matches.get(&(j, 1 - end)) == Some(&Some(i)) {
            if let Ok(RegionOrder::Transition(c)) = &mut cells[i].order {
                c.neighbors[end] = Some(j);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    fn arc(r: &ArrangedRegion) -> &CapTransition {
        let Ok(RegionOrder::Transition(c)) = &r.order else {
            panic!("missing transition {r:?}")
        };
        c
    }

    #[test]
    fn cap_seams_transport_both_ray_senses_and_both_time_limits() {
        let ball = |x| build::sphere([x, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0.).joined(&ball(4.));
        for reverse in [false, true] {
            let path = Trajectory::bezier_tumble(
                [0.; 3],
                [0., 1., 2., 3.].map(|t| [if reverse { 3. - t } else { t }, 0., 0.]),
                [0.; 3],
            )
            .unwrap();
            let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
            let index = env.section_index(7).unwrap();
            for s in [1., -2.] {
                let dir = [0.25 * s, s, 0.];
                for (i, x) in [0., 3., 4., 7.].into_iter().enumerate() {
                    let end = (i % 2 == 1) ^ reverse;
                    let x_at = |z: f64| x - 0.25 * (1. - z * z).sqrt();
                    let mid = x_at(0.3);
                    let mut cells = Vec::new();
                    for (l, h) in [(0.29, 0.30), (0.30, 0.31)] {
                        let mut cover = index
                            .isolate_adaptive(
                                [mid - 0.01, 0., l],
                                [mid + 0.01, 0., h],
                                dir,
                                0,
                                50000,
                            )
                            .unwrap();
                        cover.recover_support(50000);
                        // Regular selection cannot report the cap over
                        // the whole region. Arrangement has two owners.
                        assert!(cover.select_regions(0, 0)[0].visits.is_err());
                        cells.extend(cover.arrange_regions(0, 0));
                        let c = arc(cells.last().unwrap());
                        assert_eq!(
                            c.cap.unique.generator,
                            if end { End(i / 2) } else { Start(i / 2) }
                        );
                        assert_eq!(c.contact.generator, Face(i / 2));
                        assert_eq!(c.cap_below, i % 2 == 0);
                        assert_eq!(c.before, usize::from(s > 0.));
                        assert_eq!(c.after, usize::from(s < 0.));
                        assert!(c.exposed());
                        let views = cover.cross_exposed(dir, 1, 10000).unwrap();
                        assert_eq!(views.tested, 0);
                        assert!(matches!(
                            views.regions[0].checks,
                            Err(SelectionIssue::Support(_))
                        ));
                        assert_eq!((c.axis, c.free), (0, 2));
                        assert_eq!(c.neighbors, [None; 2]);
                        for (z, span) in [(l, c.ends[0]), (h, c.ends[1])] {
                            let d = s * (0.25 * x + (1. - z * z).sqrt());
                            assert!(span[0] <= x_at(z) && x_at(z) <= span[1]);
                            assert!(c.span[0] <= x_at(z) && x_at(z) <= c.span[1]);
                            assert!(c.depth[0] <= d && d <= c.depth[1]);
                        }
                        // Check the actual selected generator on each
                        // open side against an independent point query.
                        for dx in [-0.006, 0.006] {
                            let o = [mid + dx, 0., (l + h) * 0.5];
                            let mut test = index.isolate_adaptive(o, o, dir, 0, 50000).unwrap();
                            test.recover_support(50000);
                            let visits = test.select_regions(0, 0);
                            let stack = visits[0].visits.as_ref().unwrap();
                            assert_eq!(stack.len(), c.others.len() + 1);
                            let v = stack[c.slot];
                            assert_eq!((v.before, v.after), (c.before, c.after));
                            let g = if (dx < 0.) == c.cap_below {
                                c.cap.unique.generator
                            } else {
                                c.contact.generator
                            };
                            assert_eq!(v.root.unique.generator, g);
                        }
                    }
                    connect(&index, dir, &mut cells);
                    assert_eq!(arc(&cells[0]).neighbors, [None, Some(1)]);
                    assert_eq!(arc(&cells[1]).neighbors, [Some(0), None]);
                    let Ok(RegionOrder::Transition(c)) = &mut cells[1].order else {
                        unreachable!()
                    };
                    c.before += 1;
                    connect(&index, dir, &mut cells);
                    assert_eq!(arc(&cells[0]).neighbors, [None; 2]);
                }
            }
        }
    }
    #[test]
    fn buried_transition_retains_integer_coverage() {
        // The earlier ball's cylinder covers the other ball's
        // near-start rim. Its two extra visits change both counts.
        let ball = |x, y| build::sphere([x, y, 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0., 0.).joined(&ball(-2.2, 0.4));
        let path =
            Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|t| [t, 0., 0.]), [0.; 3])
                .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let x = -0.25 * (1. - 0.3_f64 * 0.3).sqrt();
        for s in [1., -1.] {
            let mut cover = index
                .isolate_adaptive(
                    [x - 0.001, 0., 0.299],
                    [x + 0.001, 0., 0.301],
                    [s * 0.25, s, 0.],
                    0,
                    50000,
                )
                .unwrap();
            cover.recover_support(50000);
            let regions = cover.arrange_regions(0, 0);
            let c = arc(&regions[0]);
            assert_eq!(c.cap.unique.generator, Start(0));
            assert!(!c.exposed());
            assert_eq!((c.before, c.after), if s > 0. { (2, 1) } else { (1, 2) });
            assert_eq!(c.others.len(), 3);
            let report = cover.cross_exposed([-0.25 * s, -s, 0.], 0, 50000).unwrap();
            let checks = report.regions[0].checks.as_ref().unwrap();
            assert_eq!(checks.len(), 2);
            for check in checks {
                assert!(check.visit.exposed());
                let link = check.target.as_ref().unwrap();
                assert!(link.local && link.reversed);
                assert_eq!(check.visit.before, link.visit.after);
                assert_eq!(check.visit.after, link.visit.before);
            }
        }
    }

    #[test]
    fn multiple_pending_contacts_and_a_missing_cap_stay_open() {
        let tool = build::sphere([0.; 3], [0., 0., 1.], 1.).unwrap();
        let path =
            Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|t| [t, 0., 0.]), [0.; 3])
                .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let x = -0.25 * (1. - 0.3_f64 * 0.3).sqrt();
        for (mid, dir, limit) in [(0., [0., 1., 0.], 50000), (x, [0.25, 1., 0.], 0)] {
            let cover = index
                .isolate_adaptive(
                    [mid - 0.001, 0., 0.299],
                    [mid + 0.001, 0., 0.301],
                    dir,
                    0,
                    limit,
                )
                .unwrap();
            let regions = cover.arrange_regions(0, 0);
            assert!(matches!(regions[0].order, Err(SelectionIssue::Support(_))));
        }
    }

    #[test]
    fn cylindrical_source_joins_a_flat_contact_strip() {
        let tool = build::prism(&build::disc([0.; 3], [0., 0., 1.], 1.2), -1., 1.).unwrap();
        let path =
            Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|t| [t, 0., 0.]), [0.; 3])
                .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        for x in [0., 3.] {
            let mut cover = index
                .isolate_adaptive(
                    [x - 0.301, 0., 0.231],
                    [x - 0.299, 0., 0.233],
                    [0.25, 1., 0.],
                    0,
                    50000,
                )
                .unwrap();
            cover.recover_support(50000);
            let cells = cover.arrange_regions(0, 0);
            let c = arc(&cells[0]);
            assert!(c.exposed());
            assert_eq!(c.cap_below, x == 0.);
            assert_eq!((c.axis, c.free), (0, 2));
            let depth = 0.25 * x + 1.2;
            assert!(c.depth[0] <= depth && depth <= c.depth[1]);
            for [a, b] in c.ends {
                assert!(a <= x - 0.3 && x - 0.3 <= b);
            }
        }
    }
}
