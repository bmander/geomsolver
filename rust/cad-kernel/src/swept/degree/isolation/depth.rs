//! Compare depths at the same line origin. See lean/DepthGap.lean.
use super::*;

#[derive(Clone, Copy)]
struct Depth {
    center: Iv,
    slope: [Iv; 2],
}

impl Equations<'_, '_, '_> {
    // Differentiate the implicit equations along a segment of origins.
    // The right side is (project(delta), 0). Append the fixed-coordinate
    // equation for a two-parameter support. The depth row times the
    // inverse Jacobian gives the response to the projected displacement.
    fn slope(&self, x: Box3) -> Option<[Iv; 2]> {
        let (_, [a, b, c]) = self.read(x)?;
        let g = self.cell.generator;
        let c = match g {
            Face(_) => c,
            Start(_) | End(_) => c3([0., 0., 1.]),
            Edge(_) | Knot(..) => c3([0., 1., 0.]),
        };
        let bc = cross3(b, c);
        let det = dot3(a, bc);
        if det.has_zero() {
            return None;
        }
        let mut src = source(self.index.env, g, x)?;
        if let Face(i) = g {
            if let Surface::BSpline(_, net) = &self.index.env.tool.faces()[i].surface {
                // Use the same one-sided partials as the contact row.
                if let Some((q, _)) =
                    net.contact_span([self.cell.args[0], self.cell.args[1]], [x[0], x[1]])
                {
                    if !q.proved {
                        return None;
                    }
                    src = q;
                }
            }
        }
        let m = Pose::from(self.index.path.motion_jet(iv(x[2]).0?)?);
        let row = [
            matrix(m.r, src.d[0]),
            matrix(m.r, src.d[1]),
            m.velocity(src.at),
        ]
        .map(|v| dot3(self.line.dir, v));
        Some([bc, cross3(c, a)].map(|v| dot3(row, v) / det))
    }

    fn center_depth(&self, mut root: RootBox) -> Option<Iv> {
        self.restrict(&mut root);
        let x = root.within;
        let src = source(self.index.env, root.unique.generator, x)?;
        let m = Pose::from(self.index.path.motion_jet(iv(x[2]).0?)?);
        Some(dot3(self.line.dir, m.point(src.at)))
    }
}

fn gap(a: Depth, b: Depth, delta: [Iv; 2]) -> Iv {
    b.center - a.center
        + (b.slope[0] - a.slope[0]) * delta[0]
        + (b.slope[1] - a.slope[1]) * delta[1]
}

pub(super) fn order(
    index: &SectionIndex,
    proj: &Projection,
    poses: &PoseCache,
    stack: &mut [Candidate],
) -> Result<(), SelectionIssue> {
    stack.sort_unstable_by(|a, b| a.depth[0].total_cmp(&b.depth[0]));
    let mut start = 0;
    while start < stack.len() {
        // Only spend the extra evaluations on connected groups of
        // overlapping intervals. A wide interval may contain many
        // disjoint ones. Reorder the entire group together.
        let mut end = start + 1;
        let mut high = stack[start].depth[1];
        while end < stack.len() && stack[end].depth[0] <= high {
            high = high.max(stack[end].depth[1]);
            end += 1;
        }
        if end - start > 1 {
            relative_order(index, proj, poses, &mut stack[start..end])?;
        }
        start = end;
    }
    Ok(())
}

fn relative_order(
    index: &SectionIndex,
    proj: &Projection,
    poses: &PoseCache,
    stack: &mut [Candidate],
) -> Result<(), SelectionIssue> {
    let mid = proj
        .origin
        .map(|w| Iv::point(w.mid().clamp(w.lo(), w.hi())));
    let center = Projection {
        origin: mid,
        ..*proj
    };
    let delta = proj.project(sub3(proj.origin, mid));
    let mut group = Vec::with_capacity(stack.len());
    for &v in stack.iter() {
        let sys = Equations {
            index,
            line: proj,
            cell: v.root.unique,
            shared: true,
            poses,
        };
        let slope = sys.slope(v.root.within).unwrap_or([Iv::ANY; 2]);
        let at = Equations {
            line: &center,
            ..sys
        };
        let center = at.center_depth(v.root).unwrap_or(Iv::ANY).meet(iv(v.depth));
        group.push((v, Depth { center, slope }));
    }
    // Center order is only a proposal. Every adjacent pair must
    // separate on the full box, either absolutely or by its gap.
    group.sort_unstable_by(|a, b| a.1.center.lo().total_cmp(&b.1.center.lo()));
    for pair in group.windows(2) {
        let [(a, da), (b, db)] = [pair[0], pair[1]];
        if a.depth[1] >= b.depth[0] && !(gap(da, db, delta).lo() > 0.) {
            return Err(SelectionIssue::Depth(Box::new([a.root, b.root])));
        }
    }
    for (dst, (v, _)) in stack.iter_mut().zip(group) {
        *dst = v;
    }
    Ok(())
}

/// Identity of an endpoint in the original arrangement and transport
/// of the two visit names. When swapped, lower on this arc corresponds
/// to upper on the other arc.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExchangeLink {
    pub region: usize,
    pub end: usize,
    pub swapped: bool,
}

/// A unique graph over the other varying origin coordinate, or a
/// single transverse root on a 1D region. The branch at `lower[first]`
/// continues to `upper[first+1]`, and conversely. Every other index is
/// fixed. The side stacks apply on open sides of the graph.
#[derive(Debug)]
pub struct DepthExchange {
    /// Transverse coordinate in origin space.
    pub axis: usize,
    /// Outer bound on the graph coordinate over the entire strip.
    pub span: Span,
    /// Bounds on the transverse coordinate at the low and high ends
    /// of the free coordinate. Identical for a single fiber.
    pub ends: [Span; 2],
    /// Free coordinate ranges at the two ends, in increasing order.
    /// A clipped arc can terminate on a transverse wall. None in 1D.
    pub free_ends: Option<[Span; 2]>,
    /// For each end, the region index on the opposite side of the
    /// shared cut, in the original arrange_regions result. None means
    /// an outer boundary or no established continuation.
    pub neighbors: [Option<ExchangeLink>; 2],
    /// Derivative of depth(second) - depth(first), in lower stack
    /// identity order, with respect to increasing transverse coordinate.
    pub derivative: Span,
    pub first: usize,
    pub lower: Vec<RegionVisit>,
    pub upper: Vec<RegionVisit>,
}
impl DepthExchange {
    /// Material incidence. A buried exchange has no exposed half-sheet.
    pub fn exposed(&self) -> bool {
        self.lower[self.first..self.first + 2]
            .iter()
            .chain(&self.upper[self.first..self.first + 2])
            .any(RegionVisit::exposed)
    }
}

fn same_branch(a: RootBox, b: RootBox) -> bool {
    a.unique.generator == b.unique.generator
        && a.unique.on_sheet == b.unique.on_sheet
        && a.unique.args == b.unique.args
}

// Check the two lists with just one member of the proposed pair at a
// time. Each must be strictly ordered on the WHOLE region. Equal slots
// then rule out a third visit between the two at any origin.
pub(super) fn exchange(
    index: &SectionIndex,
    proj: &Projection,
    poses: &PoseCache,
    stack: &[Candidate],
    pair: [RootBox; 2],
) -> Result<Option<DepthExchange>, SelectionIssue> {
    let mut sides = [Vec::new(), Vec::new()];
    let mut slots = [0; 2];
    for i in 0..2 {
        let row = &mut sides[i];
        row.extend(
            stack
                .iter()
                .copied()
                .filter(|v| !same_branch(v.root, pair[1 - i])),
        );
        if row.len() + 1 != stack.len() || order(index, proj, poses, row).is_err() {
            return Ok(None);
        }
        let Some(slot) = row.iter().position(|v| same_branch(v.root, pair[i])) else {
            return Ok(None);
        };
        slots[i] = slot;
    }
    let first = slots[0];
    if slots[1] != first
        || sides[0]
            .iter()
            .zip(&sides[1])
            .enumerate()
            .any(|(j, (a, b))| j != first && !same_branch(a.root, b.root))
    {
        return Ok(None);
    }
    let Some(Graph {
        axis,
        span,
        ends,
        free_ends,
        rate,
    }) = graph(index, proj, poses, pair)
    else {
        return Ok(None);
    };
    let [mut ab, mut ba] = sides;
    ab.insert(first + 1, ba[first]);
    ba.insert(first + 1, ab[first]);
    let mut lower = scan(ab)?;
    let mut upper = scan(ba)?;
    // Positive rate means the second branch was earlier at the low end.
    let derivative = if rate.lo() > 0. {
        std::mem::swap(&mut lower, &mut upper);
        -rate
    } else {
        rate
    };
    Ok(Some(DepthExchange {
        axis,
        span,
        ends,
        free_ends,
        neighbors: [None; 2],
        derivative: [derivative.lo(), derivative.hi()],
        first,
        lower,
        upper,
    }))
}

struct Graph {
    axis: usize,
    span: Span,
    ends: [Span; 2],
    free_ends: Option<[Span; 2]>,
    rate: Iv,
}

// Strict interval Newton inclusion simultaneously brackets a unique
// zero for every fiber. No corner sampling. See DepthExchange.lean.
fn graph(
    index: &SectionIndex,
    proj: &Projection,
    poses: &PoseCache,
    pair: [RootBox; 2],
) -> Option<Graph> {
    let axes: Vec<_> = (0..3)
        .filter(|&k| proj.origin[k].lo() < proj.origin[k].hi())
        .collect();
    if axes.is_empty() || axes.len() > 2 {
        return None;
    }
    let sys = pair.map(|root| Equations {
        index,
        line: proj,
        cell: root.unique,
        shared: true,
        poses,
    });
    let slopes = [sys[0].slope(pair[0].within)?, sys[1].slope(pair[1].within)?];
    let rate = |axis| {
        let mut e = zero();
        e[axis] = Iv::point(1.);
        let [x, y] = proj.project(e);
        (slopes[1][0] - slopes[0][0]) * x + (slopes[1][1] - slopes[0][1]) * y
    };
    let mid = proj
        .origin
        .map(|w| Iv::point(w.mid().clamp(w.lo(), w.hi())));
    let point_gap = |origin| {
        let line = Projection { origin, ..*proj };
        let depth = |i: usize| {
            Equations {
                index,
                line: &line,
                cell: pair[i].unique,
                shared: true,
                poses,
            }
            .center_depth(pair[i])
        };
        Some(depth(1)? - depth(0)?)
    };
    // Given existence on a side, contract in the varying coordinate.
    let refine = |mut origin: I3, k: usize, mut x: Iv, r: Iv| {
        for _ in 0..10 {
            origin[k] = Iv::point(x.mid().clamp(x.lo(), x.hi()));
            let Some(g) = point_gap(origin) else {
                break;
            };
            let q = x.meet(origin[k] - g / r);
            if q.hi() - q.lo() >= 0.9 * (x.hi() - x.lo()) {
                break;
            }
            x = q;
        }
        [x.lo(), x.hi()]
    };
    let center = point_gap(mid)?;
    for &axis in &axes {
        let r = rate(axis);
        if r.has_zero() || r.bounds().is_none() {
            continue;
        }
        let free = axes.iter().copied().find(|&k| k != axis);
        let range = proj.origin[axis];
        let on_slice = if let Some(j) = free {
            center + rate(j) * (proj.origin[j] - mid[j])
        } else {
            center
        };
        let strip = mid[axis] - on_slice / r;
        if !(range.lo() < strip.lo() && strip.hi() < range.hi()) {
            continue;
        }
        let ends = [false, true].map(|high| {
            let mut origin = mid;
            if let Some(j) = free {
                let side = proj.origin[j];
                origin[j] = Iv::point(if high { side.hi() } else { side.lo() });
            }
            refine(origin, axis, strip, r)
        });
        let free_ends = free.map(|j| [[proj.origin[j].lo(); 2], [proj.origin[j].hi(); 2]]);
        return Some(Graph {
            axis,
            span: [strip.lo(), strip.hi()],
            ends,
            free_ends,
            rate: r,
        });
    }
    // The graph can cross adjacent sides instead of spanning a strip.
    // Strict monotonicity in both coordinates reduces the fiber domain
    // to one interval. Each side has at most one root. A corner tie or
    // failure to separate the two ends remains unresolved.
    if axes.len() != 2 {
        return None;
    }
    let axis = axes[0];
    let free = axes[1];
    let r = rate(axis);
    let s = rate(free);
    if r.has_zero() || s.has_zero() {
        return None;
    }
    let edges = |k: usize| [proj.origin[k].lo(), proj.origin[k].hi()];
    let mut sign = [[false; 2]; 2];
    for (i, x) in edges(axis).into_iter().enumerate() {
        for (j, y) in edges(free).into_iter().enumerate() {
            let mut p = mid;
            p[axis] = Iv::point(x);
            p[free] = Iv::point(y);
            sign[i][j] = positive(point_gap(p)?)?;
        }
    }
    let mut cuts = Vec::new();
    for j in 0..2 {
        if sign[0][j] != sign[1][j] {
            let mut p = mid;
            let y = edges(free)[j];
            p[free] = Iv::point(y);
            cuts.push((refine(p, axis, proj.origin[axis], r), [y; 2]));
        }
        if sign[j][0] != sign[j][1] {
            let mut p = mid;
            let x = edges(axis)[j];
            p[axis] = Iv::point(x);
            cuts.push(([x; 2], refine(p, free, proj.origin[free], s)));
        }
    }
    if cuts.len() != 2 {
        return None;
    }
    cuts.sort_by(|a, b| a.1[0].total_cmp(&b.1[0]));
    if cuts[0].1[1] >= cuts[1].1[0] {
        return None;
    }
    let ends = [cuts[0].0, cuts[1].0];
    let span = [ends[0][0].min(ends[1][0]), ends[0][1].max(ends[1][1])];
    Some(Graph {
        axis,
        span,
        ends,
        free_ends: Some([cuts[0].1, cuts[1].1]),
        rate: r,
    })
}

// A wall fixes one varying origin coordinate. Arcs on opposite sides
// of it may use either transverse axis, or terminate on a clipped side.
#[derive(Clone, Copy)]
struct End {
    region: usize,
    end: usize,
    along: Span,
}

fn arc(r: &ArrangedRegion) -> &DepthExchange {
    let Ok(RegionOrder::Exchange(x)) = &r.order else {
        unreachable!()
    };
    x
}

// Put one tied origin and both its roots in the other chart's
// uniqueness domains. The same wall cannot contain another crossing
// there. See DepthExchange.endpoint and ExchangeCycle.sectors.
fn continues(
    index: &SectionIndex,
    dir: V,
    regions: &[ArrangedRegion],
    along: usize,
    wall: usize,
    a: End,
    b: End,
) -> Option<bool> {
    let poses = Default::default();
    let cut = regions[a.region].hi[wall];
    let inside = |a: End, b: End, swapped: bool| {
        let x = arc(&regions[a.region]);
        let target = &regions[b.region];
        let y = arc(target);
        let [l, h] = a.along;
        if !(target.lo[along] < l && h < target.hi[along]) {
            return false;
        }
        let mut origin = c3(target.lo);
        origin[wall] = Iv::point(cut);
        origin[along] = Iv::new(l, h);
        let line = Query::new(origin, dir, None, &[]).projection;
        let (lower, upper) = if swapped {
            (&y.upper, &y.lower)
        } else {
            (&y.lower, &y.upper)
        };
        (0..2).all(|i| {
            let p = x.lower[x.first + i];
            let q = lower[y.first + i];
            let same_label =
                |p: RegionVisit, q: RegionVisit| p.before == q.before && p.after == q.after;
            if !same_label(p, q)
                || !same_label(x.upper[x.first + i], upper[y.first + i])
                || p.root.unique.generator != q.root.unique.generator
                || p.root.unique.on_sheet != q.root.unique.on_sheet
            {
                return false;
            }
            let mut root = p.root;
            Equations {
                index,
                line: &line,
                cell: root.unique,
                shared: true,
                poses: &poses,
            }
            .restrict(&mut root);
            (0..3).all(|k| {
                let [lo, hi] = q.root.unique.args[k];
                let [u, v] = root.within[k];
                lo <= u && v <= hi
            })
        })
    };
    [false, true]
        .into_iter()
        .find(|&swap| inside(a, b, swap) || inside(b, a, swap))
}

// Each side of a cut is partitioned into intervals with disjoint
// interiors. Merge the sorted sides. Only use on a single disjoint
// cover with a common index, projection and direction.
pub(super) fn connect(index: &SectionIndex, dir: V, regions: &mut [ArrangedRegion]) {
    use std::collections::BTreeMap;
    let mut cuts = BTreeMap::new();
    for (region, r) in regions.iter().enumerate() {
        let Ok(RegionOrder::Exchange(x)) = &r.order else {
            continue;
        };
        let Some(ends) = x.free_ends else {
            continue;
        };
        let Some(free) = (0..3).find(|&k| k != x.axis && r.lo[k] < r.hi[k]) else {
            continue;
        };
        let fixed = 3 - free - x.axis;
        for (end, y) in ends.into_iter().enumerate() {
            let t = x.ends[end];
            for (wall, along, at, span) in [(free, x.axis, y, t), (x.axis, free, t, y)] {
                let side = if at == [r.lo[wall]; 2] {
                    0
                } else if at == [r.hi[wall]; 2] {
                    1
                } else {
                    continue;
                };
                let key = (along, wall, limit_bits(r.lo[fixed]), limit_bits(at[0]));
                cuts.entry(key).or_insert_with(|| [Vec::new(), Vec::new()])[side].push(End {
                    region,
                    end,
                    along: span,
                });
                break;
            }
        }
    }
    for ((along, wall, _, _), [mut starts, mut ends]) in cuts {
        for side in [&mut starts, &mut ends] {
            side.sort_unstable_by(|i, j| {
                regions[i.region].lo[along].total_cmp(&regions[j.region].lo[along])
            });
        }
        let (mut i, mut j) = (0, 0);
        while i < ends.len() && j < starts.len() {
            let (a, b) = (ends[i], starts[j]);
            let (u, v) = (regions[a.region].hi[along], regions[b.region].hi[along]);
            if u > regions[b.region].lo[along] && v > regions[a.region].lo[along] {
                if let Some(swapped) = continues(index, dir, regions, along, wall, a, b) {
                    for (here, other) in [(a, b), (b, a)] {
                        if let Ok(RegionOrder::Exchange(x)) = &mut regions[here.region].order {
                            x.neighbors[here.end] = Some(ExchangeLink {
                                region: other.region,
                                end: other.end,
                                swapped,
                            });
                        }
                    }
                }
            }
            if u <= v {
                i += 1;
            }
            if v <= u {
                j += 1;
            }
        }
    }
}

impl ArrangedRegion {
    /// Trace the component beginning at the low free-coordinate end
    /// of an exchange. Each item gives its entering end and cumulative
    /// permutation relative to the initial lower-side order. Require
    /// reciprocal links, exact return and identity of both branch names.
    /// None for a non-exchange, a broken link or an unclosed component.
    pub fn exchange_cycle(regions: &[Self], start: usize) -> Option<Vec<ExchangeLink>> {
        let get = |i: usize| match &regions.get(i)?.order {
            Ok(RegionOrder::Exchange(x)) => Some(x.as_ref()),
            _ => None,
        };
        let mut path = Vec::new();
        let mut here = ExchangeLink {
            region: start,
            end: 0,
            swapped: false,
        };
        loop {
            if path.len() >= regions.len() {
                return None;
            }
            path.push(here);
            let exit = 1 - here.end;
            let to = get(here.region)?.neighbors[exit]?;
            let back = *get(to.region)?.neighbors.get(to.end)?;
            if back
                != Some(ExchangeLink {
                    region: here.region,
                    end: exit,
                    swapped: to.swapped,
                })
            {
                return None;
            }
            here = ExchangeLink {
                swapped: here.swapped ^ to.swapped,
                ..to
            };
            if here.region == start {
                return (here.end == 0 && !here.swapped).then_some(path);
            }
        }
    }
}
