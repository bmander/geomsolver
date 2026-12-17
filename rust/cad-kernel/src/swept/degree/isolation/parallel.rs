//! Projecting onto parallel lines changes only the first two right
//! hand sides. The Jacobian, preconditioner and interval remainder
//! belong to the parameter box and are shared by every line in it.
use super::*;

#[path = "adaptive.rs"]
mod adaptive;
pub use adaptive::{
    ArrangedRegion, BoundaryBranch, BoundaryCover, BoundaryEvent, CapArc, CapCycle, CapCycleIssue,
    CapTransition, CapVertex, ContactWall, Crossing, DepthExchange, EventBox, ExchangeLink,
    PeriodicSplit, ProjectionTest, RegionCover, RegionNode, RegionOrder, RegionVisit, RunCut,
    RunEnd, SectionAtlas, SectionRow, SectionRun, SectionStrip, SelectedRegion, SelectionIssue,
    StripLink, StripSeam, VertexEnd, VertexKind, VertexTransition, ViewCheck, ViewIssue, ViewLink,
    ViewRegion, ViewReport, ViewWall, WallAssembly, WallGap, WallIssue, WallJoinIssue, WallLink,
    WallRim, WallTile,
};

/// One support branch over the entire convex hull of these origins.
/// Only the indicated parameter box is covered. Other branches can
/// start or end between the queried lines.
#[derive(Debug)]
pub struct BundleRoot {
    pub unique: SearchBox,
    pub within: Box3,
    /// Indices into the input slice and ParallelReport::sections.
    pub origins: Vec<usize>,
}

#[derive(Default, Debug)]
pub struct ParallelReport {
    /// Same order as the requested origins.
    pub sections: Vec<SectionReport>,
    /// Strict inclusions shared by at least two input lines.
    pub branches: Vec<BundleRoot>,
    /// Parameter boxes tested, counting a shared test once.
    pub tested: usize,
    /// Boxes tested on two or more lines together.
    pub shared: usize,
}

struct Query {
    projection: Projection,
    line: Option<Line>,
    adaptive: bool,
    report: SectionReport,
}
impl Query {
    fn region(lo: V, hi: V, dir: V, deferred: &[SearchBox]) -> Result<Self, KernelError> {
        line(lo, dir)?;
        if (0..3).any(|i| !hi[i].is_finite() || hi[i] < lo[i]) {
            return Err(KernelError::failed("invalid section region"));
        }
        let origin = std::array::from_fn(|i| Iv::new(lo[i], hi[i]));
        Ok(Self::new(origin, dir, None, deferred))
    }

    fn new(origin: I3, dir: V, line: Option<Line>, deferred: &[SearchBox]) -> Self {
        let k = (0..3)
            .max_by(|&a, &b| dir[a].abs().total_cmp(&dir[b].abs()))
            .unwrap();
        Self {
            projection: Projection {
                origin,
                dir: c3(dir),
                k,
            },
            line,
            adaptive: false,
            report: SectionReport {
                unresolved: deferred.to_vec(),
                ..Default::default()
            },
        }
    }
}
impl Projection {
    // For each row the widest projected separation is attained by
    // one of these two diagonals, even for an oblique direction.
    fn diagonals(&self) -> [[Iv; 2]; 2] {
        let mut delta = sub3(
            c3(self.origin.map(|x| x.hi())),
            c3(self.origin.map(|x| x.lo())),
        );
        let first = self.project(delta);
        delta[self.k] = -delta[self.k];
        [first, self.project(delta)]
    }
    fn intersects(&self, b: Bounds<3>) -> bool {
        let p = std::array::from_fn(|i| Iv::new(b.lo[i], b.hi[i]));
        self.residual(p).iter().all(|x| x.has_zero())
    }
}

fn members(mut mask: u64) -> impl Iterator<Item = usize> {
    std::iter::from_fn(move || {
        if mask == 0 {
            return None;
        }
        let i = mask.trailing_zeros();
        mask &= mask - 1;
        Some(i as usize)
    })
}
fn line(o: V, d: V) -> Result<Line, KernelError> {
    Line::new(o, d).ok_or_else(|| KernelError::failed("invalid section line"))
}

impl SectionIndex<'_, '_> {
    /// Audit one line. The limit counts subdivision tests, excluding
    /// the reusable broad phase and final numerical classification.
    pub fn isolate(&self, origin: V, dir: V, limit: usize) -> Result<SectionReport, KernelError> {
        let q = Query::new(c3(origin), dir, Some(line(origin, dir)?), &self.deferred);
        Ok(self.single(q, limit))
    }

    /// Cover every parallel line whose origin lies in the closed box
    /// `[lo,hi]`. Each reported box contains one support root for *each*
    /// origin, subject to the enclosure assumptions. No single numerical
    /// hit represents such a family, so hit is always None. A branch that
    /// ends in the region can leave unresolved boxes.
    pub fn isolate_region(
        &self,
        lo: V,
        hi: V,
        dir: V,
        limit: usize,
    ) -> Result<SectionReport, KernelError> {
        Ok(self.single(Query::region(lo, hi, dir, &self.deferred)?, limit))
    }

    fn single(&self, mut q: Query, limit: usize) -> SectionReport {
        let poses = Default::default();
        let proj = q.projection;
        let mut counts = ParallelReport::default();
        self.tree.query(
            |b| proj.intersects(b),
            |i| {
                let sys = Equations {
                    index: self,
                    line: &proj,
                    poses: &poses,
                    cell: self.boxes[i],
                    shared: false,
                };
                sys.route(std::slice::from_mut(&mut q), 1, limit, &mut counts);
            },
        );
        q.report
    }

    /// Audit the supplied lines. Group neighboring origins together for
    /// reuse. The limit applies independently to each line. This covers
    /// the finite set only, see isolate_region for continuous families.
    pub fn isolate_parallel(
        &self,
        origins: &[V],
        dir: V,
        limit: usize,
    ) -> Result<ParallelReport, KernelError> {
        line([0.; 3], dir)?;
        let mut out = ParallelReport::default();
        let mut masks = vec![0u64; self.boxes.len()];
        let mut active = Vec::new();
        let poses = Default::default();
        for group in origins.chunks(64) {
            let mut queries = Vec::with_capacity(group.len());
            for (i, &o) in group.iter().enumerate() {
                let q = Query::new(c3(o), dir, Some(line(o, dir)?), &self.deferred);
                self.tree.query(
                    |b| q.projection.intersects(b),
                    |id| {
                        if masks[id] == 0 {
                            active.push(id)
                        }
                        masks[id] |= 1u64 << i;
                    },
                );
                queries.push(q);
            }
            for id in active.drain(..) {
                let mask = std::mem::take(&mut masks[id]);
                let proj = queries[mask.trailing_zeros() as usize].projection;
                let sys = Equations {
                    index: self,
                    line: &proj,
                    poses: &poses,
                    cell: self.boxes[id],
                    shared: true,
                };
                sys.route(&mut queries, mask, limit, &mut out);
            }
            out.sections.extend(queries.into_iter().map(|q| q.report));
        }
        Ok(out)
    }
}

impl<'e, 't> Equations<'_, 'e, 't> {
    fn route(&self, queries: &mut [Query], mask: u64, limit: usize, out: &mut ParallelReport) {
        if self.cell.on_sheet || matches!(self.cell.generator, Face(_)) {
            self.search::<3>(queries, mask, limit, out)
        } else {
            self.search::<2>(queries, mask, limit, out)
        }
    }

    fn at_line<'a>(&'a self, p: &'a Projection, shared: bool) -> Equations<'a, 'e, 't> {
        Equations {
            line: p,
            shared,
            ..*self
        }
    }

    // F_i = F_anchor - shift_i. All projections use the original
    // direction. Form the shift by interval subtraction before
    // projection, including the rounding of large nearby origins.
    fn group<const N: usize>(
        &self,
        x: &[Span; N],
        queries: &mut [Query],
        mut mask: u64,
        mut visit: impl FnMut(usize, &mut Query, Option<[Iv; N]>),
    ) -> bool {
        let (range, j) = self.over(x);
        if N == 3 && !range[2].has_zero() {
            return false;
        }
        let mut shifts = [[Iv::ANY; 2]; 64];
        for i in members(mask) {
            let d = self.line.residual(queries[i].projection.origin);
            if (0..2).any(|l| d[l].hi() < range[l].lo() || d[l].lo() > range[l].hi()) {
                mask &= !(1 << i);
            } else {
                shifts[i] = d
            }
        }
        if mask == 0 {
            return false;
        }
        let (m, r) = isolate::about(x);
        let fm = self.value(m);
        let mean: [Iv; N] = std::array::from_fn(|i| (0..N).fold(fm[i], |v, l| v + j[i][l] * r[l]));
        if N == 3 && !mean[2].has_zero() {
            return false;
        }
        for i in members(mask) {
            if (0..2).any(|l| shifts[i][l].hi() < mean[l].lo() || shifts[i][l].lo() > mean[l].hi())
            {
                mask &= !(1 << i);
            }
        }
        if mask == 0 {
            return false;
        }
        let map = isolate::image(m, r, fm, j).ok();
        let mut split_origin = false;
        for i in members(mask) {
            let [a, b] = shifts[i];
            if queries[i].adaptive
                && map
                    .as_ref()
                    .is_some_and(|(y, k)| !adaptive::feasible(x, [a, b], y, k))
            {
                continue;
            }
            let k = map.as_ref().map(|(y, k)| {
                std::array::from_fn(|l| {
                    let shift = a.times(y[l][0]) + b.times(y[l][1]);
                    let image = k[l] + shift;
                    // On a blocking row, bisect the origin region first
                    // when the translation spans more than the remainder.
                    // This is a scheduling decision, never an exclusion.
                    if queries[i].adaptive
                        && (image.lo() <= x[l][0] || image.hi() >= x[l][1])
                        && shift.hi() - shift.lo() > k[l].hi() - k[l].lo()
                    {
                        split_origin = true;
                    }
                    image
                })
            });
            visit(i, &mut queries[i], k);
        }
        // If the patch spans less than the separation of two lines
        // in one projection row, no subbox can serve the whole region.
        // Retain such boxes for subdivision of the origin region.
        split_origin
            || queries[0].line.is_none()
                && queries[0].projection.diagonals().iter().any(|delta| {
                    (0..2).any(|i| {
                        let span = range[i] - range[i];
                        span.hi() < delta[i].lo() || span.lo() > delta[i].hi()
                    })
                })
    }

    fn search<const N: usize>(
        &self,
        queries: &mut [Query],
        mask: u64,
        limit: usize,
        out: &mut ParallelReport,
    ) {
        let axes = self.cell.axes();
        let initial: [Span; N] = std::array::from_fn(|i| self.cell.args[axes[i]]);
        let width = |[a, b]: Span| b - a;
        let relative = |x: [Span; N], i: usize| width(x[i]) / width(initial[i]);
        let cell = |b| SearchBox {
            args: self.lift(b),
            ..self.cell
        };
        let mut stack = vec![(initial, 0, mask)];
        while let Some((x, depth, mut mask)) = stack.pop() {
            for i in members(mask) {
                let report = &mut queries[i].report;
                if report.tested >= limit || depth >= 80 {
                    report.unresolved.push(cell(x));
                    mask &= !(1 << i);
                } else {
                    report.tested += 1
                }
            }
            if mask == 0 {
                continue;
            }
            out.tested += 1;
            let mut pending = 0u64;
            let mut accepted = 0u64;
            let mut hull = [[f64::INFINITY, f64::NEG_INFINITY]; N];
            let mut next = [[f64::INFINITY, f64::NEG_INFINITY]; N];
            let mut visit = |i: usize, q: &mut Query, k: Option<[Iv; N]>| {
                let Some(k) = k else {
                    pending |= 1 << i;
                    next = x;
                    return;
                };
                if (0..N).any(|l| k[l].hi() < x[l][0] || k[l].lo() > x[l][1]) {
                    return;
                }
                if (0..N).all(|l| k[l].lo() > x[l][0] && k[l].hi() < x[l][1]) {
                    // Save the common, untranslated remainder before
                    // per-line refinement, which changes the preconditioner.
                    if !mask.is_power_of_two() {
                        accepted |= 1 << i;
                        for l in 0..N {
                            hull[l][0] = hull[l][0].min(k[l].lo());
                            hull[l][1] = hull[l][1].max(k[l].hi());
                        }
                    }
                    let root = self
                        .at_line(&q.projection, false)
                        .finish(cell(x), k, q.line);
                    q.report.roots.push(root);
                    return;
                }
                // Only the undecided lines need another visit. Their
                // union fits in the hull of the contracted boxes.
                pending |= 1 << i;
                for l in 0..N {
                    next[l][0] = next[l][0].min(k[l].lo());
                    next[l][1] = next[l][1].max(k[l].hi());
                }
            };
            let mut partial = false;
            if queries[0].line.is_none() {
                // The whole family is one interval right hand side.
                let mut anchor = queries[0].projection;
                anchor.origin = c3(anchor.origin.map(|x| x.lo()));
                let sys = self.at_line(&anchor, true);
                partial = sys.group(&x, queries, mask, &mut visit);
            } else if mask.is_power_of_two() {
                let i = mask.trailing_zeros() as usize;
                let sys = self.at_line(&queries[i].projection, false);
                match isolate::krawczyk(&sys, &x) {
                    Ok(None) => {}
                    Ok(Some(k)) => visit(i, &mut queries[i], Some(k)),
                    Err(()) => visit(i, &mut queries[i], None),
                }
            } else {
                out.shared += 1;
                let anchor = queries[mask.trailing_zeros() as usize].projection;
                let sys = self.at_line(&anchor, true);
                sys.group(&x, queries, mask, &mut visit);
            }
            if accepted.count_ones() >= 2 {
                out.branches.push(BundleRoot {
                    unique: cell(x),
                    within: self.lift(hull),
                    origins: members(accepted).map(|i| out.sections.len() + i).collect(),
                });
            }
            if pending == 0 {
                continue;
            }
            for i in 0..N {
                let slack = (width(x[i]) / 256.).max(f64::EPSILON.sqrt() * width(initial[i]));
                // Each adaptive child inherits a new initial width.
                // Preserve rounding room for the other coordinates
                // even after several generations of contraction.
                let slack = if queries[0].line.is_none() {
                    let scale = x[i][0].abs().max(x[i][1].abs()).max(1.);
                    slack.max(64. * f64::EPSILON * scale)
                } else {
                    slack
                };
                next[i] = [
                    (next[i][0] - slack).max(x[i][0]),
                    (next[i][1] + slack).min(x[i][1]),
                ];
            }
            if (0..N).any(|i| width(next[i]) < width(x[i]) * 0.5) {
                stack.push((next, depth + 1, pending));
                continue;
            }
            if partial {
                queries[0].report.unresolved.push(cell(next));
                continue;
            }
            let split = |i: usize| {
                let [l, h] = next[i];
                let m = l + (h - l) * (31. / 64.);
                (l < m && m < h && relative(next, i) >= 1e-12).then_some((i, m))
            };
            let Some((i, m)) = (0..N)
                .filter_map(split)
                .max_by(|&(i, _), &(j, _)| relative(next, i).total_cmp(&relative(next, j)))
            else {
                for j in members(pending) {
                    queries[j].report.unresolved.push(cell(next))
                }
                continue;
            };
            let mut left = next;
            left[i][1] = m;
            next[i][0] = m;
            stack.push((next, depth + 1, pending));
            stack.push((left, depth + 1, pending));
        }
    }
}
