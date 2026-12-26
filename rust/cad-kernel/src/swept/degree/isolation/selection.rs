//! Transfer a complete cover of regular supports to material decisions.
//! See lean/SectionCell.lean. Classify whole enclosures, never the
//! approximate Hit at a representative origin.
use super::*;
use crate::topo::Pcurve;

#[path = "bounds.rs"]
mod bounds;

#[path = "view.rs"]
mod view;
pub use view::{ViewCheck, ViewIssue, ViewLink, ViewRegion, ViewReport, ViewWall};

#[path = "vertex.rs"]
mod vertex;
pub use vertex::{VertexEnd, VertexKind, VertexTransition};

#[path = "span_flow.rs"]
mod span_flow;

#[path = "wall.rs"]
mod wall;
pub use wall::{
    ContactWall, WallAssembly, WallGap, WallIssue, WallJoinIssue, WallLink, WallRim, WallTile,
};

#[path = "cycle.rs"]
mod cycle;
pub use cycle::{CapArc, CapCycle, CapCycleIssue, CapVertex};

#[path = "cap.rs"]
mod cap;
pub use cap::CapTransition;

#[path = "depth.rs"]
mod depth;
pub use depth::{DepthExchange, ExchangeLink};

/// Arrangement on one closed origin region, including the first
/// outstanding obligation if neither regular nor a simple exchange.
#[derive(Debug)]
pub struct ArrangedRegion {
    pub lo: V,
    pub hi: V,
    pub order: Result<RegionOrder, SelectionIssue>,
}

#[derive(Debug)]
pub enum RegionOrder {
    Regular(Vec<RegionVisit>),
    Exchange(Box<DepthExchange>),
    Transition(Box<CapTransition>),
    Vertex(Box<VertexTransition>),
}

/// A visit retained in the signed stack, including buried crossings.
#[derive(Debug, Clone, Copy)]
pub struct RegionVisit {
    pub root: RootBox,
    /// Bounds on point · direction, using the supplied (unnormalized)
    /// direction. Only differences of this coordinate on a line matter.
    /// Successive ranges may overlap if the difference at a common
    /// origin is proved strictly positive over the whole region.
    pub depth: [f64; 2],
    pub before: usize,
    pub after: usize,
}

impl RegionVisit {
    pub fn exposed(&self) -> bool {
        (self.before == 0) != (self.after == 0)
    }
}

/// First unmet obligation. An overlap requires further work even when
/// both midpoint hits coincide. No ordering by tolerance or source ID.
#[derive(Debug, Clone)]
pub enum SelectionIssue {
    Support(SearchBox),
    Enclosure(Generator),
    SourceTrim(Generator),
    Flow(Generator),
    Orientation(Generator),
    /// Keep both visits, including time ranges for a self-intersection.
    Depth(Box<[RootBox; 2]>),
    NegativeCoverage(Generator),
    Unbalanced(usize),
}

/// Selection on a closed box of parallel line origins, conditional on
/// the source and interval assumptions of SectionIndex. A pending cell
/// never supplies a partial list of material boundaries.
#[derive(Debug)]
pub struct SelectedRegion {
    pub lo: V,
    pub hi: V,
    pub visits: Result<Vec<RegionVisit>, SelectionIssue>,
}

// UV ranges use the actual pcurve parameterization. In particular the
// endpoints stored for an inverse pcurve only choose the periodic branch.
fn uv_range(
    index: &SectionIndex,
    i: usize,
    side: &crate::topo::Coedge,
    span: Span,
) -> Option<[Iv; 2]> {
    let e = index.env.tool.edge(side.edge);
    let uv = match &side.pcurve {
        Pcurve::Line { a, b } => {
            let [lo, hi] = e.t.map(Iv::point);
            let s = (iv(span) - lo) / (hi - lo);
            // An outward rounding beyond the original knot domain
            // would add a spurious zero partial to a clamped sheet.
            // affineRange applies only within the edge's own span.
            [0, 1].map(|k| {
                let q = Iv::point(a[k]) + s * (Iv::point(b[k]) - Iv::point(a[k]));
                if e.t[0] <= span[0] && span[1] <= e.t[1] {
                    q.meet(Iv::new(a[k], b[k]))
                } else {
                    q
                }
            })
        }
        Pcurve::Curve(c) => {
            let q = c.enclose([span]);
            if !q.proved {
                return None;
            }
            [q.at[0], q.at[1]]
        }
        Pcurve::Inverse { .. } => index.inverse_range(i, side, span)?,
    };
    uv.iter().all(|x| x.0.is_some()).then_some(uv)
}

// A continuous arc strictly ahead of the whole query box contributes
// the XOR of its endpoint sides, even across internal extrema. Otherwise
// split until every piece either misses the ray or is strictly ahead.
// Each accepted piece is disjoint from the box. A failure is never an
// exclusion. Trying both axes avoids some ray/vertex alignments.
fn clip(index: &SectionIndex, i: usize, uv: [Iv; 2], k: usize) -> Option<bool> {
    if let Some(Some(band)) = index.bands.get(i) {
        return band.interior(uv).then_some(true);
    }
    let tool = index.env.tool;
    let f = &tool.faces()[i];
    let h = 1 - k;
    let mut inside = false;
    let mut stack = Vec::new();
    for wire in &f.loops {
        if let [only] = wire.as_slice() {
            if index.outside_loop(i, only, uv) {
                continue;
            }
        }
        for c in wire {
            if k == 1 {
                if let Some(parity) = index.cylinder_parity(i, c, uv) {
                    inside ^= parity;
                    continue;
                }
            }
            let e = tool.edge(c.edge);
            let range = |s| uv_range(index, i, c, s);
            stack.push(e.t);
            let mut budget = 128usize;
            while let Some([lo, hi]) = stack.pop() {
                budget = budget.checked_sub(1)?;
                let b = range([lo, hi]).unwrap_or([Iv::ANY; 2]);
                if b[h].hi() < uv[h].lo() || b[h].lo() > uv[h].hi() || b[k].hi() < uv[k].lo() {
                    continue;
                }
                if b[k].lo() > uv[k].hi() {
                    let side = |t| positive(range([t, t])?[h] - Iv::point(uv[h].mid()));
                    inside ^= side(lo)? ^ side(hi)?;
                    continue;
                }
                let mid = lo * 0.5 + hi * 0.5;
                if !(lo < mid && mid < hi) {
                    return None;
                }
                stack.push([lo, mid]);
                stack.push([mid, hi]);
            }
        }
    }
    Some(inside)
}

fn positive(x: Iv) -> Option<bool> {
    (!x.has_zero()).then(|| x.lo() > 0.)
}

// Use the midpoint rows only to choose two scalar shears.
// Each operation preserves the determinant, even if the pivot
// estimate is inaccurate. Cyclic permutations preserve its sign.
fn face_sign(rows: [I3; 3], pivot: Iv) -> Option<bool> {
    for i in 0..3 {
        let a = rows[i];
        let b = rows[(i + 1) % 3];
        let c = rows[(i + 2) % 3];
        let k = (0..3).max_by(|&u, &v| a[u].mid().abs().total_cmp(&a[v].mid().abs()))?;
        if a[k].mid() == 0. {
            continue;
        }
        let shear = |r: I3| sub3(r, scale3(a, Iv::point(r[k].mid() / a[k].mid())));
        if let Some(sign) = positive(dot3(a, cross3(shear(b), shear(c))) * pivot) {
            return Some(sign);
        }
    }
    None
}

#[derive(Clone, Copy)]
struct Candidate {
    root: RootBox,
    depth: Span,
    enter: bool,
}

// A crease has two one-sided speed signs. At the knot the ordinary
// evaluator chooses the right span. Restrict the left polynomial
// explicitly instead of perturbing the knot in floating point.
fn knot_sides(
    net: &crate::nurbs::Net,
    k: usize,
    c: f64,
    chart: Span,
    free: Span,
) -> Option<[I3; 2]> {
    let (knots, degree) = if k == 0 {
        (&net.uknots, net.du)
    } else {
        (&net.vknots, net.dv)
    };
    let start = knots.partition_point(|&t| t < c);
    let end = knots.partition_point(|&t| t <= c);
    if start == 0 || end == knots.len() || end - start != degree {
        return None;
    }
    let pair = |fixed, other| {
        if k == 0 {
            [fixed, other]
        } else {
            [other, fixed]
        }
    };
    let uv = pair([c, c], free);
    let (left, _) = net.contact_span(pair([knots[start - 1], c], chart), uv)?;
    let right = net.enclose(uv);
    if !left.proved || !right.proved {
        return None;
    }
    Some([left, right].map(|p| cross3(p.d[0], p.d[1])))
}

impl Equations<'_, '_, '_> {
    fn edge_sign(
        &self,
        i: usize,
        u: Iv,
        time: Span,
        m: &Pose,
        vel: I3,
    ) -> Result<Option<bool>, SelectionIssue> {
        let g = Edge(i);
        let env = self.index.env;
        let id = env.edges[i];

        let mut flows = [false; 2];
        for side in env.tool.edge_uses(id) {
            let f = env.tool.face(side.face);
            let c = &f.loops[side.lp][side.at];
            let uv = uv_range(self.index, side.face.index(), c, [u.lo(), u.hi()])
                .ok_or(SelectionIssue::SourceTrim(g))?
                .map(|q| [q.lo(), q.hi()]);
            let src = f.surface.enclose(uv);
            if !src.proved {
                return Err(SelectionIssue::Enclosure(g));
            }
            let n = matrix(m.r, cross3(src.d[0], src.d[1]));
            flows[usize::from(c.reversed)] = positive(dot3(n, vel))
                .filter(|_| !span_flow::needs_left(&f.surface, uv))
                .or_else(|| {
                    span_flow::inverse_flow(env, c, &f.surface, [u.lo(), u.hi()], uv, m, vel)
                })
                .or_else(|| {
                    span_flow::affine_flow(self.index, side.face.index(), c, [u.lo(), u.hi()], time)
                })
                .ok_or(SelectionIssue::Flow(g))?
                ^ f.reversed;
        }
        Ok((flows[0] != flows[1]).then_some(flows[0]))
    }

    fn restrict(&self, root: &mut RootBox) {
        // Restrict any enclosures inherited from larger origin boxes.
        for _ in 0..10 {
            let old = root.within;
            if self.cell.on_sheet || matches!(self.cell.generator, Face(_)) {
                self.tighten::<3>(&mut root.within)
            } else {
                self.tighten::<2>(&mut root.within)
            }
            if (0..3)
                .all(|k| root.within[k][1] - root.within[k][0] >= 0.99 * (old[k][1] - old[k][0]))
            {
                break;
            }
        }
    }

    fn visit(&self, mut root: RootBox) -> Result<Option<Candidate>, SelectionIssue> {
        self.restrict(&mut root);
        Ok(self
            .crossing(root.within)?
            .map(|(enter, depth)| Candidate { root, enter, depth }))
    }

    // Conditional on a root anywhere in x. Only Ok(None) proves
    // inactivity, independently of the number or existence of roots.
    fn crossing(&self, x: Box3) -> Result<Option<(bool, Span)>, SelectionIssue> {
        use SelectionIssue::*;
        let g = self.cell.generator;
        let src = source(self.index.env, g, x).ok_or(Enclosure(g))?;
        let m = Pose::from(
            self.index
                .path
                .motion_jet(iv(x[2]).0.ok_or(Enclosure(g))?)
                .ok_or(Enclosure(g))?,
        );
        let vel = m.velocity(src.at);
        let d = self.line.dir;
        let enter = match g {
            Slid(_) => return Err(Enclosure(g)),
            Start(i) | End(i) | Face(i) => {
                let f = &self.index.env.tool.faces()[i];
                let uv = [iv(x[0]), iv(x[1])];
                if !clip(self.index, i, uv, 0)
                    .or_else(|| clip(self.index, i, uv, 1))
                    .ok_or(SourceTrim(g))?
                {
                    return Ok(None);
                }
                if matches!(g, Face(_)) {
                    // facePivot and rayArea. The source orientation appears
                    // twice in the signed image normal and cancels.
                    let (_, [a, b, c]) = self.read(x).ok_or(Enclosure(g))?;
                    let det = dot3(a, cross3(b, c));
                    positive(det * d[self.line.k])
                        .or_else(|| face_sign([a, b, c], d[self.line.k]))
                        .ok_or(Orientation(g))?
                } else {
                    let n = matrix(m.r, cross3(src.d[0], src.d[1]));
                    let advancing = positive(dot3(n, vel)).ok_or(Flow(g))? ^ f.reversed;
                    if advancing == matches!(g, Start(_)) {
                        return Ok(None);
                    }
                    positive(dot3(n, d)).ok_or(Orientation(g))? == f.reversed
                }
            }
            Edge(i) if self.cell.on_sheet => {
                let env = self.index.env;
                let [a, b] = env.tool.edge_uses(env.edges[i]) else {
                    return Err(SourceTrim(g));
                };
                let flow = |side: &crate::topo::EdgeUse, feet| {
                    let f = env.tool.face(side.face);
                    let c = &f.loops[side.lp][side.at];
                    let n = self
                        .index
                        .incident_normal(side.face.index(), c, src.at, feet)?;
                    Some(positive(dot3(matrix(m.r, n), vel))? ^ f.reversed)
                };
                // If the support belongs to this trace, equal incident
                // signs cancel. Otherwise it has no weight either way.
                let signs = flow(a, None).zip(flow(b, None));
                if signs.is_some_and(|(x, y)| x == y) {
                    return Ok(None);
                }
                let (tangent, feet) = match self
                    .index
                    .trace_branch(i, [iv(x[0]), iv(x[1])], &src)
                    .ok_or(SourceTrim(g))?
                {
                    inverse::Branch::Outside => return Ok(None),
                    inverse::Branch::Tangent(t, feet) => (t, feet),
                };
                let (fa, fb) = signs
                    .or_else(|| flow(a, Some(feet)).zip(flow(b, Some(feet))))
                    .ok_or(Flow(g))?;
                if fa == fb {
                    return Ok(None);
                }
                let along = if env.tool.face(a.face).loops[a.lp][a.at].reversed {
                    fb
                } else {
                    fa
                };
                let n = cross3(matrix(m.r, tangent), vel);
                positive(dot3(n, d)).ok_or(Orientation(g))? != along
            }
            Edge(i) => {
                let Some(along) = self.edge_sign(i, iv(x[0]), x[2], &m, vel)? else {
                    return Ok(None);
                };
                // twin_lines requires identical vertex IDs, parameter
                // range and line coefficients. Both roots therefore
                // exist at this same parameter and time. Opposite
                // crease weights cancel (twinLineCancellation).
                if let Some(j) = self.index.env.twins[i] {
                    if self.edge_sign(j, iv(x[0]), x[2], &m, vel)? == Some(!along) {
                        return Ok(None);
                    }
                }
                let n = cross3(matrix(m.r, src.d[0]), vel);
                positive(dot3(n, d)).ok_or(Orientation(g))? != along
            }
            Knot(i, k, bits) => {
                let Surface::BSpline(_, net) = &self.index.env.tool.faces()[i].surface else {
                    return Err(SourceTrim(g));
                };
                let c = f64::from_bits(bits);
                let chart = self.cell.args[0];
                let sides = knot_sides(net, k, c, chart, x[0]).ok_or(Enclosure(g))?;
                // Subdivide the free parameter and time without
                // changing the one-sided parent polynomial.
                let sign = |side: usize| {
                    positive(dot3(matrix(m.r, sides[side]), vel))
                        .or_else(|| {
                            span_flow::product_sign(
                                [x[0], x[2]],
                                |[u, t]| {
                                    let normal = knot_sides(net, k, c, chart, u)?[side];
                                    let p = source(self.index.env, g, [u, x[1], t])?;
                                    let sub = Pose::from(self.index.path.motion_jet(iv(t).0?)?);
                                    Some(dot3(matrix(sub.r, normal), sub.velocity(p.at)))
                                },
                                256,
                            )
                        })
                        .ok_or(Flow(g))
                };
                let left = sign(0)?;
                if left == sign(1)? {
                    return Ok(None);
                }
                let mut uv = [iv(x[0]); 2];
                uv[k] = Iv::point(c);
                if !clip(self.index, i, uv, 0)
                    .or_else(|| clip(self.index, i, uv, 1))
                    .ok_or(SourceTrim(g))?
                {
                    return Ok(None);
                }
                let n = cross3(matrix(m.r, src.d[0]), vel);
                positive(dot3(n, d)).ok_or(Orientation(g))? != (left == (k == 0))
            }
        };
        let depth = dot3(d, m.point(src.at));
        depth.0.ok_or(Enclosure(g))?;
        Ok(Some((enter, [depth.lo(), depth.hi()])))
    }
}

fn select(
    index: &SectionIndex,
    lo: V,
    hi: V,
    dir: V,
    roots: &[RootBox],
    exchanges: bool,
) -> Result<RegionOrder, SelectionIssue> {
    let proj = Query::new(
        std::array::from_fn(|i| Iv::new(lo[i], hi[i])),
        dir,
        None,
        &[],
    )
    .projection;
    let poses = Default::default();
    let mut stack = Vec::new();
    for root in roots {
        let sys = Equations {
            index,
            line: &proj,
            cell: root.unique,
            shared: true,
            poses: &poses,
        };
        if let Some(v) = sys.visit(*root)? {
            stack.push(v);
        }
    }
    match depth::order(index, &proj, &poses, &mut stack) {
        Ok(()) => scan(stack).map(RegionOrder::Regular),
        Err(SelectionIssue::Depth(pair)) if exchanges => {
            if let Some(seam) = depth::exchange(index, &proj, &poses, &stack, *pair)? {
                Ok(RegionOrder::Exchange(Box::new(seam)))
            } else {
                Err(SelectionIssue::Depth(pair))
            }
        }
        Err(e) => Err(e),
    }
}

fn advance(
    count: &mut usize,
    Candidate { root, depth, enter }: Candidate,
) -> Result<RegionVisit, SelectionIssue> {
    let before = *count;
    let after = if enter {
        before + 1
    } else {
        before
            .checked_sub(1)
            .ok_or(SelectionIssue::NegativeCoverage(root.unique.generator))?
    };
    *count = after;
    Ok(RegionVisit {
        root,
        depth,
        before,
        after,
    })
}

fn scan(stack: Vec<Candidate>) -> Result<Vec<RegionVisit>, SelectionIssue> {
    let mut before = 0usize;
    let mut visits = Vec::with_capacity(stack.len());
    for v in stack {
        visits.push(advance(&mut before, v)?);
    }
    if before != 0 {
        return Err(SelectionIssue::Unbalanced(before));
    }
    Ok(visits)
}

impl RegionCover<'_, '_, '_> {
    // A support need not be isolated to prove its weight vanishes.
    // Retain the original boxes for raw root queries. Never discharge
    // permanent deferrals or inspect unbounded pending trees here.
    // See lean/ActiveSupport.lean.
    fn first_active(&self, node: &RegionNode) -> Option<SearchBox> {
        let first = *node.unresolved.first()?;
        if !self.index.deferred.is_empty() || node.unresolved.len() > 64 {
            return Some(first);
        }
        let Ok(query) = Query::region(node.lo, node.hi, self.dir, &[]) else {
            return Some(first);
        };
        let poses = Default::default();
        node.unresolved.iter().copied().find(|&cell| {
            let eq = Equations {
                index: self.index,
                line: &query.projection,
                cell,
                shared: true,
                poses: &poses,
            };
            !matches!(eq.crossing(cell.args), Ok(None))
        })
    }

    /// Select over every leaf, retaining all ancestors' support roots.
    /// An unresolved support is harmless only if the entire remaining
    /// box is proved inactive. Raw support queries keep those boxes.
    /// For uncertain orientation or order, split the origin box up to `depth`
    /// extra levels within a shared `splits` budget. Never split a cell
    /// with incomplete support. The output includes all pending regions.
    pub fn select_regions(&self, depth: usize, splits: usize) -> Vec<SelectedRegion> {
        self.arrange(depth, splits, false)
            .into_iter()
            .map(|r| SelectedRegion {
                lo: r.lo,
                hi: r.hi,
                visits: r.order.map(|o| match o {
                    RegionOrder::Regular(v) => v,
                    RegionOrder::Exchange(_)
                    | RegionOrder::Transition(_)
                    | RegionOrder::Vertex(_) => unreachable!(),
                }),
            })
            .collect()
    }

    /// Also isolate a single vertex event, regular exchange or transition
    /// between one cap and one contact branch. Match endpoints across
    /// neighboring cells when their common identity is established.
    /// Other depth failures retain the ordinary subdivision budget.
    pub fn arrange_regions(&self, depth: usize, splits: usize) -> Vec<ArrangedRegion> {
        let mut regions = self.arrange(depth, splits, true);
        depth::connect(self.index, self.dir, &mut regions);
        cap::connect(self.index, self.dir, &mut regions);
        vertex::connect(self.index, &mut regions);
        regions
    }

    fn arrange(&self, depth: usize, mut splits: usize, exchanges: bool) -> Vec<ArrangedRegion> {
        let mut out = Vec::new();
        let mut roots = Vec::new();
        let mut stack = vec![(0, 0, None)];
        while let Some((id, keep, pending)) = stack.pop() {
            let node = &self.nodes[id];
            let pending = pending.or_else(|| self.first_active(node));
            roots.truncate(keep);
            roots.extend_from_slice(&node.roots);
            if let Some((_, left)) = node.split {
                stack.push((left + 1, roots.len(), pending));
                stack.push((left, roots.len(), pending));
            } else {
                let mut parts = vec![(node.lo, node.hi, depth)];
                while let Some((lo, hi, levels)) = parts.pop() {
                    let visits = match pending {
                        Some(b) if exchanges && !node.unresolved.is_empty() => {
                            cap::resolve(self.index, node, self.dir, &roots)
                                .map(|c| RegionOrder::Transition(Box::new(c)))
                                .or_else(|| {
                                    vertex::resolve(self.index, node, self.dir, &roots)
                                        .map(|c| RegionOrder::Vertex(Box::new(c)))
                                })
                                .ok_or(SelectionIssue::Support(b))
                        }
                        Some(b) => Err(SelectionIssue::Support(b)),
                        None => select(self.index, lo, hi, self.dir, &roots, exchanges),
                    };
                    if levels > 0
                        && splits > 0
                        && matches!(
                            visits,
                            Err(SelectionIssue::Depth(_) | SelectionIssue::Orientation(_))
                        )
                    {
                        if let Some((k, mid)) = RegionNode::bisect_box(lo, hi, self.dir) {
                            let (mut a, mut b) = (lo, hi);
                            a[k] = mid;
                            b[k] = mid;
                            parts.push((a, hi, levels - 1));
                            parts.push((lo, b, levels - 1));
                            splits -= 1;
                            continue;
                        }
                    }
                    out.push(ArrangedRegion {
                        lo,
                        hi,
                        order: visits,
                    });
                }
            }
        }
        out
    }
}

// The caller has checked both visits have the same generator.
// A shifted chart represents the same point modulo one full turn
// only for periodic source faces. Never shift edge parameters or time.
fn contains_lift(index: &SectionIndex, target: SearchBox, within: Box3) -> bool {
    let inside = |k: usize, [l, h]: Span| target.args[k][0] <= l && h <= target.args[k][1];
    if !inside(1, within[1]) || !inside(2, within[2]) {
        return false;
    }
    if inside(0, within[0]) {
        return true;
    }
    let (Start(i) | End(i) | Face(i)) = target.generator else {
        return false;
    };
    if target.on_sheet || !matches!(index.bands.get(i), Some(Some(_))) {
        return false;
    }
    let u = iv(within[0]);
    [u - turn(), u + turn()]
        .into_iter()
        .any(|p| p.bounds().is_some_and(|s| inside(0, s)))
}

/// Two adjacent parallel-ray rectangles on the same source. Each
/// side can choose its artificial cut for complete angular faces.
/// Search limits and subdivision depths apply per side.
#[derive(Debug, Clone, Copy)]
pub struct PeriodicSplit {
    /// Divide the varying coordinate at this interior value.
    pub axis: usize,
    pub at: f64,
    /// Lower angular limit on the low and high sides, in [-π,π].
    pub cuts: [f64; 2],
    pub bins: usize,
    pub support_depth: usize,
    /// Combined interval tests for isolation and recovery.
    pub support_limit: usize,
    pub order_depth: usize,
    pub order_splits: usize,
}

impl Envelope<'_> {
    /// Arrange both halves with independent periodic charts, then
    /// join reciprocal wall endpoints over the entire rectangle.
    /// Returned work counts include support recovery. A successful
    /// call can still contain unresolved regions and open links.
    pub fn arrange_periodic(
        &self,
        lo: V,
        hi: V,
        dir: V,
        plan: PeriodicSplit,
    ) -> Result<(Vec<ArrangedRegion>, [usize; 2]), KernelError> {
        let k = plan.axis;
        if k >= 3
            || !(lo[k] < plan.at && plan.at < hi[k])
            || !plan.cuts.iter().all(|c| c.abs() <= std::f64::consts::PI)
            || (0..3).filter(|&j| lo[j] < hi[j]).count() != 2
        {
            return Err(KernelError::failed("invalid periodic section split"));
        }
        let a = self.index_with_cut(plan.bins, Some(plan.cuts[0]))?;
        let b = self.index_with_cut(plan.bins, Some(plan.cuts[1]))?;
        let mut regions = Vec::new();
        let mut work = [0; 2];
        for (side, index) in [&a, &b].into_iter().enumerate() {
            let (mut l, mut h) = (lo, hi);
            if side == 0 {
                h[k] = plan.at;
            } else {
                l[k] = plan.at;
            }
            let mut c =
                index.isolate_adaptive(l, h, dir, plan.support_depth, plan.support_limit)?;
            c.recover_support(plan.support_limit.saturating_sub(c.tested()));
            work[side] = c.tested();
            regions.extend(c.arrange(plan.order_depth, plan.order_splits, true));
        }
        // Root restriction uses the common source equations. Only
        // lift containment depends on how a periodic cut was placed.
        depth::connect(&a, dir, &mut regions);
        cap::connect(&a, dir, &mut regions);
        Ok((regions, work))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    fn translate(l: f64) -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|v| [v * l / 3., 0., 0.]),
            [0.; 3],
        )
        .unwrap()
    }
    #[test]
    fn intervals_of_two_moving_components() {
        let ball = |x| build::sphere([x, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0.).joined(&ball(4.));
        for l in [1., 2., 3., 4., 5.] {
            let path = translate(l);
            let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
            let index = env.section_index(7).unwrap();
            for y in [0.31, 0.91] {
                let z = 0.17;
                let s = (1.0_f64 - y * y - z * z).sqrt();
                let mut limits = [-s, l + s, 4. - s, 4. + l + s];
                let overlap = limits[1] > limits[2];
                limits.sort_by(f64::total_cmp);
                for dx in [1., -2.] {
                    let cover = index
                        .isolate_adaptive(
                            [0., y - 0.0001, z - 0.0001],
                            [0., y + 0.0001, z + 0.0001],
                            [dx, 0., 0.],
                            4,
                            50000,
                        )
                        .unwrap();
                    for cell in cover.select_regions(0, 0) {
                        let stack = cell
                            .visits
                            .unwrap_or_else(|e| panic!("l={l},y={y},dx={dx}: {e:?}"));
                        assert_eq!(stack.len(), 4);
                        let expected = if overlap { [1, 2, 1, 0] } else { [1, 0, 1, 0] };
                        for (i, v) in stack.iter().enumerate() {
                            let exact = dx * limits[if dx > 0. { i } else { 3 - i }];
                            assert!(v.depth[0] <= exact && exact <= v.depth[1]);
                            assert_eq!(v.after, expected[i]);
                            assert_eq!(v.exposed(), !overlap || i == 0 || i == 3);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn adjacent_side_exchange_clips_the_free_coordinate() {
        let ball = |x| build::sphere([x, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0.).joined(&ball(4.));
        let path = translate(3.);
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let z = 0.17;
        let y = (0.75_f64 - z * z).sqrt();
        // The arc enters through y = y0, leaves at z = z0 - h.
        let h = 0.0001;
        let cover = index
            .isolate_adaptive([0., y, z - h], [0., y + h, z + h], [1., 0., 0.], 0, 50000)
            .unwrap();
        let cells = cover.arrange_regions(0, 0);
        let Ok(RegionOrder::Exchange(c)) = &cells[0].order else {
            panic!("{cells:?}");
        };
        assert_eq!(c.axis, 1);
        let ends = c.free_ends.unwrap();
        assert_eq!(ends[0], [z - h; 2]);
        assert_eq!(c.ends[1], [y; 2]);
        assert!(ends[1][0] <= z && z <= ends[1][1] && ends[1][1] - ends[1][0] < 1e-9);
        let expected = (0.75 - (z - h) * (z - h)).sqrt();
        assert!(c.ends[0][0] <= expected && expected <= c.ends[0][1]);
        assert!(c.exposed());
    }

    #[test]
    fn exchange_link_requires_both_branch_identities_and_preserves_burial() {
        let ball = |x, r| build::sphere([x, 0., 0.], [0., 0., 1.], r).unwrap();
        let tool = ball(0., 1.).joined(&ball(4., 1.));
        // The third, initially disjoint component sweeps across the
        // entire exchange. It changes incidence, not the graph.
        let middle = tool.joined(&ball(2., 0.94));
        let path = translate(3.);
        for (source, buried) in [(&tool, false), (&middle, true)] {
            let env = Envelope::new(source, &path, [0., 1.], 3).unwrap();
            let index = env.section_index(7).unwrap();
            let y = (0.75_f64 - 0.17 * 0.17).sqrt();
            let mut pieces = Vec::new();
            for (l, h) in [(0.1699, 0.17), (0.17, 0.1701)] {
                let cover = index
                    .isolate_adaptive(
                        [0., y - 0.0002, l],
                        [0., y + 0.0002, h],
                        [1., 0., 0.],
                        0,
                        50000,
                    )
                    .unwrap();
                pieces.extend(cover.arrange_regions(0, 0));
            }
            assert_eq!(pieces.len(), 2);
            depth::connect(&index, [1., 0., 0.], &mut pieces);
            for (i, p) in pieces.iter().enumerate() {
                let Ok(RegionOrder::Exchange(c)) = &p.order else {
                    panic!("{p:?}");
                };
                assert_eq!(c.exposed(), !buried);
                assert_eq!(
                    c.neighbors[1 - i],
                    Some(ExchangeLink {
                        region: 1 - i,
                        end: i,
                        swapped: false
                    })
                );
                assert_eq!(c.neighbors[i], None);
            }
            // Coincident endpoint bounds cannot justify identifying a
            // different source branch on one side.
            for p in &mut pieces {
                let Ok(RegionOrder::Exchange(c)) = &mut p.order else {
                    unreachable!()
                };
                c.neighbors = [None; 2];
            }
            let Ok(RegionOrder::Exchange(c)) = &mut pieces[1].order else {
                unreachable!()
            };
            c.lower[c.first].root.unique.generator = Edge(usize::MAX);
            depth::connect(&index, [1., 0., 0.], &mut pieces);
            let Ok(RegionOrder::Exchange(c)) = &pieces[0].order else {
                unreachable!()
            };
            assert_eq!(c.neighbors, [None; 2]);
        }
    }

    #[test]
    fn transverse_exchange_has_two_sectors_and_one_shared_graph() {
        let ball = |x| build::sphere([x, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0.).joined(&ball(4.));
        let path = translate(3.);
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        for (axis, free) in [(1, 2), (2, 1)] {
            for sign in [-1., 1.] {
                for dir in [1., -2.] {
                    let mut p = [0.; 3];
                    p[free] = 0.17;
                    p[axis] = sign * (0.75_f64 - 0.17 * 0.17).sqrt();
                    let (mut a, mut b) = (p, p);
                    a[axis] -= 0.0002;
                    b[axis] += 0.0002;
                    a[free] -= 0.0001;
                    b[free] += 0.0001;
                    let cover = index
                        .isolate_adaptive(a, b, [dir, 0., 0.], 0, 50000)
                        .unwrap();
                    let cells = cover.arrange_regions(0, 0);
                    assert_eq!(cells.len(), 1);
                    let Ok(RegionOrder::Exchange(c)) = &cells[0].order else {
                        panic!("{axis} {sign} {dir}: {cells:?}");
                    };
                    assert_eq!(c.axis, axis);
                    assert_eq!(c.first, 1);
                    assert!(c.exposed() && c.derivative[1] < 0.);
                    for (i, t) in [a[free], b[free]].into_iter().enumerate() {
                        let x = sign * (0.75 - t * t).sqrt();
                        let [l, h] = c.ends[i];
                        assert!(
                            c.span[0] <= l && l <= x && x <= h && h <= c.span[1] && h - l < 1e-9,
                            "{x} outside {l}..{h}"
                        );
                    }
                    for (i, row) in [&c.lower, &c.upper].into_iter().enumerate() {
                        let outside = (sign > 0.) == (i == 1);
                        let expected = if outside { [1, 0, 1, 0] } else { [1, 2, 1, 0] };
                        assert_eq!(row.len(), 4);
                        for (v, n) in row.iter().zip(expected) {
                            assert_eq!(v.after, n);
                        }
                        assert_eq!(row[1].exposed(), outside);
                        assert_eq!(row[2].exposed(), outside);
                    }
                    for i in 1..=2 {
                        let u = c.lower[i].root.unique;
                        let v = c.upper[3 - i].root.unique;
                        assert_eq!(u.generator, v.generator);
                        assert_eq!(u.args, v.args);
                    }
                }
            }
        }
    }

    #[test]
    fn order_exchange_and_search_exhaustion_cannot_be_selected() {
        let ball = |x| build::sphere([x, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0.).joined(&ball(4.));
        let path = translate(3.);
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let z = 0.17;
        let seam = (0.75_f64 - z * z).sqrt();
        for offset in [-0.001, 0., 0.001] {
            let y = seam + offset;
            let cover = index
                .isolate_adaptive(
                    [0., y - 0.00001, z],
                    [0., y + 0.00001, z],
                    [1., 0., 0.],
                    0,
                    50000,
                )
                .unwrap();
            let cells = cover.select_regions(0, 0);
            assert_eq!(cells.len(), 1);
            if offset == 0. {
                assert!(
                    matches!(cells[0].visits, Err(SelectionIssue::Depth(_))),
                    "{cells:?}"
                );
                let cells = cover.arrange_regions(0, 0);
                let Ok(RegionOrder::Exchange(c)) = &cells[0].order else {
                    panic!("{cells:?}");
                };
                assert!(c.exposed() && c.span[0] <= seam && seam <= c.span[1]);
                assert_eq!(c.ends[0], c.ends[1]);
                // The two closed children touching the exchange must
                // remain pending. All other children have a stable order.
                let parts = cover.select_regions(5, 16);
                assert!(parts.windows(2).all(|p| p[0].hi == p[1].lo));
                assert_eq!(parts[0].lo, cells[0].lo);
                assert_eq!(parts.last().unwrap().hi, cells[0].hi);
                let mut pending = 0;
                for p in parts {
                    if p.lo[1] <= seam && seam <= p.hi[1] {
                        assert!(matches!(p.visits, Err(SelectionIssue::Depth(_))));
                        pending += 1;
                    } else {
                        let visible = p.visits.unwrap().iter().filter(|v| v.exposed()).count();
                        assert_eq!(visible, if p.hi[1] < seam { 2 } else { 4 });
                    }
                }
                assert_eq!(pending, 2);
                assert_eq!(cover.select_regions(5, 1).len(), 2);
            } else {
                let stack = cells[0].visits.as_ref().unwrap();
                assert_eq!(
                    stack.iter().filter(|v| v.exposed()).count(),
                    if offset < 0. { 2 } else { 4 }
                );
            }
        }
        let cover = index
            .isolate_adaptive([0., 0.3, z], [0., 0.4, z], [1., 0., 0.], 4, 0)
            .unwrap();
        assert!(matches!(
            cover.select_regions(0, 0)[0].visits,
            Err(SelectionIssue::Support(_))
        ));
    }

    #[test]
    fn transverse_contact_and_coincident_walls() {
        let ball = |x| build::sphere([x, 0., 0.], [0., 0., 1.], 1.).unwrap();
        let tool = ball(0.).joined(&ball(4.));
        let path = translate(5.);
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        for dy in [1., -1.] {
            for x in [1.33, 4.33, 7.33] {
                let cover = index
                    .isolate_adaptive(
                        [x, 0., 0.21],
                        [x + 0.0001, 0., 0.2101],
                        [0., dy, 0.],
                        4,
                        50000,
                    )
                    .unwrap();
                for cell in cover.select_regions(0, 0) {
                    if x == 4.33 {
                        assert!(
                            matches!(cell.visits, Err(SelectionIssue::Depth(_))),
                            "{cell:?}"
                        );
                    } else {
                        let stack = cell.visits.unwrap();
                        assert_eq!(stack.len(), 2);
                        assert!(stack
                            .iter()
                            .all(|v| matches!(v.root.unique.generator, Face(_)) && v.exposed()));
                        assert_eq!([stack[0].after, stack[1].after], [1, 0]);
                    }
                }
            }
        }
    }

    #[test]
    fn shared_depth_slope_separates_thin_oblique_sections() {
        let tool = build::block([0., -2., -2.], [0.01, 2., 2.]).unwrap();
        let path = translate(0.01);
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        // Depth is d*(2*x+y) at origin (0,y,z) for direction (d,d,0).
        // Individual ranges overlap by much more than the gap.
        for d in [1., -2.] {
            let cover = index
                .isolate_adaptive([0., -0.1, 0.31], [0., 0.1, 0.32], [d, d, 0.], 0, 50000)
                .unwrap();
            let cells = cover.select_regions(0, 0);
            assert_eq!(cells.len(), 1);
            let pair = cells[0].visits.as_ref().unwrap();
            assert_eq!(pair.len(), 2);
            assert!(pair[0].depth[1] > pair[1].depth[0]);
            for (i, v) in pair.iter().enumerate() {
                let x = if (i == 0) == (d > 0.) { 0. } else { 0.02 };
                for y in [-0.1, 0.1] {
                    let t = d * (2. * x + y);
                    assert!(v.depth[0] <= t && t <= v.depth[1]);
                }
                assert!(v.exposed());
                assert_eq!(v.after, 1 - i);
            }
        }
    }

    #[test]
    fn a_translated_polyhedron_uses_oriented_edges() {
        let tool = build::block([-1.; 3], [1.; 3]).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|v| [v, 0.6 * v, 0.4 * v]),
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        // x fixes travel to [0.33,2.33]. The whole interval satisfies z.
        for dy in [1., -2.] {
            let cover = index
                .isolate_adaptive(
                    [1.33, 0., 0.49],
                    [1.3301, 0., 0.4901],
                    [0., dy, 0.],
                    4,
                    50000,
                )
                .unwrap();
            for cell in cover.select_regions(0, 0) {
                let stack = cell.visits.unwrap();
                assert_eq!(stack.len(), 2);
                for (i, v) in stack.iter().enumerate() {
                    assert!(matches!(v.root.unique.generator, Edge(_)) && v.exposed());
                    let expected = dy
                        * if (i == 0) == (dy > 0.) {
                            0.6 * 0.33 - 1.
                        } else {
                            0.6 * 2.33 + 1.
                        };
                    assert!(v.depth[0] <= expected && expected <= v.depth[1]);
                }
            }
        }
    }

    #[test]
    fn determinant_shears_tighten_nearly_parallel_rows_without_accepting_a_tie() {
        let q = |x: f64| Iv::new(x - 0.0001, x + 0.0001);
        let a = [1., 1., 1.].map(q);
        let b = [1., 1.01, 1.].map(q);
        let c = [1., 1., 1.01].map(q);
        let one = Iv::point(1.);
        assert!(dot3(a, cross3(b, c)).has_zero());
        assert_eq!(face_sign([a, b, c], one), Some(true));
        assert_eq!(face_sign([b, a, c], one), Some(false));
        assert_eq!(face_sign([a, b, c], -one), Some(false));
        assert_eq!(face_sign([a, b, b], one), None);
    }

    #[test]
    fn zero_weight_needs_no_root_count_but_a_live_box_does() {
        let tool = build::block([-1.; 3], [1.; 3]).unwrap();
        let path = Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|v| [v, 0.6 * v, 0.4 * v]),
            [0.; 3],
        )
        .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        let lo = [1.33, 0., 0.49];
        let mut cover = index
            .isolate_adaptive(lo, [1.3301, 0., 0.4901], [0., 1., 0.], 0, 50000)
            .unwrap();
        cover.recover_support(2000);
        assert!(cover.nodes[0].unresolved.is_empty());
        let visits = cover.select_regions(0, 0).remove(0).visits.unwrap();
        let live = |g| visits.iter().any(|v| v.root.unique.generator == g);
        assert_eq!(visits.len(), 2);
        // Replace a proved root by its search box alone. First
        // remove one whose incident faces have equal flow.
        for active in [false, true] {
            let node = &mut cover.nodes[0];
            let i = node
                .roots
                .iter()
                .position(|r| {
                    matches!(r.unique.generator, Edge(_)) && live(r.unique.generator) == active
                })
                .unwrap();
            let r = node.roots.remove(i);
            node.unresolved.push(r.unique);
            let result = cover.select_regions(0, 0).remove(0).visits;
            if active {
                assert!(
                    matches!(result,Err(SelectionIssue::Support(b)) if b.generator==r.unique.generator)
                );
            } else {
                let after = result.unwrap();
                assert_eq!(after.len(), 2);
                assert!(after
                    .iter()
                    .zip(&visits)
                    .all(|(x, y)| x.root.unique.generator == y.root.unique.generator
                        && x.depth == y.depth));
            }
            assert_eq!(
                cover.at(lo).unwrap().unresolved.len(),
                1 + usize::from(active)
            );
        }
    }

    #[test]
    fn source_hole_and_exterior_are_excluded() {
        let disc = |r| build::disc([0.; 3], [0., 0., 1.], r);
        let mut profile = disc(5.);
        profile.loops.extend(disc(2.).loops);
        let tool = build::prism(&profile, -1., 1.).unwrap();
        let path =
            Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|v| [0., 0., v]), [0.; 3])
                .unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        for (x, count) in [(0.37, 0), (2.5, 2), (5.1, 0)] {
            let cover = index
                .isolate_adaptive([x, 0.29, 0.], [x + 0.01, 0.30, 0.], [0., 0., 1.], 2, 50000)
                .unwrap();
            for c in cover.select_regions(0, 0) {
                let v = c.visits.unwrap();
                assert_eq!(v.len(), count);
                if count > 0 {
                    for (hit, exact) in v.iter().zip([-1., 4.]) {
                        assert!(hit.depth[0] <= exact && exact <= hit.depth[1]);
                    }
                }
            }
        }
    }

    #[test]
    fn implicit_rims_agree_with_circles_on_an_oblique_translation() {
        use crate::{geom::Traced, nurbs::Net};
        let disc = build::disc([0.; 3], [0., 0., 1.], 1.);
        let solid = build::prism(&disc, -0.5, 0.5).unwrap();
        let mut edit = solid.clone().edit();
        for id in solid.face_ids() {
            let face = solid.face(id);
            let Surface::Plane(f) = face.surface else {
                continue;
            };
            let poles = [-2., 2.]
                .map(|u| [-2., 2.].map(|v| f.at([u, v, 0.])).to_vec())
                .to_vec();
            let knots = vec![-2., -2., 2., 2.];
            let spline =
                Surface::BSpline(f, Net::of(1, 1, knots.clone(), knots, poles, None).into());
            edit.set_face_surface(id, spline.clone());
            let rim = face.loops[0][0].edge;
            let e = solid.edge(rim);
            assert!(e.closed());
            let other = solid.edge_uses(rim).iter().find(|u| u.face != id).unwrap();
            let wall = solid.face(other.face);
            let mut side = wall.loops[other.lp][other.at].clone();
            let [a, b] =
                e.t.map(|t| side.pcurve.at(t, e, &wall.surface, solid.vertices()));
            side.pcurve = Pcurve::Inverse { a, b };
            edit.replace_coedge(other.face, other.lp, other.at, side);
            let pts = (0..=32)
                .map(|i| {
                    e.point(
                        e.t[0] + (e.t[1] - e.t[0]) * (i as f64 / 32.),
                        solid.vertices(),
                    )
                })
                .collect();
            let curve = Traced::new(spline, wall.surface.clone(), pts, true);
            edit.set_edge_curve(rim, EdgeCurve::Curve(Curve::Traced(curve.into())));
            edit.set_edge_span(rim, [0., 32.]);
        }
        let traced = edit.finish();
        let path =
            Trajectory::bezier_tumble([0.; 3], [0., 1., 2., 3.].map(|u| [u, 0., u]), [0.; 3])
                .unwrap();
        for (tool, implicit) in [(&solid, false), (&traced, true)] {
            let env = Envelope::new(tool, &path, [0., 1.], 3).unwrap();
            let index = env.section_index(7).unwrap();
            for direction in [1., -1.] {
                let cover = index
                    .isolate_adaptive(
                        [1.3999, 0.3499, 0.],
                        [1.4001, 0.3501, 0.],
                        [0., 0., direction],
                        0,
                        50000,
                    )
                    .unwrap();
                let cells = cover.select_regions(0, 0);
                let stack = cells[0].visits.as_ref().unwrap();
                assert_eq!(stack.len(), 2);
                for (v, sign) in stack.iter().zip([-1., 1.]) {
                    assert!(matches!(v.root.unique.generator, Edge(_)));
                    assert_eq!(v.root.unique.on_sheet, implicit);
                    let depth = 1.4 * direction + sign * (0.5 + (1.0_f64 - 0.35 * 0.35).sqrt());
                    assert!(v.depth[0] <= depth && depth <= v.depth[1]);
                    assert_eq!(v.before, usize::from(sign > 0.));
                    assert_eq!(v.after, usize::from(sign < 0.));
                }
                let report = cover
                    .cross_view([0., 0., -direction], true, 100000)
                    .unwrap();
                let links = report.regions[0].checks.as_ref().unwrap();
                assert_eq!(links.len(), 2);
                for link in links {
                    assert!(link.target.as_ref().unwrap().reversed);
                }
            }
        }
    }

    #[test]
    fn inverse_spline_cap_keeps_a_curved_hole() {
        // Exchange the annular prism's planar caps for bilinear nets
        // in the same coordinates. Both loops use inverse pcurves.
        let disc = |r| build::disc([0.; 3], [0., 0., 1.], r);
        let mut annulus = disc(5.);
        annulus.loops.extend(disc(2.).loops);
        let solid = build::prism(&annulus, -1., 1.).unwrap();
        let mut edit = solid.clone().edit();
        let mut caps = Vec::new();
        for id in solid.face_ids() {
            let f = solid.face(id);
            let Surface::Plane(frame) = f.surface else {
                continue;
            };
            assert!(f
                .loops
                .iter()
                .flatten()
                .all(|c| matches!(c.pcurve, Pcurve::Inverse { .. })));
            let poles = [-12., 12.]
                .map(|u| [-12., 12.].map(|v| frame.at([u, v, 0.])).to_vec())
                .to_vec();
            let knots = vec![-12., -12., 12., 12.];
            let net = crate::nurbs::Net::of(1, 1, knots.clone(), knots, poles, None);
            edit.set_face_surface(id, Surface::BSpline(frame, net.into()));
            caps.push((id.index(), frame));
        }
        let solid = edit.finish();
        assert_eq!(caps.len(), 2);
        let path = translate(3.);
        let env = Envelope::new(&solid, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(5).unwrap();
        for (i, frame) in caps {
            for (x, expected) in [
                (0.37, Some(false)),
                (2.5, Some(true)),
                (5.1, Some(false)),
                (2., None),
            ] {
                let [u, v, _] = frame.local([x, if x == 2. { 0. } else { 0.29 }, frame.o[2]]);
                let uv = [u, v].map(|a| Iv::new(a - 0.005, a + 0.005));
                assert_eq!(
                    clip(&index, i, uv, 0).or_else(|| clip(&index, i, uv, 1)),
                    expected,
                    "x={x}"
                );
            }
        }
    }

    #[test]
    fn crease_uses_both_one_sided_speeds() {
        let poles = [0., 1.]
            .map(|u| vec![[u, 0., 1.], [u, 1., 0.], [u, 2., 1.]])
            .to_vec();
        let net = crate::nurbs::Net::of(
            1,
            1,
            vec![0., 0., 1., 1.],
            vec![0., 0., 1., 2., 2.],
            poles,
            None,
        );
        let [l, r] = knot_sides(&net, 1, 1., [0., 1.], [0.35, 0.4]).unwrap();
        assert!(l[1].lo() > 0. && r[1].hi() < 0.);
        assert!(l[2].lo() > 0. && r[2].lo() > 0.);
        assert!(knot_sides(&net, 1, 0., [0., 1.], [0.35, 0.4]).is_none());
    }

    #[test]
    fn straight_boundary_does_not_extend_a_clamped_domain() {
        let b = build::block([-1.; 3], [1.; 3]).unwrap();
        let path = translate(3.);
        let env = Envelope::new(&b, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(5).unwrap();
        let mut checked = 0;
        for (i, f) in b.faces().iter().enumerate() {
            for side in f.loops.iter().flatten() {
                let Pcurve::Line { a, b: end } = side.pcurve else {
                    continue;
                };
                let t = b.edge(side.edge).t;
                let uv = uv_range(&index, i, side, t).unwrap();
                for k in 0..2 {
                    if a[k] == end[k] {
                        assert_eq!(uv[k].bounds(), Some([a[k]; 2]));
                        checked += 1;
                    }
                }
            }
        }
        assert!(checked > 0);
    }
}
