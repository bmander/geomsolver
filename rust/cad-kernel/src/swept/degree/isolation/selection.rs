//! Transfer a complete cover of regular supports to material decisions.
//! See lean/SectionCell.lean. Classify whole enclosures, never the
//! approximate Hit at a representative origin.
use super::*;
use crate::topo::Pcurve;

/// A visit retained in the signed stack, including buried crossings.
#[derive(Debug, Clone, Copy)]
pub struct RegionVisit {
    pub root: RootBox,
    /// Bounds on point · direction, using the supplied (unnormalized)
    /// direction. Only differences of this coordinate on a line matter.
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
fn uv_range(pc: &Pcurve, e: &crate::topo::Edge, surface: &Surface, span: Span) -> Option<[Iv; 2]> {
    let uv = match pc {
        Pcurve::Line { a, b } => {
            let [lo, hi] = e.t.map(Iv::point);
            let s = (iv(span) - lo) / (hi - lo);
            [0, 1].map(|k| Iv::point(a[k]) + s * (Iv::point(b[k]) - Iv::point(a[k])))
        }
        Pcurve::Curve(c) => {
            let q = c.enclose([span]);
            if !q.proved {
                return None;
            }
            [q.at[0], q.at[1]]
        }
        Pcurve::Inverse { .. } => {
            let (Surface::Plane(f), EdgeCurve::Curve(c)) = (surface, &e.curve) else {
                return None;
            };
            let q = c.enclose([span]);
            if !q.proved {
                return None;
            }
            let p = sub3(q.at, c3(f.o));
            [f.x, f.y].map(|v| dot3(c3(v), p))
        }
    };
    uv.iter().all(|x| x.0.is_some()).then_some(uv)
}

// A continuous arc strictly ahead of the whole query box contributes
// the XOR of its endpoint sides, even across internal extrema. Otherwise
// split until every piece either misses the ray or is strictly ahead.
// Each accepted piece is disjoint from the box. A failure is never an
// exclusion. Trying both axes avoids some ray/vertex alignments.
fn clip(tool: &Brep, i: usize, uv: [Iv; 2], k: usize) -> Option<bool> {
    let f = &tool.faces()[i];
    let h = 1 - k;
    let mut inside = false;
    let mut stack = Vec::new();
    for c in f.loops.iter().flatten() {
        let e = tool.edge(c.edge);
        let range = |s| uv_range(&c.pcurve, e, &f.surface, s);
        stack.push(e.t);
        let mut budget = 128usize;
        while let Some([lo, hi]) = stack.pop() {
            budget = budget.checked_sub(1)?;
            let b = range([lo, hi])?;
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
    Some(inside)
}

fn positive(x: Iv) -> Option<bool> {
    (!x.has_zero()).then(|| x.lo() > 0.)
}

struct Candidate {
    root: RootBox,
    depth: Span,
    enter: bool,
}

impl Equations<'_, '_, '_> {
    fn edge_sign(
        &self,
        i: usize,
        u: Iv,
        m: &Pose,
        vel: I3,
    ) -> Result<Option<bool>, SelectionIssue> {
        let g = Edge(i);
        let env = self.index.env;
        if env.twins[i].is_some() {
            return Err(SelectionIssue::SourceTrim(g));
        }
        let id = env.edges[i];

        let mut flows = [false; 2];
        for side in env.tool.edge_uses(id) {
            let f = env.tool.face(side.face);
            let c = &f.loops[side.lp][side.at];
            let uv = uv_range(&c.pcurve, env.tool.edge(id), &f.surface, [u.lo(), u.hi()])
                .ok_or(SelectionIssue::SourceTrim(g))?
                .map(|q| [q.lo(), q.hi()]);
            let src = f.surface.enclose(uv);
            if !src.proved {
                return Err(SelectionIssue::Enclosure(g));
            }
            let n = matrix(m.r, cross3(src.d[0], src.d[1]));
            flows[usize::from(c.reversed)] =
                positive(dot3(n, vel)).ok_or(SelectionIssue::Flow(g))? ^ f.reversed;
        }
        Ok((flows[0] != flows[1]).then_some(flows[0]))
    }

    fn visit(&self, mut root: RootBox) -> Result<Option<Candidate>, SelectionIssue> {
        use SelectionIssue::*;
        let g = self.cell.generator;
        if self.cell.on_sheet || matches!(g, Knot(..)) {
            return Err(SourceTrim(g));
        }
        // Restrict any enclosures inherited from larger origin boxes.
        for _ in 0..10 {
            let old = root.within;
            if matches!(g, Face(_)) {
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
        let x = root.within;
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
            Start(i) | End(i) | Face(i) => {
                let f = &self.index.env.tool.faces()[i];
                let uv = [iv(x[0]), iv(x[1])];
                if !clip(self.index.env.tool, i, uv, 0)
                    .or_else(|| clip(self.index.env.tool, i, uv, 1))
                    .ok_or(SourceTrim(g))?
                {
                    return Ok(None);
                }
                if matches!(g, Face(_)) {
                    // facePivot and rayArea. The source orientation appears
                    // twice in the signed image normal and cancels.
                    let (_, [a, b, c]) = self.read(x).ok_or(Enclosure(g))?;
                    let det = dot3(a, cross3(b, c));
                    positive(det * d[self.line.k]).ok_or(Orientation(g))?
                } else {
                    let n = matrix(m.r, cross3(src.d[0], src.d[1]));
                    let advancing = positive(dot3(n, vel)).ok_or(Flow(g))? ^ f.reversed;
                    if advancing == matches!(g, Start(_)) {
                        return Ok(None);
                    }
                    positive(dot3(n, d)).ok_or(Orientation(g))? == f.reversed
                }
            }
            Edge(i) => {
                let Some(along) = self.edge_sign(i, iv(x[0]), &m, vel)? else {
                    return Ok(None);
                };
                let n = cross3(matrix(m.r, src.d[0]), vel);
                positive(dot3(n, d)).ok_or(Orientation(g))? != along
            }
            Knot(..) => unreachable!(),
        };
        let depth = dot3(d, m.point(src.at));
        depth.0.ok_or(Enclosure(g))?;
        Ok(Some(Candidate {
            root,
            depth: [depth.lo(), depth.hi()],
            enter,
        }))
    }
}

fn select(
    index: &SectionIndex,
    lo: V,
    hi: V,
    dir: V,
    roots: &[RootBox],
) -> Result<Vec<RegionVisit>, SelectionIssue> {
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
    stack.sort_unstable_by(|a, b| a.depth[0].total_cmp(&b.depth[0]));
    for pair in stack.windows(2) {
        if pair[0].depth[1] >= pair[1].depth[0] {
            return Err(SelectionIssue::Depth(Box::new([
                pair[0].root,
                pair[1].root,
            ])));
        }
    }
    let mut before = 0usize;
    let mut visits = Vec::with_capacity(stack.len());
    for Candidate { root, depth, enter } in stack {
        let after = if enter {
            before + 1
        } else {
            before
                .checked_sub(1)
                .ok_or(SelectionIssue::NegativeCoverage(root.unique.generator))?
        };
        visits.push(RegionVisit {
            root,
            depth,
            before,
            after,
        });
        before = after;
    }
    if before != 0 {
        return Err(SelectionIssue::Unbalanced(before));
    }
    Ok(visits)
}

impl RegionCover<'_, '_, '_> {
    /// Select over every leaf, retaining all ancestors' support roots.
    /// When depth ranges overlap, split the origin box up to `depth`
    /// extra levels within a shared `splits` budget. Never split a cell
    /// with incomplete support. The output includes all pending regions.
    pub fn select_regions(&self, depth: usize, mut splits: usize) -> Vec<SelectedRegion> {
        let mut out = Vec::new();
        let mut roots = Vec::new();
        let mut stack = vec![(0, 0, None)];
        while let Some((id, keep, pending)) = stack.pop() {
            let node = &self.nodes[id];
            let pending = pending.or_else(|| node.unresolved.first().copied());
            roots.truncate(keep);
            roots.extend_from_slice(&node.roots);
            if let Some((_, left)) = node.split {
                stack.push((left + 1, roots.len(), pending));
                stack.push((left, roots.len(), pending));
            } else {
                let mut parts = vec![(node.lo, node.hi, depth)];
                while let Some((lo, hi, levels)) = parts.pop() {
                    let visits = match pending {
                        Some(b) => Err(SelectionIssue::Support(b)),
                        None => select(self.index, lo, hi, self.dir, &roots),
                    };
                    if levels > 0 && splits > 0 && matches!(visits, Err(SelectionIssue::Depth(_))) {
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
                    out.push(SelectedRegion { lo, hi, visits });
                }
            }
        }
        out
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
}
