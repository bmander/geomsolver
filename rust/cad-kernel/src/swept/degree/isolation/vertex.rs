//! A projected vertex switches one crossing or creates a pair.
//! See lean/VertexTransition.lean. Root inclusion and
//! monotonicity are required over the full closed origin box.
use super::*;
use crate::topo::VertexId;

/// Intersection with a wall of the origin rectangle.
#[derive(Debug, Clone, Copy)]
pub struct VertexEnd {
    pub axis: usize,
    pub at: f64,
    pub other: Span,
    pub time: Span,
    pub neighbor: Option<usize>,
}

/// With a switch, one part owns each side and the common crossing
/// is counted once. A pair lives on just one side. Its equal-depth
/// limit makes a single tied group of net weight zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VertexKind {
    Switch,
    Pair { below: bool, between: usize },
}

/// One source vertex, parameterized by the free origin coordinate.
/// Conditional on exact incidence of the supplied source.
#[derive(Debug)]
pub struct VertexTransition {
    pub vertex: VertexId,
    pub axis: usize,
    pub free: usize,
    /// Ordered by increasing free coordinate, possibly on adjacent walls.
    pub ends: [VertexEnd; 2],
    /// Time enclosure for the entire graph before clipping to the walls.
    pub time: Span,
    /// Each complete tube contains one root on its closed side of
    /// the graph and none on the opposite open side.
    /// For a switch, below then above. For a pair, in depth order.
    pub parts: [SearchBox; 2],
    pub kind: VertexKind,
    /// Enclosure of the active endpoint discrepancy in source units.
    /// This bounds input consistency, not a repair or an output error.
    pub endpoint_gap: f64,
    pub depth: Span,
    pub slot: usize,
    pub before: usize,
    pub after: usize,
    pub others: Vec<RegionVisit>,
}

impl VertexTransition {
    pub fn exposed(&self) -> bool {
        let next = match self.kind {
            VertexKind::Switch => self.after,
            VertexKind::Pair { between, .. } => between,
        };
        (self.before == 0) != (next == 0)
    }
}

fn pose(index: &SectionIndex, t: Iv) -> Option<Pose> {
    Some(Pose::from(index.path.motion_jet(t.0?)?))
}

fn inside(outer: Iv, x: Iv) -> bool {
    outer.lo() < x.lo() && x.hi() < outer.hi()
}

// Solve one world coordinate for time, uniformly over a source
// box and a band of origins. Strict inclusion gives existence on
// each fiber and a nonzero velocity gives uniqueness.
fn lift(index: &SectionIndex, p: I3, k: usize, band: Iv, mut t: Iv) -> Option<Iv> {
    for i in 0..5 {
        let d = pose(index, t)?.velocity(p)[k];
        positive(d)?;
        let m = Iv::point(t.mid());
        let x = m + (band - pose(index, m)?.point(p)[k]) / d;
        if i == 0 && !inside(t, x) {
            return None;
        }
        t = t.meet(x);
        t.0?;
    }
    Some(t)
}

struct Graph {
    vertex: VertexId,
    axis: usize,
    free: usize,
    time: Iv,
    span: Iv,
    ends: [VertexEnd; 2],
}

impl Graph {
    fn new(
        index: &SectionIndex,
        line: &Projection,
        vertex: VertexId,
        free: usize,
        t: Iv,
    ) -> Option<Self> {
        let axis = 3 - line.k - free;
        let p = c3(index.env.tool[vertex].p);
        let f = line.origin[free];
        let band = line.origin[axis];
        let time = lift(index, p, free, f, t)?;
        let span = pose(index, time)?.point(p)[axis];
        if span.hi() < band.lo() || band.hi() < span.lo() {
            return None;
        }
        // An excursion through a transverse wall between two
        // interior ends needs its own event, unless the whole
        // graph stays inside or the transverse speed is strict.
        if !inside(band, span) {
            positive(pose(index, time)?.velocity(p)[axis])?;
        }
        let end = |high: bool| {
            let at = if high { f.hi() } else { f.lo() };
            let hit = lift(index, p, free, Iv::point(at), t)?;
            let x = pose(index, hit)?.point(p)[axis];
            if inside(band, x) {
                return Some(VertexEnd {
                    axis: free,
                    at,
                    other: x.bounds()?,
                    time: hit.bounds()?,
                    neighbor: None,
                });
            }
            // An end outside the rectangle requires a strictly
            // monotone graph and a unique cut on a transverse wall.
            let v = pose(index, time)?.velocity(p);
            let up = positive(v[axis] / v[free])?;
            let at = if high == up && x.lo() > band.hi() {
                band.hi()
            } else if high != up && x.hi() < band.lo() {
                band.lo()
            } else {
                return None;
            };
            let cut = lift(index, p, axis, Iv::point(at), time)?;
            let other = pose(index, cut)?.point(p)[free];
            if !inside(f, other) {
                return None;
            }
            Some(VertexEnd {
                axis,
                at,
                other: other.bounds()?,
                time: cut.bounds()?,
                neighbor: None,
            })
        };
        let ends = [end(false)?, end(true)?];
        let coord = |e: VertexEnd| {
            if e.axis == free {
                Iv::point(e.at)
            } else {
                iv(e.other)
            }
        };
        if coord(ends[0]).hi() >= coord(ends[1]).lo() {
            return None;
        }
        Some(Self {
            vertex,
            axis,
            free,
            time,
            span,
            ends,
        })
    }
}

struct Branch {
    cell: SearchBox,
    below: bool,
    enter: bool,
    depth: Iv,
    gap: f64,
    slope: Iv,
}

// The time lift need only reach the far edge of this tube. At
// fixed free coordinate the transverse rate is a Schur complement.
// Both signs and the far-end test apply uniformly to every fiber.
fn branch(
    sys: &Equations,
    graph: &Graph,
    at: usize,
    base: Iv,
    roots: &[RootBox],
) -> Option<Branch> {
    let Edge(i) = sys.cell.generator else {
        return None;
    };
    let env = sys.index.env;
    let e = &env.tool[env.edges[i]];
    let s = e.t[at];
    let p = source(env, Edge(i), [[s; 2], [0.; 2], base.bounds()?])?.at;
    let delta = sub3(p, c3(env.tool[graph.vertex].p));
    let squared = delta[0].square() + delta[1].square() + delta[2].square();
    let gap = Iv::point(squared.bounds()?[1]).sqrt().hi();
    if !(gap <= env.source_threshold().max(e.tol())) {
        return None;
    }
    let width = sys.cell.args[0][1] - sys.cell.args[0][0];
    let band = sys.line.origin[graph.axis];
    let h = graph.free;
    let k = graph.axis;
    // A small corner cut can make the initial pending interval
    // much narrower than the distance required on another fiber.
    // Estimate that distance from the current derivative bounds,
    // then certify the entire enlarged interval again.
    let mut needed: f64 = 0.;
    for scale in [1.2, 2., 4., 8., 16.] {
        let step = (width * scale).max(needed);
        let mut cell = sys.cell;
        let far = if at == 0 { s + step } else { s - step };
        if !(e.t[0] < far && far < e.t[1]) {
            continue;
        }
        cell.args[0][1 - at] = far;
        if !sys
            .index
            .domains
            .get(&Edge(i))?
            .iter()
            .any(|d| d[0][0] <= cell.args[0][0] && cell.args[0][1] <= d[0][1])
        {
            continue;
        }
        let src = source(env, Edge(i), cell.args)?;
        let Some(t) = lift(sys.index, src.at, h, sys.line.origin[h], base) else {
            continue;
        };
        // Retain the full time range of possible roots from the
        // pending search. Outside the lift there can be no root.
        cell.args[2] = base.bounds()?;
        if roots.iter().any(|r| {
            r.unique.generator == Edge(i)
                && !(0..3)
                    .any(|j| r.within[j][1] < cell.args[j][0] || cell.args[j][1] < r.within[j][0])
        }) {
            continue;
        }
        let m = pose(sys.index, t)?;
        let du = matrix(m.r, src.d[0]);
        let v = m.velocity(src.at);
        let rate = du[k] - v[k] * du[h] / v[h];
        let change = rate * (Iv::point(far) - Iv::point(s));
        let Some(up) = positive(change) else { continue };
        let beyond = |outer: Iv| {
            if up {
                outer.lo() > band.hi()
            } else {
                outer.hi() < band.lo()
            }
        };
        // Near a turning point the minimum rate on the tube can
        // seriously underestimate the total displacement. Bound
        // the far wall directly. If dX/dH is strict there, only
        // its extreme at one end of the free interval is needed.
        let far_wall = || {
            let p = source(env, Edge(i), [[far; 2], cell.args[1], cell.args[2]])?.at;
            let free = sys.line.origin[h];
            let target = match positive(v[k] / v[h]) {
                Some(increasing) if increasing == up => Iv::point(free.lo()),
                Some(_) => Iv::point(free.hi()),
                None => free,
            };
            let hit = lift(sys.index, p, h, target, base)?;
            Some(pose(sys.index, hit)?.point(p)[k])
        };
        if !beyond(graph.span + change) && !far_wall().is_some_and(beyond) {
            needed = ((band - graph.span) / rate).mag() * 1.2;
            continue;
        }
        let local = Equations { cell, ..*sys };
        let mut bound = cell.args;
        bound[2] = t.bounds()?;
        let (enter, depth) = local.crossing(bound).ok()??;
        return Some(Branch {
            cell,
            below: !up,
            enter,
            depth: iv(depth),
            gap,
            slope: (dot3(sys.line.dir, du) - dot3(sys.line.dir, v) * du[h] / v[h]) / rate,
        });
    }
    None
}

// One cyclic fan only. Merge search fragments by edge identity,
// preserving every time and curve parameter. Inactive edges still
// need a proof over their full pending boxes.
pub(super) fn resolve(
    index: &SectionIndex,
    node: &RegionNode,
    dir: V,
    roots: &[RootBox],
) -> Option<VertexTransition> {
    let line = Query::region(node.lo, node.hi, dir, &[]).ok()?.projection;
    if !index.deferred.is_empty()
        || node.unresolved.len() > 64
        || node.lo[line.k] != node.hi[line.k]
        || (0..3).any(|i| i != line.k && (dir[i] != 0. || node.lo[i] >= node.hi[i]))
    {
        return None;
    }
    let tool = index.env.tool;
    let poses = Default::default();
    let mut parts = std::collections::BTreeMap::<usize, SearchBox>::new();
    for &b in &node.unresolved {
        let Edge(i) = b.generator else { return None };
        if b.on_sheet || index.env.twins[i].is_some() {
            return None;
        }
        let c = parts.entry(i).or_insert(b);
        for k in [0, 2] {
            c.args[k] = iv(c.args[k]).hull(iv(b.args[k])).bounds()?;
        }
    }
    let equation = |cell| Equations {
        index,
        line: &line,
        cell,
        shared: true,
        poses: &poses,
    };
    // The opposite end of an edge parallel to the ray can itself
    // project onto this path. Drop only certified inactive supports.
    parts.retain(|_, cell| !matches!(equation(*cell).crossing(cell.args), Ok(None)));
    if parts.len() != 2 {
        return None;
    }
    let (&first, c) = parts.first_key_value()?;
    let edge = &tool[index.env.edges[first]];
    let mut matches = (0..2).filter(|&i| c.args[0][i] == edge.t[i]);
    let vertex = edge.v[matches.next()?];
    if matches.next().is_some() {
        return None;
    }
    let fans = crate::swept::degree::links::vertex_fans(tool).ok()?;
    let [fan] = fans[vertex.index()].as_slice() else {
        return None;
    };
    let mut inactive = vec![];
    let mut live = vec![];
    let mut time = iv(c.args[2]);
    for &end in fan {
        let (i, at) = (end / 2, end % 2);
        let e = &tool[index.env.edges[i]];
        let Some(cell) = parts.remove(&i) else {
            if cut(index.env, Edge(i)).is_some() || index.env.twins[i].is_some() {
                return None;
            }
            inactive.push((i, e.t[at]));
            continue;
        };
        if cell.args[0][at] != e.t[at] || cell.args[0][1 - at] == e.t[1 - at] {
            return None;
        }
        time = time.hull(iv(cell.args[2]));
        live.push((equation(cell), at));
    }
    let [(a, i), (b, j)] = live.as_slice() else {
        return None;
    };
    let dt = time.hi() - time.lo();
    let [lo, hi] = index.env.span;
    for free in [(line.k + 1) % 3, (line.k + 2) % 3] {
        for grow in [1., 4., 16., 64.] {
            let t = Iv::new(
                (time.lo() - grow * dt).max(lo),
                (time.hi() + grow * dt).min(hi),
            );
            let Some(g) = Graph::new(index, &line, vertex, free, t) else {
                continue;
            };
            // Check the remaining fan labels at the seam itself
            // even when a root there was already excluded upstream.
            let seam = g.time.bounds()?;
            if !inactive.iter().all(|&(i, s)| {
                let c = SearchBox {
                    generator: Edge(i),
                    on_sheet: false,
                    args: [[s; 2], [0.; 2], seam],
                };
                matches!(equation(c).crossing(c.args), Ok(None))
            }) {
                continue;
            }
            let Some(x) = branch(a, &g, *i, t, roots) else {
                continue;
            };
            let Some(y) = branch(b, &g, *j, t, roots) else {
                continue;
            };
            let pair = x.below == y.below;
            if pair == (x.enter == y.enter) {
                continue;
            }
            // Depth difference vanishes at the vertex. Its derivative
            // along a transverse fiber orders both roots up to the seam.
            let first = if pair {
                let Some(increasing) = positive(x.slope - y.slope) else {
                    continue;
                };
                increasing == x.below
            } else {
                x.below
            };
            let (low, high) = if first { (x, y) } else { (y, x) };
            let depth = low.depth.hull(high.depth).bounds()?;
            let mut stack = vec![];
            for &root in roots {
                let sys = Equations {
                    cell: root.unique,
                    ..*a
                };
                if let Some(other) = sys.visit(root).ok()? {
                    stack.push(other)
                }
            }
            depth::order(index, &line, &poses, &mut stack).ok()?;
            let slot = stack.iter().take_while(|v| v.depth[1] < depth[0]).count();
            if stack[slot..].iter().any(|v| v.depth[0] <= depth[1]) {
                continue;
            }
            let mut count = 0usize;
            let mut others = vec![];
            for v in &stack[..slot] {
                others.push(advance(&mut count, *v).ok()?);
            }
            let before = count;
            let next = if low.enter {
                before + 1
            } else {
                before.checked_sub(1)?
            };
            let (kind, after) = if pair {
                (
                    VertexKind::Pair {
                        below: low.below,
                        between: next,
                    },
                    before,
                )
            } else {
                (VertexKind::Switch, next)
            };
            count = after;
            for v in &stack[slot..] {
                others.push(advance(&mut count, *v).ok()?);
            }
            if count != 0 {
                return None;
            }
            return Some(VertexTransition {
                vertex,
                axis: g.axis,
                free,
                ends: g.ends,
                time: g.time.bounds()?,
                kind,
                parts: [low.cell, high.cell],
                endpoint_gap: low.gap.max(high.gap),
                depth,
                slot,
                before,
                after,
                others,
            });
        }
    }
    None
}

// Match opposite walls by the same source vertex at the same time.
// The wall equation has at most one root throughout the time hull
// if its derivative has a strict sign. Overlap alone does not sew.
pub(super) fn connect(index: &SectionIndex, cells: &mut [ArrangedRegion]) {
    use std::collections::BTreeMap;
    let mut walls = BTreeMap::new();
    for (i, r) in cells.iter_mut().enumerate() {
        let Ok(RegionOrder::Vertex(c)) = &mut r.order else {
            continue;
        };
        let fixed = 3 - c.axis - c.free;
        let mut pair = c.parts.map(|p| p.generator);
        let middle = match c.kind {
            VertexKind::Switch => {
                pair.sort();
                None
            }
            VertexKind::Pair { between, .. } => Some(between),
        };
        for (n, e) in c.ends.iter_mut().enumerate() {
            e.neighbor = None;
            let key = (
                fixed,
                limit_bits(r.lo[fixed]),
                e.axis,
                limit_bits(e.at),
                c.vertex,
                (pair, middle),
                c.before,
                c.after,
            );
            let sides = walls.entry(key).or_insert_with(|| [vec![], vec![]]);
            sides[usize::from(e.at == r.hi[e.axis])].push(((i, n), *e));
        }
    }
    let mut mates = BTreeMap::new();
    for ((_, _, axis, _, vertex, _, _, _), [left, right]) in walls {
        for &(i, a) in &left {
            for &(j, b) in &right {
                if a.other[1] < b.other[0]
                    || b.other[1] < a.other[0]
                    || a.time[1] < b.time[0]
                    || b.time[1] < a.time[0]
                {
                    continue;
                }
                let t = iv(a.time).hull(iv(b.time));
                let Some(m) = pose(index, t) else { continue };
                if m.velocity(c3(index.env.tool[vertex].p))[axis].has_zero() {
                    continue;
                }
                for (this, other) in [(i, j), (j, i)] {
                    mates
                        .entry(this)
                        .and_modify(|v| *v = None)
                        .or_insert(Some(other));
                }
            }
        }
    }
    for (&(i, n), &other) in &mates {
        let Some(end) = other else { continue };
        if mates.get(&end) == Some(&Some((i, n))) {
            if let Ok(RegionOrder::Vertex(v)) = &mut cells[i].order {
                v.ends[n].neighbor = Some(end.0)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build;

    fn path() -> Trajectory {
        Trajectory::bezier_tumble(
            [0.; 3],
            [0., 1., 2., 3.].map(|x| [x, 0.6 * x, 0.4 * x]),
            [0.; 3],
        )
        .unwrap()
    }

    #[test]
    fn projected_corner_creates_a_pair_with_one_tied_limit() {
        let xy = [[1., 0., 0.], [0., 1., 0.], [-1., 0., 0.], [0., -1., 0.]];
        let edges = (0..4)
            .map(|i| build::ProfileEdge::Line {
                a: xy[i],
                b: xy[(i + 1) % 4],
            })
            .collect();
        let diamond = build::Profile {
            origin: [0.; 3],
            normal: [0., 0., 1.],
            loops: vec![edges],
            names: vec![],
        };
        let tool = build::prism(&diamond, -1., 1.).unwrap();
        let path = path();
        let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
        let index = env.section_index(7).unwrap();
        // The two sides of the moving tip at z = -1 + 0.4s
        // meet at x = 1+s, y = 0.6s. Both exist for x < 1+s.
        for dy in [1., -2.] {
            let dir = [0., dy, 0.];
            let region = |l, h| {
                let mut cover = index.isolate_adaptive(l, h, dir, 0, 100000).unwrap();
                cover.recover_support(4000);
                cover.arrange_regions(0, 0).remove(0)
            };
            let r = region([1.329, 0., -0.869], [1.331, 0., -0.867]);
            let Ok(RegionOrder::Vertex(v)) = r.order else {
                panic!("pair {:?}", r.order)
            };
            assert_eq!(tool[v.vertex].p, [1., 0., -1.]);
            assert_eq!(
                v.kind,
                VertexKind::Pair {
                    below: v.axis == 0,
                    between: 1
                }
            );
            assert!(v.exposed() && v.others.is_empty());
            assert_eq!((v.before, v.after), (0, 0));
            for (x, n) in [(1.3295, 2), (1.3305, 0)] {
                let p = [x, 0., -0.868];
                let Ok(RegionOrder::Regular(stack)) = region(p, p).order else {
                    panic!("regular")
                };
                assert_eq!(stack.len(), n);
                for (j, u) in stack.iter().enumerate() {
                    assert_eq!(u.root.unique.generator, v.parts[j].generator);
                }
            }
        }
    }

    #[test]
    fn translated_vertex_switches_one_owner_in_both_senses() {
        for split in [true, false] {
            let b = build::block([-1.; 3], [1.; 3]).unwrap();
            let mut edit = b.clone().edit();
            let z = if split {
                let id = b
                    .edge_ids()
                    .find(|&i| b[i].v.iter().all(|&v| b[v].p[0] == 1. && b[v].p[1] == -1.))
                    .unwrap();
                let t = iv(b[id].t).mid();
                let v = edit.vertex(b[id].point(t, b.vertices()));
                edit.cut_edges(&[(id, vec![(t, v)])].into_iter().collect());
                0.
            } else {
                1.
            };
            let tool = edit.finish_checked(1e-8).unwrap();
            let path = path();
            let env = Envelope::new(&tool, &path, [0., 1.], 3).unwrap();
            let index = env.section_index(7).unwrap();
            let chart = |l, h, dy| {
                let mut cover = index
                    .isolate_adaptive(
                        [l, 0., z + 0.131],
                        [h, 0., z + 0.133],
                        [0., dy, 0.],
                        0,
                        100000,
                    )
                    .unwrap();
                cover.recover_support(4000);
                let r = cover.arrange_regions(0, 0).remove(0);
                let Ok(RegionOrder::Vertex(v)) = &r.order else {
                    panic!(
                        "split {split} error {:?}, pending count {}, first {:?}",
                        r.order,
                        cover.nodes[0].unresolved.len(),
                        cover.nodes[0].unresolved.first()
                    )
                };
                assert_eq!(tool[v.vertex].p, [1., -1., z]);
                assert_eq!(v.others.len(), 1);
                assert_eq!((v.before, v.after), if dy > 0. { (0, 1) } else { (1, 0) });
                assert_eq!(v.slot, usize::from(dy < 0.));
                let y = dy * (-1. + 0.6 * 0.33);
                assert!(v.depth[0] <= y && y <= v.depth[1]);
                assert!(v.exposed());
                for end in v.ends {
                    assert_eq!(end.axis, 0);
                    let want = z + 0.4 * (end.at - 1.);
                    assert!(end.other[0] <= want && want <= end.other[1]);
                }
                r
            };
            for dy in [1., -2.] {
                let mut cells = [chart(1.329, 1.33, dy), chart(1.33, 1.331, dy)];
                connect(&index, &mut cells);
                for (i, r) in cells.iter().enumerate() {
                    let Ok(RegionOrder::Vertex(v)) = &r.order else {
                        unreachable!()
                    };
                    assert_eq!(v.ends[1 - i].neighbor, Some(1 - i));
                    assert_eq!(v.ends[i].neighbor, None);
                }
                // Coincident projections and time enclosures may
                // not substitute for a shared source identity.
                if let Ok(RegionOrder::Vertex(v)) = &mut cells[1].order {
                    v.vertex = tool.vertex_ids().find(|&id| id != v.vertex).unwrap();
                }
                connect(&index, &mut cells);
                for r in cells {
                    let Ok(RegionOrder::Vertex(v)) = r.order else {
                        unreachable!()
                    };
                    assert!(v.ends.iter().all(|e| e.neighbor.is_none()));
                }
            }
        }
    }
}
