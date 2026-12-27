//! Continue a returning crossing through changes of the active source
//! face. Two hits with the same generator can be different visits.
//! Preserve their order in the cyclic list of sectors at each corner.
use super::*;
use Generator::{Edge, Face};
use SeamKind::{Boundary, Crossing, Smooth, Tangent};

#[derive(Clone)]
struct Node {
    joint: Junction,
    ends: Vec<Option<EndUse>>,
}

impl Node {
    fn new(joint: Junction) -> Self {
        Self {
            ends: vec![None; joint.sectors.len()],
            joint,
        }
    }

    fn seam(&self, i: usize, kind: SeamKind) -> Seam {
        let v = &self.joint.sectors;
        let sides = [v[i], v[(i + 1) % v.len()]];
        Seam {
            point: self.joint.point,
            kind,
            sides,
            tangent: [0.; 3],
        }
    }
}

#[derive(Clone)]
struct Tree {
    nodes: Vec<Node>,
    arcs: Vec<Vec<Seam>>,
    base: usize,
    // These are material incidences. The other links are crossings
    // which are followed in space until they meet the next event.
    borders: Vec<(usize, usize, SeamKind)>,
}

impl Tree {
    /// The same where the arcs `known` are gone, and its corners `loose` are
    /// another's. Both are in order.
    fn without(mut self, known: &[usize], loose: &[usize]) -> Self {
        for &i in loose.iter().rev() {
            self.nodes.remove(i);
        }
        for b in &mut self.borders {
            b.0 -= loose.partition_point(|&i| i < b.0);
        }
        for u in self.nodes.iter_mut().flat_map(|n| n.ends.iter_mut().flatten()) {
            u.arc -= known.partition_point(|&i| i < u.arc);
        }
        self.base -= known.len();
        self
    }

    fn append(&mut self, from: (usize, usize), path: Vec<Seam>, joint: Junction) -> usize {
        let start = EndUse::at(2 * (self.base + self.arcs.len()), 0);
        self.nodes[from.0].ends[from.1] = Some(start);
        let mut node = Node::new(joint);
        node.ends[0] = Some(start.opposite());
        let id = self.nodes.len();
        self.nodes.push(node);
        self.arcs.push(path);
        id
    }
}

impl Envelope<'_> {
    // At the end of a crossing of two incident edges A and B,
    // B can reach their common vertex before A. At that time there
    // is a second preimage on A. Follow the resulting A/A curve.
    // Do not change any paths until every new end has a partner.
    pub(super) fn continue_returns(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let loose = (0..2 * paths.len())
            .flat_map(|i| [EndUse::at(i, 0), EndUse::at(i, 1)])
            .filter(|&u| net.is_open(u))
            .collect::<Vec<_>>();
        for &u in &loose {
            let x = end_seam(paths, u);
            if !net.is_open(u)
                || x.kind != Crossing
                || !matches!(x.sides.map(|h|h.generator),[Edge(i),Edge(j)] if i!=j)
            {
                continue;
            }
            let mut starts = loose.iter().filter_map(|&v| {
                if !net.is_open(v) {
                    return None;
                }
                let b = end_seam(paths, v);
                if b.kind != Boundary
                    || b.sides.map(|h| h.generator) != [x.sides[1].generator, x.sides[0].generator]
                    || norm(sub(x.point, b.point)) > reach
                {
                    return None;
                }
                let more = Seam {
                    sides: [b.sides[1], x.sides[0]],
                    ..x
                };
                let j = self.junction(&[x, b, more], reach)?;
                if lag(j.sectors[0].args[2], j.sectors[2].args[2]).abs()
                    < 1e-7 * (self.span[1] - self.span[0])
                    || [x, b].into_iter().enumerate().any(|(k, s)| {
                        let target = [j.sectors[k], j.sectors[k + 1]];
                        s.sides.iter().zip(target).any(|(p, h)| {
                            lag(p.args[2], h.args[2]).abs() > 0.001 * (self.span[1] - self.span[0])
                        }) || (s
                            .sides
                            .iter()
                            .zip(target)
                            .any(|(p, h)| dot(p.normal, h.normal) < 0.8)
                            && !self.approaches(s, target, j.point))
                    })
                {
                    return None;
                }
                Some((v, j))
            });
            let Some((v, j)) = starts.next() else {
                continue;
            };
            if starts.next().is_some() {
                continue;
            }
            let mut root = Node::new(j);
            root.ends[0] = Some(u);
            root.ends[1] = Some(v);
            let Some(tree) = self.follow_tree(root, paths.len(), reach) else {
                continue;
            };
            let known = |u: EndUse, all: &[usize]| all.binary_search(&u.arc).is_ok();
            let closed = self.close_tree(tree.clone(), paths, &net, reach, 256).or_else(|| {
                // Other starts can have led to parts of it already, from
                // corners of their own. It has them all, and they go.
                let parts = self.parts_of(&tree, paths, reach);
                if parts.is_empty() || known(u, &parts) || known(v, &parts) {
                    return None;
                }
                let (trial, joined) = self.close_again(tree, paths, &net, &parts, reach)?;
                (joined.open_ends().len() < net.open_ends().len()).then_some((trial, joined))
            });
            if let Some((trial, joined)) = closed {
                *paths = trial;
                net = joined;
            }
        }
        net
    }

    /// The arcs that a tree has too, in order: its crossings traced from
    /// elsewhere, and what leaves its corners.
    fn parts_of(&self, tree: &Tree, paths: &[Vec<Seam>], reach: f64) -> Vec<usize> {
        // A trace stops this much short of a corner it is not sewn at.
        let threshold = self.source_threshold().max(1e-3 * reach);
        let span = self.span[1] - self.span[0];
        let same = |a: Hit, b: Hit| {
            a.generator == b.generator && lag(a.args[2], b.args[2]).abs() < 1e-6 * span
        };
        let borders = tree.borders.iter().map(|&(i, k, kind)| tree.nodes[i].seam(k, kind));
        let borders = borders.collect::<Vec<_>>();
        let leaves = |p: &[Seam]| {
            borders.iter().any(|b| {
                [p[0], p[p.len() - 1]].iter().any(|s| {
                    s.kind == b.kind
                        && norm(sub(s.point, b.point)) <= threshold
                        && (0..2).any(|j| (0..2).all(|k| same(s.sides[k], b.sides[k ^ j])))
                })
            })
        };
        (0..paths.len())
            .filter(|&i| {
                let p = &paths[i];
                if p[0].kind == Crossing {
                    tree.arcs.iter().any(|q| self.retraced(p, q))
                } else {
                    leaves(p)
                }
            })
            .collect()
    }

    /// `close_tree` in place of the arcs `parts`. The corners they came to are
    /// taken apart, and what else met there is sewn again. At a pinch the
    /// tree's crossing takes the place of the one that goes.
    fn close_again(
        &self,
        tree: Tree,
        paths: &[Vec<Seam>],
        net: &Network,
        parts: &[usize],
        reach: f64,
    ) -> Option<(Vec<Vec<Seam>>, Network)> {
        let span = self.span[1] - self.span[0];
        let goes = |u: &EndUse| parts.binary_search(&u.arc).is_ok();
        let stays = |mut u: EndUse| {
            u.arc -= parts.partition_point(|&i| i < u.arc);
            u
        };
        let mut pinches = vec![];
        let mut loose = vec![];
        for (i, n) in tree.nodes.iter().enumerate() {
            let [Some(u)] = n.ends[..] else { continue };
            let corner = net.vertices.iter().find(|(j, fan)| {
                norm(sub(j.point, n.joint.point)) <= self.source_threshold()
                    && fan.iter().filter(|u| goes(u)).count() == 1
            });
            let Some((j, fan)) = corner else { continue };
            let arc = &tree.arcs[u.arc - tree.base];
            let fan = fan
                .iter()
                .map(|w| if goes(w) { self.in_place(paths, *w, arc, u) } else { Some(*w) });
            pinches.push((j.clone(), fan.map(|w| w.map(stays)).collect::<Option<Vec<_>>>()?));
            loose.push(i);
        }
        let mut left = paths.to_vec();
        let rest = Network::without(&mut left, net.corners_without(parts), parts).ok()?;
        let tree = tree.without(parts, &loose);
        let (mut trial, joined) = self.close_tree(tree, &left, &rest, reach, 4096)?;
        let corners = joined.vertices.into_iter().chain(pinches).collect();
        let joined = Network::assemble(&trial, corners).ok()?;
        // What goes from its corners is known now.
        let (old, new) = trial.split_at(left.len());
        let again = (0..old.len())
            .filter(|&i| {
                old[i][0].kind != Crossing && new.iter().any(|q| self.retraced(&old[i], q))
            })
            .collect::<Vec<_>>();
        let joined = Network::without(&mut trial, joined.corners_without(&again), &again).ok()?;
        // A contact that only a part of these crossed is whole again.
        let mut corners = joined.vertices.clone();
        let loose = joined.open_uses();
        for (j, fan) in net.vertices.iter().filter(|(_, fan)| fan.iter().any(goes)) {
            let left = fan.iter().map(|&u| (u, end_seam(paths, u))).filter_map(|(u, s)| {
                loose.iter().copied().find(|&w| {
                    let q = end_seam(&trial, w);
                    w.last == u.last
                        && q.kind == s.kind
                        && q.point == s.point
                        && (0..2).all(|k| q.sides[k].generator == s.sides[k].generator)
                })
            });
            let rest = left.collect::<Vec<_>>();
            let &[u, v] = &rest[..] else { continue };
            let [a, b] = [u, v].map(|u| end_seam(&trial, u));
            let one = |k: usize| {
                let (p, q) = (a.sides[k], b.sides[1 - k]);
                p.generator == q.generator && lag(p.args[2], q.args[2]).abs() < 1e-6 * span
            };
            if a.kind == b.kind && one(0) && one(1) {
                corners.push((Junction::at(Seam { point: j.point, ..a }), vec![u, v]));
            }
        }
        let joined = Network::assemble(&trial, corners).ok()?;
        let joined = self.sew_loose(&trial, joined, reach).ok()?;
        joined.clipped(&trial).ok()?;
        Some((trial, joined))
    }

    /// The end `u` of `arc` as the end `w` of a path it runs along is used:
    /// from the same visit to the same.
    fn in_place(
        &self,
        paths: &[Vec<Seam>],
        w: EndUse,
        arc: &[Seam],
        u: EndUse,
    ) -> Option<EndUse> {
        let known = &paths[w.arc];
        let s = known[known.len() / 2];
        let apart = |q: &&Seam| norm(sub(q.point, s.point));
        let q = arc.iter().min_by(|a, b| apart(a).total_cmp(&apart(b)))?;
        let off = |k: usize| {
            let (other, own) = (q.sides[k], s.sides[w.side]);
            let one = other.generator == own.generator;
            one.then(|| lag(other.args[2], own.args[2]).abs())
        };
        let side = (0..2).filter_map(|k| Some((off(k)?, k))).min_by(|a, b| a.0.total_cmp(&b.0))?.1;
        Some(EndUse { side, ..u })
    }

    fn follow_tree(&self, root: Node, base: usize, reach: f64) -> Option<Tree> {
        let mut tree = Tree {
            nodes: vec![root],
            base,
            arcs: vec![],
            borders: vec![],
        };
        let mut stack = vec![(0, 2)];
        while let Some(from) = stack.pop() {
            if tree.nodes.len() > 24 {
                return None;
            }
            let mut a = tree.nodes[from.0].seam(from.1, Crossing);
            a.tangent = normalised(cross(a.sides[0].normal, a.sides[1].normal))?;
            let (arc, joint, kinds) = self.cross_leg(a, reach)?;
            let next = tree.append(from, arc, joint);
            for (k, kind) in kinds.into_iter().enumerate() {
                if kind == Crossing {
                    stack.push((next, k + 1))
                } else {
                    tree.borders.push((next, k + 1, kind))
                }
            }
        }
        Some(tree)
    }

    // Move only into a single exposed sector. At loss of visibility,
    // retain the first rejected intersection for a third-visit solve.
    fn cross_leg(&self, start: Seam, reach: f64) -> Option<(Vec<Seam>, Junction, Vec<SeamKind>)> {
        let mut ds = reach * 0.01;
        let floor = reach * 1e-4;
        let (sign, first) = loop {
            let go = |s| self.advance(start, s).ok().flatten();
            match (go(ds), go(-ds)) {
                (Some(v), None) => break (1., v),
                (None, Some(v)) => break (-1., v),
                (None, None) if ds > floor => ds *= 0.4,
                _ => {
                    return None;
                }
            }
        };
        let mut arc = vec![start, first];
        let mut a = first;
        let mut covered = None;
        for _ in 0..512 {
            if let Ok(Some(b)) = self.advance(a, ds * sign) {
                arc.push(b);
                a = b;
                ds = (1.5 * ds).min(3. * reach);
                covered = None;
            } else {
                let p = add(a.point, scale(a.tangent, ds * sign));
                if let Some(b) = self.untrimmed_crossing(a.sides, p, a.tangent) {
                    covered = Some(b)
                }
                if ds <= floor {
                    break;
                }
                ds *= 0.45;
            }
        }
        if ds > floor {
            return None;
        }
        for s in &mut arc {
            s.tangent = scale(s.tangent, sign)
        }
        if let Some(j) = self.pinch(a, reach) {
            arc.push(Seam {
                sides: [j.sectors[0]; 2],
                point: j.point,
                ..*arc.last()?
            });
            return Some((arc, j, vec![]));
        }
        let (j, kinds) = self.cross_event(a, sign, covered, reach, floor)?;
        let sides = [j.sectors[0], j.sectors[1]];
        let tangent = scale(normalised(cross(sides[0].normal, sides[1].normal))?, sign);
        // A nearly tangent visibility ray can still see the previous
        // hit just beyond the cut. Remove overshooting stations.
        while arc.len() > 1 {
            let p = arc.last()?;
            let shift = sub(j.point, p.point);
            if dot(shift, p.tangent) > 0. && norm(shift) >= 0.5 * floor {
                break;
            }
            arc.pop();
        }
        if arc.len() < 2 {
            return None;
        }
        arc.push(Seam {
            sides,
            point: j.point,
            tangent,
            ..a
        });
        Some((arc, j, kinds.to_vec()))
    }

    fn cross_event(
        &self,
        a: Seam,
        sign: f64,
        covered: Option<Seam>,
        reach: f64,
        floor: f64,
    ) -> Option<(Junction, [SeamKind; 2])> {
        let mut choices = Vec::new();
        let mut propose = |h: Hit, kinds: [SeamKind; 2]| {
            let [p, q] = a.sides;
            let fan = [
                a,
                Seam {
                    kind: kinds[0],
                    sides: [q, h],
                    ..a
                },
                Seam {
                    kind: kinds[1],
                    sides: [h, p],
                    ..a
                },
            ];
            let Some(j) = self.junction(&fan, reach) else {
                return;
            };
            let delta = sub(j.point, a.point);
            if j.sectors.iter().enumerate().any(|(i, h)| {
                let q = j.sectors[(i + 1) % 3];
                (i == 0 || kinds[i - 1] == Crossing)
                    && h.generator == q.generator
                    && lag(h.args[2], q.args[2]).abs() < 1e-9 * (self.span[1] - self.span[0])
            }) || norm(delta) > 8. * floor
                || sign * dot(delta, a.tangent) < 0.98 * norm(delta) - 2. * floor
                || a.sides.iter().zip(&j.sectors).any(|(x, y)| {
                    dot(x.normal, y.normal) < 0.95
                        || lag(x.args[2], y.args[2]).abs() > 1e-4 * (self.span[1] - self.span[0])
                })
            {
                return;
            }
            if !choices.iter().any(|(v, k): &(Junction, _)| {
                *k == kinds
                    && v.sectors[2].generator == h.generator
                    && lag(v.sectors[2].args[2], j.sectors[2].args[2]).abs()
                        < 1e-8 * (self.span[1] - self.span[0])
                    && norm(sub(v.point, j.point)) < self.source_threshold()
            }) {
                choices.push((j, kinds));
            }
        };
        for (s, h) in a.sides.iter().enumerate() {
            self.incident(*h, reach, |r| {
                let kind = match (h.generator, r.generator) {
                    (Edge(i), Edge(j)) if i != j => Boundary,
                    (Face(i), Face(j)) if i != j => Smooth,
                    (Edge(i), Face(j)) | (Face(j), Edge(i))
                        if self.material_coedge(self.edges[i], j).is_some() =>
                    {
                        Tangent
                    }
                    _ => return,
                };
                let mut kinds = [Crossing; 2];
                kinds[1 - s] = kind;
                propose(r, kinds);
            })
        }
        if let Some(b) = covered {
            let d = add(b.sides[0].normal, b.sides[1].normal);
            if let Ok(hits) = self.probe(b.point, d, b.tangent) {
                for h in hits {
                    if h.distance > self.tol * 10.
                        && h.distance < reach
                        && b.sides.iter().all(|r| {
                            lag(r.args[2], h.args[2]).abs() > 1e-6 * (self.span[1] - self.span[0])
                        })
                    {
                        propose(h, [Crossing; 2])
                    }
                }
            }
        }
        // A smooth source split and both nominal edge contacts can
        // solve the same incidence equations. The swept common edge
        // has no exposed chart if both normal speeds have one sign.
        // The first step can still lie in the uncertainty band at a
        // smooth split. Look for a regular departure at larger scales.
        if choices.len() > 1 {
            choices.retain(|(j, kinds)| {
                kinds.iter().enumerate().all(|(i, k)| {
                    if *k != Crossing {
                        return true;
                    }
                    let sides = [j.sectors[i + 1], j.sectors[(i + 2) % 3]];
                    let Some(tangent) = normalised(cross(sides[0].normal, sides[1].normal)) else {
                        return false;
                    };
                    let next = Seam {
                        point: j.point,
                        tangent,
                        sides,
                        ..a
                    };
                    [-1., 1.].into_iter().any(|s| {
                        [8., 32., 128., 512., 2048.]
                            .iter()
                            .any(|k| self.advance(next, floor * k * s).ok().flatten().is_some())
                    })
                })
            });
        }
        if choices.len() != 1 {
            return None;
        }
        choices.pop()
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Origin {
    Existing(EndUse),
    New(usize, usize),
}

#[derive(Clone, Copy)]
struct Link {
    from: Origin,
    seam: Seam,
    side: usize,
}

impl Link {
    fn reverse(mut self) -> Self {
        self.seam.sides.swap(0, 1);
        self.side = 1 - self.side;
        self
    }
}

impl Envelope<'_> {
    // A moving source vertex can change its active sheets through
    // either a common contact or a chain of smooth source splits.
    // `most` is how many chains are tried for each of its corners.
    fn close_tree(
        &self,
        mut tree: Tree,
        paths: &[Vec<Seam>],
        net: &Network,
        reach: f64,
        most: usize,
    ) -> Option<(Vec<Vec<Seam>>, Network)> {
        let mut links = tree
            .borders
            .iter()
            .map(|&(i, k, kind)| Link {
                from: Origin::New(i, k),
                side: 0,
                seam: tree.nodes[i].seam(k, kind),
            })
            .collect::<Vec<_>>();
        let used = tree
            .nodes
            .iter()
            .flat_map(|n| n.ends.iter().flatten().map(|u| u.end()))
            .collect::<std::collections::BTreeSet<_>>();
        for e in 0..paths.len() * 2 {
            if net.ends[e / 2][e % 2].is_some() || used.contains(&e) {
                continue;
            }
            let u = EndUse::at(e, 0);
            let s = end_seam(paths, u);
            if matches!(s.kind, Boundary | Tangent | Smooth)
                && links.iter().any(|l| {
                    matches!(l.from, Origin::New(..))
                        && norm(sub(l.seam.point, s.point)) < self.size * 0.03
                })
            {
                links.push(Link {
                    from: Origin::Existing(u),
                    side: 0,
                    seam: s,
                });
            }
        }
        let required = tree.borders.len();
        if required == 0 || links.len() > 40 {
            return None;
        }
        let mut extensions = vec![];
        let mut assigned = vec![false; links.len()];
        for i in 0..required {
            if assigned[i] {
                continue;
            }
            let mut solutions = vec![];
            let mut stack = vec![vec![(i, links[i])]];
            let mut budget = most;
            while let Some(chain) = stack.pop() {
                budget = budget.checked_sub(1)?;
                let h = chain.last()?.1.seam.sides[1];
                if chain.len() >= 3 && h.generator == links[i].seam.sides[0].generator {
                    if chain
                        .iter()
                        .filter(|(_, l)| l.seam.kind == Boundary)
                        .count()
                        != 1
                    {
                        continue;
                    }
                    if let Some((j, arcs)) = self.vertex_links(&chain, reach) {
                        solutions.push((chain, j, arcs));
                    }
                    continue;
                }
                if chain.len() == 6 {
                    continue;
                }
                for (k, &s) in links.iter().enumerate() {
                    if assigned[k] || chain.iter().any(|(idx, _)| *idx == k) {
                        continue;
                    }
                    for link in [s, s.reverse()] {
                        let q = link.seam.sides[0];
                        if q.generator != h.generator
                            || lag(q.args[2], h.args[2]).abs() > 0.02 * (self.span[1] - self.span[0])
                        {
                            continue;
                        }
                        let mut next = chain.clone();
                        next.push((k, link));
                        stack.push(next);
                    }
                }
            }
            if solutions.len() != 1 {
                return None;
            }
            let (chain, j, arcs) = solutions.pop()?;
            let mut node = Node::new(j);
            for (k, ((idx, l), arc)) in chain.into_iter().zip(arcs).enumerate() {
                assigned[idx] = true;
                match l.from {
                    Origin::New(v, slot) => {
                        let u = EndUse::at(2 * (tree.base + tree.arcs.len()), 0);
                        tree.arcs.push(arc);
                        tree.nodes[v].ends[slot] = Some(if l.side == 0 { u } else { u.other() });
                        node.ends[k] = Some(u.opposite());
                    }
                    Origin::Existing(u) => {
                        extensions.push((u, arc));
                        node.ends[k] = Some(if l.side == 0 { u } else { u.other() });
                    }
                }
            }
            tree.nodes.push(node);
        }
        let mut trial = paths.to_vec();
        for (u, arc) in extensions {
            let dest = &mut trial[u.arc];
            if u.last {
                dest.extend(arc)
            } else {
                dest.splice(..0, arc.into_iter().rev());
            }
        }
        trial.extend(tree.arcs);
        let mut vertices = net.vertices.clone();
        for n in tree.nodes {
            vertices.push((n.joint, n.ends.into_iter().collect::<Option<Vec<_>>>()?));
        }
        let joined = Network::assemble(&trial, vertices).ok()?;
        let joined = self.splice_returns(&mut trial, joined).ok()?;
        if joined.vertices[net.vertices.len()..]
            .iter()
            .any(|(_, fan)| fan.len() < 3)
        {
            return None;
        }
        // Only clipping knows the final orientation of both uses.
        // A solution that leaves a port unfilled or a pair of
        // generator labels inconsistent is discarded as a whole.
        joined.clipped(&trial).ok()?;
        Some((trial, joined))
    }

    // A return tree can finish without consuming all of the original
    // tips. Close a remaining moving-vertex fan only when there is one
    // cyclic match and every extension solves its own source equation.
    pub(super) fn nearby_vertex(&self, paths: &mut [Vec<Seam>], net: &mut Network, reach: f64) {
        let loose = (0..paths.len() * 2)
            .filter(|&i| net.ends[i / 2][i % 2].is_none())
            .collect::<Vec<_>>();
        for &e in &loose {
            if net.ends[e / 2][e % 2].is_some() {
                continue;
            }
            let u = EndUse::at(e, 0);
            let a = end_seam(paths, u);
            if !matches!(a.kind, Tangent | Smooth | Boundary) {
                continue;
            }
            let mut stack = vec![vec![u]];
            let mut choices = vec![];
            let mut budget = 128;
            while let Some(chain) = stack.pop() {
                if budget == 0 {
                    break;
                }
                budget -= 1;
                let last = end_seam(paths, *chain.last().unwrap()).sides[1];
                if chain.len() >= 2 && a.sides[0].generator == last.generator {
                    if chain.len() < 3
                        || chain
                            .iter()
                            .filter(|u| paths[u.arc][0].kind == Boundary)
                            .count()
                            != 1
                    {
                        continue;
                    }
                    let links = chain
                        .iter()
                        .map(|&u| {
                            (
                                u.end(),
                                Link {
                                    from: Origin::Existing(u),
                                    side: u.side,
                                    seam: end_seam(paths, u),
                                },
                            )
                        })
                        .collect::<Vec<_>>();

                    let result = self.vertex_links(&links, reach);

                    if let Some((j, arcs)) = result {
                        choices.push((chain, j, arcs));
                    }
                    continue;
                }
                if chain.len() >= 6 {
                    continue;
                }
                for &k in &loose {
                    if !matches!(paths[k / 2][0].kind, Tangent | Smooth | Boundary)
                        || k <= e
                        || net.ends[k / 2][k % 2].is_some()
                        || chain.iter().any(|u| u.end() == k)
                    {
                        continue;
                    }
                    for side in [0, 1] {
                        let v = EndUse::at(k, side);
                        let s = end_seam(paths, v);
                        if s.sides[0].generator != last.generator
                            || norm(sub(s.point, a.point)) > self.size * 0.04
                        {
                            continue;
                        }
                        let mut next = chain.clone();
                        next.push(v);
                        stack.push(next);
                    }
                }
            }
            if choices.len() != 1 || budget == 0 {
                continue;
            }
            let (fan, j, arcs) = choices.pop().unwrap();
            let mut vertices = net.vertices.clone();
            vertices.push((j, fan.clone()));
            if let Ok(next) = Network::assemble(paths, vertices) {
                for (u, arc) in fan.into_iter().zip(arcs) {
                    let p = &mut paths[u.arc];
                    if u.last {
                        p.extend(arc)
                    } else {
                        p.splice(..0, arc.into_iter().rev());
                    }
                }
                *net = next;
            }
        }
    }
    fn vertex_links(
        &self,
        chain: &[(usize, Link)],
        reach: f64,
    ) -> Option<(Junction, Vec<Vec<Seam>>)> {
        let b = chain.iter().find(|(_, l)| l.seam.kind == Boundary)?.1.seam;
        let [Edge(_), Edge(_)] = b.sides.map(|h| h.generator) else {
            return None;
        };
        // Initialise every constraint at the same moving vertex.
        let mut hits = vec![];
        self.incident(b.sides[0], self.source_threshold(), |h| hits.push(h));
        let at = |g| hits.iter().find(|h| h.generator == g).copied();
        let fan = chain
            .iter()
            .map(|(_, l)| {
                let [a, z] = l.seam.sides;
                Some(Seam {
                    point: b.point,
                    sides: [at(a.generator)?, at(z.generator)?],
                    ..l.seam
                })
            })
            .collect::<Option<Vec<_>>>()?;
        let mut j = self.junction(&fan, self.size * 0.03)?;
        for (k, s) in fan.iter().enumerate() {
            let a = j.sectors[k];
            let z = j.sectors[(k + 1) % chain.len()];
            // Edge normals reverse when the speed order changes.
            // Require continuation to the correct exposed sector.
            if s.kind == Tangent {
                let (ei, h) = if matches!(a.generator, Edge(_)) {
                    (k, z)
                } else {
                    ((k + 1) % chain.len(), a)
                };
                if dot(j.sectors[ei].normal, h.normal).abs() < 0.9999 {
                    return None;
                }
                j.sectors[ei].normal = h.normal;
            }
        }
        let mut arcs = vec![];
        for (k, (_, l)) in chain.iter().enumerate() {
            let a = j.sectors[k];
            let z = j.sectors[(k + 1) % chain.len()];
            let s = l.seam;
            let delta = sub(j.point, s.point);
            let len = norm(delta);
            if len > self.size * 0.03
                || s.sides.iter().zip([a, z]).any(|(p, q)| {
                    lag(p.args[2], q.args[2]).abs()
                        > 0.01 * (self.span[1] - self.span[0])
                            + f64::EPSILON * q.args[2].abs().max(p.args[2].abs())
                })
            {
                return None;
            }
            if let Origin::Existing(u) = l.from {
                if len <= reach {
                    if s.sides
                        .iter()
                        .zip([a, z])
                        .any(|(p, q)| dot(p.normal, q.normal) < 0.9)
                    {
                        return None;
                    }
                    arcs.push(vec![]);
                    continue;
                }
                if dot(s.tangent, delta) * (if u.last { 1. } else { -1. }) < 0.98 * len {
                    return None;
                }
            }
            let mut arc = self.source_link(
                s,
                Seam {
                    point: j.point,
                    sides: [a, z],
                    ..s
                },
            )?;
            if let Origin::Existing(u) = l.from {
                arc.remove(0);
                for t in &mut arc {
                    if l.side == 1 {
                        t.sides.swap(0, 1)
                    }
                    if !u.last {
                        t.tangent = scale(t.tangent, -1.);
                    }
                }
            }
            arcs.push(arc);
        }
        Some((j, arcs))
    }

    fn source_link(&self, s: Seam, end: Seam) -> Option<Vec<Seam>> {
        let d = sub(end.point, s.point);
        let dir = normalised(d)?;
        if s.kind == Boundary {
            for (p, q) in s.sides.into_iter().zip(end.sides) {
                let speeds = |h: Hit| {
                    let Edge(i) = h.generator else { return None };
                    let m = self.path.at(h.args[2]).ok()?;
                    self.edge_flow(i, h.args[0], Twist::body(m), m.inverse().point(h.point))
                };
                let order = |h| {
                    let [l, r] = speeds(h)?;
                    Some(l - r)
                };
                if order(p)? * order(q)? <= 0. {
                    return None;
                }
            }
        }
        let n = ((norm(d) / (self.size * 5e-4)).ceil() as usize).clamp(6, 64);
        let mut arc = vec![s];
        let a = s.sides[0];
        for k in 1..n {
            let f = k as f64 / n as f64;
            let p = add(s.point, scale(d, f));
            let mut q = match s.kind {
                Boundary => self.untrimmed_boundary(s.sides, p).ok()??,
                Smooth => self.smooth(s.sides, p).ok()??,
                Tangent => {
                    let l = usize::from(matches!(a.generator, Face(_)));
                    let h = s.sides[l];
                    let (Edge(i), Face(j)) = (h.generator, s.sides[1 - l].generator) else {
                        return None;
                    };
                    let [u, _, t] = add(h.args, scale(sub(end.sides[l].args, h.args), f));
                    let mut r = self.restrict_contact(i, u, t, j, None, p).ok()??;
                    if l == 1 {
                        r.sides.swap(0, 1)
                    }
                    r
                }
                _ => return None,
            };
            if norm(sub(q.point, p)) > 0.03 * norm(d) || dot(dir, q.tangent).abs() < 0.98 {
                return None;
            }
            q.tangent = scale(q.tangent, dot(dir, q.tangent).signum());
            if q.kind != Smooth && !self.exposed_split(q) {
                if q.kind != Tangent || !self.tangent_limit(q) {
                    return None;
                }
            }
            arc.push(q);
        }
        arc[0].tangent = arc[1].tangent;
        arc.push(Seam {
            tangent: arc.last()?.tangent,
            ..end
        });
        Some(arc)
    }

    // Test the same material contact from both directions along the
    // seam. Very near a rank loss the transverse probes can both miss
    // the edge side. Require exposed contacts on both sides along the
    // curve and an exterior witness on the face side at the station.
    fn tangent_limit(&self, s: Seam) -> bool {
        let [a, b] = s.sides;
        let (e, f) = if matches!(a.generator, Edge(_)) {
            (a, b)
        } else {
            (b, a)
        };
        let (Edge(i), Face(j)) = (e.generator, f.generator) else {
            return false;
        };
        let Some(d) = normalised(add(e.normal, f.normal)) else {
            return false;
        };
        let Some(w) = normalised(cross(s.tangent, d)) else {
            return false;
        };
        if ![-1., 1.].iter().any(|sign| {
            [1e-6, 1e-7, 1e-8].into_iter().any(|k| {
                let r = self.size * k;
                self.exterior_visit(add(s.point, scale(w, r * sign)), d, s.tangent, f, r)
                    .unwrap_or(false)
            })
        }) {
            return false;
        }
        [-1., 1.].into_iter().all(|sign| {
            [1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 2e-4, 3e-4, 4e-4, 5e-4]
                .into_iter()
                .any(|k| {
                    let r = self.size * k;
                    let p = add(s.point, scale(s.tangent, sign * r));
                    self.restrict_contact(i, e.args[0], e.args[2], j, None, p)
                        .ok()
                        .flatten()
                        .is_some_and(|q| {
                            norm(sub(q.point, p)) < 0.03 * r
                                && dot(s.tangent, q.tangent).abs() > 0.999
                                && self.exposed_split(q)
                        })
                })
        })
    }

    pub(super) fn exposed_split(&self, s: Seam) -> bool {
        let [a, b] = s.sides;
        let Some(d) = normalised(add(a.normal, b.normal)) else {
            return false;
        };
        let Some(perp) = normalised(cross(s.tangent, d)) else {
            return false;
        };
        if s.kind == Boundary {
            for h in s.sides {
                let Edge(i) = h.generator else { return false };
                let Ok(m) = self.path.at(h.args[2]) else {
                    return false;
                };
                let Some([l, r]) =
                    self.edge_flow(i, h.args[0], Twist::body(m), m.inverse().point(h.point))
                else {
                    return false;
                };
                if l * r >= 0. {
                    return false;
                }
            }
        }
        if self.visible_join(s).ok().flatten().is_some() {
            return true;
        }
        [5000., 500., 50.].into_iter().any(|width| {
            let eps = self.tol * width;
            if eps <= 6. * norm(sub(a.point, b.point)) {
                return false;
            }
            let masks = [-1., 1.].map(|r| {
                s.sides.map(|h| {
                    self.exterior_visit(add(s.point, scale(perp, r * eps)), d, s.tangent, h, eps)
                        .ok()
                })
            });
            matches!(
                masks,
                [[Some(true), Some(false)], [Some(false), Some(true)]]
                    | [[Some(false), Some(true)], [Some(true), Some(false)]]
            )
        })
    }
}

#[test]
fn two_tangent_trims_at_a_moving_vertex() {
    // The top plane reaches a maximum at t=1/2. At the trailing
    // corner both adjacent sides have negative normal speed, so the
    // moving vertex bounds two edge charts only before the maximum.
    let tool = crate::build::block([-1.; 3], [1.; 3]).unwrap();
    let z = [-0.25, 1. / 12., 1. / 12., -0.25];
    let path = Trajectory::bezier_tumble(
        [0.; 3],
        std::array::from_fn(|k| [k as f64 / 3., k as f64 / 3., z[k]]),
        [0.; 3],
    )
    .unwrap();
    let env = Envelope::new(&tool, &path, [0., 1.], 8).unwrap();
    let v = [-1., -1., 1.];
    let edges = tool
        .edge_ids()
        .filter(|&i| {
            let e = tool.edge(i);
            e.v.iter().all(|&x| tool.vertex(x).p[2] == 1.)
                && e.v.iter().any(|&x| tool.vertex(x).p == v)
        })
        .collect::<Vec<_>>();
    let ids = [edges[0], edges[1]];
    let vertex = |t| {
        let point = path.at(t).unwrap().point(v);
        let sides = ids.map(|id| {
            let (u, _) = boundary::nearest(tool.edge(id), v).unwrap();
            Hit {
                normal: [0., 0., 1.],
                point,
                args: [u, 0., t],
                generator: Edge(id.index()),
                distance: 0.,
            }
        });
        env.untrimmed_boundary(sides, point).unwrap().unwrap()
    };
    let b = vertex(0.49);
    let t = vertex(0.5);
    let top = tool
        .edge_uses(ids[0])
        .iter()
        .find(|s| tool.face(s.face).surface.frame().z[2].abs() > 0.9)
        .unwrap()
        .face;
    let a = env
        .coedge_contact(
            ids[1].index(),
            t.sides[1].args[0],
            0.48,
            top.index(),
            None,
            None,
        )
        .unwrap()
        .unwrap();
    let mut c = env
        .coedge_contact(
            ids[0].index(),
            t.sides[0].args[0],
            0.52,
            top.index(),
            None,
            None,
        )
        .unwrap()
        .unwrap();
    c.sides.swap(0, 1);
    let chain = [b, a, c]
        .into_iter()
        .enumerate()
        .map(|(i, seam)| {
            (
                i,
                Link {
                    from: Origin::Existing(EndUse::at(i * 2 + 1, 0)),
                    seam,
                    side: 0,
                },
            )
        })
        .collect::<Vec<_>>();
    let (j, arcs) = env.vertex_links(&chain, 0.001).unwrap();
    assert!(norm(sub(j.point, t.point)) < 1e-9);
    assert!(arcs[0].len() >= 5);
    assert!(env.source_link(vertex(0.51), vertex(0.52)).is_none());
}
