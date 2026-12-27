use super::*;
use crate::swept::member::Depth;
use crate::util::par;

impl Envelope<'_> {
    // A polyline distance depends on the sampling phase. Instead use
    // the other trace's visits to solve the section through each station.
    pub(super) fn retraced(&self, p: &[Seam], known: &[Seam]) -> bool {
        if p[0].kind == SeamKind::Boundary && known[0].kind == SeamKind::Boundary {
            return self.repeated(p, known);
        }
        if !matches!(known[0].kind, SeamKind::Crossing | SeamKind::Tangent | SeamKind::Smooth)
            || p[0].kind != known[0].kind
        {
            return false;
        }
        let tol = self.source_threshold();
        let same = |x: Seam, y: Seam| {
            norm(sub(x.point, y.point)) <= tol
                && [0, 1].into_iter().any(|i| {
                    (0..2).all(|k| {
                        let (a, b) = (x.sides[k], y.sides[k ^ i]);
                        a.generator == b.generator
                            && lag(a.args[2], b.args[2]).abs() < 1e-6 * (self.span[1] - self.span[0])
                    })
                })
        };
        let mut pair = p[0].sides.map(|h| h.generator);
        let other = known[0].sides.map(|h| h.generator);
        if pair != other {
            pair.reverse();
            if pair != other {
                return false;
            }
        }
        p.iter().all(|&s| {
            known.windows(2).any(|w| {
                if same(s, w[0]) || same(s, w[1]) {
                    return true;
                }
                let project = |q: Seam| dot(sub(q.point, s.point), s.tangent);
                if project(w[0]) * project(w[1]) > 0. {
                    return false;
                }
                w.iter().any(|q| {
                    let [a, b] = q.sides;
                    if q.kind == SeamKind::Smooth {
                        return self.smooth(q.sides, s.point).ok().flatten().is_some_and(|v| same(s, v));
                    }
                    if q.kind == SeamKind::Tangent {
                        let (e, f) = if matches!(a.generator, Generator::Edge(_)) {
                            (a, b)
                        } else {
                            (b, a)
                        };
                        let (Generator::Edge(i), Generator::Face(j)) = (e.generator, f.generator)
                        else {
                            return false;
                        };
                        return self
                            .restrict_contact(i, e.args[0], e.args[2], j, None, s.point)
                            .ok()
                            .flatten()
                            .is_some_and(|v| same(s, v));
                    }
                    let axis = scale(
                        s.tangent,
                        dot(cross(a.normal, b.normal), s.tangent).signum(),
                    );
                    self.untrimmed_crossing(q.sides, s.point, axis)
                        .is_some_and(|v| same(s, v))
                })
            })
        })
    }
    // A corner's path has no unknown but the time, so a second track of it is
    // the first over some of its time.
    fn repeated(&self, p: &[Seam], known: &[Seam]) -> bool {
        let one = |s: &Seam| s.sides.map(|h| h.generator);
        let (a, b) = (one(&p[0]), one(&known[0]));
        let k = usize::from(a[0] != b[0]);
        let near = 1e-9 * (self.span[1] - self.span[0]);
        let at = |s: &Seam| s.sides[0].args[2];
        a[0] == b[k]
            && a[1] == b[1 - k]
            && matches!(a, [Generator::Edge(_), Generator::Edge(_)])
            // The first station of a sewn arc is a corner solved for.
            && (0..2).all(|j| {
                let middle = |q: &[Seam], j: usize| q[q.len() / 2].sides[j].args[0];
                (middle(p, j) - middle(known, j ^ k)).abs() <= 1e-9 * self.size
            })
            && p.iter().all(|s| {
                known.windows(2).any(|w| {
                    let [l, r] = [at(&w[0]), at(&w[1])];
                    l.min(r) - near <= at(s) && at(s) <= l.max(r) + near
                })
            })
    }
    // An isolated discovery track can sit just below another surface.
    // Require the origin strictly inside a section interval at every
    // station, with a distinct occluding generator on the outward side.
    fn buried(&self, p: &[Seam]) -> bool {
        p.iter().all(|s| {
            let [a, b] = s.sides;
            let Some(d) = normalised(add(a.normal, b.normal)) else {
                return false;
            };
            let eps = self.tol * 4.;
            self.section(s.point, d).is_ok_and(|hits| {
                hits.chunks_exact(2).any(|w| {
                    w[0].distance < -eps
                        && w[1].distance > eps
                        && w[1].generator != a.generator
                        && w[1].generator != b.generator
                })
            })
        })
    }
    /// Retry unresolved local trim events. Reach bounds prediction,
    /// never geometric acceptance. The result may still have open ends.
    pub fn complete(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Result<Network, KernelError> {
        net.check_tracing(paths)?;
        timed("close_still", || self.close_still(paths, &mut net, 17. * reach));
        timed("close_touching", || self.close_touching(paths, &mut net, 17. * reach));
        for r in [reach, 3. * reach, 17. * reach] {
            net = timed("bridge_short_trims", || self.bridge_short_trims(paths, net, r))?;
        }
        timed("nearby_vertex", || self.nearby_vertex(paths, &mut net, reach));
        // Source links may be walked from either sector. Put the
        // moving edge in slot zero, as required by contact_crossing.
        let reverse: Vec<_> = paths
            .iter()
            .map(|p| {
                p[0].kind == SeamKind::Tangent
                    && matches!(p[0].sides[1].generator, Generator::Edge(_))
            })
            .collect();
        if reverse.iter().any(|q| *q) {
            for (i, p) in paths.iter_mut().enumerate() {
                if reverse[i] {
                    for s in p {
                        s.sides.swap(0, 1);
                    }
                }
            }
            for (_, fan) in &mut net.vertices {
                for u in fan {
                    if reverse[u.arc] {
                        u.side = 1 - u.side;
                    }
                }
            }
            net = Network::assemble(paths, net.vertices)?;
        }
        net = timed("split_contacts", || self.split_contacts(paths, net))?;
        net = timed("refit_plane", || self.refit_plane(paths, net, reach));
        timed("close_rims", || self.close_rims(paths, &mut net, reach));
        self.without_repeats(paths, net)
    }

    /// Without the arcs held at neither end that are part of one held at
    /// both, or that the sweep covers.
    pub(in crate::swept::degree) fn without_repeats(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        net: Network,
    ) -> Result<Network, KernelError> {
        let mut remove = Vec::new();
        for (id, p) in paths.iter().enumerate() {
            if net.ends[id] != [None, None] {
                continue;
            }
            if paths
                .iter()
                .enumerate()
                .any(|(k, q)| net.ends[k].iter().all(Option::is_some) && self.retraced(p, q))
                || p[0].kind == SeamKind::Crossing && self.buried(p)
                || p.iter().all(|s| s.kind == SeamKind::Tangent && self.in_hollow(s))
            {
                remove.push(id);
            }
        }
        remove.extend(timed("sunken", || self.sunken(paths, &net)));
        remove.sort();
        remove.dedup();
        if remove.is_empty() {
            return Ok(net);
        }
        Network::without(paths, net.vertices, &remove)
    }

    /// How far the edges of a seam stand off their faces where it is.
    fn off_faces(&self, s: &Seam) -> f64 {
        let edge = |h: &Hit| {
            let Generator::Edge(i) = h.generator else { return 0. };
            let id = self.edges[i];
            let (e, vertices) = (self.tool.edge(id), self.tool.vertices());
            let p = e.point(h.args[0], vertices);
            let off = |side: &crate::topo::EdgeUse| {
                let f = self.tool.face(side.face);
                norm(sub(p, f.surface.point(f.loops[side.lp][side.at].pcurve.at(h.args[0], e, &f.surface, vertices))))
            };
            self.tool.edge_uses(id).iter().map(off).fold(0., f64::max)
        };
        s.sides.iter().map(edge).fold(0., f64::max)
    }

    /// The arcs joined to a loose end and to nothing but each other, where
    /// the sweep covers them all. Where two sheets cross through the pinch
    /// of an edge between them, the pinch itself is on the boundary and
    /// every contact that starts there goes under at once.
    fn sunken(&self, paths: &[Vec<Seam>], net: &Network) -> Vec<usize> {
        let source = self.located();
        // The room a cover needs is what the source is known to there, and
        // what it is located to. A cover thins out to nothing at the pinch, so
        // that is asked of the loose end, and between them that it is one.
        let least = 0.01 * self.source_threshold();
        let known = |s: &Seam| least.max(4. * self.off_faces(s).min(self.source_uncertainty));
        let [a, b] = self.span;
        let cover = |(s, eps): &(Seam, f64), over: [f64; 2], t: f64| {
            let found = Depth::default().cover(source, self.path, over, s.point, *eps, t);
            matches!(found, Ok(Some(_)))
        };
        // What goes under at a pinch is covered a moment before or after,
        // where a search over the whole motion is lost in its own contact.
        // Else one line may show that it is not, or else that is not known.
        let at_once = |x: &(Seam, f64)| {
            let (s, eps) = x;
            let own = s.sides[0].args[2];
            let mut beside =
                (0..32).flat_map(|k| [1., -1.].map(|w| w * 1e-7 * 1.5f64.powi(k) * (b - a)));
            if beside.any(|d| cover(x, [self.held(own + d); 2], own)) {
                return Some(true);
            }
            let way = normalised(add(s.sides[0].normal, s.sides[1].normal))?;
            self.runs_on(s.point, way, 0.5 * eps).filter(|on| !on)
        };
        // A search over the whole motion is dear, and one instant's is one.
        let in_time = |x: &(Seam, f64)| {
            let own = x.0.sides.map(|h| h.args[2]);
            let whole = &own[..if own[0] == own[1] { 1 } else { 2 }];
            whole.iter().any(|&t| cover(x, [a, b], t))
        };
        // The stations of an arc still to be searched for, if none is clear.
        let doubted = |i: usize| {
            let p = &paths[i];
            let from = usize::from(net.ends[i][0].is_some());
            let to = p.len() - usize::from(net.ends[i][1].is_some());
            if from >= to {
                return None;
            }
            let mut left = vec![];
            let deep = |k: usize| {
                let loose = k == 0 || k + 1 == p.len();
                (p[k], if loose { known(&p[k]) } else { least })
            };
            for s in [from, to - 1].into_iter().chain(from + 1..to - 1).map(deep) {
                match at_once(&s) {
                    Some(true) => {}
                    Some(false) => return None,
                    None => left.push(s),
                }
            }
            Some(left)
        };
        let searched = |left: &Option<Vec<(Seam, f64)>>| {
            left.as_ref().is_some_and(|left| {
                left.first().is_none_or(in_time)
                    && par::map(&left[left.len().min(1)..], in_time).into_iter().all(|x| x)
            })
        };
        let covered = |i: usize| searched(&doubted(i));
        let mut starts: Vec<usize> = net.open_ends().into_iter().map(|u| u.arc).collect();
        starts.sort();
        starts.dedup();
        let hidden = par::indices(starts.len(), |k| doubted(starts[k]));
        let hidden: Vec<usize> =
            starts.into_iter().zip(hidden).filter(|(_, left)| searched(left)).map(|x| x.0).collect();
        let (mut out, mut seen) = (vec![], std::collections::BTreeSet::new());
        for &start in &hidden {
            if !seen.insert(start) {
                continue;
            }
            let (mut group, mut next) = (vec![start], 0);
            // One that comes to an arc of another group is that group's, and
            // that was not covered.
            let mut whole = true;
            while next < group.len() && (hidden.contains(&group[next]) || covered(group[next])) {
                for v in net.ends[group[next]].into_iter().flatten() {
                    for u in &net.vertices[v].1 {
                        if seen.insert(u.arc) {
                            group.push(u.arc);
                        } else if !group.contains(&u.arc) {
                            whole = false;
                        }
                    }
                }
                next += 1;
            }
            if whole && next == group.len() {
                out.extend(group);
            }
        }
        out
    }
}

impl Network {
    pub(super) fn check_tracing(&self, paths: &[Vec<Seam>]) -> Result<(), KernelError> {
        if self
            .vertices
            .iter()
            .any(|(_, fan)| fan.is_empty() || fan.iter().any(|u| u.side > 1))
        {
            return Err(KernelError::failed("invalid trim star"));
        }
        self.clipped(paths).map(|_| ())
    }
}
