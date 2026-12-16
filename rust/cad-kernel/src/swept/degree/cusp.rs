//! A cusp can give a moving edge two exposed sheets of opposite
//! orientation. One returns to the cap while the other returns to
//! the moving vertex. Each return is a four-sector junction. Never
//! pair just the two closest ends and leave a second vertex on top.
use super::*;
use Generator::{Edge, End, Start};
use SeamKind::{Boundary, Crossing};

fn seam(j: &Junction, i: usize, kind: SeamKind) -> Seam {
    Seam {
        kind,
        sides: [j.sectors[i], j.sectors[(i + 1) % j.sectors.len()]],
        point: j.point,
        tangent: [0.; 3],
    }
}
fn link(a: Hit, b: Hit, kind: SeamKind) -> Seam {
    Seam {
        kind,
        sides: [a, b],
        point: scale(add(a.point, b.point), 0.5),
        tangent: [0.; 3],
    }
}

type Vertex = (Junction, Vec<EndUse>);

fn unique<T>(mut choices: impl Iterator<Item = T>) -> Option<T> {
    let a = choices.next()?;
    choices.next().is_none().then_some(a)
}

impl Envelope<'_> {
    pub(super) fn cap_returns(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        let free = (0..paths.len() * 2)
            .flat_map(|i| [EndUse::at(i, 0), EndUse::at(i, 1)])
            .filter(|u| net.ends[u.arc][u.last as usize].is_none())
            .collect::<Vec<_>>();
        for &first in &free {
            if net.ends[first.arc][first.last as usize].is_some() {
                continue;
            }
            let Some((vertices, extra)) = self.cusp_cycle(paths, &net, &free, first, reach) else {
                continue;
            };
            let old = paths.len();
            paths.extend(extra);
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next
            } else {
                paths.truncate(old)
            }
        }
        net
    }

    // Starting at the edge/cap crossing, require one unambiguous material
    // successor at each step. At the two returns the edge occupies
    // nonconsecutive sectors, with opposite normals. Replacing a return
    // requires agreement with its old position as well as its source IDs.
    fn cusp_cycle(
        &self,
        paths: &[Vec<Seam>],
        net: &Network,
        free: &[EndUse],
        first: EndUse,
        reach: f64,
    ) -> Option<(Vec<Vertex>, [Vec<Seam>; 3])> {
        let c = end_seam(paths, first);
        let [Edge(i), cap @ (Start(_) | End(_))] = c.sides.map(|s| s.generator) else {
            return None;
        };
        if c.kind != Crossing {
            return None;
        }
        let radius = self.size * 0.02;
        let find = |kind, a, pt: V, r: f64| {
            free.iter()
                .copied()
                .filter(|u| net.ends[u.arc][u.last as usize].is_none())
                .map(|u| (u, end_seam(paths, u)))
                .filter(move |(_, s)| {
                    s.kind == kind && s.sides[0].generator == a && norm(sub(s.point, pt)) <= r
                })
        };

        // The missing fourth coedge follows the other cap face up to
        // its corner with a second moving edge.
        let (second, d) = unique(find(Boundary, cap, c.point, reach).filter(|(_, s)| {
            s.sides[1].generator == Edge(i) && dot(c.sides[0].normal, s.sides[1].normal) < -0.95
        }))?;
        let (third, e) = unique(find(Crossing, Edge(i), c.point, reach).filter(|(_, s)| {
            let g = s.sides[1].generator;
            matches!((cap, g), (Start(_), Start(_)) | (End(_), End(_)))
                && cap != g
                && dot(s.sides[0].normal, d.sides[1].normal) > 0.95
        }))?;
        let cap_return =
            self.junction(&[c, d, e, link(e.sides[1], c.sides[0], Boundary)], reach)?;
        let a = self.tool.edge(self.edges[i]);
        let (fourth, k, shared) = unique(
            find(Boundary, e.sides[1].generator, cap_return.point, radius).filter_map(|(u, s)| {
                let Edge(k) = s.sides[1].generator else {
                    return None;
                };
                if i == k {
                    return None;
                }
                let b = self.tool.edge(self.edges[k]);
                Some((u.other(), k, a.v.iter().position(|v| b.v.contains(v))?))
            }),
        )?;
        let f = end_seam(paths, fourth);
        let mid = Hit {
            args: [a.t[shared], 0., f.sides[1].args[2]],
            point: f.point,
            ..cap_return.sectors[0]
        };
        let corner = self.junction(
            &[
                f,
                link(f.sides[1], mid, Boundary),
                link(mid, f.sides[0], Boundary),
            ],
            reach,
        )?;

        // The two moving edges meet a third sheet at distinct times.
        let (end, y, start, x) = unique(find(Crossing, Edge(k), corner.point, radius).filter_map(
            |(end, y)| {
                let (start, x) = unique(
                    find(Crossing, y.sides[1].generator, y.point, reach * 4.).filter(|(_, s)| {
                        s.sides[1].generator == Edge(i)
                            && dot(s.sides[1].normal, cap_return.sectors[2].normal) > 0.95
                    }),
                )?;
                Some((end, y, start, x))
            },
        ))?;
        let mut keys = [first, second, third, fourth, start, end].map(|u| u.end());
        keys.sort_unstable();
        if keys.windows(2).any(|w| w[0] == w[1]) {
            return None;
        }
        let triple = self.junction(&[x, link(x.sides[1], y.sides[0], Crossing), y], reach * 4.)?;
        let cross_leg = seam(&triple, 1, Crossing);
        let boundary = seam(&corner, 2, Boundary).flip_sides();

        // Both crossings must collapse at the very same vertex.
        let (vertex, p, q, fold) = unique(net.vertices.iter().enumerate().filter_map(
            |(vertex, (old, fan))| {
                if fan.len() != 2 || norm(sub(old.point, corner.point)) > radius {
                    return None;
                }
                let p = if paths[fan[0].arc][0].kind == Crossing {
                    fan[0]
                } else {
                    fan[1]
                };
                let p = if end_seam(paths, p).sides[0].generator == Edge(i) {
                    p
                } else {
                    p.other()
                };
                let mut q = if fan[0].arc == p.arc { fan[1] } else { fan[0] };
                if end_seam(paths, q).sides[0].generator == Edge(i) {
                    q = q.other()
                }
                let l = end_seam(paths, p);
                let mut r = end_seam(paths, q);
                let Edge(other) = l.sides[1].generator else {
                    return None;
                };
                if l.kind != Crossing
                    || r.kind != Boundary
                    || l.sides[0].generator != Edge(i)
                    || other == k
                    || other == i
                    || r.sides.map(|u| u.generator) != [Edge(other), Edge(i)]
                    || !self.tool.edge(self.edges[other]).v.contains(&a.v[shared])
                {
                    return None;
                }
                r.sides[1].normal = scale(l.sides[0].normal, -1.);
                let v = self.junction(&[l, r, cross_leg, boundary], radius)?;
                (norm(sub(v.point, old.point)) <= self.source_threshold())
                    .then_some((vertex, p, q, v))
            },
        ))?;
        let arcs = [
            self.return_arc(cross_leg, seam(&fold, 2, Crossing))?,
            self.return_arc(seam(&fold, 3, Boundary), boundary)?,
            self.return_arc(seam(&cap_return, 3, Boundary), seam(&corner, 1, Boundary))?,
        ];
        let base = 2 * paths.len();
        let mut vertices = net.vertices.clone();
        vertices[vertex] = (
            fold,
            vec![p, q, EndUse::at(base + 1, 0), EndUse::at(base + 2, 0)],
        );
        vertices.push((triple, vec![start, EndUse::at(base, 0), end]));
        vertices.push((
            corner,
            vec![fourth, EndUse::at(base + 5, 0), EndUse::at(base + 3, 1)],
        ));
        vertices.push((
            cap_return,
            vec![first, second, third, EndUse::at(base + 4, 0)],
        ));
        Some((vertices, arcs))
    }

    // Two returns to a single face can terminate independently, one
    // on its time boundary and one on an incident coedge. The two
    // missing contacts then meet where that coedge reaches the cap.
    pub(super) fn contact_returns(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        mut net: Network,
        reach: f64,
    ) -> Network {
        use Generator::Face;
        use SeamKind::{Cap, Tangent};
        let free = (0..2 * paths.len())
            .flat_map(|e| [EndUse::at(e, 0), EndUse::at(e, 1)])
            .filter(|u| net.ends[u.arc][u.last as usize].is_none())
            .collect::<Vec<_>>();
        for &tip in &free {
            let x = end_seam(paths, tip);
            let [cap @ (Start(i) | End(i)), Face(j)] = x.sides.map(|h| h.generator) else {
                continue;
            };
            if i != j || x.kind != Crossing || net.ends[tip.arc][tip.last as usize].is_some() {
                continue;
            }
            let Some(time) = self.junction(&[x, link(x.sides[1], x.sides[0], Cap)], reach) else {
                continue;
            };
            let search = |kind, from, point, r: f64| {
                free.iter()
                    .copied()
                    .filter(|u| net.ends[u.arc][u.last as usize].is_none())
                    .map(|u| (u, end_seam(paths, u)))
                    .filter(move |(_, s)| {
                        s.kind == kind
                            && s.sides[0].generator == from
                            && norm(sub(s.point, point)) < r
                    })
            };
            let radius = self.size * 0.05;
            let Some((first, second, tail, corner, edge)) = unique(
                search(Boundary, cap, time.point, radius).filter_map(|(first, a)| {
                    let (second, d) = unique(
                        search(Boundary, a.sides[1].generator, a.point, reach)
                            .filter(|(_, s)| matches!(s.sides[1].generator, Edge(_))),
                    )?;
                    let generator = d.sides[1].generator;
                    let Edge(k) = generator else { return None };
                    if !self
                        .tool
                        .edge_uses(self.edges[k])
                        .iter()
                        .any(|u| u.face.index() == i)
                    {
                        return None;
                    }
                    let contact = Hit {
                        generator: Face(i),
                        ..a.sides[0]
                    };
                    let corner = self.junction(
                        &[
                            a,
                            d,
                            link(d.sides[1], contact, Tangent),
                            link(contact, a.sides[0], Cap),
                        ],
                        reach,
                    )?;
                    let (tail, y) = unique(
                        search(Crossing, Face(i), corner.point, radius)
                            .filter(|(_, s)| s.sides[1].generator == generator),
                    )?;
                    let edge = self.junction(&[y, link(y.sides[1], y.sides[0], Tangent)], reach)?;
                    Some((first, second, tail, corner, edge))
                }),
            ) else {
                continue;
            };
            let Some(a) = self.return_arc(seam(&corner, 3, Cap).flip_sides(), seam(&time, 0, Cap))
            else {
                continue;
            };
            let Some(b) = self.return_arc(seam(&corner, 2, Tangent), seam(&edge, 1, Tangent))
            else {
                continue;
            };
            let base = 2 * paths.len();
            let mut vertices = net.vertices.clone();
            vertices.push((time, vec![tip, EndUse::at(base + 1, 1)]));
            vertices.push((edge, vec![tail, EndUse::at(base + 3, 0)]));
            vertices.push((
                corner,
                vec![first, second, EndUse::at(base + 2, 0), EndUse::at(base, 1)],
            ));
            let old = paths.len();
            paths.extend([a, b]);
            if let Ok(next) = Network::assemble(paths, vertices) {
                net = next
            } else {
                paths.truncate(old)
            }
        }
        net
    }

    fn return_arc(&self, a: Seam, b: Seam) -> Option<Vec<Seam>> {
        let d = sub(b.point, a.point);
        let dir = normalised(d)?;
        let count = ((norm(d) / (self.size * 2e-4)).ceil() as usize).clamp(12, 96);
        let mut path = vec![a];
        for i in 1..count {
            let f = i as f64 / count as f64;
            let p = add(a.point, scale(d, f));
            let mut sides = a.sides;
            for (h, q) in sides.iter_mut().zip(b.sides) {
                if dot(h.normal, q.normal) < 0.9 {
                    return None;
                }
                h.args = add(h.args, scale(sub(q.args, h.args), f));
            }
            let mut s = if a.kind == SeamKind::Cap {
                self.cap_contact(sides[0], p).ok()??
            } else if a.kind == SeamKind::Tangent {
                self.join(sides[0], sides[1], p).ok()??
            } else if a.kind == Crossing {
                self.intersect(sides, p).ok()??
            } else {
                let v = self.untrimmed_boundary(sides, p).ok()??;
                if self.visible_join(v).ok().flatten().is_none() && !self.narrow_tip(v) {
                    return None;
                }
                v
            };
            if norm(sub(s.point, p)) > norm(d) * 0.05 || dot(s.tangent, dir).abs() < 0.98 {
                return None;
            }
            s.tangent = scale(s.tangent, dot(s.tangent, dir).signum());
            path.push(s)
        }
        path[0].tangent = path[1].tangent;
        path.push(Seam {
            tangent: path.last()?.tangent,
            ..b
        });
        Some(path)
    }

    // When the two boundary normals nearly cancel, probe across
    // the thin wedge along their difference. The same short ray
    // must enter and leave on successive, correctly oriented visits.
    fn narrow_tip(&self, s: Seam) -> bool {
        let [a, b] = s.sides;
        if dot(a.normal, b.normal) > -0.98 {
            return false;
        }
        let Some(d) = normalised(sub(a.normal, b.normal)) else {
            return false;
        };
        let Some(x) = normalised(cross(s.tangent, d)) else {
            return false;
        };
        let matches = |g: Hit, h: Hit, r: f64| {
            g.generator == h.generator
                && dot(g.normal, h.normal) > 0.995
                && (g.args[2] - h.args[2]).abs() < 1e-4 * (self.span[1] - self.span[0])
                && g.distance.abs() < r
        };
        [1e6, 1e7, 1e5].into_iter().any(|k| {
            [-1., 1.].into_iter().any(|sign| {
                let r = k * self.tol;
                let Ok(hits) = self.section(add(s.point, scale(x, r * sign)), d) else {
                    return false;
                };
                hits.chunks_exact(2)
                    .any(|pair| matches(pair[0], b, r) && matches(pair[1], a, r))
            })
        })
    }
}
impl Seam {
    fn flip_sides(mut self) -> Self {
        self.sides.swap(0, 1);
        self
    }
}
