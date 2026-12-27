//! Points of the tool that a turn leaves where they are.
//!
//! A tool that turns about one axis has the points of its surface on that
//! axis at the same place at every instant. A contact of the face goes through
//! each, since nothing moves there, and sweeps a cone with its tip at that
//! point. The boundary has the nappe on the outer side, for the face at some
//! instant or other covers everything about the axis on its inner side.
//!
//! In the face's arguments the tip is no point but a stretch of all the times
//! at one place on the face. So it is no corner that sheets solved for by
//! their instants would come to. It is found from the axis instead. Where the
//! turn has ends, three trims meet at it: the contacts at the first and the
//! last pose, and the crossing of the face with itself at the two. Once round
//! there is no trim at all, and the cut of the sheet ends there.
//!
//! A motion that goes round and is no turn can hold a point of space on the
//! tool's boundary at every instant too, which is another point of the tool at
//! each: a ball carried round a circle less than itself has two, on the axis of
//! the circle, the tips of a spindle. A contact goes through it at each instant
//! as well. Where the point goes from one face of the tool to the next, the
//! seam between their sheets ends at it, and all that do are met there in the
//! order of their times.
use super::*;
use Generator::{End, Face, Start};
use SeamKind::{Cap, Crossing};

/// A point of a face that stands still.
#[derive(Clone, Copy, Debug)]
pub(in crate::swept::degree) struct Still {
    pub face: usize,
    pub uv: [f64; 2],
    pub point: V,
    /// Along the axis, out of the tool.
    pub out: V,
}

impl Envelope<'_> {
    /// The axis of the motion on the body, by its nearest point to the tool
    /// and its direction, if one line of it never moves.
    pub(super) fn axis(&self) -> Option<(V, V)> {
        let twist = |m: &Motion| Twist::body(*m);
        let fast = self
            .poses
            .iter()
            .max_by(|a, b| norm(twist(&a.1).omega).total_cmp(&norm(twist(&b.1).omega)))?;
        let (from, along, _) = twist(&fast.1).axis()?;
        let (lo, hi) = self.tool.bounds();
        let middle = scale(add(lo, hi), 0.5);
        let from = add(from, scale(along, dot(sub(middle, from), along)));
        let ends = [-1., 1.].map(|s| add(from, scale(along, s * self.size)));
        let spin = norm(twist(&fast.1).omega);
        let still = |m: &Motion| {
            ends.iter().all(|&p| norm(twist(m).velocity(p)) < 1e-10 * spin * self.size)
        };
        self.poses.iter().all(|(_, m)| still(m)).then_some((from, along))
    }

    /// The points inside the faces that stand still all the time.
    pub(in crate::swept::degree) fn still(&self) -> &[Still] {
        self.still.get_or_init(|| {
            let Some(axis) = self.axis() else { return self.held_on() };
            let found =
                crate::util::par::indices(self.tool.faces().len(), |j| self.still_on(j, axis));
            found.into_iter().flatten().collect()
        })
    }

    /// Points of space on a face of the tool at every instant of a motion that
    /// goes round, by the face and the place in it at the first.
    fn held_on(&self) -> Vec<Still> {
        const STARTS: usize = 6;
        if !self.turns() {
            return vec![];
        }
        let n = self.poses.len() - 2;
        let three = [0, n / 3, 2 * n / 3].map(|k| self.poses[k].1);
        let starts = crate::util::par::indices(self.tool.faces().len() * STARTS * STARTS, |k| {
            let j = k / (STARTS * STARTS);
            let dom = &self.domains[j];
            let part = |axis: usize, i: usize| {
                dom.lo[axis] + (dom.hi[axis] - dom.lo[axis]) * (i as f64 + 0.5) / STARTS as f64
            };
            let uv = [part(0, k / STARTS % STARTS), part(1, k % STARTS)];
            if !dom.contains(self.tool, j, uv) {
                return None;
            }
            // It moves in the face at the first instant.
            let (p, a, b) = self.tool.faces()[j].surface.d1(uv);
            let w = Twist::body(three[0]).velocity(p);
            if dot(normalised(cross(a, b))?, w).abs() > 0.3 * norm(w) {
                return None;
            }
            let mut p = three[0].point(p);
            for _ in 0..12 {
                let at: Vec<(f64, V)> =
                    three.iter().map(|m| self.on_face(m, p)).collect::<Option<_>>()?;
                let [f, g, h] = [at[0], at[1], at[2]];
                let (x, y, z) = (cross(g.1, h.1), cross(h.1, f.1), cross(f.1, g.1));
                let det = dot(f.1, x);
                if det.abs() < 1e-3 {
                    return None;
                }
                let step = add(add(scale(x, f.0), scale(y, g.0)), scale(z, h.0));
                p = sub(p, scale(step, 1. / det));
                if norm(step) < self.tol * det.abs() {
                    return Some(p);
                }
            }
            None
        });
        let mut out: Vec<Still> = vec![];
        for p in starts.into_iter().flatten() {
            if out.iter().any(|s| norm(sub(s.point, p)) < 1e-6 * self.size) {
                continue;
            }
            // What the tool leaves free of the point is the cone that is
            // outside it at every instant, and its axis is among the normals.
            let normals = self.poses[..n].iter().map(|(_, m)| {
                self.on_face(m, p).filter(|x| x.0.abs() < self.source_threshold()).map(|x| x.1)
            });
            let Some(normals) = normals.collect::<Option<Vec<V>>>() else { continue };
            let Some(way) = normalised(normals.iter().fold([0.; 3], |s, n| add(s, *n))) else {
                continue;
            };
            if normals.iter().any(|n| dot(*n, way) < 1e-6) {
                continue;
            }
            // The place in the face is another at each instant, and the one
            // that is asked for is where the sheets are cut.
            let Ok(first) = self.path.at(self.span[0]) else { continue };
            let first = first.inverse().point(p);
            let Some((face, uv)) = self.foot(first) else { continue };
            out.push(Still { face, uv, point: p, out: way });
        }
        out
    }

    /// How far a point of space is out of the tool at a pose, and the normal
    /// there, if a face is what is nearest.
    fn on_face(&self, m: &Motion, p: V) -> Option<(f64, V)> {
        let near = self.located().nearest_feature(m.inverse().point(p), self.size)?;
        let crate::query::Feature::Face { face, uv } = near.feature else { return None };
        let f = &self.tool.faces()[face];
        let (_, a, b) = f.surface.d1(uv);
        let n = normalised(cross(a, b))?;
        Some((near.signed, m.vector(if f.reversed { scale(n, -1.) } else { n })))
    }

    /// The face a point of the tool's boundary is in, and where in it.
    fn foot(&self, q: V) -> Option<(usize, [f64; 2])> {
        let near = self.located().nearest_feature(q, self.size)?;
        match near.feature {
            crate::query::Feature::Face { face, uv } => Some((face, uv)),
            _ => None,
        }
    }

    /// The seam between two faces that ends near a point held at every
    /// instant, at the point itself: when it passes the edge, and where.
    fn seam_at(&self, s: Seam, p: V) -> Option<Seam> {
        let [Face(j), Face(k)] = s.sides.map(|h| h.generator) else { return None };
        let mut t = s.sides[0].args[2];
        let shared = |e: usize| {
            let has = |f: usize| {
                self.tool.edge_uses(self.edges[e]).iter().any(|u| u.face.index() == f)
            };
            has(j) && has(k)
        };
        let q = self.path.at(t).ok()?.inverse().point(s.point);
        let curves = (0..self.edges.len()).filter(|&e| shared(e)).filter_map(|e| {
            let e = self.tool.edge(self.edges[e]);
            let EdgeCurve::Curve(c) = &e.curve else { return None };
            boundary::nearest(e, q).map(|(u, d)| (c, u, d))
        });
        let (c, mut u, _) = curves.min_by(|a, b| a.2.total_cmp(&b.2))?;
        let mut settled = false;
        for _ in 0..20 {
            let m = self.path.at(t).ok()?;
            let (x, a) = c.d1(u);
            let (off, a, w) = (sub(p, m.point(x)), m.vector(a), m.vector(Twist::body(m).velocity(x)));
            let [aa, aw, ww] = [dot(a, a), dot(a, w), dot(w, w)];
            let det = aa * ww - aw * aw;
            if det <= 1e-12 * aa * ww {
                return None;
            }
            let [x, y] = [dot(off, a), dot(off, w)];
            let step = [(x * ww - y * aw) / det, (y * aa - x * aw) / det];
            (u, t) = (u + step[0], t + step[1]);
            settled = norm(off) < self.source_threshold();
            if settled && step[1].abs() < 1e-12 {
                break;
            }
        }
        if !settled || lag(t, s.sides[0].args[2]).abs() > 0.05 {
            return None;
        }
        let m = self.path.at(t).ok()?;
        let q = c.d1(u).0;
        let side = |h: Hit, j: usize| {
            let f = &self.tool.faces()[j].surface;
            let mut uv = [h.args[0], h.args[1]];
            for _ in 0..20 {
                let (x, a, b) = f.d1(uv);
                let off = sub(q, x);
                let [aa, ab, bb] = [dot(a, a), dot(a, b), dot(b, b)];
                let det = aa * bb - ab * ab;
                let [x, y] = [dot(off, a), dot(off, b)];
                let step = [(x * bb - y * ab) / det, (y * aa - x * ab) / det];
                uv = [uv[0] + step[0], uv[1] + step[1]];
                if step[0].abs() * aa.sqrt() + step[1].abs() * bb.sqrt() < 1e-12 * self.size {
                    break;
                }
            }
            let (x, a, b) = f.d1(uv);
            if norm(sub(x, q)) > self.source_threshold() {
                return None;
            }
            let n = m.vector(normalised(cross(a, b))?);
            let normal = if self.tool.faces()[j].reversed { scale(n, -1.) } else { n };
            Some(Hit { args: [uv[0], uv[1], t], normal, point: p, ..h })
        };
        Some(Seam { sides: [side(s.sides[0], j)?, side(s.sides[1], k)?], point: p, ..s })
    }

    /// Join the seams that end at each point held on the tool's boundary.
    fn close_held(&self, paths: &mut Vec<Vec<Seam>>, net: &mut Network, reach: f64) {
        for at in self.still() {
            let near = |u: &EndUse| {
                let s = end_seam(paths, *u);
                s.kind == SeamKind::Smooth && norm(sub(s.point, at.point)) < reach
            };
            let mut tails = vec![];
            for u in net.open_ends().into_iter().filter(near) {
                let Some(s) = self.seam_at(end_seam(paths, u), at.point) else { continue };
                let t = s.sides[0].args[2];
                tails.push((t - t.floor(), u, s));
            }
            tails.sort_by(|a, b| a.0.total_cmp(&b.0));
            if tails.len() < 2 {
                continue;
            }
            // The face the point is in from each to the next.
            let next = |k: usize| {
                let (a, b) = (tails[k].0, tails[(k + 1) % tails.len()].0);
                let mid = a + 0.5 * (b - a + if b > a { 0. } else { 1. });
                let m = self.path.at(mid - mid.floor()).ok()?;
                self.foot(m.inverse().point(at.point)).map(|x| Face(x.0))
            };
            let faces: Option<Vec<Generator>> = (0..tails.len()).map(next).collect();
            let Some(faces) = faces else { continue };
            let turned = tails.iter().enumerate().map(|(k, (_, u, s))| {
                let sides = [faces[(k + faces.len() - 1) % faces.len()], faces[k]];
                let own = s.sides.map(|h| h.generator);
                let u = if own == sides { *u } else { u.other() };
                (own == sides || own == [sides[1], sides[0]]).then_some((u, *s))
            });
            let Some(fan) = turned.collect::<Option<Vec<_>>>() else { continue };
            let corner = Junction {
                point: at.point,
                sectors: fan.iter().map(|(u, s)| s.sides[u.side]).collect(),
                gap: 0.,
            };
            let ends = fan.iter().map(|x| x.0).collect();
            let tails = fan.into_iter().map(|(u, s)| (EndUse { side: 0, ..u }, vec![s]));
            net.graft(paths, [(corner, ends)], [], tails);
        }
    }

    /// Where the line through `from` along `along` goes through face `j`.
    fn still_on(&self, j: usize, (from, along): (V, V)) -> Vec<Still> {
        const STARTS: usize = 12;
        let f = &self.tool.faces()[j];
        let dom = &self.domains[j];
        let (x, y) = across(along);
        let mut out: Vec<Still> = vec![];
        for k in 0..STARTS * STARTS {
            let part = |axis: usize, i: usize| {
                dom.lo[axis] + (dom.hi[axis] - dom.lo[axis]) * (i as f64 + 0.5) / STARTS as f64
            };
            let mut uv = [part(0, k / STARTS), part(1, k % STARTS)];
            let mut settled = false;
            for _ in 0..24 {
                let (p, a, b) = f.surface.d1(uv);
                let off = sub(p, from);
                let [g, h] = [x, y].map(|e| dot(off, e));
                let [ga, gb, ha, hb] = [dot(a, x), dot(b, x), dot(a, y), dot(b, y)];
                let det = ga * hb - gb * ha;
                if det == 0. || !det.is_finite() {
                    break;
                }
                let step = [(g * hb - h * gb) / det, (h * ga - g * ha) / det];
                uv = [uv[0] - step[0], uv[1] - step[1]];
                if !(0..2).all(|k| {
                    let room = 0.5 * (dom.hi[k] - dom.lo[k]);
                    uv[k] > dom.lo[k] - room && uv[k] < dom.hi[k] + room
                }) {
                    break;
                }
                if step[0].abs() * norm(a) + step[1].abs() * norm(b) < self.tol {
                    settled = true;
                    break;
                }
            }
            if !settled || !dom.contains(self.tool, j, uv) {
                continue;
            }
            let (p, a, b) = f.surface.d1(uv);
            let Some(n) = normalised(cross(a, b)) else { continue };
            let up = dot(n, along) * if f.reversed { -1. } else { 1. };
            // An axis in the face's own plane is met by no cone.
            let m = self.poses[0].1;
            let point = m.point(p);
            if up.abs() < 1e-6 || out.iter().any(|s| norm(sub(s.point, point)) < 1e-6 * self.size) {
                continue;
            }
            out.push(Still { face: j, uv, point, out: scale(m.vector(along), up.signum()) });
        }
        out
    }

    /// The way from the loose end `u` to the point `to`, by halves. `end` has
    /// the sides of a station there.
    pub(super) fn run_to(
        &self,
        paths: &[Vec<Seam>],
        u: EndUse,
        to: V,
        end: impl Fn(&Seam) -> [Hit; 2],
    ) -> Option<Vec<Seam>> {
        const HALVES: usize = 6;
        let mut s = end_seam(paths, EndUse { side: 0, ..u });
        let whole = norm(sub(to, s.point));
        let way = scale(sub(to, s.point), 1. / whole.max(f64::MIN_POSITIVE));
        if whole > self.tol && dot(way, outward(s, u)) < 0.9 {
            return None;
        }
        let mut out = vec![];
        for _ in 0..HALVES {
            let left = norm(sub(to, s.point));
            if left < 1e-4 {
                break;
            }
            let mid = scale(add(s.point, to), 0.5);
            let next = if s.kind == Cap {
                let k = usize::from(matches!(s.sides[0].generator, Face(_)));
                let q = self.cap_station(s.sides[k], mid).ok()??;
                Seam { sides: if k == 0 { q.sides } else { [q.sides[1], q.sides[0]] }, ..q }
            } else {
                let axis = scale(
                    s.tangent,
                    dot(cross(s.sides[0].normal, s.sides[1].normal), s.tangent).signum(),
                );
                match self.untrimmed_crossing(s.sides, mid, axis) {
                    Some(q) => q,
                    // Two sheets that touch at the end are too nearly one
                    // to be told apart so near it, and a chord is as good.
                    None if left < 1e-4 * self.size => break,
                    None => return None,
                }
            };
            if norm(sub(next.point, mid)) > 0.2 * left {
                return None;
            }
            let ahead = dot(next.tangent, s.tangent).signum();
            s = Seam { tangent: scale(next.tangent, ahead), ..next };
            out.push(s);
        }
        out.push(Seam { sides: end(&s), point: to, ..s });
        Some(out)
    }

    /// Join the three trims that end at each point that stands still.
    pub(in crate::swept::degree) fn close_still(
        &self,
        paths: &mut Vec<Vec<Seam>>,
        net: &mut Network,
        reach: f64,
    ) {
        if self.turns() {
            return self.close_held(paths, net, reach);
        }
        for at in self.still() {
            let j = at.face;
            let open = net.open_uses();
            // The end near it of a trim between these two sheets. A scrap of
            // the same trim can lie between, and does not come from as far.
            let coming = |a: Generator, b: Generator, kind: SeamKind| {
                open.iter()
                    .copied()
                    .filter(|&u| {
                        let s = end_seam(paths, u);
                        s.kind == kind
                            && s.sides.map(|h| h.generator) == [a, b]
                            && norm(sub(s.point, at.point)) < reach
                    })
                    .max_by(|&u, &v| {
                        let far = |u: EndUse| {
                            norm(sub(
                                end_seam(paths, EndUse { last: !u.last, ..u }).point,
                                at.point,
                            ))
                        };
                        far(u).total_cmp(&far(v))
                    })
            };
            let fan = [
                coming(Start(j), End(j), Crossing),
                coming(End(j), Face(j), Cap),
                coming(Face(j), Start(j), Cap),
            ];
            let [Some(a), Some(b), Some(c)] = fan else { continue };
            let fan = vec![a, b, c];
            let end = |s: &Seam| {
                s.sides.map(|h| Hit { args: [at.uv[0], at.uv[1], h.args[2]], point: at.point, ..h })
            };
            let Some(tails) = fan
                .iter()
                .map(|&u| Some((u, self.run_to(paths, u, at.point, end)?)))
                .collect::<Option<Vec<_>>>()
            else {
                continue;
            };
            let sectors = tails.iter().map(|(u, part)| {
                let h = part[part.len() - 1].sides[u.side];
                Hit { distance: 0., ..h }
            });
            let corner = Junction { point: at.point, sectors: sectors.collect(), gap: 0. };
            net.graft(
                paths,
                [(corner, fan)],
                [],
                tails.into_iter().map(|(u, part)| (EndUse { side: 0, ..u }, part)),
            );
        }
    }
}
