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
    fn axis(&self) -> Option<(V, V)> {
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
            let Some(axis) = self.axis() else { return vec![] };
            let found =
                crate::util::par::indices(self.tool.faces().len(), |j| self.still_on(j, axis));
            found.into_iter().flatten().collect()
        })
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
            return;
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
