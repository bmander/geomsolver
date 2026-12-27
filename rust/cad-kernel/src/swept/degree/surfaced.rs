//! A trim followed on under another sheet is cut back to where it goes under.
//!
//! Whether a station shows is read off the crossings of a line through it, and
//! a line that misses two of them, one of them in and one of them out, still
//! balances. The tool's own distance at every pose does not depend on the
//! sheets, but costs too much to ask of every step. It is asked of the ends that
//! nothing meets, where a trim that ran on under a sheet has its last such
//! station.
//!
//! A line can miss one crossing as well, and says then of a station that shows
//! that it does not. The line along the normal of a round tool's rim leaves it
//! through the rim across from there, where two sheets begin at one point. Such
//! a trim stops short, and is followed on by its own equations as far as the
//! tool's distance has nothing over it.
use super::*;
use SeamKind::Crossing;

/// What the tool's mesh is off its faces (`Envelope::meshed`), in the unit the
/// sweep is read in.
const ROOM: f64 = 0.02;

impl Envelope<'_> {
    /// Whether the tool holds a station at some instant, deeper than its place
    /// is in doubt. A pose that does is a witness of it. That there is none is
    /// not shown, and a station is left then as the line had it: every dip of
    /// the tool's distance between the poses of the search is gone down.
    fn under_the_tool(&self, s: &Seam) -> bool {
        self.held_under(s.point, &s.sides, 16. * self.source_threshold())
    }

    /// The same for a place on some sheets, that a pose holds deeper than `deep`.
    pub(super) fn held_under(&self, p: V, sheets: &[Hit], deep: f64) -> bool {
        let Some(mesh) = self.meshed() else { return false };
        let source = self.located();
        let there: Vec<V> = self.poses.iter().map(|(_, m)| m.inverse().point(p)).collect();
        // The distance at each pose, or no more than it, for one pose says how
        // far the point can go before the tool is near.
        let mut line: Vec<(f64, f64)> = Vec::with_capacity(there.len());
        while line.len() < there.len() {
            let k = line.len();
            let d = mesh.signed_beside(there[k]);
            if d < -(ROOM + deep) {
                return true;
            }
            line.push((self.poses[k].0, d));
            let mut gone = 0.;
            for j in k + 1..there.len() {
                gone += norm(sub(there[j], there[j - 1]));
                if d - gone < 4. * ROOM {
                    break;
                }
                line.push((self.poses[j].0, d - gone));
            }
        }
        let mut depth = crate::swept::member::Depth::default();
        (0..line.len()).any(|k| {
            let (l, r) = (line[k.saturating_sub(1)], line[(k + 1).min(line.len() - 1)]);
            let (t, d) = line[k];
            // As far down again as it came, and what the mesh is off by.
            let room = (l.1 - d).max(r.1 - d) + 2. * ROOM;
            if d > l.1 || d > r.1 || d > room {
                return false;
            }
            // The visits it is of are dips of their own, down to nought.
            let own = |h: &Hit| lag(h.args[2], l.0) >= 0. && lag(h.args[2], r.0) <= 0.;
            if d > -2. * ROOM && sheets.iter().any(own) {
                return false;
            }
            self.dip(&mut depth, source, p, [l.0, t, r.0], [deep, room.max(0.) + d.abs() + ROOM])
        })
    }

    /// Whether the source holds a point deeper than `deep` where its distance
    /// is least about the middle one of three instants.
    fn dip(
        &self,
        depth: &mut crate::swept::member::Depth,
        source: &crate::query::Located,
        x: V,
        [mut lo, t, mut hi]: [f64; 3],
        [deep, reach]: [f64; 2],
    ) -> bool {
        let mut at = |t: f64| depth.at(source, self.path, x, t, reach);
        let Some(first) = at(t) else { return false };
        let mut best = (t, first);
        while best.1 >= -deep && hi - lo > 1e-7 * (self.span[1] - self.span[0]) {
            // The wider side of the least so far, a golden part into it.
            let wider = if hi - best.0 > best.0 - lo { hi } else { lo };
            let t = best.0 + 0.381_966 * (wider - best.0);
            let Some(d) = at(t) else { return false };
            // No dip goes further on than it has come.
            let slope = (d - best.1).abs() / (t - best.0).abs();
            let (was, now) = if d < best.1 { (best.0, (t, d)) } else { (t, best) };
            if was < now.0 { lo = was } else { hi = was }
            best = now;
            if best.1 - 4. * slope * (hi - lo) > -deep {
                return false;
            }
        }
        best.1 < -deep
    }

    /// Bring the open ends to where their trims go under the tool, and say
    /// which had to be. What the tool holds of one is cut back, and where few
    /// are left one that shows is followed on, to within the least of the
    /// `steps`. An end is asked of once. A trim held all along is left, for
    /// what takes those away.
    pub(in crate::swept::degree) fn surface_ends(
        &self,
        paths: &mut [Vec<Seam>],
        net: &Network,
        region: Option<&super::tracing::Region>,
        steps: [f64; 3],
        on: bool,
        asked: &mut std::collections::BTreeSet<(usize, usize)>,
    ) -> Vec<(usize, usize)> {
        let mut ends: Vec<_> = net.open_ends().into_iter().map(|u| (u.arc, usize::from(u.last))).collect();
        ends.retain(|&(a, k)| {
            let s = if k == 1 { paths[a][paths[a].len() - 1] } else { paths[a][0] };
            region.is_none_or(|r| r.contains(s.point, s.sides)) && asked.insert((a, k))
        });
        let on = on && ends.len() <= super::tracing::FEW;
        let kept = crate::util::par::indices(ends.len(), |i| {
            let (a, k) = ends[i];
            let mut path = paths[a].clone();
            if k == 0 {
                path.reverse();
            }
            // Every step on asks the whole motion. Of many ends most are closed
            // by what comes after the tracing.
            self.surfaced(&path, steps[2]).or_else(|| {
                let more = if on { self.run_on(paths, a, &path, steps) } else { vec![] };
                (!more.is_empty()).then_some((0, more))
            })
        });
        let mut cut = vec![];
        for (&(a, k), kept) in ends.iter().zip(kept) {
            let Some((n, more)) = kept else { continue };
            // (one cut from both ends keeps what is between them)
            let path = &mut paths[a];
            if n + 1 >= path.len() {
                continue;
            }
            if k == 1 {
                path.truncate(path.len() - n);
                path.extend(more);
            } else {
                path.drain(..n);
                path.splice(0..0, more.into_iter().rev());
            }
            cut.push((a, k));
        }
        cut
    }

    /// How many stations at the end of a path the tool holds, and one after
    /// the others that it hardly does not, as near to where it goes under as
    /// that can be told. None where it holds none of them, or all.
    fn surfaced(&self, path: &[Seam], least: f64) -> Option<(usize, Vec<Seam>)> {
        let last = path.iter().rposition(|s| !self.under_the_tool(s))?;
        let mut held = path.get(last + 1)?.point;
        let mut out = path[last];
        while norm(sub(held, out.point)) > least {
            let middle = scale(add(held, out.point), 0.5);
            let Some(s) = self.material_station(out.kind, out.sides, middle) else { break };
            // (the way it runs, which its own equations do not know)
            let s = Seam { tangent: scale(s.tangent, dot(s.tangent, out.tangent).signum()), ..s };
            if norm(sub(s.point, middle)) > 0.25 * norm(sub(held, out.point)) {
                break;
            }
            if self.under_the_tool(&s) { held = s.point } else { out = s }
        }
        Some((path.len() - 1 - last, (out.point != path[last].point).then_some(out).into_iter().collect()))
    }

    /// The stations that show past the end of a path, as far as it goes on by
    /// itself: not past a fold, and not along another trim that is known.
    fn run_on(&self, paths: &[Vec<Seam>], own: usize, path: &[Seam], [first, most, least]: [f64; 3]) -> Vec<Seam> {
        let mut s = path[path.len() - 1];
        let way = dot(s.tangent, sub(s.point, path[path.len() - 2].point)).signum();
        let there = |q: &Seam, near: f64| {
            let same = |x: &Seam| norm(sub(x.point, q.point)) < near && super::tracing::same_visit(x, q);
            paths.iter().enumerate().any(|(i, p)| {
                // (its own other end, and not the one it goes on from)
                let known = if i == own { &path[..path.len() / 2] } else { &p[..] };
                super::tracing::key(&known[0]) == super::tracing::key(q) && known.iter().any(same)
            })
        };
        let mut on: Vec<Seam> = vec![];
        let mut step = first;
        while on.len() < 200 {
            let p = add(s.point, scale(s.tangent, way * step));
            let q = self.material_station(s.kind, s.sides, p).and_then(|q| {
                let along = dot(q.tangent, s.tangent);
                let q = Seam { tangent: scale(q.tangent, along.signum()), ..q };
                let goes = along.abs() > 0.8
                    && norm(sub(q.point, p)) <= 0.5 * step
                    && s.sides.iter().zip(&q.sides).all(|(a, b)| self.parted(a, b) < 0.02)
                    && (q.kind == Crossing || self.fold_rate(&q).is_none_or(|r| r > 0.))
                    && !(q.kind == SeamKind::Boundary && self.inactive_boundary(&q))
                    && self.uppermost(&q);
                goes.then_some(q)
            });
            match q {
                Some(q) if there(&q, step) => break,
                Some(q) => {
                    on.push(q);
                    s = q;
                    step = (1.5 * step).min(most);
                }
                None if step > least => step *= 0.5,
                None => break,
            }
        }
        on
    }
}
