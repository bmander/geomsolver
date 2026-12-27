//! A trim followed on under another sheet is cut back to where it goes under.
//!
//! Whether a station shows is read off the crossings of a line through it, and
//! a line that misses two of them, one of them in and one of them out, still
//! balances. The tool's own distance at every pose does not depend on the
//! sheets, but costs too much to ask of every step. It is asked of the ends that
//! nothing meets, where a trim that ran on under a sheet has its last such
//! station.
use super::*;

/// What the tool's mesh is off its faces (`Envelope::meshed`), in the unit the
/// sweep is read in.
const ROOM: f64 = 0.02;

impl Envelope<'_> {
    /// Whether the tool holds a station at some instant, deeper than its place
    /// is in doubt. A pose that does is a witness of it. That there is none is
    /// not shown, and a station is left then as the line had it: every dip of
    /// the tool's distance between the poses of the search is gone down.
    fn under_the_tool(&self, s: &Seam) -> bool {
        let Some(mesh) = self.meshed() else { return false };
        let deep = 16. * self.source_threshold();
        let source = self.located();
        let there: Vec<V> = self.poses.iter().map(|(_, m)| m.inverse().point(s.point)).collect();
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
            // The two visits it is of are dips of their own, down to nought.
            let own = |h: &Hit| lag(h.args[2], l.0) >= 0. && lag(h.args[2], r.0) <= 0.;
            if d > -2. * ROOM && s.sides.iter().any(own) {
                return false;
            }
            self.dip(&mut depth, source, s.point, [l.0, t, r.0], [deep, room.max(0.) + d.abs() + ROOM])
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

    /// Cut the open ends that the tool holds back to where their trims go under
    /// it, each to within `least`, and say which those are. An end is asked of
    /// once. A trim held all along is left, for what takes those away.
    pub(in crate::swept::degree) fn surface_ends(
        &self,
        paths: &mut [Vec<Seam>],
        net: &Network,
        region: Option<&super::tracing::Region>,
        least: f64,
        asked: &mut std::collections::BTreeSet<(usize, usize)>,
    ) -> Vec<(usize, usize)> {
        let mut ends: Vec<_> = net.open_ends().into_iter().map(|u| (u.arc, usize::from(u.last))).collect();
        ends.retain(|&(a, k)| {
            let s = if k == 1 { paths[a][paths[a].len() - 1] } else { paths[a][0] };
            region.is_none_or(|r| r.contains(s.point, s.sides)) && asked.insert((a, k))
        });
        let kept = crate::util::par::indices(ends.len(), |i| {
            let (a, k) = ends[i];
            let mut path = paths[a].clone();
            if k == 0 {
                path.reverse();
            }
            self.surfaced(&path, least)
        });
        let mut cut = vec![];
        for (&(a, k), kept) in ends.iter().zip(kept) {
            let Some((n, last)) = kept else { continue };
            // (one cut from both ends keeps what is between them)
            let path = &mut paths[a];
            if n + 1 >= path.len() {
                continue;
            }
            if k == 1 {
                path.truncate(path.len() - n);
                path.extend(last);
            } else {
                path.drain(..n);
                last.into_iter().for_each(|s| path.insert(0, s));
            }
            cut.push((a, k));
        }
        cut
    }

    /// How many stations at the end of a path the tool holds, and one after
    /// the others that it hardly does not, as near to where it goes under as
    /// that can be told. None where it holds none of them, or all.
    fn surfaced(&self, path: &[Seam], least: f64) -> Option<(usize, Option<Seam>)> {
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
        Some((path.len() - 1 - last, (out.point != path[last].point).then_some(out)))
    }
}
