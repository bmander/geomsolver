//! A contact that was traced twice.
//!
//! One that comes back to where it began is closed by its steps, and they can
//! go over a notch: a stretch under another sheet, shorter than they are. Then
//! it is there again from one corner of the notch the long way round to the
//! other. And where an edge crosses itself, a contact round it is parted where
//! the crossing ends, while another trace of it can be left whole.
//!
//! Neither leaves an end open. But a trim that is there twice takes the same
//! sheet twice.
use super::*;
use SeamKind::Tangent;

impl Envelope<'_> {
    /// One of each closed contact that is joined to nothing.
    pub(in crate::swept::degree) fn drop_circuits(&self, paths: &mut Vec<Vec<Seam>>, net: Network) -> Result<Network, KernelError> {
        let all: Vec<_> = (0..paths.len()).filter(|&i| paths[i][0].kind == Tangent && alone(&net, i)).collect();
        let mut kept: Vec<usize> = vec![];
        let mut again = vec![];
        for i in all {
            let there = kept.iter().any(|&k| paths[i].iter().all(|s| self.on(s, &paths[k])));
            if there { again.push(i) } else { kept.push(i) }
        }
        if again.is_empty() { Ok(net) } else { Network::without(paths, net.vertices, &again) }
    }

    /// One of each contact: with its notches, and parted where it is.
    pub(in crate::swept::degree) fn drop_copies(&self, paths: &mut Vec<Vec<Seam>>, mut net: Network) -> Result<Network, KernelError> {
        let mut from = net.clipped(paths)?;
        while let Some(n) = self.notched(&from, &net) {
            *paths = from;
            net = n.cut(paths, net)?;
            from = net.clipped(paths)?;
        }
        let whole: Vec<_> = (0..from.len())
            .filter(|&i| {
                let others = |s: &Seam| (0..from.len()).any(|k| k != i && !alone(&net, k) && self.on(s, &from[k]));
                from[i][0].kind == Tangent && alone(&net, i) && from[i].iter().all(others)
            })
            .collect();
        if whole.is_empty() { Ok(net) } else { Network::without(paths, net.vertices, &whole) }
    }

    fn on(&self, s: &Seam, path: &[Seam]) -> bool {
        labels(&path[0]) == labels(s) && path[0].kind == s.kind && self.retraced(&[*s], path)
    }

    /// The station of a path that follows a place on it.
    fn after(&self, s: &Seam, path: &[Seam]) -> Option<usize> {
        (1..path.len()).find(|&i| self.retraced(&[*s], &path[i - 1..=i]))
    }

    fn notched(&self, paths: &[Vec<Seam>], net: &Network) -> Option<Notch> {
        let tangent = |i: &usize| paths[*i][0].kind == Tangent && paths[*i].len() > 2;
        let all: Vec<_> = (0..paths.len()).filter(tangent).collect();
        all.iter().find_map(|&round| {
            let r = &paths[round];
            let [Some(a), Some(b)] = net.ends[round] else { return None };
            if a == b {
                return None;
            }
            all.iter().filter(|&&i| i != round && labels(&paths[i][0]) == labels(&r[0])).find_map(|&over| {
                let p = &paths[over];
                let [i, j] = [self.after(&r[0], p)?, self.after(&r[r.len() - 1], p)?];
                let (at, first) = if i <= j { ([i, j], false) } else { ([j, i], true) };
                // The long way is over all of it but between its ends, and
                // what else is on the long way is there without it.
                let elsewhere = |s: &Seam| self.on(s, p) || all.iter().any(|&k| k != round && k != over && self.on(s, &paths[k]));
                (self.retraced(&p[..at[0]], r) && self.retraced(&p[at[1]..], r) && r.iter().all(elsewhere))
                    .then_some(Notch { round, over, at, first })
            })
        })
    }
}

fn labels(s: &Seam) -> [Generator; 2] {
    s.sides.map(|h| h.generator)
}

/// Whether an arc is closed on itself, and joined to no other.
fn alone(net: &Network, i: usize) -> bool {
    let [Some(a), Some(b)] = net.ends[i] else { return false };
    a == b && net.vertices[a].1.iter().all(|u| u.arc == i)
}

/// A trace that goes over a notch, and one the long way round from the notch's
/// one corner to the other.
struct Notch {
    round: usize,
    over: usize,
    /// The stations of `over` that follow the corners.
    at: [usize; 2],
    /// Whether `round` ends at the first of them, and starts at the other.
    first: bool,
}

impl Notch {
    fn cut(self, paths: &mut Vec<Vec<Seam>>, mut net: Network) -> Result<Network, KernelError> {
        let Notch { round, over, at, first } = self;
        if alone(&net, over) {
            net.vertices.retain(|(_, fan)| fan.iter().all(|u| u.arc != over));
            return Network::without(paths, net.vertices, &[over]);
        }
        let r = &paths[round];
        let mut corners = [r[0], r[r.len() - 1]];
        if first {
            corners.reverse();
        }
        let mut head = paths[over][..at[0]].to_vec();
        head.push(corners[0]);
        let mut tail = vec![corners[1]];
        tail.extend(&paths[over][at[1]..]);
        let new = paths.len();
        paths[over] = head;
        paths.push(tail);
        for u in net.vertices.iter_mut().flat_map(|(_, fan)| fan) {
            if u.arc == over && u.last {
                u.arc = new;
            } else if u.arc == round {
                (u.arc, u.last) = if u.last == first { (over, true) } else { (new, false) };
            }
        }
        Network::without(paths, net.vertices, &[round])
    }
}
