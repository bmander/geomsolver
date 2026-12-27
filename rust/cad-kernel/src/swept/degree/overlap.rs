//! Where a strip of a sheet between two trims closes for a while.
//!
//! Two other sheets cut the strip out of the one, each along a trim. Where
//! they both reach over the middle of it neither trim is on the boundary, from
//! the point where the trims cross to the point where they cross back. Above
//! it the two sheets meet one another instead. But where they do so all along
//! there, the three are the walls of a hollow, and it is the hollow that
//! closes: the three trims all end at the one point and go on from the other.
//!
//! That can be a third of a millimetre long and less than a micron deep, and
//! be gone between two stations of every trim. All of them close without it.
//! How far a trim is under the other's sheet says exactly whether it is there.
//!
//! One of the two can be a contact, along which the sheet runs on into the next
//! without a corner. It is under the other's sheet the same way, and the next
//! sheet is what that meets there.
use super::*;
use SeamKind::{Boundary, Crossing};

macro_rules! say {
    ($($x:tt)*) => { if crate::timing() { eprintln!($($x)*) } };
}

/// How often one tracing is parted so.
const MOST: usize = 32;

/// How far a chord is off the trim it is of, at the most, for its length. The
/// trims are followed in steps that turn less than a quarter round.
const BOWED: f64 = 0.5;

/// Two trims that come by one another on a sheet: each with the side that is
/// on it, and the station of the first where they are nearest. The second is a
/// crossing.
#[derive(Clone, Copy, Debug)]
struct Beside {
    arcs: [usize; 2],
    on: [usize; 2],
    at: usize,
}

/// A place on a trim, in stations from its start.
type Place = f64;

struct Overlap {
    joints: [Junction; 2],
    /// The trims that end there, about a corner in this order.
    cuts: Vec<Cut>,
    /// The third crossing, where there is none yet.
    arc: Option<Vec<Seam>>,
}

/// A trim that ends at the two corners.
struct Cut {
    arc: usize,
    /// Whether its sides are the other way round in the corners' order.
    swap: bool,
    /// Where on it the corners are.
    places: [Place; 2],
}

impl Envelope<'_> {
    /// Part the trims at every place where they are under each other's sheets.
    pub(in crate::swept::degree) fn part_overlaps(&self, (mut paths, mut net): Tracing) -> Result<Tracing, KernelError> {
        for _ in 0..MOST {
            let near = nearest(self, &paths);
            let found = crate::util::par::indices(near.len(), |i| self.closed_strip(&paths, near[i]));
            let next = found.into_iter().flatten().find_map(|o| {
                let (p, vertices) = parted(&paths, &net, o);
                let next = Network::assemble(&p, vertices).ok()?;
                next.wires.iter().all(|w| w.closed).then_some((p, next))
            });
            let Some(next) = next else { break };
            (paths, net) = next;
        }
        Ok((net.clipped(&paths)?, net))
    }

    /// How far under a sheet is under it.
    fn least_overlap(&self) -> f64 {
        8. * self.source_threshold()
    }

    fn closed_strip(&self, paths: &[Vec<Seam>], n: Beside) -> Option<Overlap> {
        let [a, b] = n.arcs.map(|i| &paths[i]);
        let least = self.least_overlap();
        let depth = |x: Place| self.under(a, x, b, 1 - n.on[1]);
        // Deepest between the stations on either side of the nearest.
        let [mut lo, mut hi] = [n.at as f64 - 1., n.at as f64 + 1.];
        let golden = 0.5 * (5f64.sqrt() - 1.);
        let mut x = [hi - golden * (hi - lo), lo + golden * (hi - lo)];
        let mut d = [depth(x[0])?.1, depth(x[1])?.1];
        for _ in 0..32 {
            if d[0].max(d[1]) > least {
                break;
            }
            if d[0] > d[1] {
                hi = x[1];
                x = [hi - golden * (hi - lo), x[0]];
                d = [depth(x[0])?.1, d[0]];
            } else {
                lo = x[0];
                x = [x[1], lo + golden * (hi - lo)];
                d = [d[1], depth(x[1])?.1];
            }
        }
        let deep = x[usize::from(d[1] > d[0])];
        if d[0].max(d[1]) <= least {
            return None;
        }
        // Out from there each way to where it comes clear.
        let end = |sign: f64| -> Option<Place> {
            let (mut under, mut clear) = (deep, deep);
            loop {
                clear += 0.25 * sign;
                if !(0. ..=(a.len() - 1) as f64).contains(&clear) {
                    return None;
                }
                if depth(clear)?.1 < 0. {
                    break;
                }
                under = clear;
            }
            for _ in 0..40 {
                let x = 0.5 * (under + clear);
                if depth(x)?.1 < 0. { clear = x } else { under = x }
            }
            Some(0.5 * (under + clear))
        };
        let ends = [end(-1.)?, end(1.)?];
        let corner = |x: Place| -> Option<(Junction, Place)> {
            let (s, _) = depth(x)?;
            let place = along(b, s.point)?;
            let t = self.station_at(b, place)?;
            let x = turned(s, n.on[0] == 0);
            let y = turned(t, n.on[1] == 1);
            let z = Seam { kind: Crossing, sides: [y.sides[1], x.sides[0]], ..x };
            let j = self.junction(&[x, y, z], 0.01)?;
            (norm(sub(j.point, s.point)) < 1e-3).then_some((j, place))
        };
        let [(p, u), (q, v)] = [corner(ends[0])?, corner(ends[1])?];
        // The other is under the first's sheet as well. Past a contact there is
        // none to be under.
        if a[0].kind == Crossing && self.under(b, 0.5 * (u + v), a, 1 - n.on[0])?.1 <= 0. {
            return None;
        }
        let mut cuts = vec![
            Cut { arc: n.arcs[0], swap: n.on[0] == 0, places: ends },
            Cut { arc: n.arcs[1], swap: n.on[1] == 1, places: [u, v] },
        ];
        let over = |j: &Junction| [j.sectors[2], j.sectors[0]];
        let third = (0..paths.len()).filter(|i| !n.arcs.contains(i)).find_map(|i| through(self, paths, i, [&p, &q].map(over)));
        let arc = match third {
            Some(cut) => {
                cuts.push(cut);
                None
            }
            None => Some(self.short_arc(over(&p), over(&q), Crossing, f64::INFINITY)?),
        };
        say!("overlap: {:?} to {:?} with {} trims", p.point, q.point, cuts.len());
        Some(Overlap { joints: [p, q], cuts, arc })
    }

    /// The station at a place on a trim, whatever is over it.
    fn station_at(&self, path: &[Seam], x: Place) -> Option<Seam> {
        let k = (x.max(0.) as usize).min(path.len() - 2);
        let (l, r) = (path[k], path[k + 1]);
        let f = x - k as f64;
        let near = if f < 0.5 { l } else { r };
        let p = add(l.point, scale(sub(r.point, l.point), f));
        if near.kind != Crossing {
            return self.contact_near(&near, p);
        }
        let [a, b] = near.sides.map(|h| h.normal);
        let s = self.untrimmed_crossing(near.sides, p, normalised(cross(a, b))?)?;
        let sign = dot(s.tangent, near.tangent).signum();
        Some(Seam { tangent: scale(s.tangent, sign), ..s })
    }

    /// The station at a place on a trim, and how far it is under the sheet on
    /// one side of another.
    fn under(&self, path: &[Seam], x: Place, other: &[Seam], side: usize) -> Option<(Seam, f64)> {
        let s = self.station_at(path, x)?;
        let near = other.iter().min_by(|a, b| {
            let far = |s2: &Seam| norm(sub(s2.point, s.point));
            far(a).total_cmp(&far(b))
        })?;
        let h = near.sides[side];
        let over = self.lift(h, s.point, h.normal)?;
        Some((s, dot(sub(over.point, s.point), h.normal)))
    }
}

/// A station with its sides exchanged or not.
fn turned(mut s: Seam, swap: bool) -> Seam {
    if swap {
        s.sides.swap(0, 1);
    }
    s
}

/// Trim `i` where it runs through two corners, between the two sheets it has
/// there.
fn through(env: &Envelope, paths: &[Vec<Seam>], i: usize, corners: [[Hit; 2]; 2]) -> Option<Cut> {
    let path = &paths[i];
    if path[0].kind != Crossing || path.len() < 2 {
        return None;
    }
    let within = 0.01 * (env.span[1] - env.span[0]);
    [false, true].into_iter().find_map(|swap| {
        let mut places = [0.; 2];
        for (place, sides) in places.iter_mut().zip(corners) {
            let x = along(path, sides[0].point)?;
            let k = (x as usize).min(path.len() - 2);
            let w = &path[k..k + 2];
            let one = turned(w[usize::from(x - k as f64 > 0.5)], swap);
            let same = one.sides.iter().zip(sides).all(|(a, b)| {
                a.generator == b.generator && lag(a.args[2], b.args[2]).abs() < within
            });
            let inside = x > 0. && x < (path.len() - 1) as f64;
            if !same || !inside || on_chord(w, sides[0].point).1 > 0.05 * norm(sub(w[1].point, w[0].point)) {
                return None;
            }
            *place = x;
        }
        Some(Cut { arc: i, swap, places })
    })
}

/// The place on a trim nearest to a point.
fn along(path: &[Seam], p: V) -> Option<Place> {
    let reads = path.windows(2).enumerate().map(|(k, w)| {
        let (f, off) = on_chord(w, p);
        (k as f64 + f, off)
    });
    reads.min_by(|a, b| a.1.total_cmp(&b.1)).map(|a| a.0)
}

fn on_chord(w: &[Seam], p: V) -> (f64, f64) {
    let v = sub(w[1].point, w[0].point);
    let f = (dot(sub(p, w[0].point), v) / dot(v, v).max(1e-300)).clamp(0., 1.);
    (f, norm(sub(p, add(w[0].point, scale(v, f)))))
}

/// Where two trims on one sheet come as near to each other as their chords
/// can tell, and part again; and where one is under the other's sheet from one
/// station to a later one, as deep as it goes. Two that cross at a slant are
/// nowhere near there, for the length of their chords.
fn nearest(env: &Envelope, paths: &[Vec<Seam>]) -> Vec<Beside> {
    let within = 0.01 * (env.span[1] - env.span[0]);
    let least = env.least_overlap();
    let pairs = (0..paths.len()).flat_map(|i| (0..paths.len()).map(move |j| [i, j])).filter(|&[i, j]| {
        // From the contact, or the one with the more stations.
        let contact = paths[i][0].kind != Crossing;
        i != j
            && paths[i][0].kind != Boundary
            && paths[j][0].kind == Crossing
            && [i, j].iter().all(|&k| paths[k].len() > 1)
            && (contact || (paths[i].len(), i) > (paths[j].len(), j))
    });
    let pairs = pairs.collect::<Vec<_>>();
    let found = crate::util::par::indices(pairs.len(), |n| {
        let arcs = pairs[n];
        let [a, b] = arcs.map(|i| &paths[i]);
        let mut out = vec![];
        for on in [[0, 0], [0, 1], [1, 0], [1, 1]] {
            if a[0].sides[on[0]].generator != b[0].sides[on[1]].generator {
                continue;
            }
            let on_b = on[1];
            let read = |s: &Seam| {
                let t = s.sides[on[0]].args[2];
                let on = b.windows(2).filter(|w| lag(w[0].sides[on[1]].args[2], t).abs() < within);
                let reads = on.map(|w| {
                    let ((f, off), long) = (on_chord(w, s.point), norm(sub(w[1].point, w[0].point)));
                    // Under the sheet there, as flat as it is at the nearer station.
                    let near = &w[usize::from(f > 0.5)];
                    let under = dot(sub(near.point, s.point), near.sides[1 - on_b].normal);
                    (off, long, if f > 0. && f < 1. { under } else { 0. })
                });
                reads.min_by(|a, b| a.0.total_cmp(&b.0)).unwrap_or((f64::INFINITY, 0., 0.))
            };
            let far = a.iter().map(read).collect::<Vec<_>>();
            for at in 1..a.len() - 1 {
                let own = norm(sub(a[at + 1].point, a[at - 1].point));
                let chord = far[at].1.max(own);
                let [l, d, r] = [at - 1, at, at + 1].map(|k| far[k]);
                let near = d.0 < BOWED * chord && d.0 <= l.0 && d.0 < r.0;
                let deep = d.0 < chord && d.2 > least && d.2 >= l.2 && d.2 > r.2;
                if near || deep {
                    out.push(Beside { arcs, on, at });
                }
            }
        }
        out
    });
    found.into_iter().flatten().collect()
}

/// The trims without what is under each other's sheets, and the third.
fn parted(paths: &[Vec<Seam>], net: &Network, o: Overlap) -> (Vec<Vec<Seam>>, Vec<(Junction, Vec<EndUse>)>) {
    let mut paths = paths.to_vec();
    let mut vertices = net.vertices.clone();
    let mut fans = [vec![], vec![]];
    for (which, cut) in o.cuts.iter().enumerate() {
        let id = cut.arc;
        // The corners in the order of this trim.
        let order = if cut.places[0] < cut.places[1] { [0, 1] } else { [1, 0] };
        let end = |k: usize, like: Seam| {
            let j = &o.joints[k];
            let sides = [which, (which + 1) % 3].map(|k| j.sectors[k]);
            turned(Seam { point: j.point, sides, ..like }, cut.swap)
        };
        let tail = paths.len();
        let path = std::mem::take(&mut paths[id]);
        let [l, r] = order.map(|k| cut.places[k] as usize);
        let mut head = path[..=l].to_vec();
        head.push(end(order[0], path[l]));
        let mut rest = vec![end(order[1], path[r + 1])];
        rest.extend_from_slice(&path[r + 1..]);
        for u in vertices.iter_mut().flat_map(|v| &mut v.1) {
            if u.arc == id && u.last {
                u.arc = tail;
            }
        }
        paths[id] = head;
        paths.push(rest);
        fans[order[0]].push(EndUse::at(2 * id + 1, usize::from(cut.swap)));
        fans[order[1]].push(EndUse::at(2 * tail, usize::from(cut.swap)));
    }
    if let Some(arc) = o.arc {
        for (e, fan) in fans.iter_mut().enumerate() {
            fan.push(EndUse::at(2 * paths.len() + e, 0));
        }
        paths.push(arc);
    }
    vertices.extend(o.joints.into_iter().zip(fans));
    (paths, vertices)
}
