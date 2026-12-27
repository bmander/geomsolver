//! The whole trim network of a sweep, from discovery to closed wires.
//!
//! Lines along the three axes find which generators the boundary shows
//! next to each other. Each such pair is solved and continued to where it
//! ends, the ends are met with their neighbours, and what is still loose is
//! sought again from other lines with other steps. Every accepted station
//! solves the original equations, whichever search proposed it. Lengths of
//! steps and reaches are millimetres, for models measured in them.
use super::{
    closed, lag, on_turn, Envelope,
    Generator::{self, Edge, End, Face, Start},
    Hit, Network, Seam, SeamKind,
};
use crate::{
    topo::Brep,
    trajectory::Trajectory,
    util::{
        clock::{timed, Instant},
        meter, par,
        space::*,
    },
    KernelError, V,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    f64::consts::TAU,
};

/// The stations of every arc, and how arcs meet and bound regions.
pub type Tracing = (Vec<Vec<Seam>>, Network);

macro_rules! say {
    ($($x:tt)*) => { if crate::timing() { eprintln!($($x)*) } };
}

/// How far a tracing goes for ends that its first search leaves open, and the
/// short ones about them. Those of the whole tool after it take many times as
/// long, and another way of dividing the tool may need none.
pub struct Effort {
    all: bool,
    held: std::cell::Cell<bool>,
}

impl Effort {
    /// Every search there is.
    pub fn whole() -> Self {
        Self { all: true, held: Default::default() }
    }
    /// The first, and again about what it leaves open.
    pub fn first() -> Self {
        Self { all: false, held: Default::default() }
    }
    /// Whether ends were left open that the other searches were not asked of.
    pub fn held_back(&self) -> bool {
        self.held.get()
    }
}

/// What the tracings of one envelope have come to: the places beside trims
/// that they went without, and the arcs the first search had, before any was
/// cut to a network. The next goes on from those and follows only what starts
/// at the places.
#[derive(Clone, Default)]
pub struct Known {
    pub missed: Vec<Missed>,
    arcs: Vec<Vec<Seam>>,
}

impl Known {
    /// Whether it was looked for from this place.
    fn has(&self, m: &Missed) -> bool {
        self.missed.iter().any(|q| q.under == m.under)
    }
}

/// A search is a short one where what it is about is less of the trims than
/// this. Of a small tool two or three arcs from a loose end are most of it.
const SMALL: f64 = 0.25;

/// The closed trims of the solid `tool` passes through over [0, 1], from
/// `intervals` search cells in time. `allowance` is what the source's own
/// edges may be off its faces, in model units.
pub fn trims(
    env: &Envelope,
    intervals: usize,
    known: &mut Known,
    effort: &Effort,
) -> Result<Tracing, KernelError> {
    let best = trims_over(env, intervals, known, effort)?;
    let best = timed("part_at_pinches", || env.part_at_pinches(best))?;
    let best = timed("part_overlaps", || env.part_overlaps(best))?;
    canonicalize(best)
}

/// How often a closed motion is traced again for the trims its cut misses.
const AGAIN: usize = 3;

/// Whether a tracing has a trim that another lacks. A trim is known by its two
/// sheets and where it begins and ends, or by going round, and of those alike
/// in this by how many there are. How it was stepped along does not tell.
pub fn adds((paths, _): &Tracing, to: &Tracing) -> bool {
    let place = |a: &Seam, b: &Seam| {
        let at = |g: &Hit, h: &Hit| g.generator == h.generator && lag(g.args[2], h.args[2]).abs() < 0.004;
        let sheets = |k: usize| (0..2).all(|i| at(&a.sides[i], &b.sides[i ^ k]));
        norm(sub(a.point, b.point)) < PRIMARY.reach && (sheets(0) || sheets(1))
    };
    let ends = |p: &[Seam]| [p[0], p[p.len() - 1]];
    let round = |[a, b]: [Seam; 2]| norm(sub(a.point, b.point)) < 1e-9;
    let alike = |p: &[Seam], q: &[Seam]| {
        let ([a, b], [c, d]) = (ends(p), ends(q));
        round([a, b]) && round([c, d]) || place(&a, &c) && place(&b, &d) || place(&a, &d) && place(&b, &c)
    };
    let [mut new, mut old] = [BTreeMap::<_, Vec<&[Seam]>>::new(), BTreeMap::new()];
    for (index, paths) in [(&mut new, paths), (&mut old, &to.0)] {
        for p in paths {
            index.entry(key(&p[0])).or_default().push(p);
        }
    }
    new.iter().any(|(k, new)| {
        let old = old.get(k).map_or(&[][..], |v| v);
        let count = |p: &[Seam], of: &[&[Seam]]| of.iter().filter(|q| alike(p, q)).count();
        new.iter().any(|p| count(p, new) > count(p, old))
    })
}

/// The trims of a closed motion before any cut. They are the same wherever it
/// is cut, so they are traced for one instant and carried to the next.
#[derive(Default)]
pub struct Circuits {
    traced: Option<Traced>,
    /// Whether the last search brought nothing that was not there.
    spent: bool,
}

struct Traced {
    /// The instant of the motion that the times of `found` begin at.
    from: f64,
    /// The places it was looked for from, and the arcs it goes on from.
    known: Known,
    found: Tracing,
}

impl Circuits {
    /// The trims of a motion that `env` takes from the instant `from` of it,
    /// each sheet cut there, or nothing if the search from the places `missed`
    /// adds none to those there were. They are traced only where no tracing
    /// yet was from all of those places.
    pub fn cut(
        &mut self,
        env: &Envelope,
        from: f64,
        intervals: usize,
        missed: &[Missed],
        effort: &Effort,
    ) -> Result<Option<Tracing>, KernelError> {
        let mut missed = missed.to_vec();
        let mut why = None;
        for left in (0..=AGAIN).rev() {
            missed.retain(|m| self.traced.as_ref().is_none_or(|t| !t.known.has(m)));
            if self.traced.is_none() || !missed.is_empty() {
                if !self.spent {
                    let last = self.traced.as_ref().map(|t| t.at(from));
                    let (last, mut known) = last.map_or((None, Known::default()), |(f, k)| (Some(f), k));
                    known.missed.append(&mut missed);
                    let found = trims(env, intervals, &mut known, effort)?;
                    self.spent = last.is_some_and(|last| !adds(&found, &last));
                    self.traced = Some(Traced { from, known, found });
                }
                if self.spent {
                    return why.map_or(Ok(None), Err);
                }
            }
            let traced = self.traced.as_ref().expect("a tracing");
            match timed("cut", || env.cut(traced.at(from).0)) {
                Ok(best) => return Ok(Some(best)),
                // A trim that goes round leaves nothing open where it is missed.
                // Looked for from the same places again it is missed again.
                Err(lost) if left > 0 && lost.missed.iter().any(|m| !traced.known.has(m)) => {
                    say!("{}, looked for from {} places", lost.why, lost.missed.len());
                    missed = lost.missed;
                    why = Some(lost.why);
                }
                Err(lost) => return Err(lost.why),
            }
        }
        unreachable!("the last cut returns")
    }
}

impl Traced {
    /// The trims, and what is known of them, with their times counted from the
    /// instant `from`.
    fn at(&self, from: f64) -> (Tracing, Known) {
        let ((mut paths, mut net), mut known) = (self.found.clone(), self.known.clone());
        let late = from - self.from;
        if late != 0. {
            let arcs = paths.iter_mut().chain(&mut known.arcs);
            let stations = arcs.flatten().flat_map(|s| &mut s.sides);
            let corners = net.vertices.iter_mut().flat_map(|v| &mut v.0.sectors);
            for h in stations.chain(corners) {
                h.args[2] -= late;
                on_turn(h);
            }
        }
        ((paths, net), known)
    }
}

fn left_open(ends: usize, wires: usize) -> KernelError {
    KernelError::failed(format!("the trims of the sweep leave {ends} ends and {wires} wires open"))
}

/// The envelope of a tool whose faces meet to `allowance`, over a path or,
/// where it goes `round`, over a turn of it and each sheet cut where it begins.
pub fn envelope<'a>(
    tool: &'a Brep,
    path: &'a Trajectory,
    round: bool,
    intervals: usize,
    allowance: f64,
) -> Result<Envelope<'a>, KernelError> {
    let span = if round { closed::TURN } else { [0., 1.] };
    timed("index", || {
        Envelope::new(tool, path, span, intervals)?.with_source_uncertainty(allowance)
    })
}

fn trims_over(
    env: &Envelope,
    intervals: usize,
    known: &mut Known,
    effort: &Effort,
) -> Result<Tracing, KernelError> {
    let now = Instant::now();
    let finer = |n: usize| {
        Envelope::new(env.tool, env.path, env.span, n)?
            .with_source_uncertainty(env.source_uncertainty)
    };
    let grain = env.grain();
    let first = PRIMARY.of(grain);
    let (found, arcs) = discover(env, first, None, known, false)?;
    let mut best = finish_tracing(env, found, first.reach)?;
    report_closure("Primary", &best, now);
    // First again only about the ends left open, which takes a tenth of the
    // time of a whole grid, and what each search closes is kept. A whole
    // grid follows where they do not help, and before the others the first
    // again with open ends followed on: some stop short where a line
    // miscounts, however they are come to. (To follow every one on from the
    // first takes some past corners that the rest finds.)
    let same = |c: &Sampling| c.bins == PRIMARY.bins;
    let local = RETRIES.iter().filter(|c| same(c)).map(|c| (c, true, false));
    let whole = RETRIES.iter().map(|c| (c, false, false));
    for (config, near, further) in local.chain([(&PRIMARY, false, true)]).chain(whole) {
        let (ends, wires) = score(&best.1);
        if (ends, wires) == (0, 0) {
            break;
        }
        let region = near.then(|| Region::around_open_ends(&best)).flatten();
        let small = || region.as_ref().is_none_or(|r| r.share(&best) < SMALL);
        if !effort.all && !(near && small()) {
            effort.held.set(true);
            return Err(left_open(ends, wires));
        }
        meter::go_on()?;
        if near && region.is_none() {
            continue;
        }
        let retry = || {
            let index;
            let search = if same(config) {
                env
            } else {
                index = finer(intervals * config.bins / PRIMARY.bins)?;
                &index
            };
            let from = Known { missed: known.missed.clone(), arcs: vec![] };
            let (found, _) = discover(search, config.of(grain), region.as_ref(), &from, further)?;
            if further {
                // From the starts of the first it misses nothing that has.
                let next = finish_tracing(search, found, first.reach)?;
                return Ok(improves(&best.1, &next.1).then_some(next));
            }
            exchange(env, &best, found, first.reach)
        };
        match retry() {
            Ok(Some(next)) => {
                best = next;
                report_closure(if near { "Local retry" } else { "Improved" }, &best, now);
            }
            Ok(None) => say!("No improvement in final closure"),
            Err(error) => say!("Independent tracing failed, retaining prior trims. {error}"),
        }
    }
    let (ends, wires) = score(&best.1);
    if (ends, wires) != (0, 0) {
        return Err(left_open(ends, wires));
    }
    known.arcs = arcs;
    Ok(best)
}

// The cap coordinates are shared even if the returning face has a
// different inverse time. Keep separate periodic lifts and real visits.
// Both were solved for at one point, each to a tolerance in space, so they
// agree to that and not to a rounding.
pub fn same_lift(a: Hit, b: Hit) -> bool {
    a.generator == b.generator
        && a.args
            .into_iter()
            .zip(b.args)
            .enumerate()
            .map(|(k, (x, y))| (if k == 2 { lag(x, y) } else { x - y }, x, y))
            .all(|(d, x, y)| d.abs() <= 1e-9 * x.abs().max(y.abs()).max(1.))
        && dot(a.normal, b.normal) > 1. - 1e-12
}

// A two-station contact or crossing can collapse when both ends are clipped to
// the same vertex. Remove only a singleton edge wire with identical
// edge parameters and no interior samples. Its incident face must
// continue through that vertex in the very same material chart.
pub fn canonicalize((mut paths, mut net): Tracing) -> Result<Tracing, KernelError> {
    let mut remove = BTreeSet::new();
    for wire in &net.wires {
        let [u] = wire.uses.as_slice() else { continue };
        if !wire.closed || !matches!(wire.generator, Edge(_)) {
            continue;
        }
        let i = u.arc;
        let [a, b] = paths[i].as_slice() else {
            continue;
        };
        let [Some(j), Some(k)] = net.ends[i] else {
            continue;
        };
        let (v, fan) = &mut net.vertices[j];
        let edge = u.side;
        let face = 1 - edge;
        if j != k
            || !matches!(a.kind, SeamKind::Tangent | SeamKind::Crossing)
            || b.kind != a.kind
            || a.point != v.point
            || b.point != v.point
            || a.sides[edge].args != b.sides[edge].args
            || !matches!(a.sides[face].generator, Face(_))
            || !same_lift(a.sides[face], b.sides[face])
            || fan.len() < 4
        {
            continue;
        }
        let Some(m) = fan.iter().position(|z| z.arc == i && z.side == face) else {
            continue;
        };
        let count = fan.len();
        if fan[(m + 1) % count].arc != i
            || !same_lift(v.sectors[m], v.sectors[(m + 2) % count])
            || (count == 4 && fan[(m + 2) % 4].arc == fan[(m + 3) % 4].arc)
        {
            continue;
        }
        fan.rotate_left(m);
        v.sectors.rotate_left(m);
        fan.drain(..2);
        v.sectors.drain(..2);
        remove.insert(i);
    }
    if !remove.is_empty() {
        let mut map = vec![0; paths.len()];
        for &i in remove.iter().rev() {
            paths.remove(i);
            net.ends.remove(i);
        }
        for (next, old) in (0..map.len()).filter(|i| !remove.contains(i)).enumerate() {
            map[old] = next;
        }
        for (_, fan) in &mut net.vertices {
            for u in fan {
                u.arc = map[u.arc];
            }
        }
        for w in &mut net.wires {
            w.uses.retain(|u| !remove.contains(&u.arc));
            for u in &mut w.uses {
                u.arc = map[u.arc];
            }
        }
        net.wires.retain(|w| !w.uses.is_empty());
        paths = net.clipped(&paths)?;
        say!("Contracted {} collapsed loops", remove.len());
    }
    for (v, fan) in &net.vertices {
        for (k, u) in fan.iter().enumerate() {
            let p = &mut paths[u.arc];
            let tip = if u.last { p.last_mut() } else { p.first_mut() }.unwrap();
            for j in 0..2 {
                let sector = v.sectors[(k + j) % fan.len()];
                let h = &mut tip.sides[u.side ^ j];
                if matches!(sector.generator, Start(_) | End(_))
                    && h.args[2] == sector.args[2]
                    && same_lift(*h, sector)
                {
                    *h = sector;
                }
            }
        }
    }
    Ok((paths, net))
}

fn report_closure(label: &str, (paths, net): &Tracing, start: Instant) {
    let (ends, wires) = score(net);
    say!(
        "{label} after branch ordering in {:?}, {ends} open ends, {wires} open wires",
        start.elapsed()
    );
    if ends != 0 {
        let mut pairs = BTreeMap::new();
        for (path, tips) in paths.iter().zip(&net.ends) {
            let mut pair = path[0].sides.map(|h| h.generator);
            pair.sort();
            for (_, tip) in tips.iter().zip([path[0], path[path.len() - 1]]).filter(|(end, _)| end.is_none()) {
                say!("open {:?} {} stations at {:?} args {:?}", tip.kind, path.len(), tip.point, tip.sides.map(|h| (h.generator, h.args)));
                *pairs.entry(pair).or_insert(0usize) += 1;
                for s in path {
                    say!("station {:?} t {:?}", s.point, s.sides.map(|h| h.args[2]));
                }
                for (i, q) in paths.iter().enumerate() {
                    let d = |s: &Seam| norm(sub(s.point, tip.point));
                    let k = (0..q.len()).min_by(|&a, &b| d(&q[a]).total_cmp(&d(&q[b]))).unwrap();
                    let s = q[k];
                    if d(&s) < 0.5 {
                        say!("  {:.6} arc {i} at {k} of {} ends {:?} {:?} {:?} t {:.7?} u {:.6?} normals {:.4?}", d(&s), q.len(), net.ends[i], s.kind, s.sides.map(|h| h.generator), s.sides.map(|h| h.args[2]), s.sides.map(|h| h.args[0]), s.sides.map(|h| h.normal));
                    }
                }
            }
        }
        say!("Open ends by generator pair {pairs:?}");
    }
}

// Compare only clipped, branch-ordered networks. A grid can appear to
// resolve many ends which local continuation would have closed anyway.
// See cad-kernel/lean/TrimRetry.lean.
pub fn score(net: &Network) -> (usize, usize) {
    (
        net.ends
            .iter()
            .flatten()
            .filter(|end| end.is_none())
            .count(),
        net.wires.iter().filter(|wire| !wire.closed).count(),
    )
}

pub fn improves(best: &Network, candidate: &Network) -> bool {
    score(candidate) < score(best)
}

fn finish_tracing(env: &Envelope, (mut paths, mut net): Tracing, reach: f64) -> Result<Tracing, KernelError> {
    if score(&net).0 != 0 {
        net = timed("complete", || env.complete(&mut paths, net, reach))?;
        if score(&net).0 != 0 {
            net = timed("close_intervals", || {
                env.close_intervals(&mut paths, net, reach)
            })?;
            // What was still loose then may be whole by now.
            net = env.without_repeats(&mut paths, net)?;
            net = without_scraps(env, &mut paths, net, reach)?;
        }
    }
    // A closed permutation may still take the wrong branch at a diagonal return.
    net = timed("resolve_branch_order", || {
        env.resolve_branch_order(&mut paths, net)
    })?;
    Ok((net.clipped(&paths)?, net))
}

fn exchange(env: &Envelope, best: &Tracing, other: Tracing, reach: f64) -> Result<Option<Tracing>, KernelError> {
    let (alt, net) = finish_tracing(env, other, reach)?;
    // Keep whole components between matching stars. A sparse grid can
    // miss an entire component, so never replace the whole tracing just
    // because it has fewer loose ends.
    let (mut paths, current) = best.clone();
    let merged = timed("reconcile", || env.reconcile(&mut paths, current, &alt, &net))?;
    // What the one had loose the other can have whole.
    let merged = env.without_repeats(&mut paths, merged)?;
    if !improves(&best.1, &merged) {
        return Ok(None);
    }
    // Both sides have already been ordered. Check the new interfaces,
    // including any newly enabled return, before committing the exchange.
    let merged = env.resolve_branch_order(&mut paths, merged)?;
    if !improves(&best.1, &merged) {
        return Ok(None);
    }
    Ok(Some((merged.clipped(&paths)?, merged)))
}

// Change the discovery rays and the predictor steps, keeping the
// trajectory, source uncertainty and geometric acceptance tests fixed.
#[derive(Copy, Clone)]
struct Sampling {
    bins: usize, // relative to the primary index, in sixths
    phase: [f64; 2],
    walk: [f64; 3], // initial, maximum, minimum step (mm)
    branch: [f64; 3],
    reach: f64,
}
impl Sampling {
    /// The same for a sweep of this `grain`. What lies across the skin is as
    /// much smaller as the skin is thin, and what lies along it by the root of
    /// that. A long step is still long: it is halved where it does not hold.
    fn of(mut self, grain: f64) -> Self {
        self.walk[2] *= grain;
        self.branch[0] *= grain;
        self.branch[2] *= grain;
        self.reach *= grain.sqrt();
        self
    }
}

const PRIMARY: Sampling = Sampling {
    bins: 6,
    phase: [0.413, 0.637],
    walk: [0.25, 0.35, 0.001],
    branch: [0.01, 0.26, 0.0004],
    reach: 0.01,
};
const RETRIES: [Sampling; 5] = [
    Sampling {
        bins: 6,
        phase: [0.263, 0.334],
        walk: [0.13, 0.18, 0.0012],
        branch: [0.012, 0.35, 0.0003],
        reach: 0.008,
    },
    Sampling {
        bins: 6,
        phase: [0.819, 0.131],
        walk: [0.21, 0.25, 0.00016],
        branch: [0.006, 0.18, 0.00012],
        reach: 0.018,
    },
    Sampling {
        bins: 9,
        phase: [0.771, 0.823],
        walk: [0.27, 0.42, 0.00032],
        branch: [0.009, 0.28, 0.00032],
        reach: 0.012,
    },
    Sampling {
        bins: 8,
        phase: [0.313, 0.951],
        walk: [0.35, 0.45, 0.001],
        branch: [0.009, 0.26, 0.0004],
        reach: 0.01,
    },
    Sampling {
        bins: 6,
        phase: [0.572, 0.232],
        walk: [0.18, 0.30, 0.001],
        branch: [0.017, 0.16, 0.0006],
        reach: 0.005,
    },
];
/// How many open ends are looked into one by one at the most.
pub(super) const FEW: usize = 32;

// Restrict *starts* only. Continue each proposed arc to its natural
// endpoints. The sparse trial is never used as a replacement network:
// exchange requires whole components bounded by compatible stars.
pub struct Region {
    pairs: BTreeSet<[Generator; 2]>,
    centers: Vec<V>,
    stations: Vec<V>,
}

impl Region {
    pub fn around_open_ends((paths, net): &Tracing) -> Option<Self> {
        let count = score(net).0;
        if !(1..=FEW).contains(&count) {
            return None;
        }
        let mut centers = vec![];
        let mut arcs = BTreeSet::new();
        for (i, ends) in net.ends.iter().enumerate() {
            for (k, end) in ends.iter().enumerate() {
                if end.is_none() {
                    arcs.insert(i);
                    centers.push(if k == 0 {
                        paths[i][0].point
                    } else {
                        paths[i].last()?.point
                    });
                }
            }
        }
        // One hop reaches the other arms of the first anchor, the
        // next supplies context for the continuation at those arms.
        // A fixed spatial crop can miss the far end of a long arc.
        for _ in 0..2 {
            let mut next = arcs.clone();
            for i in arcs {
                for &v in net.ends[i].iter().flatten() {
                    for u in &net.vertices[v].1 {
                        next.insert(u.arc);
                    }
                }
            }
            arcs = next;
        }
        let pairs = arcs.iter().map(|&i| Self::key(paths[i][0].sides)).collect();
        let stations = arcs.iter().flat_map(|&i| paths[i].iter().map(|s| s.point)).collect();
        Some(Self { pairs, centers, stations })
    }
    /// How much of all the trims it is about.
    fn share(&self, (paths, _): &Tracing) -> f64 {
        self.stations.len() as f64 / paths.iter().map(Vec::len).sum::<usize>().max(1) as f64
    }
    fn key(sides: [Hit; 2]) -> [Generator; 2] {
        let mut a = sides.map(|q| q.generator);
        a.sort();
        a
    }
    // Whether each of the unit grid's lines along `axis` passes near
    // the arcs. `lo` is the grid's corner and `n` its size.
    fn lines(&self, axis: usize, lo: V, n: [usize; 3]) -> Vec<bool> {
        let (j, k) = ((axis + 1) % 3, (axis + 2) % 3);
        let mut near = vec![false; n[j] * n[k]];
        let around = |x: f64, n: usize| {
            let i = x.floor() as i64;
            (i - 2).clamp(0, n as i64) as usize..(i + 3).clamp(0, n as i64) as usize
        };
        for p in &self.stations {
            for b in around(p[k] - lo[k], n[k]) {
                for a in around(p[j] - lo[j], n[j]) {
                    near[b * n[j] + a] = true;
                }
            }
        }
        near
    }
    // One grid pitch around a tip also admits a missing generator
    // pair that does not yet exist in the primary network.
    pub fn contains(&self, p: V, sides: [Hit; 2]) -> bool {
        self.pairs.contains(&Self::key(sides)) || self.centers.iter().any(|&q| norm(sub(p, q)) < 1.)
    }
}

/// A point of a sheet that the motion covers, the pairs of places about it on
/// the sheet between which that ends, and a normal of the sheet.
#[derive(Clone, Debug)]
pub struct Missed {
    pub under: V,
    pub clear: Vec<[V; 2]>,
    pub normal: V,
}

/// The two sheets on either side of a trim that was missed, and near it.
/// Where they face one another over a slit the one is not seen along the
/// normal from under the other, but it is from where the slit is open.
///
/// A sheet is told to be clear while it is still under the other by less than
/// a mesh is read to. Where the two places are on one sheet the trim is
/// further out, on the way there from `from`.
fn beside(env: &Envelope, from: V, [under, clear]: [V; 2], normal: V) -> Option<[Hit; 2]> {
    const NEAR: f64 = 0.02;
    /// How near the trim is come to: a corner of the tool can stand out of the
    /// rest by no more than a few of these.
    const CLOSE: f64 = 2e-3;
    const ASIDE: f64 = 1e-3;
    let seen = |p: V| {
        let mut hits = env.section(p, normal).ok()?;
        hits.sort_by(|a, b| a.distance.abs().total_cmp(&b.distance.abs()));
        Some(hits)
    };
    // A line that comes to an edge of the tool tells nothing. One beside it
    // does, and no nearer the end than an edge that all of the way lies on.
    let (e, f) = across(normal);
    let aside = [[0., 0.], [1., 0.], [0., 1.], [-1., 0.], [0., -1.]].map(|[a, b]| scale(add(scale(e, a), scale(f, b)), ASIDE));
    let top = |p: V| aside.into_iter().find_map(|d| seen(add(p, d))?.into_iter().next());
    // Nothing is seen just at a corner of the tool, but beside it there is.
    let read = |x: V, to: V| {
        let at = [0., 0.05, 0.1].map(|f| add(x, scale(sub(to, x), f)));
        at.into_iter().find_map(|x| Some((x, top(x)?)))
    };
    let ((mut p, mut a), (mut q, mut b)) = (read(under, clear)?, read(clear, under)?);
    // A sheet's instant goes on with the way along it, and another's is off
    // from the start.
    const APART: f64 = 0.005;
    const ON: f64 = 0.1;
    let span = env.span[1] - env.span[0];
    let other = |a: &Hit, b: &Hit, step: f64| {
        a.generator != b.generator || lag(a.args[2], b.args[2]).abs() > (APART + ON * step.min(1.)) * span
    };
    if !other(&a, &b, norm(sub(q, p))) {
        const STEPS: usize = 12;
        let way = scale(sub(clear, from), 0.25);
        let step = norm(way);
        let (mut p1, mut a1) = (q, b);
        for k in 1..=STEPS {
            let q1 = add(clear, scale(way, k as f64));
            let Some(b1) = top(q1) else { break };
            if other(&a1, &b1, step) {
                (p, a, q, b) = (p1, a1, q1, b1);
                break;
            }
            (p1, a1) = (q1, b1);
        }
    }
    while norm(sub(p, q)) > CLOSE {
        let x = scale(add(p, q), 0.5);
        let h = top(x)?;
        // The sheet it is on is the one it is like, by its generator and
        // then by when.
        let far = |o: &Hit| (o.generator != h.generator, lag(o.args[2], h.args[2]).abs());
        if far(&a) < far(&b) {
            (p, a) = (x, h);
        } else {
            (q, b) = (x, h);
        }
    }
    if a.distance.abs() < 2. * NEAR {
        return Some([a, b]);
    }
    let mut open = seen(q)?.into_iter().filter(|h| h.distance.abs() < 2. * NEAR);
    Some([open.next()?, open.next()?])
}

fn discover(
    env: &Envelope,
    cfg: Sampling,
    region: Option<&Region>,
    known: &Known,
    further: bool,
) -> Result<(Tracing, Vec<Vec<Seam>>), KernelError> {
    let Known { missed, arcs } = known;
    let mut found = BTreeSet::new();
    let near = par::indices(missed.len(), |i| {
        let m = &missed[i];
        m.clear.iter().filter_map(|&c| beside(env, m.under, c, m.normal)).collect::<Vec<_>>()
    });
    let mut seeds = near.into_iter().flatten().collect::<Vec<_>>();
    say!("{} starts beside {} places gone under", seeds.len(), missed.len());
    for [a, b] in &seeds {
        say!("beside {:?} {:?}", [a, b].map(|h| (h.generator, h.args[2])), a.point);
    }
    if !arcs.is_empty() {
        // An arc between two sheets that a start is between may be what kept
        // the trim there from being found. It is followed again, after that.
        // (What a kept surface ends at is known whole, and stays.)
        let kept = |g: &Generator| matches!(g, Generator::Slid(_));
        let asked: BTreeSet<_> = seeds.iter().map(|&s| Region::key(s)).filter(|k| !k.iter().any(kept)).collect();
        let (again, on): (Vec<_>, Vec<_>) = arcs.iter().cloned().partition(|p| asked.contains(&key(&p[0])));
        seeds.extend(again.iter().map(|p| p[p.len() / 2].sides));
        return timed("trace", || trace(env, &seeds, &on, cfg, region, further));
    }
    let rims = env.closed_rims();
    let on = |s: &[Hit; 2]| region.is_none_or(|r| r.contains(s[0].point, *s));
    seeds.extend(rims.into_iter().filter(on));
    // Lines a unit apart over all the tool can reach.
    let (low, high) = env.reach();
    let lo = low.map(|x| x.floor() - 1.);
    let nx = [0, 1, 2].map(|k| (high[k].ceil() + 1. - lo[k]) as usize);
    for axis in 0..3 {
        let start = Instant::now();
        let mut dir = [0.; 3];
        dir[axis] = 1.;
        let (j, k) = ((axis + 1) % 3, (axis + 2) % 3);
        let near = region.map(|r| r.lines(axis, lo, nx));
        let rows = par::indices(nx[j] * nx[k], |i| {
            if near.as_ref().is_some_and(|near| !near[i]) {
                return Vec::new();
            }
            let mut o = lo;
            o[j] += (i % nx[j]) as f64 + cfg.phase[0];
            o[k] += (i / nx[j]) as f64 + cfg.phase[1];
            // A line is only where a trace may start. One along which the
            // tool goes with the motion cannot be read, and is left out.
            env.section(o, dir)
                .or_else(|_| {
                    o[j] += 0.001;
                    env.section(o, dir)
                })
                .unwrap_or_default()
        });
        // The pairs of each line with the two before it, gathered in the order
        // of the lines.
        let pairs = par::indices(rows.len(), |i| {
            let mut seeds = Vec::new();
            for &a in &rows[i] {
                for offset in [1, nx[j]] {
                    if i < offset || (offset == 1 && i % nx[j] == 0) {
                        continue;
                    }
                    for &b in &rows[i - offset] {
                        if a.normal[axis] * b.normal[axis] < 0.
                            || (a.distance - b.distance).abs() > 2.
                        {
                            continue;
                        }
                        // Two near visits of one generator are taken for one
                        // sheet, unless its contacts turn back between them.
                        let same = a.generator == b.generator
                            && (dot(a.normal, b.normal) > 0.998
                                || lag(a.args[2], b.args[2]).abs() < 0.002);
                        if same && !env.turns_back(a, b) {
                            continue;
                        }
                        if region
                            .is_none_or(|r| r.contains(scale(add(a.point, b.point), 0.5), [a, b]))
                        {
                            seeds.push([a, b]);
                        }
                    }
                }
            }
            seeds
        });
        seeds.extend(pairs.into_iter().flatten());
        let mut volume = 0.;
        let mut count = 0;
        for row in &rows {
            assert_eq!(row.len() % 2, 0);
            for pair in row.chunks_exact(2) {
                assert!(pair[0].normal[axis] < 0. && pair[1].normal[axis] > 0.);
                volume += pair[1].distance - pair[0].distance;
            }
            count += row.len();
            found.extend(row.iter().map(|a| a.generator));
        }
        say!(
            "axis {axis} {} sections {count} exposed hits volume {volume} in {:?}",
            rows.len(),
            start.elapsed()
        );
    }
    // Last, for what no line came to.
    seeds.extend(env.circles().into_iter().filter(on));
    say!(
        "{} visible generators, {} starting pairs",
        found.len(),
        seeds.len()
    );
    timed("trace", || trace(env, &seeds, &[], cfg, region, further))
}

// Follow regular arcs independently for each pair of generators.
// The end of a trace is a limit of continuation, not a model vertex.
// A shared label pair can support unrelated intersection curves,
// including both a tangency and a later transverse return.
pub(super) fn same_visit(a: &Seam, b: &Seam) -> bool {
    a.kind == b.kind
        && dot(a.tangent, b.tangent).abs() > 0.95
        && [0, 1].into_iter().any(|swap| {
            (0..2).all(|k| {
                let (l, r) = (a.sides[k], b.sides[k ^ swap]);
                l.generator == r.generator
                    && lag(l.args[2], r.args[2]).abs() < 0.004
                    && dot(l.normal, r.normal) > 0.94
            })
        })
}

/// Walk on from the last station, forward or back, until the arc ends or
/// comes to a known one. The number of errors on the way.
fn go(env: &Envelope, near: &[Seam], points: &mut Vec<Seam>, sign: f64, cfg: Sampling) -> usize {
    let seed = points[points.len() - 1];
    let mut s = seed;
    let mut ds = cfg.walk[0];
    for _ in 0..1200 {
        match env.advance(s, sign * ds) {
            Ok(Some(q)) => {
                if norm(sub(q.point, seed.point)) < ds * 0.5
                    || near
                        .iter()
                        .any(|old| norm(sub(old.point, q.point)) < ds * 0.5 && same_visit(old, &q))
                {
                    break;
                }
                s = q;
                points.push(q);
                ds = (ds * 1.4).min(cfg.walk[1]);
            }
            Ok(None) | Err(_) if ds > cfg.walk[2] => {
                ds *= 0.5;
            }
            Err(_) => return 1,
            _ => break,
        }
    }
    0
}

//
// Two generators that share a trim of the source can cross one another right
// beside it, from where one of the two goes under. Such a crossing is looked
// for apart from the trim they share if `crossings`, which takes time.
fn follow(
    env: &Envelope,
    seeds: &[[Hit; 2]],
    mut near: Vec<Seam>,
    cfg: Sampling,
    crossings: bool,
) -> (Vec<Vec<Seam>>, usize) {
    let mut paths = Vec::new();
    let mut failed = 0;
    let kinds = if crossings { 2 } else { 1 };
    for (&[a, b], only) in (0..kinds).flat_map(|k| seeds.iter().map(move |s| (s, k == 1))) {
        let p = scale(add(a.point, b.point), 0.5);
        if near.iter().any(|s| (!only || s.kind == SeamKind::Crossing) && norm(sub(s.point, p)) < 0.65) {
            continue;
        }
        let candidate = match (a.generator, b.generator) {
            _ if only => match env.close_on_crossing(a, b, 1e-3) {
                Some([a, b]) => env.intersect([a, b], scale(add(a.point, b.point), 0.5)),
                None => continue,
            },
            (Start(i) | End(i), Face(j)) if i == j => env.cap_contact(a, p),
            (Face(i), Start(j) | End(j)) if i == j => env.cap_contact(b, p),
            (Face(i), Face(j)) if i != j && lag(a.args[2], b.args[2]).abs() < 0.04 => {
                env.smooth([a, b], p)
            }
            (Edge(_), Face(_)) => env.join(a, b, p),
            (Face(_), Edge(_)) => env.join(b, a, p),
            _ if lag(a.args[2], b.args[2]).abs() < 0.05 => env.boundary([a, b], p),
            _ => Ok(None),
        };
        let candidate = match candidate {
            Ok(None) if dot(a.normal, b.normal) < 0.999999995 => env.intersect([a, b], p),
            other => other,
        };
        // Neighbouring rays can straddle a pleat too narrow for either
        // sheet to reach the point between them.
        let candidate = match candidate {
            Ok(None) => match env.close_on_pleat(a, b, 0.02) {
                Some([a, b]) => env.intersect([a, b], scale(add(a.point, b.point), 0.5)),
                None => Ok(None),
            },
            other => other,
        };
        let seed = match candidate {
            Ok(Some(s)) if norm(sub(p, s.point)) < 2. => s,
            Err(_) => {
                failed += 1;
                continue;
            }
            _ => continue,
        };
        if near
            .iter()
            .any(|s| norm(sub(s.point, seed.point)) < 0.15 && same_visit(s, &seed))
        {
            continue;
        }
        let mut points = vec![seed];
        for sign in [-1., 1.] {
            failed += go(env, &near, &mut points, sign, cfg);
            if sign < 0. {
                points.reverse()
            }
        }

        if points.iter().all(|s| s.kind == SeamKind::Crossing && env.one_visit(s)) {
            continue;
        }
        points.iter_mut().flat_map(|s| &mut s.sides).for_each(on_turn);
        near.extend_from_slice(&points);
        let within = meter::charge(meter::Stage::Trace, points.len() as u64, || (seed.point, "a sweep's trim".into()));
        paths.push(points);
        if !within {
            break;
        }
    }
    (paths, failed)
}

/// The trims from some starts and what they lead to, together with the arcs
/// `on` that are known already, and all the arcs as they were followed.
fn trace(
    env: &Envelope,
    seeds: &[[Hit; 2]],
    on: &[Vec<Seam>],
    cfg: Sampling,
    region: Option<&Region>,
    further: bool,
) -> Result<(Tracing, Vec<Vec<Seam>>), KernelError> {
    let mut groups = BTreeMap::new();
    // What a kept surface has of trims is known whole, and is no start.
    let kept = |h: &Hit| matches!(h.generator, Generator::Slid(_));
    let outlines = timed("outlines", || {
        // (those of what is gone on from are among its arcs)
        let slid = if on.is_empty() { env.slid.len() } else { 0 };
        (0..slid).map(|k| env.outline(k)).collect::<Result<Vec<_>, _>>()
    })?;
    let rising = outlines.iter().flat_map(|o| &o.corners);
    let within = outlines.iter().enumerate()
        .flat_map(|(k, o)| o.corners.iter().flat_map(move |&c| env.within_corner(c, k)))
        .collect::<Vec<_>>();
    for &[a, b] in seeds.iter().filter(|s| !s.iter().any(kept)).chain(rising).chain(&within) {
        let mut key = [a.generator, b.generator];
        key.sort();
        groups.entry(key).or_insert_with(Vec::new).push([a, b]);
    }
    // Made here, where every core is free to help.
    timed("mesh", || env.meshed().is_some());
    let mut known = BTreeMap::<_, Vec<Seam>>::new();
    for p in on {
        known.entry(key(&p[0])).or_default().extend_from_slice(p);
    }
    let mut traces = Vec::new();
    let mut junction_errors = 0;
    for pass in 0..6 {
        let items = std::mem::take(&mut groups).into_iter().collect::<Vec<_>>();
        // Take the pairs with most starts first, so that none of them is
        // left to run alone at the end.
        let mut order = (0..items.len()).collect::<Vec<_>>();
        order.sort_by_key(|&i| std::cmp::Reverse(items[i].1.len()));
        let mut batch = par::map(&order, |&i| {
            let (key, seeds) = &items[i];
            let near = known.get(key).cloned().unwrap_or_default();
            (i, follow(env, seeds, near, cfg, region.is_some()))
        });
        batch.sort_by_key(|&(i, _)| i);
        let mut batch = batch.into_iter().map(|(_, b)| b).collect::<Vec<_>>();
        // Beyond a point where a sheet touches itself its crossing goes on by
        // arms that a start beside the first is taken for.
        for ((key, _), (paths, failed)) in items.iter().zip(&mut batch) {
            if key[0] != key[1] {
                continue;
            }
            let ends = |p: &Vec<Seam>| [p[0], p[p.len() - 1]];
            let tips = paths.iter().filter(|p| p.len() > 1).flat_map(ends).collect::<Vec<_>>();
            let mut near = known.get(key).cloned().unwrap_or_default();
            near.extend(paths.iter().flatten());
            for (arm, sign) in env.arms_beyond(&tips, &near) {
                let mut points = vec![arm];
                *failed += go(env, &near, &mut points, sign, cfg);
                if sign < 0. {
                    points.reverse()
                }
                points.iter_mut().flat_map(|s| &mut s.sides).for_each(on_turn);
                near.extend_from_slice(&points);
                paths.push(points);
            }
        }
        let mut endpoints = Vec::new();
        for ((key, _), (paths, _)) in items.iter().zip(&batch) {
            for path in paths {
                known.entry(*key).or_default().extend_from_slice(path);
                if path.len() > 1 {
                    endpoints.push(path[0]);
                    endpoints.push(*path.last().unwrap());
                }
            }
        }
        if let Some(r) = region {
            endpoints.retain(|s| r.contains(s.point, s.sides));
        }
        traces.extend(batch);
        say!("pass {pass} {} endpoints", endpoints.len());
        if pass == 5 || endpoints.is_empty() {
            break;
        }
        // Around a trace end, sample a small transverse circle to
        // discover the generators across the junction. The samples
        // are starts only. Continuation solves both generators again.
        // Where ends stay open, wider ones too: what leaves a trim at a
        // small angle is not apart from it any nearer.
        let radii: &[f64] = if region.is_some() { &[0.04, 0.12, 0.36] } else { &[0.04] };
        let starts = par::indices(endpoints.len(), |i| {
            let s = endpoints[i];
            let d = unit(add(s.sides[0].normal, s.sides[1].normal));
            let mut ring = Vec::<Hit>::new();
            let mut errors = 0;
            for (r, k) in radii.iter().flat_map(|&r| (0..10).map(move |k| (r, k))) {
                let a = (k as f64 + 0.23) * TAU / 10.;
                let p = add(
                    s.point,
                    add(
                        scale(s.tangent, r * a.cos()),
                        scale(cross(d, s.tangent), r * a.sin()),
                    ),
                );
                let result = env
                    .section(p, d)
                    .or_else(|_| env.section(p, unit(add(d, scale(s.tangent, 0.17)))));
                if let Ok(hits) = result {
                    for h in hits {
                        if h.distance.abs() < 0.17
                            && dot(d, h.normal) > 0.
                            && !ring.iter().any(|q| {
                                q.generator == h.generator && lag(q.args[2], h.args[2]).abs() < 0.002
                            })
                        {
                            ring.push(h)
                        }
                    }
                } else {
                    errors += 1;
                }
            }
            (ring, errors)
        });
        for (ring, errors) in starts {
            junction_errors += errors;
            for (i, &a) in ring.iter().enumerate() {
                for &b in &ring[..i] {
                    if kept(&a) || kept(&b) {
                        continue;
                    }
                    let mut key = [a.generator, b.generator];
                    key.sort();
                    if region.is_none_or(|r| r.contains(scale(add(a.point, b.point), 0.5), [a, b]))
                    {
                        groups.entry(key).or_insert_with(Vec::new).push([a, b]);
                    }
                }
            }
        }
    }
    let mut failed = traces.iter().map(|(_, n)| n).sum::<usize>();
    let mut paths: Vec<_> = traces
        .into_iter()
        .flat_map(|(paths, _)| paths)
        .filter(|p| p.len() > 1)
        .collect();
    let new = paths.len();
    paths.extend_from_slice(on);
    for p in &mut paths[..new] {
        if let Some(n) = env.circuit_end(p) {
            p.truncate(n);
            p.push(p[0]);
        }
    }
    paths.extend(outlines.into_iter().flat_map(|o| o.paths));
    let net = timed("recover", || recover(env, &mut paths, &mut failed, cfg, region, further))?;
    let followed = paths.clone();
    let net = timed("drop_circuits", || env.drop_circuits(&mut paths, net))?;
    let net = timed("split_circuits", || env.split_circuits(&mut paths, net))?;
    let net = timed("drop_copies", || env.drop_copies(&mut paths, net))?;
    let net = timed("bridge_short_trims", || {
        env.bridge_short_trims(&mut paths, net, cfg.reach)
    })?;
    let net = timed("split_contacts", || env.split_contacts(&mut paths, net))?;
    let net = timed("complete_circles", || env.complete_circles(&mut paths, net))?;
    say!("{failed} trace errors and {junction_errors} junction probe errors");
    Ok(((net.clipped(&paths)?, net), followed))
}

// Two branches can share their generators and a terminal point,
// for example when an edge meets itself at two different times.
// At a common endpoint compare directed departures as well.
fn repeats(p: &[Seam], v: &[Seam]) -> bool {
    if p[0].kind != v[0].kind {
        return false;
    }
    for i in [0, p.len() - 1] {
        for j in [0, v.len() - 1] {
            let a = p[i];
            let b = v[j];
            let turn = if (i == 0) == (j == 0) { 1. } else { -1. };
            if norm(sub(a.point, b.point)) >= 0.001 || turn * dot(a.tangent, b.tangent) < 0.8 {
                continue;
            }
            if [0, 1].into_iter().any(|swap| {
                (0..2).all(|k| {
                    let l = a.sides[k];
                    let r = b.sides[k ^ swap];
                    l.generator == r.generator && lag(l.args[2], r.args[2]).abs() < 0.0005
                })
            }) {
                return true;
            }
        }
    }
    false
}

pub(super) fn key(s: &Seam) -> [Generator; 2] {
    let mut k = s.sides.map(|h| h.generator);
    k.sort();
    k
}

fn between<'a>(index: &'a BTreeMap<[Generator; 2], Vec<usize>>, s: &Seam) -> &'a [usize] {
    index.get(&key(s)).map_or(&[], Vec::as_slice)
}

/// Whether a trim goes through a start, `within` so little of it that to
/// follow the start would trace the trim again.
fn passes(path: &[Seam], s: &Seam, within: f64) -> bool {
    path.windows(2).any(|w| {
        let d = sub(w[1].point, w[0].point);
        let q = (dot(sub(s.point, w[0].point), d) / dot(d, d)).clamp(0., 1.);
        norm(sub(s.point, add(w[0].point, scale(d, q)))) < within
            && same_visit(&w[usize::from(q > 0.5)], s)
    })
}

/// How much shorter than the least step the first from a start can be.
const SHORT: f64 = 0.03;

/// The trims through some starts, each followed both ways, and how many
/// steps failed.
fn both_ways(env: &Envelope, cfg: Sampling, starts: &[Seam]) -> Vec<(Vec<Seam>, usize)> {
    // The two directions from a start do not depend on each other. Where a
    // contact leaves its face takes longest to follow, and goes first so
    // that none is left to run alone at the end.
    let mut order = (0..2 * starts.len()).collect::<Vec<_>>();
    order.sort_by_key(|&i| starts[i / 2].kind != SeamKind::Tangent);
    let mut arms = par::map(&order, |&i| {
        let mut errors = 0;
        let seed = starts[i / 2];
        let dir = [-1., 1.][i % 2];
        let mut v = Vec::new();
        let mut s = seed;
        let mut ds = cfg.branch[0];
        for _ in 0..1200 {
            let went = env.advance(s, dir * ds);
            match went {
                Ok(Some(q)) => {
                    if norm(sub(q.point, seed.point)) < 0.4 * ds {
                        break;
                    }
                    // Or stepped over it, home from the other side.
                    let ahead = |x: &Seam| dir * dot(sub(x.point, seed.point), seed.tangent);
                    let far = |x: &Seam| norm(sub(x.point, seed.point));
                    let chord = norm(sub(q.point, s.point));
                    let home = ahead(&s) < 0. && ahead(&q) >= 0. && far(&s).max(far(&q)) <= 1.1 * chord;
                    s = q;
                    v.push(q);
                    if home && same_visit(&q, &seed) {
                        break;
                    }
                    ds = (1.5 * ds).min(cfg.branch[1]);
                }
                // (an arc shorter than the least step is still one)
                _ if ds > cfg.branch[2] * if v.is_empty() { SHORT } else { 1. } => ds *= 0.5,
                Err(_) => {
                    errors += 1;
                    break;
                }
                Ok(None) => break,
            }
        }
        (i, v, errors)
    });
    arms.sort_by_key(|a| a.0);
    let whole = arms.chunks_exact(2).zip(starts).map(|(arms, &seed)| {
        let (back, ahead) = (&arms[0], &arms[1]);
        let mut v = back.1.iter().rev().copied().collect::<Vec<_>>();
        v.push(seed);
        v.extend(&ahead.1);
        (v, back.2 + ahead.2)
    });
    whole.collect()
}

/// Another trace of a trim there already is.
enum Alternative {
    /// Of this one of the paths.
    Path(usize, Vec<Seam>),
    /// Not followed yet, from where a path goes through.
    Start(Seam),
}

// The reverse continuation may reach a missing corner that the first
// pass missed. A common start alone doesn't tell which trace to keep.
// Recompute the incidence graph and require a strict gain, preserving
// all earlier assignments on every other arc.
fn resolve_alternatives(
    env: &Envelope,
    paths: &mut [Vec<Seam>],
    mut net: Network,
    alternatives: Vec<Alternative>,
    cfg: Sampling,
) -> Network {
    let r = cfg.reach;
    // Only a trim with an end to meet has use for another trace of it.
    let open = |i: usize| net.ends[i].iter().any(Option::is_none);
    let wanted = (0..paths.len()).filter(|&i| open(i)).map(|i| key(&paths[i][0]));
    let wanted = wanted.collect::<BTreeSet<_>>();
    let starts = alternatives.iter().filter_map(|a| match a {
        Alternative::Start(s) if wanted.contains(&key(s)) => Some(*s),
        _ => None,
    });
    let mut traced = both_ways(env, cfg, &starts.collect::<Vec<_>>()).into_iter();
    let mut changed = 0;
    for alternative in alternatives {
        let (i, mut candidate) = match alternative {
            Alternative::Path(i, v) => (i, v),
            Alternative::Start(s) if wanted.contains(&key(&s)) => {
                let Some((v, _)) = traced.next() else { continue };
                let same = |p: &Vec<Seam>| key(&p[0]) == key(&v[0]) && repeats(p, &v);
                let Some(i) = paths.iter().position(same) else { continue };
                (i, v)
            }
            Alternative::Start(_) => continue,
        };
        let ends = net.ends[i];
        if ends.iter().all(Option::is_some) {
            continue;
        }
        let tip = |p: &[Seam], k: usize| p[if k == 0 { 0 } else { p.len() - 1 }].point;
        if !(0..2).any(|j| {
            // The new endpoint needs an unassigned neighbour.
            let x = tip(&candidate, j);
            (0..2).all(|k| norm(sub(x, tip(&paths[i], k))) > 0.001)
                && paths.iter().enumerate().any(|(l, q)| {
                    l != i
                        && (0..2).any(|k| net.ends[l][k].is_none() && norm(sub(x, tip(q, k))) < r)
                })
        }) {
            continue;
        }
        std::mem::swap(&mut paths[i], &mut candidate);
        if let Ok(next) = env.sew_with_returns(paths, r, 8. * r) {
            let gain = next.ends[i].iter().flatten().count() > ends.iter().flatten().count();
            if gain
                && net
                    .ends
                    .iter()
                    .zip(&next.ends)
                    .enumerate()
                    .all(|(j, (a, b))| i == j || (0..2).all(|k| a[k].is_none() || b[k].is_some()))
            {
                net = next;
                changed += 1;
                continue;
            }
        }
        std::mem::swap(&mut paths[i], &mut candidate);
    }
    say!(
        "retained {changed} alternate continuations, {} closed, {} open",
        net.wires.iter().filter(|w| w.closed).count(),
        net.wires.iter().filter(|w| !w.closed).count()
    );
    net
}

/// All that a start is, to the last bit.
type Bits = ([(Generator, [u64; 3], [u64; 3]); 2], [[u64; 3]; 2], u8);

fn bits(s: &Seam) -> Bits {
    let of = |v: V| v.map(f64::to_bits);
    let sides = s.sides.map(|h| (h.generator, of(h.args), of(h.normal)));
    (sides, [of(s.point), of(s.tangent)], s.kind as u8)
}

/// The starts that were followed, whatever came of it.
#[derive(Default)]
pub struct Tried(BTreeSet<Bits>);

impl Tried {
    /// Of some starts those to follow now. The same start again can only
    /// repeat a branch traced or rejected before. Of those `proposed` one
    /// beside another start is left for it, but not for one that was tried.
    pub fn choose(&mut self, mut starts: Vec<Seam>, proposed: impl Iterator<Item = Seam>) -> Vec<Seam> {
        starts.retain(|s| !self.0.contains(&bits(s)));
        for s in proposed.filter(|s| !self.0.contains(&bits(s))) {
            let beside = |p: &Seam| {
                key(p) == key(&s) && norm(sub(p.point, s.point)) < 0.04 && same_visit(p, &s)
            };
            if !starts.iter().any(beside) {
                starts.push(s);
            }
        }
        starts.retain(|s| self.0.insert(bits(s)));
        starts
    }
}

/// Without the pieces of trims that only stand in the way, where fewer ends
/// are loose without them. So near a corner what is under the skin by less
/// than it is known to still shows, and is followed.
fn without_scraps(
    env: &Envelope,
    paths: &mut Vec<Vec<Seam>>,
    mut net: Network,
    reach: f64,
) -> Result<Network, KernelError> {
    let loose = |net: &Network| net.ends.iter().flatten().filter(|v| v.is_none()).count();
    let without = |paths: &[Vec<Seam>], net: &Network, scrap: &[usize]| {
        let mut vertices = net.vertices.clone();
        vertices.retain(|(_, fan)| fan.iter().all(|u| !scrap.contains(&u.arc)));
        let mut rest = paths.to_vec();
        let next = Network::without(&mut rest, vertices, scrap)?;
        let next = env.sew_loose(&rest, next, reach)?;
        Ok::<_, KernelError>((loose(&next) < loose(net)).then_some((rest, next)))
    };
    'again: loop {
        for scrap in scraps(paths, &net, reach) {
            if let Some((rest, next)) = without(paths, &net, &scrap)? {
                (*paths, net) = (rest, next);
                continue 'again;
            }
        }
        return Ok(net);
    }
}

/// What can be no part of a trim: an arc with a loose end that is shorter than
/// any step, and arcs that hang together and are shorter than the ends reach,
/// with ends that no other loose end is near enough to be sewn to.
fn scraps(paths: &[Vec<Seam>], net: &Network, reach: f64) -> Vec<Vec<usize>> {
    use super::network::{length, SCRAP};
    let open = |i: usize| net.ends[i].contains(&None);
    let mut out = (0..paths.len())
        .filter(|&i| open(i) && length(&paths[i]) < SCRAP * reach)
        .map(|i| vec![i])
        .collect::<Vec<_>>();
    let tips = |i: usize| {
        let p = &paths[i];
        let ends = [(net.ends[i][0], p[0].point), (net.ends[i][1], p[p.len() - 1].point)];
        ends.into_iter().filter(|e| e.0.is_none()).map(|e| e.1)
    };
    let mut seen = BTreeSet::new();
    for first in (0..paths.len()).filter(|&i| open(i)) {
        let (mut group, mut k) = (vec![first], 0);
        while k < group.len() && length(&paths[group[k]]) < reach {
            for u in net.ends[group[k]].iter().flatten().flat_map(|&v| &net.vertices[v].1) {
                if !group.contains(&u.arc) {
                    group.push(u.arc);
                }
            }
            k += 1;
        }
        group.sort();
        let small = k == group.len() && group.iter().map(|&i| length(&paths[i])).sum::<f64>() < reach;
        if small && group.len() > 1 && seen.insert(group.clone()) {
            let own = group.iter().flat_map(|&i| tips(i)).collect::<Vec<_>>();
            let near = |p: V| own.iter().any(|&q| norm(sub(p, q)) < reach);
            if !(0..paths.len()).any(|i| !group.contains(&i) && tips(i).any(near)) {
                out.push(group);
            }
        }
    }
    out
}

// Recover branches missed by the longer initial steps. Predictions
// only seed continuation. Every station is solved and clipped again.
// Open ends that show are followed on where asked for.
fn recover(
    env: &Envelope,
    paths: &mut Vec<Vec<Seam>>,
    failed: &mut usize,
    cfg: Sampling,
    region: Option<&Region>,
    further: bool,
) -> Result<Network, KernelError> {
    let now = Instant::now();
    let r = cfg.reach;
    let (mut pass, mut limit) = (0, 5);
    let (mut idle, mut looked) = (false, false);
    let mut cache = BTreeMap::new();
    let mut surfaced = BTreeSet::new();
    let mut tried = Tried::default();
    let mut alternatives = Vec::new();
    // The paths between each two sheets, in order.
    let mut index = BTreeMap::<_, Vec<usize>>::new();
    for (i, p) in paths.iter().enumerate() {
        index.entry(key(&p[0])).or_default().push(i);
    }
    loop {
        let net = timed("sew", || env.sew_with_returns(paths, r, 8. * r))?;
        let closed = net.wires.iter().filter(|w| w.closed).collect::<Vec<_>>();
        say!(
            "r={r} {:?} vertices {}, solved {} of {} ends, {} closed loops ({} uses), {} open",
            now.elapsed(),
            net.vertices.len(),
            net.ends.iter().flatten().filter(|v| v.is_some()).count(),
            net.ends.len() * 2,
            closed.len(),
            closed.iter().map(|w| w.uses.len()).sum::<usize>(),
            net.wires.len() - closed.len()
        );
        // What the lines and the ends lead to is followed. A loop between
        // the lines has no such end, and is looked for once on its own.
        let mut left = vec![];
        if idle || pass == limit || net.wires.len() == closed.len() {
            // An end that nothing meets may have gone on under the tool, or
            // have stopped short of that.
            let cut = timed("surface", || {
                let net = env.close_triples(paths, net.clone(), r);
                env.surface_ends(paths, &net, region, cfg.branch, further, &mut surfaced)
            });
            if !cut.is_empty() {
                say!("{} ends brought to where they go under the tool", cut.len());
                cache.retain(|end, _| !cut.contains(end));
                (idle, limit) = (false, pass + 5);
                continue;
            }
            if region.is_none() && !looked {
                left = timed("leaves", || env.leaves(paths));
                say!("{} contacts leave a face unfollowed", left.len());
                let folds = timed("fold_starts", || env.fold_starts(paths, &net));
                say!("{} crossings start at a fold unfollowed", folds.len());
                left.extend(folds);
                let contacts = timed("risen_contacts", || env.risen_contacts(paths, &net));
                say!("{} contacts come out at a fold unfollowed", contacts.len());
                left.extend(contacts);
            }
            if left.is_empty() {
                let net = resolve_alternatives(env, paths, net, alternatives, cfg);
                return without_scraps(env, paths, net, cfg.reach);
            }
            (looked, limit) = (true, pass + 5);
        }
        let mut starts = timed("departures", || env.departures(paths, &net, r));
        starts.extend(left);
        if pass == 0 {
            starts.extend(env.cap_seeds(paths));
        }
        let within = |s: &Seam| region.is_none_or(|r| r.contains(s.point, s.sides));
        starts.retain(within);
        // Cap rims can expose a new neighboring chart on the final
        // recovery passes. Only new ends pay for a visibility search.
        {
            let tips = paths
                .iter()
                .enumerate()
                .flat_map(|(i, p)| {
                    [p[0], *p.last().unwrap()]
                        .into_iter()
                        .enumerate()
                        .filter(|(k, s)| {
                            net.ends[i][*k].is_none()
                                && region.is_none_or(|r| r.contains(s.point, s.sides))
                        })
                        .map(|(k, s)| ((i, k), s))
                        .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>();
            // Proposals depend only on a fixed arc end. Retest them
            // against the changing network without repeating the search.
            let fresh = tips
                .iter()
                .filter(|(id, _)| !cache.contains_key(id))
                .collect::<Vec<_>>();
            let proposals = timed("reveal", || {
                par::indices(fresh.len(), |i| env.reveal(fresh[i].1, r))
            });
            for ((id, _), v) in fresh.into_iter().zip(proposals) {
                cache.insert(*id, v);
            }
            let proposed = tips.iter().flat_map(|(id, _)| cache[id].iter().copied());
            let traced = |s: &Seam| {
                let near = |pt: &Seam| norm(sub(pt.point, s.point)) < 0.015 && same_visit(pt, s);
                between(&index, s).iter().any(|&i| paths[i].iter().any(near))
            };
            starts = tried.choose(starts, proposed.filter(|s| within(s) && !traced(s)));
        }
        // Both ends of a missing trim propose it. Of the starts between two
        // sheets one is followed first, and then those it did not come past.
        let mut met = BTreeSet::new();
        let (first, rest): (Vec<_>, Vec<_>) =
            (0..starts.len()).partition(|&i| met.insert(key(&starts[i])));
        let strands = |which: &[usize]| {
            let seeds = which.iter().map(|&i| starts[i]).collect::<Vec<_>>();
            let traced = both_ways(env, cfg, &seeds).into_iter().map(Some);
            which.iter().copied().zip(traced).collect::<Vec<_>>()
        };
        let mut batch = strands(&first);
        let found = batch.iter().filter_map(|(i, v)| Some((key(&starts[*i]), &v.as_ref()?.0)));
        let found = found.collect::<BTreeMap<_, _>>();
        let (copies, rest): (Vec<_>, Vec<_>) = rest.into_iter().partition(|&i| {
            let s = &starts[i];
            found.get(&key(s)).is_some_and(|v| passes(v, s, 0.1 * r))
        });
        batch.extend(strands(&rest));
        batch.extend(copies.into_iter().map(|i| (i, None)));
        batch.sort_by_key(|b| b.0);
        let mut added = 0;
        for (i, strand) in batch {
            let Some((mut v, errors)) = strand else {
                alternatives.push(Alternative::Start(starts[i]));
                continue;
            };
            *failed += errors;
            if v.len() <= 1 {
                continue;
            }
            if let Some(n) = env.circuit_end(&v) {
                v.truncate(n);
                v.push(v[0]);
            }
            v.iter_mut().flat_map(|s| &mut s.sides).for_each(on_turn);

            if let Some(&i) = between(&index, &v[0]).iter().find(|&&i| repeats(&paths[i], &v)) {
                alternatives.push(Alternative::Path(i, v));
                continue;
            }
            index.entry(key(&v[0])).or_default().push(paths.len());
            paths.push(v);
            added += 1
        }
        say!("{} proposed {added} added pass {pass}", starts.len());
        idle = added == 0;
        pass += 1;
    }
}

impl Envelope<'_> {
    /// A box that holds the tool at every pose the search has.
    fn reach(&self) -> (V, V) {
        let b = self.tool.bounds();
        let mut out = ([f64::MAX; 3], [f64::MIN; 3]);
        for (_, m) in &self.poses {
            for i in 0..8 {
                let p = m.point([0, 1, 2].map(|k| if i >> k & 1 == 0 { b.0[k] } else { b.1[k] }));
                for k in 0..3 {
                    out.0[k] = out.0[k].min(p[k]);
                    out.1[k] = out.1[k].max(p[k]);
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_start_on_a_trim_is_told_from_one_beside_it() {
        let at = |x: f64, y: f64, t: f64| {
            let side = |i, normal| Hit {
                generator: Face(i),
                args: [0., 0., t],
                normal,
                point: [x, y, 0.],
                distance: 0.,
            };
            Seam {
                kind: SeamKind::Crossing,
                sides: [side(1, [0., 0., 1.]), side(2, [0., 1., 0.])],
                point: [x, y, 0.],
                tangent: [1., 0., 0.],
            }
        };
        let path = [at(0., 0., 0.5), at(1., 0., 0.501), at(2., 0., 0.502)];
        assert!(passes(&path, &at(1.4, 5e-4, 0.5015), 1e-3));
        assert!(passes(&path, &at(-5e-4, 0., 0.5), 1e-3));
        // Too far off, past the end, and there at another time.
        assert!(!passes(&path, &at(1.4, 2e-3, 0.5015), 1e-3));
        assert!(!passes(&path, &at(2.1, 0., 0.502), 1e-3));
        assert!(!passes(&path, &at(1.4, 0., 0.6), 1e-3));
    }
}
