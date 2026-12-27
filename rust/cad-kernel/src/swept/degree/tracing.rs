//! The whole trim network of a sweep, from discovery to closed wires.
//!
//! Every crossing of two sheets is found by a search of space (`crossings`),
//! and what else bounds a sheet on the source's own faces and edges. Each is
//! continued to where it ends, the ends are met with their neighbours, and
//! what is still loose is followed again with other steps. Every accepted station
//! solves the original equations, whichever search proposed it. Lengths of
//! steps and reaches are millimetres, for models measured in them.
use super::{
    Envelope,
    Generator::{self, Edge, End, Face, Start},
    Hit, Network, Seam, SeamKind,
};
use crate::{
    topo::Brep,
    trajectory::Trajectory,
    util::{
        clock::{timed, Instant},
        par,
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

/// The closed trims of the solid `tool` passes through over [0, 1], from
/// `intervals` search cells in time. `allowance` is what the source's own
/// edges may be off its faces, in model units.
pub fn trims(tool: &Brep, path: &Trajectory, intervals: usize, allowance: f64) -> Result<Tracing, KernelError> {
    let now = Instant::now();
    let envelope = |n: usize| Envelope::new(tool, path, [0., 1.], n)?.with_source_uncertainty(allowance);
    let env = timed("index", || envelope(intervals))?;
    let starts = Starts::of(&env);
    let traced = timed("trace", || trace(&env, &starts, PRIMARY, None))?;
    let mut best = finish_tracing(&env, traced)?;
    report_closure("Primary", &best, now);
    // First again only about the ends left open, which takes a tenth of the
    // time of the whole, and what each search closes is kept. The whole
    // follows where they do not help.
    let same = |c: &Sampling| c.bins == PRIMARY.bins;
    // Other steps find the way at a few ends. Where most are loose no steps
    // do: a face that glides along itself has no trims to follow.
    let hopeless = |(paths, net): &Tracing| score(net).0 > paths.len();
    let local = RETRIES.iter().filter(|c| same(c)).map(|c| (c, true));
    for (config, near) in local.chain(RETRIES.iter().map(|c| (c, false))) {
        if score(&best.1) == (0, 0) || hopeless(&best) {
            break;
        }
        let region = near.then(|| Region::around_open_ends(&best)).flatten();
        if near && region.is_none() {
            continue;
        }
        let retry = || {
            let traced = if same(config) {
                trace(&env, &starts, *config, region.as_ref())
            } else {
                let other = envelope(intervals * config.bins / PRIMARY.bins)?;
                trace(&other, &Starts::of(&other), *config, None)
            };
            exchange(&env, &best, traced?)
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
        return Err(KernelError::failed(format!("the trims of the sweep leave {ends} ends and {wires} wires open")));
    }
    let best = timed("close_lenses", || env.close_lenses(best))?;
    let best = timed("part_at_pinches", || env.part_at_pinches(best))?;
    canonicalize(best)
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
            .all(|(x, y)| (x - y).abs() <= 1e-9 * x.abs().max(y.abs()).max(1.))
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
            }
        }
        say!("Open ends by generator pair {pairs:?}");
    }
}

// Compare only clipped, branch-ordered networks. A retry can appear to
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

fn finish_tracing(env: &Envelope, tracing: Tracing) -> Result<Tracing, KernelError> {
    let (mut paths, mut net) = closed_ends(env, tracing, PRIMARY.reach)?;
    if score(&net).0 != 0 {
        net = timed("settle", || env.settle(&mut paths, net, PRIMARY.reach))?;
    }
    // A closed permutation may still take the wrong branch at a diagonal return.
    net = timed("resolve_branch_order", || {
        env.resolve_branch_order(&mut paths, net)
    })?;
    Ok((net.clipped(&paths)?, net))
}

/// The loose ends of a network closed by whatever local way there is.
fn closed_ends(env: &Envelope, (mut paths, mut net): Tracing, reach: f64) -> Result<Tracing, KernelError> {
    if score(&net).0 != 0 {
        net = timed("complete", || env.complete(&mut paths, net, reach))?;
        if score(&net).0 != 0 {
            net = timed("close_intervals", || env.close_intervals(&mut paths, net, reach))?;
        }
    }
    Ok((paths, net))
}

/// A few trims by themselves, sewn and closed like those of a whole sweep.
pub(super) fn sewn(env: &Envelope, mut paths: Vec<Vec<Seam>>, reach: f64) -> Result<Tracing, KernelError> {
    let net = env.sew_with_returns(&paths, reach, 8. * reach)?;
    let net = env.bridge_short_trims(&mut paths, net, reach)?;
    let net = env.split_contacts(&mut paths, net)?;
    let paths = net.clipped(&paths)?;
    let (paths, net) = closed_ends(env, (paths, net), reach)?;
    Ok((net.clipped(&paths)?, net))
}

fn exchange(env: &Envelope, best: &Tracing, other: Tracing) -> Result<Option<Tracing>, KernelError> {
    let (alt, net) = finish_tracing(env, other)?;
    // Keep whole components between matching stars. Other steps can
    // miss an entire component, so never replace the whole tracing just
    // because it has fewer loose ends.
    let (mut paths, current) = best.clone();
    let merged = timed("reconcile", || env.reconcile(&mut paths, current, &alt, &net))?;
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

// Change the cells of time and the predictor steps, keeping the
// trajectory, source uncertainty and geometric acceptance tests fixed.
#[derive(Copy, Clone)]
struct Sampling {
    bins: usize, // relative to the primary index, in sixths
    walk: [f64; 3], // initial, maximum, minimum step (mm)
    branch: [f64; 3],
    reach: f64,
}
const PRIMARY: Sampling = Sampling {
    bins: 6,
    walk: [0.25, 0.35, 0.001],
    branch: [0.01, 0.26, 0.0004],
    reach: 0.01,
};
const RETRIES: [Sampling; 5] = [
    Sampling {
        bins: 6,
        walk: [0.13, 0.18, 0.0012],
        branch: [0.012, 0.35, 0.0003],
        reach: 0.008,
    },
    Sampling {
        bins: 6,
        walk: [0.21, 0.25, 0.00016],
        branch: [0.006, 0.18, 0.00012],
        reach: 0.018,
    },
    Sampling {
        bins: 9,
        walk: [0.27, 0.42, 0.00032],
        branch: [0.009, 0.28, 0.00032],
        reach: 0.012,
    },
    Sampling {
        bins: 8,
        walk: [0.35, 0.45, 0.001],
        branch: [0.009, 0.26, 0.0004],
        reach: 0.01,
    },
    Sampling {
        bins: 6,
        walk: [0.18, 0.30, 0.001],
        branch: [0.017, 0.16, 0.0006],
        reach: 0.005,
    },
];
// Restrict *starts* only. Continue each proposed arc to its natural
// endpoints. The sparse trial is never used as a replacement network:
// exchange requires whole components bounded by compatible stars.
pub struct Region {
    pairs: BTreeSet<[Generator; 2]>,
    centers: Vec<V>,
}

impl Region {
    pub fn around_open_ends((paths, net): &Tracing) -> Option<Self> {
        let count = score(net).0;
        if !(1..=256).contains(&count) {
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
        Some(Self { pairs, centers })
    }
    fn key(sides: [Hit; 2]) -> [Generator; 2] {
        let mut a = sides.map(|q| q.generator);
        a.sort();
        a
    }
    // A millimetre around a tip also admits a missing generator
    // pair that does not yet exist in the primary network.
    pub fn contains(&self, p: V, sides: [Hit; 2]) -> bool {
        self.pairs.contains(&Self::key(sides)) || self.centers.iter().any(|&q| norm(sub(p, q)) < 1.)
    }
}

/// Where the trims are followed from.
struct Starts {
    /// Beside each other on two sheets.
    pairs: Vec<[Hit; 2]>,
    /// On two sheets that cross, exposed or not.
    crossings: Vec<Seam>,
}

impl Starts {
    fn of(env: &Envelope) -> Self {
        let crossings = timed("crossings", || env.crossings());
        let pairs = timed("rests", || env.rests());
        say!("{} crossings and {} rests to start from", crossings.len(), pairs.len());
        Self { pairs, crossings }
    }
}

// Follow regular arcs independently for each pair of generators.
// The end of a trace is a limit of continuation, not a model vertex.
// A shared label pair can support unrelated intersection curves,
// including both a tangency and a later transverse return.
pub(super) fn same_visit(a: &Seam, b: &Seam) -> bool {
    visits(a, a.sides.map(|h| h.args[2]), b, SAME_TIME)
}

/// How far apart in time two stations at one place can be of one trim.
const SAME_TIME: f64 = 0.004;

/// Whether b is of the trim that has the sheets of a where it is, at `times`.
fn visits(a: &Seam, times: [f64; 2], b: &Seam, slack: f64) -> bool {
    a.kind == b.kind
        && dot(a.tangent, b.tangent).abs() > 0.95
        && [0, 1].into_iter().any(|swap| {
            (0..2).all(|k| {
                let (l, r) = (a.sides[k], b.sides[k ^ swap]);
                l.generator == r.generator
                    && (times[k] - r.args[2]).abs() < slack
                    && dot(l.normal, r.normal) > 0.94
            })
        })
}

/// One trim followed both ways from an exposed start in `steps`, to where it
/// ends or comes to one of the `paths` between its two sheets, and how many
/// steps failed.
fn walk(env: &Envelope, seed: Seam, paths: &[Vec<Seam>], steps: [f64; 3]) -> (Vec<Seam>, usize) {
    let mut points = vec![seed];
    let mut lost = 0;
    for sign in [-1., 1.] {
        let mut s = seed;
        let mut ds = steps[0];
        for _ in 0..1200 {
            match env.advance(s, sign * ds) {
                Ok(Some(q)) => {
                    if norm(sub(q.point, seed.point)) < ds * 0.5 || paths.iter().any(|p| passes(p, &q, ds * 0.5)) {
                        break;
                    }
                    s = q;
                    points.push(q);
                    ds = (ds * 1.4).min(steps[1]);
                }
                Ok(None) | Err(_) if ds > steps[2] => {
                    ds *= 0.5;
                }
                Err(_) => {
                    lost += 1;
                    break;
                }
                _ => break,
            }
        }
        if sign < 0. {
            points.reverse()
        }
    }
    (points, lost)
}

/// Whether a shorter step than one that failed might not. Below the `least` a
/// trim is only followed where it swerves, and its next station is not to be
/// found at that length at all, covered or not.
fn finer(env: &Envelope, s: Seam, step: f64, least: f64) -> bool {
    const SWERVE: f64 = 1e-3 * PRIMARY.reach;
    step.abs() > least || (step.abs() > SWERVE && env.advance_unseen(s, step).is_none())
}

/// The stations of a trim past a spot where the lines it is looked at along
/// see nothing exposed, and no pose covers it either. None if within `most` of
/// it the trim neither shows again nor `stop` holds.
fn past(env: &Envelope, mut s: Seam, failed: f64, most: f64, stop: impl Fn(&Seam) -> bool) -> Vec<Seam> {
    let mut out = Vec::<Seam>::new();
    let (mut ds, mut gone) = (failed, 0.);
    while gone < most {
        let Some(q) = env.advance_unseen(s, ds) else { break };
        gone += ds.abs();
        let shown = env.advance(q, 0.).ok().flatten().filter(|_| gone > failed.abs());
        s = shown.unwrap_or(q);
        out.push(s);
        if shown.is_some() || stop(&s) {
            return if out.iter().any(|q| env.over(q.point)) { vec![] } else { out };
        }
        ds *= 1.5;
    }
    vec![]
}

/// A trace from its first station on, up to where it first goes under cover.
/// Lines through a point can all miss a sheet that hardly covers it, and the
/// trace goes on below. The motion tells, but takes longer to ask, and only
/// the end is asked about.
fn uncovered(env: &Envelope, mut arm: Vec<Seam>, sign: f64, least: f64) -> Vec<Seam> {
    let mut under = None;
    while arm.len() > 1 && env.over(arm[arm.len() - 1].point) {
        under = arm.pop();
    }
    let Some(under) = under else { return arm };
    let mut s = arm[arm.len() - 1];
    let mut ds = 0.5 * norm(sub(under.point, s.point));
    while ds > least {
        if let Ok(Some(q)) = env.advance(s, sign * ds) {
            if !env.over(q.point) {
                s = q;
                arm.push(q);
            }
        }
        ds *= 0.5;
    }
    arm
}

/// The stations of a trim on from one of them, with the care that is not taken
/// over every one: each is asked of the motion whether it is covered, a swerve
/// is followed in as short steps as it takes, and a spot where nothing shows
/// is crossed. Steps are no longer than `most`, to where the trim ends or
/// `stop` holds.
fn pressed(
    env: &Envelope,
    mut s: Seam,
    sign: f64,
    most: f64,
    cfg: Sampling,
    stop: impl Fn(&Seam) -> bool,
) -> Vec<Seam> {
    let mut arm = vec![];
    let mut ds = cfg.branch[0].min(most);
    for _ in 0..1200 {
        if stop(&s) {
            break;
        }
        match env.advance(s, sign * ds) {
            Ok(Some(q)) if !env.over(q.point) => {
                s = q;
                arm.push(q);
                ds = (1.5 * ds).min(most);
            }
            _ if finer(env, s, sign * ds, cfg.branch[2]) => ds *= 0.25,
            _ => {
                let next = past(env, s, sign * ds, cfg.reach, &stop);
                let Some(&q) = next.last() else { break };
                s = q;
                arm.extend(next);
            }
        }
    }
    arm
}

/// The loose ends of the trims taken out from under what covers them, or on
/// past what they need not have stopped at, each with the trim it makes. An end is left
/// where it is if that is no farther than a corner reaches: the way from the
/// end to the corner is what tells one trim there from another. One that has
/// come to another loose end stays with it, unless `apart`: those two have
/// been found not to make a corner.
fn press_on(env: &Envelope, paths: &[Vec<Seam>], net: &Network, cfg: Sampling, apart: bool) -> Vec<((usize, usize), Vec<Seam>)> {
    let loose = (0..2 * paths.len()).filter(|i| net.ends[i / 2][i % 2].is_none()).collect::<Vec<_>>();
    let moved = par::map(&loose, |&e| {
        let (i, sign) = (e / 2, [-1., 1.][e % 2]);
        let mut arm = paths[i].clone();
        if e % 2 == 0 {
            arm.reverse();
        }
        let count = arm.len();
        let s = arm[count - 1];
        let mut arm = uncovered(env, arm, sign, cfg.branch[2]);
        if arm.len() == count {
            let tips = |s: &Seam| {
                !apart && loose.iter().any(|&o| {
                    let p = &paths[o / 2];
                    let tip = &p[(o % 2) * (p.len() - 1)];
                    let shared = |a: &Hit| tip.sides.iter().any(|b| a.generator == b.generator);
                    o != e && norm(sub(tip.point, s.point)) < 0.1 * cfg.reach && s.sides.iter().any(shared)
                })
            };
            // With no other end beside it, nothing says that the trim stops.
            let far = Sampling { reach: 4. * cfg.reach, ..cfg };
            arm.extend(pressed(env, s, sign, cfg.branch[1], far, tips));
        }
        // Along the trim, which can turn back to where it was.
        let since = count.min(arm.len()) - 1;
        let gone = arm[since..].windows(2).map(|w| norm(sub(w[1].point, w[0].point))).sum::<f64>();
        let changed = gone + norm(sub(arm[since].point, s.point)) > if apart { 0. } else { 0.2 * cfg.reach };
        if e % 2 == 0 {
            arm.reverse();
        }
        changed.then_some(arm)
    });
    let mut ends = Vec::<((usize, usize), Vec<Seam>)>::new();
    for (e, arm) in loose.into_iter().zip(moved) {
        // Of a trim with both ends loose one is moved at a time.
        let Some(arm) = arm.filter(|_| ends.last().is_none_or(|l| l.0 .0 != e / 2)) else { continue };
        // What is left of one covered all along is dropped in the end.
        if arm.len() > 1 {
            ends.push(((e / 2, e % 2), arm));
        }
    }
    ends
}

/// Where a loose end lies on another trim of one of its sheets, that trim may
/// have stepped over what the end stopped at, since a step looks only where it
/// lands. That stretch is gone along again from both sides in short steps, and
/// where neither gets across, the trim is two. The new ones are put last, and
/// the numbers of those they were part of are returned.
fn part_at_gaps(env: &Envelope, paths: &mut Vec<Vec<Seam>>, net: &Network, cfg: Sampling) -> Vec<usize> {
    let loose = net.ends.iter().zip(paths.iter()).flat_map(|(ends, p)| {
        [(ends[0], p[0]), (ends[1], p[p.len() - 1])].into_iter().filter(|e| e.0.is_none()).map(|e| e.1)
    });
    let loose = loose.collect::<Vec<_>>();
    let beside = |w: &[Seam], e: &Seam| {
        let d = sub(w[1].point, w[0].point);
        let at = dot(sub(e.point, w[0].point), d) / dot(d, d);
        let shared = |a: &Hit| e.sides.iter().any(|b| a.generator == b.generator && (a.args[2] - b.args[2]).abs() < 0.02);
        (0. ..=1.).contains(&at)
            && norm(sub(e.point, add(w[0].point, scale(d, at)))) < cfg.reach
            && norm(sub(e.point, w[0].point)).min(norm(sub(e.point, w[1].point))) > 0.
            && norm(d) > cfg.branch[0]
            && w[0].sides.iter().any(shared)
    };
    let doubted = par::indices(paths.len(), |i| {
        let doubted = |k: &usize| loose.iter().any(|e| beside(&paths[i][*k..*k + 2], e));
        // From the last on, so that the parts before keep their numbers.
        let cuts = (0..paths[i].len() - 1).rev().filter(doubted).filter_map(|k| Some((k, across(env, paths[i][k], paths[i][k + 1], cfg)?)));
        cuts.collect::<Vec<_>>()
    });
    let mut parted = vec![];
    for (i, cuts) in doubted.into_iter().enumerate() {
        for (k, [ahead, back]) in cuts {
            let mut rest = back;
            rest.extend(paths[i].drain(k + 1..));
            paths[i].extend(ahead);
            if rest.len() > 1 {
                paths.push(rest);
                parted.push(i);
            }
        }
    }
    parted
}

/// The stations either side of a gap between two of one trim, or none if
/// short steps from either get to the other.
fn across(env: &Envelope, a: Seam, b: Seam, cfg: Sampling) -> Option<[Vec<Seam>; 2]> {
    let go = |from: Seam, to: Seam, sign: f64| {
        // Another visit of a sheet can come by just as near.
        let then = |s: &Seam| (0..2).all(|k| (s.sides[k].args[2] - to.sides[k].args[2]).abs() < 0.1 * SAME_TIME);
        let there = |s: &Seam| norm(sub(to.point, s.point)) <= cfg.branch[0] && (then(s) || same_visit(s, &to));
        let arm = pressed(env, from, sign, cfg.branch[0], cfg, there);
        (!arm.last().is_some_and(there)).then_some(arm)
    };
    let ahead = go(a, b, 1.)?;
    let mut back = go(b, a, -1.)?;
    back.reverse();
    Some([ahead, back])
}

/// The crossings two sheets still have where none of the `known` trims
/// between them goes, followed in the steps a corner is left with. Most of
/// them are too short for the first steps.
fn strays(
    env: &Envelope,
    crossings: &[Seam],
    known: &[&Vec<Seam>],
    cfg: Sampling,
) -> (Vec<Vec<Seam>>, usize) {
    let mut found = Vec::<Vec<Seam>>::new();
    let (mut lost, mut last) = (0, vec![]);
    for s in crossings {
        let passed = |p: &Vec<Seam>| on(p, s) || passes(p, s, 0.015);
        if known.iter().any(|p| passed(p)) || found.iter().any(passed) {
            continue;
        }
        match exposed(env, s, &mut last) {
            Ok(Some(s)) => {
                let (path, errors) = walk(env, s, &found, cfg.branch);
                lost += errors;
                found.push(path);
            }
            Ok(None) => {}
            Err(_) => lost += 1,
        }
    }
    found.retain(|p| p.len() > 1);
    (found, lost)
}

/// A crossing where it shows from outside. `last` is when the ones before it
/// that did not were covered.
fn exposed(env: &Envelope, s: &Seam, last: &mut Vec<f64>) -> Result<Option<Seam>, KernelError> {
    let Some(axis) = normalised(cross(s.sides[0].normal, s.sides[1].normal)) else { return Ok(None) };
    if env.engulfed_by(s.point, last) {
        return Ok(None);
    }
    env.visible_crossing(*s, axis, None)
}

/// The trims between two sheets, those `known` and the ones found from
/// `pairs` and `crossings`, and how many steps and starts failed.
fn follow(
    env: &Envelope,
    (pairs, crossings): &(Vec<[Hit; 2]>, Vec<Seam>),
    known: &[Vec<Seam>],
    cfg: Sampling,
) -> (Vec<Vec<Seam>>, usize) {
    let mut all = known.to_vec();
    let mut brief = Vec::<Vec<Seam>>::new();
    let (mut lost, mut last) = (0, vec![]);
    let passed = |all: &[Vec<Seam>], p: V| all.iter().flatten().any(|s| norm(sub(s.point, p)) < 0.65);
    for s in crossings {
        if passed(&all, s.point) || brief.iter().any(|p| on(p, s)) {
            continue;
        }
        match exposed(env, s, &mut last) {
            Ok(Some(s)) => {
                let (path, errors) = walk(env, s, &all, cfg.walk);
                // One that these steps hardly get along is left for finer ones.
                if path.windows(2).map(|w| norm(sub(w[1].point, w[0].point))).sum::<f64>() > 4. * cfg.walk[0] {
                    lost += errors;
                    all.push(path);
                } else {
                    brief.push(path);
                }
            }
            Ok(None) => {}
            Err(_) => lost += 1,
        }
    }
    for &[a, b] in pairs {
        let p = scale(add(a.point, b.point), 0.5);
        if passed(&all, p) {
            continue;
        }
        let candidate = match (a.generator, b.generator) {
            (Start(i) | End(i), Face(j)) if i == j => env.cap_contact(a, p),
            (Face(i), Start(j) | End(j)) if i == j => env.cap_contact(b, p),
            (Face(i), Face(j)) if i != j && (a.args[2] - b.args[2]).abs() < 0.04 => {
                env.smooth([a, b], p)
            }
            (Edge(_), Face(_)) => env.join(a, b, p),
            (Face(_), Edge(_)) => env.join(b, a, p),
            _ if (a.args[2] - b.args[2]).abs() < 0.05 => env.boundary([a, b], p),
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
                lost += 1;
                continue;
            }
            _ => continue,
        };
        if all.iter().any(|p| passes(p, &seed, 0.15)) {
            continue;
        }
        let (path, errors) = walk(env, seed, &all, cfg.walk);
        lost += errors;
        all.push(path);
    }
    (all, lost)
}

fn trace(
    env: &Envelope,
    starts: &Starts,
    cfg: Sampling,
    region: Option<&Region>,
) -> Result<Tracing, KernelError> {
    let mut groups = BTreeMap::<_, (Vec<[Hit; 2]>, Vec<Seam>)>::new();
    let wanted = |p: V, sides: [Hit; 2]| region.is_none_or(|r| r.contains(p, sides));
    for s in starts.crossings.iter().filter(|s| wanted(s.point, s.sides)) {
        groups.entry(key(s)).or_default().1.push(*s);
    }
    for &sides in starts.pairs.iter().filter(|s| wanted(s[0].point, **s)) {
        groups.entry(Region::key(sides)).or_default().0.push(sides);
    }
    let crossings = groups.iter().map(|(&k, v)| (k, v.1.clone())).collect::<BTreeMap<_, _>>();
    // Made here, where every core is free to help.
    timed("held", || env.held().is_some());
    let mut known = BTreeMap::<_, Vec<Vec<Seam>>>::new();
    let (mut failed, mut junction_errors) = (0, 0);
    for pass in 0..6 {
        let items = std::mem::take(&mut groups).into_iter().collect::<Vec<_>>();
        // Take the pairs with most starts first, so that none of them is
        // left to run alone at the end.
        let mut order = (0..items.len()).collect::<Vec<_>>();
        order.sort_by_key(|&i| std::cmp::Reverse(items[i].1 .0.len() + items[i].1 .1.len()));
        let mut batch = par::map(&order, |&i| {
            let (key, seeds) = &items[i];
            let near = known.get(key).map_or(&[][..], Vec::as_slice);
            (i, follow(env, seeds, near, cfg))
        });
        batch.sort_by_key(|&(i, _)| i);
        let batch = batch.into_iter().map(|(_, b)| b).collect::<Vec<_>>();
        let mut endpoints = Vec::new();
        for ((key, _), (paths, lost)) in items.iter().zip(batch) {
            failed += lost;
            let place = |s: &Seam| s.point.map(f64::to_bits);
            let ends = |p: &Vec<Seam>| [p[0], p[p.len() - 1]];
            let before = known.insert(*key, paths).unwrap_or_default();
            let before = before.iter().flat_map(ends).map(|s| place(&s)).collect::<BTreeSet<_>>();
            let now = known[key].iter().filter(|p| p.len() > 1).flat_map(ends);
            endpoints.extend(now.filter(|s| !before.contains(&place(s))));
        }
        if let Some(r) = region {
            endpoints.retain(|s| r.contains(s.point, s.sides));
        }
        say!("pass {pass} {} endpoints", endpoints.len());
        if pass == 5 || endpoints.is_empty() {
            break;
        }
        // Around a trace end, sample a small transverse circle to
        // discover the generators across the junction. The samples
        // are starts only. Continuation solves both generators again.
        let starts = par::indices(endpoints.len(), |i| {
            let s = endpoints[i];
            let d = unit(add(s.sides[0].normal, s.sides[1].normal));
            let mut ring = Vec::<Hit>::new();
            let mut errors = 0;
            for k in 0..10 {
                let a = (k as f64 + 0.23) * TAU / 10.;
                let p = add(
                    s.point,
                    add(
                        scale(s.tangent, 0.04 * a.cos()),
                        scale(cross(d, s.tangent), 0.04 * a.sin()),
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
                                q.generator == h.generator && (q.args[2] - h.args[2]).abs() < 0.002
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
                    let mut key = [a.generator, b.generator];
                    key.sort();
                    if region.is_none_or(|r| r.contains(scale(add(a.point, b.point), 0.5), [a, b]))
                    {
                        groups.entry(key).or_default().0.push([a, b]);
                    }
                }
            }
        }
    }
    let mut paths = known.into_values().flatten().filter(|p| p.len() > 1).collect::<Vec<_>>();
    for p in &mut paths {
        close_circuit(env, p);
    }
    let net = timed("recover", || recover(env, &mut paths, &crossings, &mut failed, cfg, region))?;
    let net = timed("split_circuits", || env.split_circuits(&mut paths, net))?;
    let net = timed("bridge_short_trims", || {
        env.bridge_short_trims(&mut paths, net, cfg.reach)
    })?;
    let net = timed("split_contacts", || env.split_contacts(&mut paths, net))?;
    let net = timed("complete_circles", || env.complete_circles(&mut paths, net))?;
    say!("{failed} trace errors and {junction_errors} junction probe errors");
    Ok((net.clipped(&paths)?, net))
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
                    l.generator == r.generator && (l.args[2] - r.args[2]).abs() < 0.0005
                })
            }) {
                return true;
            }
        }
    }
    false
}

// Whether one of two traces follows the other, by its ends or most of its way.
fn retraces(p: &[Seam], v: &[Seam]) -> bool {
    let most = |p: &[Seam], q: &[Seam]| 2 * q.iter().filter(|s| on(p, s)).count() > q.len();
    repeats(p, v) || most(p, v) || most(v, p)
}

fn key(s: &Seam) -> [Generator; 2] {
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
    beside(path, s, |_| within)
}

/// Whether a trim goes through a start, to within how far its stations can
/// stand off the curve between them.
pub(super) fn on(path: &[Seam], s: &Seam) -> bool {
    beside(path, s, |step| 0.05 * step + 1e-3)
}

/// Whether a start is as near to a trim as `within` has it for the step
/// between the stations it is beside, and there at the time the trim is.
fn beside(path: &[Seam], s: &Seam, within: impl Fn(f64) -> f64) -> bool {
    if let [q] = path {
        return norm(sub(s.point, q.point)) < within(0.) && same_visit(q, s);
    }
    path.windows(2).any(|w| {
        let d = sub(w[1].point, w[0].point);
        let q = (dot(sub(s.point, w[0].point), d) / dot(d, d)).clamp(0., 1.);
        if !(norm(sub(s.point, add(w[0].point, scale(d, q)))) < within(norm(d))) {
            return false;
        }
        // A step can take any part of the motion, and between two stations
        // the time is known to a part of that.
        let [a, b] = [0, 1].map(|k| w[k].sides.map(|h| h.args[2]));
        let step = (b[0] - a[0]).abs().max((b[1] - a[1]).abs());
        let at = [0, 1].map(|k| a[k] + q * (b[k] - a[k]));
        visits(&w[usize::from(q > 0.5)], at, s, SAME_TIME + 0.25 * step)
    })
}

/// A trim followed right round a closed edge, cut to one lap.
fn close_circuit(env: &Envelope, path: &mut Vec<Seam>) {
    if let Some(n) = env.circuit_end(path) {
        path.truncate(n);
        path.push(path[0]);
    }
}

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
                    s = q;
                    v.push(q);
                    ds = (1.5 * ds).min(cfg.branch[1]);
                }
                _ if ds > cfg.branch[2] => ds *= 0.5,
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
        close_circuit(env, &mut v);
        (v, back.2 + ahead.2)
    });
    whole.collect()
}

/// The trims through some starts, as they are first followed.
pub(super) fn followed(env: &Envelope, starts: &[Seam]) -> Vec<Vec<Seam>> {
    let found = both_ways(env, PRIMARY, starts).into_iter().map(|(v, _)| v);
    found.filter(|v| v.len() > 1).collect()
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

/// What is looked for once the ends of the trims lead to nothing new.
#[derive(Copy, Clone, Debug)]
enum Search {
    /// Crossings no trim goes through. Most are shorter than the first steps.
    Strays,
    /// Trims that stepped over what others stop at.
    Gaps,
    /// Loose ends that went too far, or need not have stopped.
    Ends,
    /// Contacts that leave a face where no trim does.
    Leaves,
    /// Loose ends beside others that they make no corner with.
    Past,
}

/// The trims as they are left once nothing more is looked for: `back` holds
/// what ends were before they were moved, for those that still meet nothing.
fn leave(
    env: &Envelope,
    paths: &mut Vec<Vec<Seam>>,
    mut net: Network,
    back: Vec<((usize, usize), Vec<Seam>)>,
    mut alternatives: Vec<Alternative>,
    cfg: Sampling,
) -> Result<Network, KernelError> {
    let r = cfg.reach;
    let mut again = false;
    for ((i, k), old) in back {
        if net.ends[i][k].is_none() {
            paths[i] = old;
            again = true;
        }
    }
    if again {
        net = env.sew_with_returns(paths, r, 8. * r)?;
    }
    // Covered all along, or gone along by one that another found.
    let mut beside = BTreeMap::<_, Vec<usize>>::new();
    for (i, p) in paths.iter().enumerate() {
        beside.entry(key(&p[0])).or_default().push(i);
    }
    // Two that are one trim can also have a corner each.
    let loose = |i: usize| net.ends[i].iter().all(Option::is_none);
    let half = |i: usize| net.ends[i].contains(&None) && !loose(i);
    let most = |i: usize, j: usize| 2 * paths[i].iter().filter(|s| on(&paths[j], s)).count() > paths[i].len();
    let lost = par::indices(paths.len(), |i| {
        let twice = |&j: &usize| match loose(i) {
            true => j != i && (!loose(j) || j < i) && most(i, j),
            false => j < i && half(j) && most(i, j) && most(j, i),
        };
        (loose(i) || half(i)) && beside[&key(&paths[i][0])].iter().any(twice)
            || loose(i) && paths[i].iter().all(|s| env.over(s.point))
    });
    if lost.contains(&true) {
        // Alternatives are to trims by number.
        alternatives.retain_mut(|a| match a {
            Alternative::Path(i, _) => {
                let kept = !lost[*i];
                *i -= lost[..*i].iter().filter(|&&x| x).count();
                kept
            }
            Alternative::Start(_) => true,
        });
        let mut lost = lost.iter();
        paths.retain(|_| lost.next() == Some(&false));
        net = env.sew_with_returns(paths, r, 8. * r)?;
    }
    let net = resolve_alternatives(env, paths, net, alternatives, cfg);
    Ok(env.faint_ends(paths, net, r))
}

// Recover branches missed by the longer initial steps. Predictions
// only seed continuation. Every station is solved and clipped again.
fn recover(
    env: &Envelope,
    paths: &mut Vec<Vec<Seam>>,
    crossings: &BTreeMap<[Generator; 2], Vec<Seam>>,
    failed: &mut usize,
    cfg: Sampling,
    region: Option<&Region>,
) -> Result<Network, KernelError> {
    let now = Instant::now();
    let r = cfg.reach;
    let (mut pass, mut limit) = (0, 5);
    let mut idle = false;
    use Search::{Ends, Gaps, Leaves, Past, Strays};
    let mut searches = [Strays, Gaps, Ends, Leaves, Gaps, Past].into_iter();
    let mut cache = BTreeMap::new();
    let mut attempted = BTreeSet::new();
    let mut alternatives = Vec::new();
    let (mut left, mut back) = (vec![], vec![]);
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
        // What the ends lead to is followed. When they lead to nothing more
        // the rest is looked for once, and what that finds is followed too.
        // The first time the rims of the caps are to be followed whatever is
        // closed: one that nothing else meets has no other start.
        if pass > 0 && (idle || pass == limit || net.wires.len() == closed.len()) {
            let Some(search) = searches.next() else {
                return leave(env, paths, net, back, alternatives, cfg);
            };
            let count = paths.len();
            let mut moved = 0;
            match search {
                Search::Strays => {
                    let pairs = crossings.iter().collect::<Vec<_>>();
                    let found = timed("strays", || {
                        par::map(&pairs, |(key, starts)| {
                            let known = index.get(*key).into_iter().flatten().map(|&i| &paths[i]);
                            strays(env, starts, &known.collect::<Vec<_>>(), cfg)
                        })
                    });
                    for (key, (found, lost)) in crossings.keys().zip(found) {
                        *failed += lost;
                        for mut p in found {
                            close_circuit(env, &mut p);
                            let known = index.entry(*key).or_default();
                            if let Some(&i) = known.iter().find(|&&i| retraces(&paths[i], &p)) {
                                alternatives.push(Alternative::Path(i, p));
                                continue;
                            }
                            known.push(paths.len());
                            paths.push(p);
                        }
                    }
                }
                Search::Gaps => {
                    let parted = timed("gaps", || part_at_gaps(env, paths, &net, cfg));
                    for (j, i) in (count..).zip(parted) {
                        cache.remove(&(i, 1));
                        index.entry(key(&paths[i][0])).or_default().push(j);
                    }
                }
                Search::Ends | Search::Past => {
                    let apart = matches!(search, Search::Past);
                    let ends = timed("press_on", || press_on(env, paths, &net, cfg, apart));
                    moved = ends.len();
                    for (end, arm) in ends {
                        cache.remove(&end);
                        let old = std::mem::replace(&mut paths[end.0], arm);
                        if apart {
                            back.push((end, old));
                        }
                    }
                }
                Search::Leaves if region.is_none() => left = timed("leaves", || env.leaves(paths)),
                Search::Leaves => {}
            }
            say!("{search:?}: {} trims, {moved} ends moved, {} starts", paths.len() - count, left.len());
            limit = pass + 5;
            if left.is_empty() {
                idle = paths.len() == count && moved == 0;
                continue;
            }
        }
        let mut starts = timed("departures", || env.departures(paths, &net, r));
        starts.append(&mut left);
        if pass == 0 {
            starts.extend(env.cap_seeds(paths));
        }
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
            let collected = tips.iter().map(|(id, _)| cache[id].iter().copied());
            let n_starts = starts.len();
            for s in collected.into_iter().flatten() {
                if starts.iter().any(|p| {
                    key(p) == key(&s) && norm(sub(p.point, s.point)) < 0.04 && same_visit(p, &s)
                }) {
                    continue;
                }
                if between(&index, &s).iter().any(|&i| passes(&paths[i], &s, 0.015)) {
                    continue;
                }
                starts.push(s);
            }
            say!("extra proposed {}", starts.len() - n_starts);
        }
        // No path is dropped before the end. An identical start can only repeat
        // a previously traced or already rejected branch.
        starts.retain(|s| {
            region.is_none_or(|r| r.contains(s.point, s.sides))
                && attempted.insert((
                    s.sides.map(|h| {
                        (
                            h.generator,
                            h.args.map(f64::to_bits),
                            h.normal.map(f64::to_bits),
                        )
                    }),
                    s.point.map(f64::to_bits),
                    s.tangent.map(f64::to_bits),
                    s.kind as u8,
                ))
        });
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
            let Some((v, errors)) = strand else {
                alternatives.push(Alternative::Start(starts[i]));
                continue;
            };
            *failed += errors;
            if v.len() <= 1 {
                continue;
            }

            if let Some(&i) = between(&index, &v[0]).iter().find(|&&i| retraces(&paths[i], &v)) {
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
    pub(super) fn reach(&self) -> (V, V) {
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
    fn a_rim_found_late_is_followed_round_once() {
        let tool = crate::build::cone([0.; 3], [0., 0., 1.], 1., 2., 2.).unwrap();
        let up = [0., 1., 2., 3.].map(|t| [0., 0., t]);
        let path = Trajectory::bezier_tumble([0.; 3], up, [0.; 3]).unwrap();
        let env = Envelope::new(&tool, &path, [0., 1.], 16).unwrap();
        let rims = env.cap_seeds(&[]);
        // Between two faces at the start, and about the wide end's wall.
        assert_eq!(rims.len(), 3);
        for (v, _) in both_ways(&env, PRIMARY, &rims) {
            let length = v.windows(2).map(|w| norm(sub(w[1].point, w[0].point))).sum::<f64>();
            let lap = TAU * v[0].point[0].hypot(v[0].point[1]);
            assert!(v[0].point == v.last().unwrap().point);
            assert!(length < lap && length > 0.98 * lap, "{length} of {lap}");
        }
    }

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
        // A quarter of the motion from one station to the next.
        let fast = [at(0., 0., 0.), at(1., 0., 0.25), at(2., 0., 0.5)];
        assert!(passes(&fast, &at(1.4, 0., 0.35), 1e-3));
        assert!(!passes(&fast, &at(1.4, 0., 0.45), 1e-3));
    }
}
