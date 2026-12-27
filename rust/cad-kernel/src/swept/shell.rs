//! The boundary of a sweep as a closed B-rep, from its traced trims.
//!
//! `degree` finds where the boundary's sheets start and stop: a network of
//! stations, each solved on the source and its motion. Every sheet between
//! those trims is a contact of one source face (g(u, v, t) = 0), the path
//! of one source edge, or a cap. Here each is divided until a projection
//! holds it as a graph, fitted once as a tensor spline against the exact
//! equations, and joined to its neighbours along shared trims. No shell is
//! fitted and mended afterwards, so no face is ever cut by another.
//!
//! The steps and reaches of the search are lengths for a tool of ordinary
//! size. One of another size is read in a unit in which it is of that size
//! (`unit`), and its solid is given back in the units of the model.
use super::degree::{self, Generator, Network, Seam};
use crate::{
    step_read::context::Context,
    topo::Brep,
    trajectory::Trajectory,
    util::{clock::timed, par},
    KernelError,
};
#[path = "shell/assemble.rs"]
mod assemble;
#[path = "shell/audit.rs"]
mod audit;
#[path = "shell/bow.rs"]
mod bow;
#[path = "shell/chart.rs"]
mod chart;
#[path = "shell/kept.rs"]
mod kept;
#[path = "shell/piece.rs"]
mod piece;
#[path = "shell/refine.rs"]
mod refine;
#[path = "shell/region.rs"]
mod region;
#[path = "shell/rolled.rs"]
mod rolled;
#[path = "shell/solve.rs"]
mod solve;
#[path = "shell/source.rs"]
mod source;
#[path = "shell/spline.rs"]
mod spline;
#[path = "shell/spun.rs"]
mod spun;
#[path = "shell/spur.rs"]
mod spur;
#[path = "shell/constant.rs"]
mod constant;
#[path = "shell/tensor.rs"]
mod tensor;
#[path = "shell/unit.rs"]
mod unit;
#[path = "shell/widen.rs"]
mod widen;
use degree::tracing::{Circuits, Effort, Known};
use piece::{side, Arcs, Material, Piece, Ring, Use};
use std::collections::{BTreeMap, BTreeSet};

/// How near a sheet is held to the exact boundary, of the tolerance asked
/// for: the rest of it is for its trims and for what a reader adds.
const HELD: f64 = 0.3;

/// The loosest a sheet is fitted, in the unit the sweep is read in. The trims
/// are found and parted by lengths of that unit, and a sheet as far off as
/// those are does not meet the next one.
const LOOSEST: f64 = 3e-3;

/// Cells of time the search for trims starts from.
const INTERVALS: usize = 192;

/// The solid `tool` passes through as `path` runs over [0, 1]. `allowance`
/// is what the edges of the source may be off its faces, in model units,
/// where the caller knows them to be off by more than a reading of them says.
/// The solid is as near the exact one as `STATED`.
pub fn sweep(tool: &Brep, path: &Trajectory, allowance: f64) -> Result<Brep, KernelError> {
    sweep_to(tool, path, allowance, STATED)
}

/// `sweep` to a tolerance of the caller's, which is `STATED` or looser.
pub fn sweep_to(tool: &Brep, path: &Trajectory, allowance: f64, tol: f64) -> Result<Brep, KernelError> {
    sweep_counted(tool, path, allowance, tol).map(|(b, _)| b)
}

/// `sweep_to`, and how many ways of dividing the tool were given up first.
pub fn sweep_counted(tool: &Brep, path: &Trajectory, allowance: f64, tol: f64) -> Result<(Brep, usize), KernelError> {
    if !(tol >= STATED && tol.is_finite()) {
        return Err(KernelError::failed("a traced sweep is fitted, and not so closely"));
    }
    // A power of two, so that nothing is rounded on the way in or out.
    let k = unit::of(tool, path)?;
    let mut tool = if k == 1. { tool.clone() } else { tool.mapped(&unit::by(k)?) };
    let (path, allowance) = (&path.scaled(k), k * allowance);
    let near = (HELD * tol * k.min(1.)).min(LOOSEST);
    let sound = |b: Brep| sound(b, tol);
    let out = |b: Brep| Ok(if k == 1. { b } else { b.mapped(&unit::by(1. / k)?) });
    // The arrangement reads the edges as they are on the faces.
    if allowance <= 0. {
        let made = constant::swept(&tool, path, tol * k.min(1.));
        if let Some(b) = made.and_then(|b| out(b).and_then(sound).ok()) {
            return Ok((b, 0));
        }
    }
    if allowance > 0. {
        tool = degree::align_insets(tool, allowance)?;
    }
    // Whatever the caller knows of the source, each edge stands off its faces as it does.
    let whole = degree::end_at_creases(tool.measured());
    let mut last = Err(KernelError::failed("no way to divide the tool"));
    // Where a ball or a ring is cut into patches is of no account either.
    let mut ways = vec![];
    for turn in 0..TURNS {
        let tool = degree::divide(whole.clone(), turn)?;
        if turn > 0 && tool.faces().len() == whole.faces().len() {
            break;
        }
        ways.push((turn, tool));
    }
    // One way may close at the first search that another leaves open after
    // every one there is, so each has its first before any has the others.
    // (What is searched again about a few loose ends alone is of the first:
    // it takes a tenth of it, and the next way takes the whole.)
    let quick = ways.len() > 1;
    for first in [true, false].into_iter().filter(|&f| quick || !f) {
        let mut open = vec![];
        for (turn, tool) in ways {
            crate::util::meter::go_on()?;
            let effort = if first { Effort::first() } else { Effort::whole() };
            let made = swept(&tool, path, allowance, near, &effort);
            match made.and_then(out).and_then(sound) {
                Ok(b) => return Ok((b, turn)),
                Err(why) => {
                    crate::timing().then(|| eprintln!("divided the {turn}. way: {why}"));
                    last = Err(why);
                }
            }
            if effort.held_back() {
                open.push((turn, tool));
            }
        }
        ways = open;
    }
    last
}

/// How many ways a tool's closed faces are cut into patches, one after
/// another until the sweep is whole.
const TURNS: usize = 3;

/// The solid as it is, if it is one a reader of its file would take.
fn sound(b: Brep, tol: f64) -> Result<Brep, KernelError> {
    timed("sound", || {
        b.check(crate::geom::tolerance(b.size()).max(tol))?;
        let context = Context { entity: 0, length: 1., angle: 1., uncertainty: Some(tol) };
        crate::step_read::sound::sound(&b, &context).map_err(|e| KernelError::failed(e.msg))
    })?;
    Ok(b)
}

/// The uncertainty a file states of such a solid where no other was asked for,
/// and the least that can be, in model units.
pub(super) const STATED: f64 = 1e-3;

fn swept(
    tool: &Brep,
    path: &Trajectory,
    allowance: f64,
    near: f64,
    effort: &Effort,
) -> Result<Brep, KernelError> {
    let path = match degree::twisted(path, center(tool), 0.5 * tool.size())? {
        Some(even) => even,
        None => degree::steady(path, center(tool), 0.5 * tool.size())?,
    };
    if let Some(cuts) = degree::closes(&path, center(tool), 0.5 * tool.size())? {
        let path = degree::measured(path)?;
        let mut last = Err(KernelError::failed("no instant to cut a closed motion at"));
        let mut circuits = Circuits::default();
        // Where its sheets are cut is of no account, but what lies next to a
        // cut can be too fine for it.
        for from in cuts {
            let path = &degree::round_from(&path, from);
            last = degree::tracing::envelope(tool, path, true, INTERVALS, allowance)
                .and_then(|env| rounds(tool, path, near, &env, |m| circuits.cut(&env, from, INTERVALS, m, effort)));
            match &last {
                Ok(_) => break,
                Err(why) if crate::timing() => eprintln!("cut at {from}: {why}"),
                _ => {}
            }
        }
        return last;
    }
    let path = &degree::measured(path)?;
    let tool = &degree::part_kept(tool.clone(), path)?;
    let env = degree::tracing::envelope(tool, path, false, INTERVALS, allowance)?;
    let (mut known, mut last) = (Known::default(), None);
    rounds(tool, path, near, &env, |missed| {
        known.missed = missed.to_vec();
        let found = degree::tracing::trims(&env, INTERVALS, &mut known, effort)?;
        let more = last.replace(found.clone()).is_none_or(|last| degree::tracing::adds(&found, &last));
        Ok(more.then_some(found))
    })
}

/// The solid of the trims that are found, each time from the places beside
/// those missed before as well. Where that finds none that was not there, the
/// sheets are what they were.
fn rounds(
    tool: &Brep,
    path: &Trajectory,
    near: f64,
    env: &degree::Envelope,
    mut trims: impl FnMut(&[degree::Missed]) -> Result<Option<degree::Tracing>, KernelError>,
) -> Result<Brep, KernelError> {
    let mut missed = vec![];
    for _ in 0..ROUNDS {
        crate::util::meter::go_on()?;
        let Some((arcs, net)) = timed("trims", || trims(&missed))? else {
            return Err(covered(&missed));
        };
        match attempt(tool, path, arcs, &net, near, Some(env))? {
            Built::Whole(b) => return Ok(b),
            Built::Covered(more) => missed.extend(more),
        }
    }
    Err(covered(&missed))
}

/// How often the trims are traced again for what a tracing missed.
const ROUNDS: usize = 3;

enum Built {
    Whole(Brep),
    /// Sheets the motion covers in places, and those.
    Covered(Vec<degree::Missed>),
}

fn covered(missed: &[degree::Missed]) -> KernelError {
    let p = missed[missed.len() - 1].under;
    KernelError::failed(format!("the motion covers a sheet of the sweep at {p:.4?}, where no trim was found"))
}

/// A closed trim of a sheet: its arcs, the side of each, and whether it is
/// taken from its end.
type Wire = (Generator, Vec<(usize, usize, bool)>);

/// The middle of a solid's vertices.
fn center(tool: &Brep) -> crate::V {
    let n = tool.vertices().len().max(1) as f64;
    tool.vertices().iter().fold([0.; 3], |s, v| [0, 1, 2].map(|k| s[k] + v.p[k] / n))
}

/// The solid `tool` passes through as `path` runs over [0, 1], from the
/// trims `degree` traced: the stations of each arc and the closed wires
/// that use them.
pub fn build(tool: &Brep, path: &Trajectory, arcs: Vec<Vec<Seam>>, net: &Network) -> Result<Brep, KernelError> {
    match attempt(tool, path, arcs, net, HELD * STATED, None)? {
        Built::Whole(b) => Ok(b),
        Built::Covered(missed) => Err(covered(&missed)),
    }
}

fn attempt(
    tool: &Brep,
    path: &Trajectory,
    mut arcs: Vec<Vec<Seam>>,
    net: &Network,
    near: f64,
    env: Option<&degree::Envelope>,
) -> Result<Built, KernelError> {
    if net.wires.iter().any(|w| !w.closed) {
        return Err(KernelError::failed("the trims of the sweep leave a wire open"));
    }
    let mut wires: Vec<Wire> =
        net.wires.iter().map(|w| (w.generator, w.uses.iter().map(|u| (u.arc, u.side, u.last)).collect())).collect();
    let src = source::Source::new(tool, path);
    without_points(&src, &arcs, &mut wires);
    timed("trims refined", || {
        part_at_folds(&src, &mut arcs, &mut wires);
        bow::part(&src, &mut arcs, &mut wires);
        wires = parted_at_corners(&src, &arcs, std::mem::take(&mut wires));
        refined(&src, &mut arcs, &wires, near);
    });
    let pieces = timed("regions", || regions(&src, &arcs, &wires))?;
    let solved = timed("sheets", || {
        par::indices(pieces.len(), |k| {
            let piece = pieces[k].clone();
            let mut m = Material::new(&src, piece.generator);
            let mut own = Arcs { traced: &arcs, cuts: vec![] };
            m.side = side(&m, &own, &piece);
            solve::solve(&m, &mut own, piece, near, solve::DEPTH).map(|leaves| (leaves, own.cuts, m.side))
        })
    });
    let source = crate::query::Located::new(tool, 1e-3 * crate::geom::tolerance(tool.size()));
    let sweep = audit::Sweep { path, source: &source, env };
    if solved.iter().any(|s| s.is_err()) {
        // A region that lacks a trim has no end to be divided by.
        let lost: BTreeSet<Generator> = pieces.iter().zip(&solved).filter(|s| s.1.is_err()).map(|s| s.0.generator).collect();
        let own = Arcs { traced: &arcs, cuts: vec![] };
        let missed: Vec<_> = timed("astray", || {
            let of = |g: &Generator| {
                let rings: Vec<Ring> = pieces.iter().filter(|p| p.generator == *g).flat_map(|p| p.rings.clone()).collect();
                audit::astray(&Material::new(&src, *g), &own, &rings, &sweep, 3. * near)
            };
            lost.iter().flat_map(of).collect()
        });
        if !missed.is_empty() {
            return Ok(Built::Covered(missed));
        }
    }
    let solved = solved.into_iter().collect::<Result<Vec<_>, String>>().map_err(KernelError::failed)?;
    let missed = timed("audit", || {
        let all: Vec<_> = solved.iter().flat_map(|s| s.0.iter().map(move |l| (l, &s.1))).collect();
        par::indices(all.len(), |i| {
            let (leaf, cuts) = all[i];
            let m = Material::new(&src, leaf.piece.generator);
            audit::covered(&m, &Arcs { traced: &arcs, cuts: cuts.clone() }, leaf, &sweep, 3. * near)
        })
    });
    let mut missed: Vec<_> = missed.into_iter().flatten().collect();
    missed.extend(timed("corners", || {
        let all: Vec<_> = solved
            .iter()
            .flat_map(|s| s.0.iter().map(|l| (l, Arcs { traced: &arcs, cuts: s.1.clone() })))
            .collect();
        audit::bare(&src, &all, &sweep, 3. * near)
    }));
    if !missed.is_empty() {
        return Ok(Built::Covered(missed));
    }
    timed("shell", || assemble::brep(&src, &arcs, solved, 0.5 * near)).map(Built::Whole)
}

/// A trace that stepped across a narrow fold is parted there, and the ring
/// that folds goes along the crossing and back.
fn part_at_folds(src: &source::Source, arcs: &mut Vec<Vec<Seam>>, wires: &mut [Wire]) {
    let found = par::indices(arcs.len(), |i| [0, 1].into_iter().find_map(|s| spur::find(src, &arcs[i], s).map(|f| (s, f))));
    for (i, (s, f)) in found.into_iter().enumerate().filter_map(|(i, f)| Some((i, f?))) {
        let (tail, cross) = (arcs.len(), arcs.len() + 1);
        arcs[i] = f.first;
        arcs.extend([f.second, f.crossing]);
        for (_, uses) in wires.iter_mut() {
            *uses = uses
                .iter()
                .flat_map(|&(arc, side, back)| {
                    if arc != i {
                        return vec![(arc, side, back)];
                    }
                    let mut parts = vec![(i, side, false), (tail, side, false)];
                    if side == s {
                        parts.splice(1..1, [(cross, 0, false), (cross, 1, true)]);
                    }
                    if back {
                        parts.reverse();
                        parts.iter_mut().for_each(|p| p.2 = !p.2);
                    }
                    parts
                })
                .collect();
        }
    }
}

/// Take out the arcs that go nowhere, in space or in either generator. Three
/// trims can meet so nearly in one point that the arc between two of the
/// corners is no longer than rounding. Both its faces go by it as a point, and
/// one that has only such arcs is not there.
fn without_points(src: &source::Source, arcs: &[Vec<Seam>], wires: &mut Vec<Wire>) {
    const POINT: f64 = 1e-9;
    let still = |line: &Vec<Seam>| {
        let from = &line[0];
        line.iter().all(|z| crate::util::space::distance(z.point, from.point) < POINT)
            && (0..2).all(|s| {
                let to = from.sides[s].args;
                let m = Material::new(src, from.sides[s].generator);
                line.iter().all(|z| {
                    let mut x = z.sides[s].args;
                    m.near(&mut x, to);
                    (0..3).all(|k| (x[k] - to[k]).abs() < POINT)
                })
            })
    };
    let still: Vec<bool> = arcs.iter().map(still).collect();
    wires.iter_mut().for_each(|w| w.1.retain(|u| !still[u.0]));
    wires.retain(|w| !w.1.is_empty());
}

/// A ring that comes twice through one place of its sheet is parted there. What
/// it bounds hangs together at a point only, or has a hole that touches its rim:
/// no face has a neighbourhood at such a corner.
fn parted_at_corners(src: &source::Source, arcs: &[Vec<Seam>], wires: Vec<Wire>) -> Vec<Wire> {
    const POINT: f64 = 1e-9;
    let mut out = vec![];
    let mut left = wires;
    while let Some((g, uses)) = left.pop() {
        let m = Material::new(src, g);
        let starts: Vec<_> = uses
            .iter()
            .map(|&(arc, side, back)| {
                let z = &arcs[arc][if back { arcs[arc].len() - 1 } else { 0 }];
                (z.point, z.sides[side].args)
            })
            .collect();
        let same = |i: usize, j: usize| {
            let (a, b) = (starts[i], starts[j]);
            let mut x = a.1;
            m.near(&mut x, b.1);
            crate::util::space::distance(a.0, b.0) < POINT
                && (0..3).all(|k| (x[k] - b.1[k]).abs() < POINT)
        };
        let n = uses.len();
        let mut pairs = (0..n).flat_map(|i| (i + 1..n).map(move |j| (i, j)));
        let twice = pairs.find(|&(i, j)| same(i, j));
        match twice {
            Some((i, j)) => {
                let mut rest = uses[..i].to_vec();
                rest.extend(&uses[j..]);
                left.extend([(g, rest), (g, uses[i..j].to_vec())]);
            }
            None => out.push((g, uses)),
        }
    }
    out.reverse();
    out
}

/// Stations close enough that what is drawn between them is the trim.
fn refined(src: &source::Source, arcs: &mut Vec<Vec<Seam>>, wires: &[Wire], near: f64) {
    // A ring that takes a stretch twice is cut from its pinch, which
    // may lie closer to the far side than the tracer's stations.
    let mut least = vec![0; arcs.len()];
    for (_, uses) in wires {
        let mut seen: Vec<usize> = uses.iter().map(|u| u.0).collect();
        seen.sort();
        if seen.windows(2).any(|w| w[0] == w[1]) {
            seen.iter().for_each(|&i| least[i] = 100);
        }
    }
    *arcs = par::indices(arcs.len(), |i| refine::arc(src, &arcs[i], near / 3., least[i]));
}

/// The rings of every generator, each with its holes.
fn regions(src: &source::Source, arcs: &[Vec<Seam>], wires: &[Wire]) -> Result<Vec<Piece>, KernelError> {
    let mut wires: Vec<(Generator, Ring)> = wires
        .iter()
        .map(|(g, uses)| {
            let one = |&(arc, side, reversed): &(usize, usize, bool)| Use { arc, side, reversed, lo: 0, hi: arcs[arc].len() - 1 };
            (*g, uses.iter().map(one).collect())
        })
        .collect();
    solve::orient(src, arcs, &mut wires);
    let mut by: BTreeMap<Generator, Vec<Ring>> = BTreeMap::new();
    for (g, ring) in wires {
        by.entry(g).or_default().push(ring);
    }
    let all: Vec<_> = by.into_iter().collect();
    let grouped = par::indices(all.len(), |i| {
        let (g, rings) = all[i].clone();
        solve::pieces(src, arcs, g, rings).ok_or_else(|| format!("{g:?}: cannot place its holes"))
    });
    let mut out = vec![];
    for g in grouped {
        out.extend(g.map_err(KernelError::failed)?);
    }
    Ok(out)
}
