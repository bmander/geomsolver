//! **Two solids found in contact, asked whether they share material** (#1936): `a clear(0mm) b`
//! holds where they touch and share nothing, and no faceting ever says so, however fine, for the
//! facets of two faces on one surface cross.
//!
//! The kernel's common of the two exact B-reps decides it, as it does an assembly's pairs
//! (`assembly`), and is asked once the facets leave it open; refused, it is asked finer, never
//! coarser (`boolean::common`, #1956).
//! - **Nothing in it is a proof that they are disjoint to within `SHARED` of the kernel's
//!   tolerances**: that is what the Boolean answers for (the kernel's contract, *Two solids with
//!   nothing in common…*), and it is what the verdict says its measurement is known to.
//! - **Something in it is no proof by itself**: what refutes is a ball in both solids, its middle
//!   found in the common and its radius read there off each exact boundary.
//! - **What is left of neither shrunk by a radius proves no ball that wide is in both** (`no_wider`,
//!   #1967), which is the far end of how deep the overlap is: a ball of radius `r` stands in a solid
//!   where its middle stands in the solid shrunk by `r`.
//! - A common refused, or one in which no such ball is found, decides nothing.

use super::{pressed, Interval};
use crate::brep::boolean::{self, SHARED};
use crate::brep::geom::{self, tolerance};
use crate::brep::offset::{self, Join};
use crate::brep::query::{Feature, Located};
use crate::brep::topo::Brep;
use crate::solid::EvaluatedSolid;
use crate::space::{cross, dot, norm, sub};
use std::collections::BTreeSet;

type V = [f64; 3];

/// How much narrower than the widest a ball may be and be taken for it, as a part of its width.
const NEARLY: f64 = 1e-3;

/// How many times two points found near each other are brought nearer.
const STEPS: usize = 64;

/// How finely what two solids share is sampled for where its widest ball is, as a part of their size:
/// what is found there is climbed from, so it has only to be near.
const SAMPLED: f64 = 1e-2;

/// How many times a ball is moved, or its step halved, in looking for a wider.
const CLIMBS: usize = 200;

/// How much wider than the widest ball found none is asked to be, as a part of its width.
const WIDER: f64 = 0.01;

/// How many times it is asked, each of a wider ball than the last or of more of the two's faces.
const ASKED: usize = 8;

/// What the exact solids said, in the first one's coordinates and model units.
pub(super) struct Reading {
    /// Whether the two share no material.
    pub apart: bool,
    /// How far apart they stand, below nothing where they overlap: the end nearer the surfaces is
    /// between the points of `at`, and the other what is proved.
    pub interval: Interval,
    /// A point of each, the nearest found; or, where they overlap, the middle of the largest ball
    /// found in both, twice.
    pub at: [V; 2],
}

/// Whether `a` and `b`, moved by `pose`, share material, where their facets, known to `known`,
/// could not tell; `near` the point of `a`'s facets nearest `b`'s.  `Err` says why it is undecided.
pub(super) fn read(
    a: &EvaluatedSolid,
    b: &EvaluatedSolid,
    pose: Option<crate::envelope::Motion>,
    known: Interval,
    near: V,
) -> Result<Reading, String> {
    let missing = |s: &EvaluatedSolid| format!("`{}` is not read from an exact build", s.called());
    let (xa, _) = a.exact().ok_or_else(|| missing(a))?;
    let (xb, _) = b.exact().ok_or_else(|| missing(b))?;
    let mm = xa.mm;
    if xb.mm != mm {
        return Err("the two are built to different units".into());
    }
    let into_a = a.between(b, pose);
    let stands = geom::Rigid { r: into_a.r, t: into_a.t.map(|x| x * mm) };
    let other = xb.brep.placed(&stands).map_err(|e| e.to_string())?;
    let size = xa.brep.size().max(other.size());
    let (la, lb) = (Located::new(&xa.brep, tolerance(size)), Located::new(&other, tolerance(size)));
    let model = |p: V| p.map(|x| x / mm);
    let common = boolean::common(&xa.brep, &other).map_err(|e| e.to_string())?;
    if common.faces().is_empty() {
        // no farther apart than a point of one is from the other, each brought nearer the other's
        let apart = |p: V, q: V| norm(sub(p, q));
        let mut p = foot(&la, near.map(|x| x * mm), size);
        let mut q = foot(&lb, p, size);
        for _ in 0..STEPS {
            let (x, y) = (foot(&la, q, size), foot(&lb, foot(&la, q, size), size));
            if apart(x, y) >= apart(p, q) * (1.0 - NEARLY) {
                break;
            }
            (p, q) = (x, y);
        }
        let gap = apart(p, q) / mm;
        let proved = SHARED * tolerance(size) / mm;
        return Ok(Reading {
            apart: true, interval: Interval::new(-proved, gap)?, at: [model(p), model(q)],
        });
    }
    let middles = sampled(&common, size)?;
    // (where the facets have it deepest is a place to look too)
    let start = middles.iter().copied().chain([near.map(|x| x * mm)]);
    let Some(found) = ball(start, &la, &lb, size) else {
        return Err("no ball is found in what they share".into());
    };
    if 2.0 * found.1 <= tolerance(size) {
        return Err("what they share is no thicker than it is known to".into());
    }
    let (found, most) = no_wider(found, &middles, &la, &lb, size);
    let wide = 2.0 * found.1 / mm;
    // as deep at most as is proved, or else as the facets had it
    let deepest = most.map_or(known.lower(), |w| -w / mm);
    Ok(Reading {
        apart: false,
        interval: Interval::new(deepest.min(-wide), -wide)?,
        at: [model(found.0); 2],
    })
}

/// The point of a boundary nearest `p`, which is its own where it is on the boundary.
fn foot(l: &Located, p: V, size: f64) -> V {
    l.nearest_feature(p, 2.0 * size).map_or(p, |n| n.at)
}

/// A ball in both solids: its middle and its radius.
type Ball = (V, f64);

/// Points of the boundary of what two solids share.
fn sampled(common: &Brep, size: f64) -> Result<Vec<V>, String> {
    pressed::some_points(common, SAMPLED * size, size)
}

/// The widest ball found in the two solids `la` and `lb` read: of those halfway between the feet on
/// each boundary of a point `from`, which is across what they share where it is a film, the widest,
/// climbed from.
fn ball(from: impl Iterator<Item = V>, la: &Located, lb: &Located, size: f64) -> Option<Ball> {
    let mut across: Vec<(f64, V)> = from.flat_map(|p| {
        let (width, middle) = between(p, la, lb, size);
        // (a point well inside both, where what they share is no film, is a middle itself)
        [(width, middle), (2.0 * radius(p, la, lb, size), p)]
    }).collect();
    across.sort_by(|p, q| q.0.total_cmp(&p.0));
    let mut best: Option<Ball> = None;
    for (width, middle) in across {
        // no ball between two feet is wider than they are apart: one nearly so is the widest
        if best.is_some_and(|(_, r)| r >= 0.5 * width * (1.0 - NEARLY)) {
            break;
        }
        let radius = radius(middle, la, lb, size);
        if radius > best.map_or(0.0, |b| b.1) {
            best = Some((middle, radius));
        }
    }
    best.map(|b| climbed(b, la, lb, size))
}

/// How far apart the feet of `p` on the two boundaries are, and the point halfway between them.
fn between(p: V, la: &Located, lb: &Located, size: f64) -> (f64, V) {
    let (x, y) = (foot(la, p, size), foot(lb, p, size));
    (norm(sub(x, y)), std::array::from_fn(|k| x[k].midpoint(y[k])))
}

/// How wide a ball about `p` both solids hold, by its radius: nothing or less where one does not hold
/// `p`.
fn radius(p: V, la: &Located, lb: &Located, size: f64) -> f64 {
    let inside = |l: &Located| l.signed_near(p, 2.0 * size).map_or(0.0, |d| -d);
    inside(la).min(inside(lb))
}

/// A ball no narrower than `from`, moved to where none a step off is wider: a step along what the two
/// share and one across it, each tried as it lands and put back halfway between the two boundaries,
/// for a film is left by any step longer than it is thick.
fn climbed(from: Ball, la: &Located, lb: &Located, size: f64) -> Ball {
    let (mut at, mut wide) = from;
    let mut step = size / 8.0;
    for _ in 0..CLIMBS {
        if step < NEARLY * wide {
            break;
        }
        let (x, y) = (foot(la, at, size), foot(lb, at, size));
        let n = Some(sub(y, x)).filter(|n| norm(*n) > 0.0).map_or([0.0, 0.0, 1.0], |n| {
            let l = norm(n);
            n.map(|c| c / l)
        });
        let least = (0..3).min_by(|&i, &j| n[i].abs().total_cmp(&n[j].abs())).unwrap_or(0);
        let axis: V = std::array::from_fn(|k| if k == least { 1.0 } else { 0.0 });
        let u = cross(n, axis);
        let u = u.map(|c| c / dot(u, u).sqrt());
        let mut better: Option<Ball> = None;
        for d in [u, cross(n, u), n] {
            for s in [step, -step] {
                let p: V = std::array::from_fn(|k| at[k] + s * d[k]);
                for q in [p, between(p, la, lb, size).1] {
                    let r = radius(q, la, lb, size);
                    if r > better.map_or(wide * (1.0 + 1e-6), |b| b.1) {
                        better = Some((q, r));
                    }
                }
            }
        }
        match better {
            Some(b) => (at, wide) = b,
            None => step *= 0.5,
        }
    }
    (at, wide)
}

/// **How wide a ball can be in both solids, proved** (#1967): `found`, or a wider one come upon in the
/// proving, and a width none in both is over, where one is proved.
///
/// The middle of a ball of radius `r` in both stands in each shrunk by `r`, so where the two so shrunk
/// share nothing there is none, to what an empty common is known to (`SHARED`).  **Each is shrunk from
/// some of its faces** (`offset::hollow`, the rest left open): a middle kept that another face would
/// have taken only widens what is proved.  First from those the widest balls stand nearest, and not
/// from the thin sides of a film, which no Boolean need be asked of; then, where something is left
/// and no wider ball is in it, from those that keep one from it too.
fn no_wider(mut found: Ball, middles: &[V], la: &Located, lb: &Located, size: f64)
    -> (Ball, Option<f64>) {
    let solids = [la, lb];
    let mut walls = [BTreeSet::new(), BTreeSet::new()];
    let wall = |walls: &mut [BTreeSet<usize>; 2], p: V, within: f64| {
        for (l, met) in solids.iter().zip(walls) {
            match l.nearest_feature(p, 2.0 * size).filter(|n| -n.signed < within).map(|n| n.feature) {
                Some(Feature::Face { face, .. }) => { met.insert(face); }
                Some(Feature::Edge { edge, .. }) => {
                    met.extend(l.b.uses()[edge].iter().map(|u| u.face.index()));
                }
                None => {}
            }
        }
    };
    wall(&mut walls, found.0, f64::INFINITY);
    for &p in middles {
        let (_, middle) = between(p, la, lb, size);
        if radius(middle, la, lb, size) > 0.5 * found.1 {
            wall(&mut walls, middle, f64::INFINITY);
        }
    }
    for _ in 0..ASKED {
        let wide = 2.0 * found.1 * (1.0 + WIDER) + tolerance(size);
        let shrunk = |k: usize| {
            let (b, met) = (&solids[k].b, &walls[k]);
            let open: Vec<usize> = (0..b.faces().len()).filter(|f| !met.contains(f)).collect();
            offset::hollow(b, &open, 0.5 * wide, Join::Round).ok()
        };
        let Some(left) = shrunk(0).and_then(|a| boolean::common(&a, &shrunk(1)?).ok()) else { break };
        if left.faces().is_empty() {
            return (found, Some(wide + SHARED * tolerance(size)));
        }
        let Ok(from) = sampled(&left, size) else { break };
        match ball(from.iter().copied(), la, lb, size).filter(|b| b.1 > found.1 * (1.0 + 1e-6)) {
            Some(wider) => found = wider,
            None => {
                let was = walls.clone();
                for p in from {
                    wall(&mut walls, p, 0.5 * wide);
                }
                if walls == was {
                    break;
                }
            }
        }
    }
    (found, None)
}
