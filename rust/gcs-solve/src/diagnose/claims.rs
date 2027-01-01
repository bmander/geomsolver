//! **Claims judged (Solvent §9.7)**, against the drawing the rest of the document made.
//!
//! A claim is no equation, so nothing else the diagnosis reads has seen one: the system, the
//! matching, the ranks and every set are exactly what they would be with the claims deleted —
//! which is the contract, since a claim states only that deleting it changes nothing.  Judging one
//! takes a second compile that *does* carry its rows (`System::with_claims`), read three ways: its
//! residual (does it hold?), and the rank of the other rows with and without it (does the drawing
//! already say it, or would enforcing it have taken a freedom?).  All of it is behind the
//! emptiness test, so a document with no claim in it pays nothing.
//!
//! It is asked of `sys` — the system already compiled, already warm — through
//! `conditioned_with`, and never of a second `System` built over the claims.  A compile is what
//! invalidates the remembered trace poses (it calls `locus::forget`, since only a recompile can
//! put another contact at a given address), so a second system beside a live one throws that
//! one's poses away and every contact re-walks its march from the home: on `peaucellier`, a
//! traced document that ends on a claim, 834 µs a diagnosis against 45 µs for the whole of the
//! rest of it.  The residual is `Constraint::error`, which needs no system at all.

use super::*;

/// Every claim's verdict, plain claims first and then each `claim { … }` block's rows filed
/// under its one verdict.
#[derive(Default)]
pub(super) struct Claims {
    pub theorem: Vec<u32>,
    pub violated: Vec<u32>,
    pub consuming: Vec<u32>,
    /// Those of a curve's points, each as it came to, filed above too where it is told.
    pub along: Vec<crate::solve::ranged::proved::Judged>,
    /// Those along a parameter, `claim over t { … }`, each as it was read, one broken filed above.
    pub over: Vec<crate::limits::Limited>,
}

/// Whether a claim's row holds (§9.7): the rule `violated_constraints` states against a compiled
/// system, in the units the row carries — the residual over its own size to its kernel's power
/// (`Sizes`, #492), no larger than `extent`, never a NaN.  `x` is the drawing's numbers, read
/// once by the caller for every claim it asks of.
pub(super) fn claim_holds(
    sk: &Sketch,
    x: &[f64],
    c: &Constraint,
    tol: f64,
    extent: f64,
    sizes: &Sizes,
) -> bool {
    let e = c.error(sk);
    let size = sizes.size(x, c.params(sk).into_iter().map(|p| p as usize), extent);
    !e.is_nan() && e <= tol * size.dpowi(c.kernel_in(sk).degree as i32)
}

/// Judge every claim of `sk` at the pose `sys` was compiled for.  `numeric` is whether ranks are
/// read at all (the diagnosis's own gate): past it a claim that holds is reported a theorem.
/// None is judged on a pose no solve settled at (`settled` false), which may not even satisfy
/// the claim's premises (#449).
pub(super) fn judge(
    sk: &mut Sketch,
    sys: &mut System,
    tol: f64,
    numeric: bool,
    settled: bool,
) -> Claims {
    let mut out = Claims::default();
    if !settled {
        return out;
    }
    plain(sk, sys, tol, numeric, &mut out);
    bounded(sk, sys, numeric, &mut out);
    blocks(sk, sys, tol, numeric, &mut out);
    along(sk, &mut out);
    out.over = crate::limits::claimed(sk);
    out.violated.extend(out.over.iter().filter(|l| l.places.is_ok() && !l.holds()).map(|l| l.id));
    out
}

/// How much of a move along a freedom a bound's reading may show and still be the drawing's: well
/// over the rounding of a reading over the step it is moved.
const STILL: f64 = 1e-4;
/// How many times shorter the step a crease is read over again is.
const FINER: f64 = 8.0;

/// The bounds claimed (`claim a distance(<= 40mm) b`), each held or not by the rule a stated one is
/// (`solve::claim_reading`).  A bound adds no rank, so what tells one the drawing says from one only
/// its pose keeps is whether the number it reads is the drawing's: **a theorem where no freedom
/// moves it**, and else consuming.
fn bounded(sk: &Sketch, sys: &mut System, numeric: bool, out: &mut Claims) {
    let tol = crate::solve::bound_tol(sk);
    let held: Vec<&Constraint> = sk.constraints.iter().filter(|c| {
        c.claim && c.bound.is_some() && c.witness.is_none()
            && c.ranged.is_none() && c.over.is_none()
    }).filter(|c| {
        // one nothing can be read of holds of nothing
        let holds = crate::solve::claim_reading(sk, c, tol).is_some_and(|r| r.holds);
        if !holds {
            out.violated.push(c.id);
        }
        holds
    }).collect();
    let moves = match numeric && !held.is_empty() {
        true => moving(sk, sys, &held),
        false => vec![false; held.len()],
    };
    for (c, moves) in held.iter().zip(moves) {
        if moves { &mut out.consuming } else { &mut out.theorem }.push(c.id);
    }
}

/// Whether some freedom of the drawing moves how far what each of `claims` reads stands from its
/// edges: its slope along each, and its crease, which a distance of nothing has where its slope is
/// none.  A step straight on leaves the curve of the drawing's solutions, by its square over the
/// size of what turns: a bend that falls away with the step is that curve's, and a crease does not.
/// An edge may read an unknown of the drawing, and move as the reading does or by itself.
fn moving(sk: &Sketch, sys: &mut System, claims: &[&Constraint]) -> Vec<bool> {
    let z = sys.z0(sk);
    let ways = crate::limits::ways(sys, &z);
    if ways.cols == 0 {
        return vec![false; claims.len()];
    }
    // one read by a search is asked of no freedom: it holds where it was found
    let mut out: Vec<bool> = claims.iter().map(|c| c.kind.searched()).collect();
    let size = sk.extent().max(f64::MIN_POSITIVE);
    let h = 1e-6 * size;
    let read = |sk: &Sketch| -> Vec<[f64; 2]> {
        claims.iter().map(|c| {
            if c.kind.searched() {
                return [0.0; 2];
            }
            let at = c.reading(sk).unwrap_or(f64::NAN);
            // the unknown's where the drawing is moved to, which the bound's own number is not told
            let edge = c.free.map_or(0.0, |f| f.m * sk.params[f.param as usize].value + f.c);
            [at - edge, if c.bound.is_some_and(|b| b.hi.is_some()) { at } else { 0.0 }]
        }).collect()
    };
    let unit: Vec<f64> = claims.iter().map(|c| match c.kind.dimension_kind() {
        crate::constraints::SpecKind::Length => 1.0,
        _ => size,
    }).collect();
    // not read there is not still
    let still = |v: f64| v <= STILL;
    let here = read(sk);
    let mut moved = sk.clone();
    for j in 0..ways.cols {
        if out.iter().all(|&moves| moves) {
            break;
        }
        let mut put = |s: f64| {
            let to: Vec<f64> = z.iter().enumerate().map(|(i, x)| x + s * ways.at(i, j)).collect();
            moved.set_x(&sys.full_x(&to));
            let _ = crate::expr::evaluate(&mut moved);
            read(&moved)
        };
        // the slope and the bend of each claim's two readings
        let mut bent = |h: f64| -> Vec<[[f64; 2]; 2]> {
            let (ahead, back) = (put(h), put(-h));
            (0..claims.len()).map(|k| [0, 1].map(|e| {
                let (a, b, o) = (ahead[k][e], back[k][e], here[k][e]);
                [a - b, a + b - 2.0 * o].map(|v| unit[k] * v.abs() / (2.0 * h))
            })).collect()
        };
        let found = bent(h);
        let finer = found.iter().flatten().any(|r| !still(r[1])).then(|| bent(h / FINER));
        for (k, moves) in out.iter_mut().enumerate() {
            *moves |= (0..2).any(|e| {
                let [slope, bend] = found[k][e];
                let creased = finer.as_ref().map(|f| f[k][e][1])
                    .is_some_and(|fine| !still(fine) && !(fine < 0.5 * bend));
                !still(slope) || creased
            });
        }
    }
    out
}

/// The claims of every point of a curve, or of some (#1669): a bound adds no rank, so one that is
/// proved is a theorem, and one that is not told is in no list but its own.
fn along(sk: &Sketch, out: &mut Claims) {
    use crate::solve::ranged::proved::{self, Outcome};
    out.along = proved::judge(sk);
    for j in &out.along {
        match j.outcome {
            Outcome::Holds => out.theorem.push(j.id),
            Outcome::Broken => out.violated.push(j.id),
            Outcome::Open(_) => {}
        }
    }
}

/// The claims stated one at a time.  A claim with witnesses of its own is judged by its block
/// (`blocks`), and a bound by what it reads (`bounded`), of a curve's points by the curve
/// (`along`).
fn plain(sk: &Sketch, sys: &mut System, tol: f64, numeric: bool, out: &mut Claims) {
    let claims: Vec<&Constraint> =
        sk.constraints.iter()
            .filter(|c| c.claim && c.witness.is_none() && c.bound.is_none()).collect();
    if claims.is_empty() {
        return;
    }
    // "does it hold?" is the same rule `violated_constraints` states against a compiled
    // system, in the units the row carries: the residual over its own size^degree
    let (extent, sizes, x) = (sk.extent(), Sizes::of(sk), sk.get_x());
    let held: BTreeSet<u32> = claims
        .iter()
        .filter(|c| claim_holds(sk, &x, c, tol, extent, &sizes))
        .map(|c| c.id)
        .collect();
    // The rank question is the numeric cross-check's kind of question, and is gated the same
    // way; past the limit a claim that holds is reported a theorem, under the same
    // `numeric_skipped` flag the rest of the numeric reading carries.  Judged against the
    // claim-free base rather than through `removable_constraints`, which measures each row
    // against every other row there is: §9.7 asks what the *rest of the document* implies,
    // so a claim two other claims imply is still consuming.
    // no `n_res` test: a base with no rows at all is a real case (a lone grounded point), and
    // a claim over it is exactly the one that adds rank
    let judged = (numeric && sys.n_free > 0).then(|| {
        let z = sys.z0(sk);
        let (jc, row_c) = sys.conditioned_with(sk, &z, &claims);
        let claimed: BTreeSet<u32> = claims.iter().map(|c| c.id).collect();
        let base: Vec<usize> =
            (0..jc.rows()).filter(|&r| !claimed.contains(&row_c[r])).collect();
        let rank = jc.select_rows(&base).rank_rrqr(RANK_TOL);
        (jc, row_c, base, rank)
    });
    // One rank over every row answers the whole question when the answer is "none of them" —
    // which is the case a claim is written for.  Only when the claims together do add rank
    // does it cost a factorisation each to say which.
    let any_adds = judged
        .as_ref()
        .is_some_and(|(jc, _, _, rank)| jc.rank_rrqr(RANK_TOL) > *rank);
    let mut rows: Vec<usize> = Vec::new();
    for c in &claims {
        if !held.contains(&c.id) {
            out.violated.push(c.id);
            continue;
        }
        let consuming = any_adds
            && judged.as_ref().is_some_and(|(jc, row_c, base, rank)| {
                rows.clear();
                rows.extend_from_slice(base);
                rows.extend((0..jc.rows()).filter(|&r| row_c[r] == c.id));
                jc.select_rows(&rows).rank_rrqr(RANK_TOL) > *rank
            });
        if consuming {
            out.consuming.push(c.id);
        } else {
            out.theorem.push(c.id);
        }
    }
}

/// A `claim { … }` block (#460): its witnesses solved after the drawing, the drawing held, and
/// the block judged as one claim — every statement of it filed under the one verdict.
fn blocks(sk: &mut Sketch, sys: &mut System, tol: f64, numeric: bool, out: &mut Claims) {
    let blocks = witnessed::blocks(sk);
    if blocks.is_empty() {
        return;
    }
    // read once for every block: the drawing's extent before any witness moves, and its own
    // rank, which no block's solve changes (a witness is no column of `sys`)
    let extent = sk.extent();
    let rank = numeric.then(|| match sys.n_free {
        0 => 0,
        _ => {
            let z = sys.z0(sk);
            sys.conditioned(&z).rank_rrqr(RANK_TOL)
        }
    });
    for (w, rows) in blocks {
        let into = match witnessed::judge(sk, sys, w, tol, extent, rank) {
            witnessed::Verdict::Theorem => &mut out.theorem,
            witnessed::Verdict::Violated => &mut out.violated,
            witnessed::Verdict::Consuming => &mut out.consuming,
        };
        into.extend(rows);
    }
}
