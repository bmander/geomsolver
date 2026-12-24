//! **Interference across an assembly** (#539): every pair of the solids it is given, not one claim
//! at a time.  An assembly of seventy-five parts is 2,775 pairs, and nobody writes 2,775 claims or
//! knows beforehand which pair will collide, so the pairs are found here: those whose boxes meet
//! are measured as `a clear(0) b` is (`measure_pair`), piece against piece, and the rest are apart.
//!
//! **Contact is not interference.**  A bush in its eye, a journal in its shell and a head on its
//! gasket are drawn touching, on purpose, in every assembly there is, and the facets of two
//! cylinders of one radius cross.  A pair the faceting cannot decide is therefore decided by the
//! exact B-reps (`shared`): the kernel's common of the two, which has a volume where they
//! share material and none where they meet in faces.  Only what neither reading decides — an
//! exact build or a common the kernel refuses — is left undecided, and says why.

use super::{measure_pair, Nearest};
use crate::brep::{boolean, geom, props};
use crate::model::{Sketch, SolidRequirement};
use crate::solid::{self, ApproximationPolicy, EvaluatedSolid, Exact};
use std::rc::Rc;

/// The thickest film two solids share that is contact and not interference, as a part of the
/// larger one's size: what a solve leaves between two faces it was asked to put together.  A third
/// of a micrometre for a part 300 mm long, under any fit a shop states.
pub const CONTACT: f64 = 1e-6;

/// Two of the solids that share material, or that may: `a` before `b`, by index.
#[derive(Clone, Debug)]
pub struct Meeting {
    pub a: usize,
    pub b: usize,
    /// How deep the material they share is (model units): the diameter of the largest ball in it,
    /// or — read off the exact B-reps, where the faceting could not tell — its mean thickness.
    /// For an undecided pair, what the faceting measured, 0 where that was a gap.
    pub depth: f64,
    /// How far `depth` may be off.
    pub within: f64,
    /// The volume of what they share, where the exact B-reps were asked.
    pub volume: Option<f64>,
    /// The faces it is between, and where.
    pub nearest: Option<Nearest>,
}

/// What a check of every pair came to.
#[derive(Clone, Debug, Default)]
pub struct Interference {
    /// The solids checked, and those that could not be, each with why.
    pub solids: Vec<usize>,
    pub unbuilt: Vec<(usize, String)>,
    /// How many of the pairs have boxes that meet: those measured.
    pub near: usize,
    /// The pairs that share material, deepest first.
    pub overlapping: Vec<Meeting>,
    /// The pairs neither the faceting nor the exact B-reps decide, deepest first, each with why.
    pub undecided: Vec<(Meeting, String)>,
}

impl Interference {
    /// How many pairs the solids checked make.
    pub fn pairs(&self) -> usize {
        self.solids.len() * self.solids.len().saturating_sub(1) / 2
    }

    /// Whether every pair was checked and none shares material.
    pub fn clear(&self) -> bool {
        self.overlapping.is_empty() && self.undecided.is_empty() && self.unbuilt.is_empty()
    }
}

/// **Every pair of `solids` that share material**, where the drawing stands.
pub fn interference(sk: &Sketch, solids: &[usize]) -> Interference {
    if !solid::EVALUATES {
        let why = || solid::UNEVALUATED.to_string();
        return Interference {
            unbuilt: solids.iter().map(|&i| (i, why())).collect(), ..Default::default()
        };
    }
    let _holding = sk.caches.held.open();
    crate::progress::during(|| crate::progress::Work::interfere(solids.len()), || check(sk, solids))
}

fn check(sk: &Sketch, solids: &[usize]) -> Interference {
    let mut out = Interference::default();
    let mut read: Vec<Rc<EvaluatedSolid>> = Vec::new();
    for &i in solids {
        match evaluated(sk, i) {
            Ok(e) => {
                out.solids.push(i);
                read.push(e);
            }
            Err(why) => out.unbuilt.push((i, why)),
        }
    }
    let near = near(&read);
    out.near = near.len();
    let requirement = SolidRequirement::from_word(crate::constraints::SolidWord::Clear, 0.0)
        .expect("no gap is a gap");
    for (k, &(x, y)) in near.iter().enumerate() {
        crate::progress::gauge(|| format!("pair {} of {}", k + 1, near.len()));
        let (a, b) = (out.solids[x], out.solids[y]);
        let measured = measure_pair(&requirement, &read[x], &read[y], None, false);
        let (interval, nearest) = match &measured {
            Ok(e) => (e.measurement().interval(), e.nearest().cloned()),
            Err(_) => (None, None),
        };
        let meeting = |depth: f64, within: f64, volume| {
            Meeting { a, b, depth, within, volume, nearest: nearest.clone() }
        };
        match interval {
            // apart, or touching with nothing between them to be off
            Some(i) if i.lower() >= 0.0 => {}
            // or a film the solve leaves between two faces it put together, their facets exact
            Some(i) if i.lower() == i.upper() && -i.lower() <= CONTACT * size(&read[x], &read[y]) => {}
            Some(i) if i.upper() < 0.0 => {
                let (depth, within) = (-i.midpoint(), i.uncertainty());
                // decided, but how deep is mostly the faceting's: read off the exact solids, and
                // left as measured where the kernel refuses them
                let read = if within > depth / 2.0 { shared(sk, a, b) } else { Ok(None) };
                out.overlapping.push(match read {
                    Ok(Some((film, volume))) => meeting(film, 0.0, Some(volume)),
                    _ => meeting(depth, within, None),
                });
            }
            _ => {
                let (depth, within) =
                    interval.map_or((0.0, 0.0), |i| ((-i.midpoint()).max(0.0), i.uncertainty()));
                match shared(sk, a, b) {
                    Ok(None) => {}
                    Ok(Some((film, volume))) => {
                        out.overlapping.push(meeting(film, 0.0, Some(volume)));
                    }
                    Err(why) => out.undecided.push((meeting(depth, within, None), match measured {
                        Ok(_) => format!("within the faceting, and not decided exactly: {why}"),
                        Err(e) => e,
                    })),
                }
            }
        }
    }
    out.overlapping.sort_by(|p, q| q.depth.total_cmp(&p.depth));
    out.undecided.sort_by(|p, q| q.0.depth.total_cmp(&p.0.depth));
    out
}

/// Solid `i` as a claim measures it: from its exact build where the kernel makes one.
fn evaluated(sk: &Sketch, i: usize) -> Result<Rc<EvaluatedSolid>, String> {
    let policy = ApproximationPolicy::from_unit(solid::REPORT_UNIT);
    if !sk.built_solid(i, policy).is_some_and(|r| r.is_ok()) {
        crate::brep::export::supply_exact_of(sk, i);
    }
    sk.evaluated_solid(i, policy)
}

/// The larger of two solids' sizes: the diagonals of their boxes.
fn size(a: &EvaluatedSolid, b: &EvaluatedSolid) -> f64 {
    let diagonal = |e: &EvaluatedSolid| {
        let x = e.bounds();
        crate::plane::norm(std::array::from_fn(|k| x.hi[k] - x.lo[k]))
    };
    diagonal(a).max(diagonal(b))
}

/// The pairs whose boxes meet, each grown by how far its facets may stand inside the surface they
/// stand for: in the order given, found by a sweep along `x`.
fn near(read: &[Rc<EvaluatedSolid>]) -> Vec<(usize, usize)> {
    let boxes: Vec<solid::Box3> = read.iter().map(|e| e.world_bounds().grown(e.sagitta())).collect();
    let mut order: Vec<usize> = (0..boxes.len()).filter(|&i| !read[i].boundary().is_empty()).collect();
    order.sort_by(|&p, &q| boxes[p].lo[0].total_cmp(&boxes[q].lo[0]).then(p.cmp(&q)));
    let mut pairs = Vec::new();
    for (k, &p) in order.iter().enumerate() {
        for &q in order[k + 1..].iter().take_while(|&&q| boxes[q].lo[0] <= boxes[p].hi[0]) {
            if boxes[p].overlaps(&boxes[q]) {
                pairs.push((p.min(q), p.max(q)));
            }
        }
    }
    pairs.sort_unstable();
    pairs
}

/// **What two solids share, by their exact B-reps**: the mean thickness and the volume of the
/// kernel's common of them (model units), or `None` where they share nothing thicker than contact
/// (`CONTACT`).  Refused where either is not built exactly, or the kernel refuses the common.
fn shared(sk: &Sketch, a: usize, b: usize) -> Result<Option<(f64, f64)>, String> {
    let (a, b) = (exact(sk, a)?, exact(sk, b)?);
    // each about its own origin, in millimetres: `b` moved to stand about `a`'s
    let t = std::array::from_fn(|k| (b.origin[k] - a.origin[k]) * a.mm);
    let moved = b.brep.moved(&geom::Rigid { t, ..geom::Rigid::identity() });
    let common = boolean::combined(&a.brep, &moved, boolean::Op::Common, 0.0)
        .map_err(|e| e.to_string())?;
    if common.faces().is_empty() {
        return Ok(None);
    }
    let (volume, area) = (props::volume(&common),
        common.faces().iter().map(|f| props::area(&common, f)).sum::<f64>());
    // a film's boundary is its two sides, so its thickness is its volume over half its area
    let film = 2.0 * volume / area;
    if !film.is_finite() {
        return Err("what they share could not be measured".into());
    }
    let size = a.brep.size().max(b.brep.size());
    Ok((film > CONTACT * size).then(|| (film / a.mm, volume / a.mm.powi(3))))
}

/// Solid `i`'s exact B-rep: the one supplied for a swept body, else the drawing's own build.
fn exact(sk: &Sketch, i: usize) -> Result<Rc<Exact>, String> {
    match sk.supplied_exact_solid(i) {
        Some(x) if sk.is_swept(i) => Ok(x),
        _ => sk.exact_solid(i),
    }
}
