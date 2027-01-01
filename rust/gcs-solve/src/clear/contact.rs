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
//! - A common refused, or one in which no such ball is found, decides nothing.

use super::{pressed, Interval};
use crate::brep::boolean::{self, SHARED};
use crate::brep::geom::{self, tolerance};
use crate::brep::query::Located;
use crate::brep::topo::Brep;
use crate::solid::EvaluatedSolid;

type V = [f64; 3];

/// How much narrower than the widest a ball may be and be taken for it, as a part of its width.
const NEARLY: f64 = 1e-3;

/// How many times two points found near each other are brought nearer.
const STEPS: usize = 64;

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
        let apart = |p: V, q: V| crate::space::norm(crate::space::sub(p, q));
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
    let Some((middle, radius)) = ball(&common, &la, &lb, size)? else {
        return Err("no ball is found in what they share".into());
    };
    let wide = 2.0 * radius;
    if wide <= tolerance(size) {
        return Err("what they share is no thicker than it is known to".into());
    }
    let wide = wide / mm;
    Ok(Reading {
        apart: false,
        interval: Interval::new(known.lower().min(-wide), -wide)?,
        at: [model(middle); 2],
    })
}

/// The point of a boundary nearest `p`, which is its own where it is on the boundary.
fn foot(l: &Located, p: V, size: f64) -> V {
    l.nearest_feature(p, 2.0 * size).map_or(p, |n| n.at)
}

/// The widest ball found in the two solids `la` and `lb` read: of those halfway between the feet on
/// each boundary of a point of what they share, `common`, which is across it where it is a film.
fn ball(common: &Brep, la: &Located, lb: &Located, size: f64) -> Result<Option<(V, f64)>, String> {
    let mut across: Vec<(f64, V)> = pressed::some_points(common, 0.0, size)?.into_iter().map(|p| {
        let (x, y) = (foot(la, p, size), foot(lb, p, size));
        (crate::space::norm(crate::space::sub(x, y)), std::array::from_fn(|k| x[k].midpoint(y[k])))
    }).collect();
    across.sort_by(|p, q| q.0.total_cmp(&p.0));
    let mut best: Option<(V, f64)> = None;
    for (width, middle) in across {
        // no ball between two feet is wider than they are apart: one nearly so is the widest
        if best.is_some_and(|(_, r)| r >= 0.5 * width * (1.0 - NEARLY)) {
            break;
        }
        let inside = |l: &Located| l.signed_near(middle, 2.0 * size).map_or(0.0, |d| -d);
        let radius = inside(la).min(inside(lb));
        if radius > best.map_or(0.0, |b| b.1) {
            best = Some((middle, radius));
        }
    }
    Ok(best)
}
