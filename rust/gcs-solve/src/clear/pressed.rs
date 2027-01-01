//! **A clearance below none** ([0.299], #539): `claim bush clear(-0.03mm) eye` says what
//! `clear(d)` does of any `d` — every point of the first solid stands at least `d` from the second,
//! the distance negative inside it — so the two may share material, and no point of the first is
//! deeper in the second than `-d`.  A press fit, a thread drawn at its major diameter.
//!
//! **Of the first in the second**, and the other way round may differ: a thin pin through a thick
//! plate has points deep in the plate, and no point of the plate is deep in the pin.
//!
//! **Decided by the exact B-reps**, a press being finer than any faceting.  A point of the first
//! found deeper than that refutes it.  It holds where the first shares nothing with the second
//! **shrunk by that much**, which is the points of it deeper still.  Where the kernel refuses the
//! common or the shrinking, it is undecided, and says why.

use super::assembly::{common, Common, CONTACT};
use super::{measure_pair, GeometricEvidence, Interval, Measurement, Nearest, Predicate};
use crate::brep::topo::Brep;
use crate::brep::{mesh, offset, query};
use crate::model::{Sketch, SolidRequirement};
use crate::solid::EvaluatedSolid;

/// How finely what the two share is sampled for its deepest point, as a part of the depth allowed,
/// and how coarse its facets' turn may be.
const SAG: f64 = 0.1;
const TURN: f64 = 0.3;
/// How many of the deepest of a mesh's own points are brought onto the exact surface and read there.
const TRIED: usize = 16;

/// Whether every point of `a` stands at least `gap` (below none) from `b`, the two evaluated `ea`
/// and `eb`.
pub(super) fn evidence(
    sk: &Sketch,
    requirement: &SolidRequirement,
    gap: f64,
    (a, ea): (usize, &EvaluatedSolid),
    (b, eb): (usize, &EvaluatedSolid),
) -> Result<GeometricEvidence, String> {
    // its verdict is its predicate alone, the slack of a contact taken where the depth is read
    let said = |predicate, measurement, nearest| GeometricEvidence {
        requirement: requirement.clone(), predicate, measurement, nearest, slack: 0.0, finer: None,
        exact: true,
    };
    let apart = SolidRequirement::Clear { gap: crate::model::Length::new(0.0)? };
    let faceted = measure_pair(&apart, ea, eb, None, false)?;
    let undecided = |why: String| {
        Ok(said(Predicate::Unresolved(why), faceted.measurement.clone(), faceted.nearest.clone()))
    };
    let Some(measured) = faceted.measurement.interval() else {
        return undecided("one of the two has no material to measure".into());
    };
    // apart, past what the facets may be off
    if measured.lower() >= 0.0 {
        return Ok(said(Predicate::Satisfied, faceted.measurement, faceted.nearest));
    }
    let shared = match common(sk, a, b) {
        Ok(Some(shared)) => shared,
        // meeting in faces, and sharing nothing thicker than contact
        Ok(None) => {
            let none = Measurement::Bounded(Interval::new(0.0, 0.0)?);
            return Ok(said(Predicate::Satisfied, none, faceted.nearest));
        }
        Err(why) => return undecided(why),
    };
    let (mm, size) = (shared.a.mm, shared.size);
    let allowed = -gap * mm;
    let within = query::Located::new(&shared.b, 1e-9 * size.max(1.0));
    let deepest = |piece: &Brep| deepest(piece, &within, SAG * allowed, size);
    // no point of `b` is deeper in it than half its least width
    let most = eb.bounds();
    let most = (0..3).map(|k| (most.hi[k] - most.lo[k]) * 0.5).fold(f64::INFINITY, f64::min) * mm;
    let slack = CONTACT * size;
    let (mut at, mut depth) = match deepest(&shared.brep) {
        Ok(found) => found,
        Err(why) => return undecided(why),
    };
    // a point deeper than is allowed is found, or, where none was, there is none: `a` shares
    // nothing with what of `b` is deeper
    let (predicate, bound) = if depth > allowed + slack {
        (Predicate::Refuted, most.max(depth))
    } else if most <= allowed {
        (Predicate::Satisfied, most.max(depth))
    } else {
        let deeper = offset::shrunk(&shared.b, allowed, offset::Join::Round)
            .map_err(|e| e.to_string())
            .and_then(|inner| Common::of(&shared.a.brep, &inner, size));
        match deeper {
            Ok(None) => (Predicate::Satisfied, allowed.max(depth)),
            Ok(Some(more)) => {
                (at, depth) = match deepest(&more.brep) {
                    Ok(found) if found.1 > depth => found,
                    _ => (at, depth),
                };
                (Predicate::Refuted, most.max(depth))
            }
            Err(why) => return undecided(format!("not decided exactly: {why}")),
        }
    };
    let world = std::array::from_fn(|k| at[k] / mm + shared.a.origin[k]);
    let nearest = faceted.nearest.map(|n| Nearest { at_a: world, at_b: world, deepest: true, ..n });
    let interval = Interval::new(-bound / mm, -depth.max(0.0) / mm)?;
    Ok(said(predicate, Measurement::Bounded(interval), nearest))
}

/// Points of a mesh of `piece` to a sag of `sag`, or as near that as a solid of size `size` is worth.
pub(super) fn points(piece: &Brep, sag: f64, size: f64) -> Result<Vec<[f64; 3]>, String> {
    let m = mesh::mesh(piece, sag.clamp(1e-5 * size, 1e-2 * size), TURN)
        .map_err(|e| e.to_string())?;
    Ok(spread(&m))
}

/// `points`, those of the faces of `piece` that mesh where not all of them do: a film's side is a
/// strip as thin as the film, and one too thin to part into facets takes nothing from what the others
/// say.  `Err` where none does.  For who reads what it finds of each point, and not of the whole.
pub(super) fn some_points(piece: &Brep, sag: f64, size: f64) -> Result<Vec<[f64; 3]>, String> {
    points(piece, sag, size).or_else(|why| {
        let bar = sag.clamp(1e-5 * size, 1e-2 * size);
        let found: Vec<[f64; 3]> = (0..piece.faces().len())
            .filter_map(|k| mesh::mesh_faces(piece, bar, TURN, &|i| i == k).ok())
            .flat_map(|m| spread(&m)).collect();
        if found.is_empty() { Err(why) } else { Ok(found) }
    })
}

/// A mesh's corners, its facets' middles and their sides'.
fn spread(m: &mesh::Mesh) -> Vec<[f64; 3]> {
    // a film's corners are all on its rim, where it is no depth: its facets' middles, and
    // their sides', are read too
    let mean = |of: &[u32]| std::array::from_fn(|k| {
        of.iter().map(|&i| m.pts[i as usize][k]).sum::<f64>() / of.len() as f64
    });
    m.pts.iter().copied().chain(m.tris.iter().flat_map(|&[a, b, c]| {
        [mean(&[a, b, c]), mean(&[a, b]), mean(&[b, c]), mean(&[c, a])]
    })).collect()
}

/// The deepest point found of the boundary of `piece` in the solid `within` reads, and how deep: a
/// mesh's points of it (`points`), the deepest of them brought onto the exact surface.
fn deepest(piece: &Brep, within: &query::Located, sag: f64, size: f64)
    -> Result<([f64; 3], f64), String> {
    let depth = |p: [f64; 3]| Some((p, -within.signed_near(p, 2.0 * size)?));
    let mut found: Vec<([f64; 3], f64)> =
        points(piece, sag, size)?.into_iter().filter_map(depth).collect();
    found.sort_by(|p, q| q.1.total_cmp(&p.1));
    // a facet's middle is off the surface by its sag: its foot is a point of the solid
    let on = query::Located::new(piece, 1e-9 * size.max(1.0));
    found.iter().take(TRIED)
        .filter_map(|&(p, _)| depth(on.nearest_feature(p, 2.0 * size)?.at))
        .max_by(|p, q| p.1.total_cmp(&q.1))
        .ok_or_else(|| "what they share has no point to measure".to_string())
}

/// **Whether `a` and `b` share no more where the drawing stands than it claims they may**: `None`
/// where it claims no clearance below none of the two, either way round, else whether one that it
/// does holds here, or why that is not decided.
pub(super) fn claimed(sk: &Sketch, (a, ea): (usize, &EvaluatedSolid),
                      (b, eb): (usize, &EvaluatedSolid)) -> Option<Result<bool, String>> {
    let mut came = None;
    for c in &sk.solid_claims {
        let Some(gap) = c.requirement.pressed() else { continue };
        let (first, second) = (c.a as usize, c.b as usize);
        let found = if (first, second) == (a, b) {
            evidence(sk, &c.requirement, gap, (a, ea), (b, eb))
        } else if (first, second) == (b, a) {
            evidence(sk, &c.requirement, gap, (b, eb), (a, ea))
        } else {
            continue;
        };
        let read = found.and_then(|e| match (e.holds(), e.predicate()) {
            (Some(held), _) => Ok(held),
            (None, Predicate::Unresolved(why)) => Err(why.clone()),
            (None, _) => Err("within geometric uncertainty".into()),
        });
        match read {
            Ok(true) => return Some(read),
            // one undecided may yet allow it, whatever another refutes
            Err(_) => came = Some(read),
            Ok(false) => came = came.or(Some(read)),
        }
    }
    came
}
