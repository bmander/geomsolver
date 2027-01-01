//! **A set offset more than once** (§6.21, #1920).  `S` grown by `a` is the points within `a` of it, and
//! shrunk by `a` what is left of it more than `a` from what is outside it.  Two offsets of it are one, by
//! their sum, only sometimes:
//!
//! * **the same way, always**: a point within `a + b` of a set is within `b` of a point within `a` of it,
//!   on the straight line to the set; and shrinking is growing what is outside;
//! * **there and back again, always**: `S` grown by `a`, shrunk by no more than `a` and grown by at least
//!   as much again is `S` grown by the sum (growing after shrinking after growing by one distance is
//!   growing by it once), and the other way about;
//! * **grown and then shrunk, where `S` is convex**: the sum of `S` and a ball is taken apart by the ball
//!   again, `(S ⊕ aB) ⊖ aB = S`, and `S` offset either way is convex still, so wherever this comes
//!   among its offsets;
//! * **shrunk and then grown, where what is outside `S` is convex**: the same, said of what is outside.
//!
//! What is left is a set shrunk and then grown, rounded wherever the ball does not reach into it — never
//! the set shrunk by the difference, whose corners are sharp — or a set neither convex nor all but a
//! convex one, grown and then shrunk, filleted at its hollows.  A convex set shrunk away to nothing stays
//! nothing, however it is grown after.  A cone's is built, the cone it is shrunk to being a cone
//! (`general::measure_at`); any other is refused by name (`RegionTerm::not_one`).
use crate::model::{RegionShape, RegionTerm, Sketch, OffsetBy, Target, TermNumber};
use std::f64::consts::{FRAC_PI_2, PI};

/// What is known of a set or of what is outside it: which holds the segment between any two of its
/// points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bulk {
    /// The set.
    Convex,
    /// What is outside it.
    Hollow,
    /// Both: a half-space.
    Flat,
    /// Neither, or not known.
    Neither,
}

/// Lengths this near each other, for the largest they are read beside, are the same one.
const SAME: f64 = 1e-9;

/// The offsets of a set that `totals` are the running sums of, from nothing, as few as they are known to
/// be (the module's rule): none where they come to the set itself, one where they are their sum, and two
/// the other way about from what `bulk` joins — one of a convex set shrunk and then grown.
pub fn moves(totals: &[f64], bulk: Bulk) -> Vec<f64> {
    let slack = SAME * totals.iter().fold(0.0f64, |m, t| m.max(t.abs()));
    let mut at = 0.0;
    let mut out: Vec<f64> = totals.iter().map(|&t| { let by = t - at; at = t; by }).collect();
    loop {
        out.retain(|m| m.abs() > slack);
        let same = |k: &usize| out[*k] * out[k + 1] > 0.0 || bulk == Bulk::Flat;
        // a dip no deeper than what is grown either side of it
        let dip = |k: &usize| out[*k].abs() <= out[k - 1].abs().min(out[k + 1].abs()) + slack;
        // grown and then shrunk, of a set as convex as it was however it has been offset
        let joined = |k: &usize| match bulk {
            Bulk::Convex => out[*k] > 0.0,
            Bulk::Hollow => out[*k] < 0.0,
            _ => false,
        };
        let pairs = || 0..out.len().saturating_sub(1);
        if let Some(k) = pairs().find(same).or_else(|| pairs().find(joined)) {
            out[k] += out.remove(k + 1);
        } else if let Some(k) = (1..out.len().saturating_sub(1)).find(dip) {
            out[k - 1] += out[k] + out[k + 1];
            out.drain(k..k + 2);
        } else {
            return out;
        }
    }
}

/// The first of the two offsets, and no more, that a set offset by each of `totals`' steps in turn, the
/// running totals of them, is known to come to — nothing where it is one: by the numbers where all are
/// stated, else by which way each goes, an unknown taken for more than nothing, as the length it is.
/// `None` where it is not known.
pub fn first(totals: &[TermNumber], bulk: Bulk) -> Option<TermNumber> {
    let nothing = TermNumber::stated(0.0);
    if let Some(stated) = totals.iter().map(|n| n.free.is_none().then_some(n.c)).collect::<Option<Vec<f64>>>() {
        return match moves(&stated, bulk)[..] {
            [] | [_] => Some(nothing),
            [first, _] => Some(TermNumber::stated(first)),
            _ => None,
        };
    }
    // each run of one way, by its way and where it ends
    let mut at = &nothing;
    let mut runs: Vec<(bool, &TermNumber)> = Vec::new();
    for t in totals {
        let (a, b) = (at.free.as_ref(), t.free.as_ref());
        if a.zip(b).is_some_and(|(a, b)| a.0 != b.0) {
            return None;
        }
        let (c, m) = (t.c - at.c, b.map_or(0.0, |f| f.1) - a.map_or(0.0, |f| f.1));
        if c * m < 0.0 {
            return None;
        }
        at = t;
        if c + m != 0.0 {
            let grows = c + m > 0.0;
            match runs.last_mut().filter(|r| r.0 == grows) {
                Some(run) => run.1 = t,
                None => runs.push((grows, t)),
            }
        }
    }
    match (&runs[..], bulk) {
        ([] | [_], _) | (_, Bulk::Flat) => Some(nothing),
        ([(grows, _), _], Bulk::Convex) if *grows => Some(nothing),
        ([(grows, _), _], Bulk::Hollow) if !*grows => Some(nothing),
        ([(_, end), _], Bulk::Convex | Bulk::Hollow) => Some((*end).clone()),
        _ => None,
    }
}

/// `first` of `t`'s own numbers, whatever the unknowns they read come to: nothing for a ball or a cylinder
/// none stated shrinks to nothing, a half-space, or a term of one offset; `None` for what is known to be no
/// two.
pub fn known_first(t: &RegionTerm) -> Option<TermNumber> {
    let nothing = TermNumber::stated(0.0);
    match (&t.shape, &t.grow) {
        _ if t.through.is_empty() => Some(nothing),
        (RegionShape::Ball { .. } | RegionShape::Cylinder { .. }, _) =>
            t.through.iter().all(|n| n.free.is_some() || n.c > 0.0).then_some(nothing),
        (RegionShape::Cone { .. }, Some(g)) if t.lo.free.is_none() =>
            first(&[&t.through[..], std::slice::from_ref(g)].concat(), cone(t.lo.c)?),
        (RegionShape::Cone { .. }, Some(g)) =>
            first(&[&t.through[..], std::slice::from_ref(g)].concat(), Bulk::Neither),
        _ => None,
    }
}

/// How a cone opening `half` off its axis lies: convex narrower than square, all but the one the other way
/// wider, and a half-space square.  `None` for one of no width, or all of space but one.
pub fn cone(half: f64) -> Option<Bulk> {
    if !(half > 0.0 && half < PI) {
        None
    } else if (half - FRAC_PI_2).abs() <= SAME {
        Some(Bulk::Flat)
    } else {
        Some(if half < FRAC_PI_2 { Bulk::Convex } else { Bulk::Hollow })
    }
}

/// Why a set called `name` offset one way and then back is refused.
pub fn not_one(name: &str) -> String {
    let of = if name.is_empty() { "a set".to_string() } else { format!("`{name}`") };
    format!("{of} is offset one way and then back: the two are one offset, by their difference, only of a \
        convex set grown and then shrunk, or of one whose outside is convex shrunk and then grown, and \
        what they leave of any other is not built yet")
}

/// `t` with the offsets it was `through`, kept only as far as they may matter: a half-space's never do, a
/// ball's or a cylinder's (its own radius the first of them) where it may be shrunk to nothing, and any
/// other's where, every number stated, they are not known to be one.
pub fn taken(mut t: RegionTerm, mut through: Vec<TermNumber>) -> RegionTerm {
    let stated = |ns: &[TermNumber]| ns.iter().map(|n| n.free.is_none().then_some(n.c)).collect::<Option<Vec<f64>>>();
    let last = match (&t.shape, &t.grow) {
        (RegionShape::Cone { .. }, Some(g)) => g.clone(),
        _ => t.lo.clone(),
    };
    let one = |bulk| {
        let totals = stated(&through).zip(stated(std::slice::from_ref(&last)));
        totals.is_some_and(|(mut all, end)| { all.extend(end); moves(&all, bulk).len() <= 1 })
    };
    match &t.shape {
        RegionShape::Plane { .. } => through.clear(),
        RegionShape::Ball { .. } | RegionShape::Cylinder { .. } => {
            let size = through.iter().fold(last.c.abs(), |m, n| m.max(n.c.abs()));
            through = through.into_iter().skip(1).filter(|n| n.free.is_some() || n.c <= SAME * size).collect();
        }
        RegionShape::Cone { .. } if t.lo.free.is_none() => {
            if cone(t.lo.c).is_some_and(one) { through.clear() }
        }
        _ => if one(Bulk::Neither) { through.clear() },
    }
    t.through = through;
    t
}

/// `t`'s numbers (`RegionTerm::stood`), `lo` and `grow` read and the offsets it was taken through beside.
pub(crate) fn stood(sk: &Sketch, t: &RegionTerm, lo: f64, grow: f64) -> Result<OffsetBy, String> {
    let mut totals = t.through.iter().map(|n| n.value(sk)).collect::<Result<Vec<f64>, String>>()?;
    let one = OffsetBy { lo, first: 0.0, grow };
    match &t.shape {
        RegionShape::Cone { .. } => {
            totals.push(grow);
            let bulk = cone(lo).ok_or_else(|| format!("`{}`: a cone of no width, which has no offset", t.name))?;
            match moves(&totals, bulk)[..] {
                [] => Ok(OffsetBy { grow: 0.0, ..one }),
                [_] => Ok(one),
                [first, grow] => Ok(OffsetBy { lo, first, grow }),
                _ => Err(t.not_one()),
            }
        }
        RegionShape::Plane { .. } => Ok(one),
        // within a distance of a point or a line: what is once shrunk to nothing stays nothing, said as a
        // number no distance is under
        RegionShape::Ball { .. } | RegionShape::Cylinder { .. } => {
            totals.push(lo);
            let slack = SAME * totals.iter().fold(0.0f64, |m, t| m.max(t.abs()));
            let least = totals.iter().fold(f64::INFINITY, |m, t| m.min(*t));
            match least > slack {
                true => Ok(one),
                false if t.hi.is_some() => Err(format!("`{}` is of a set shrunk away to nothing", t.name)),
                false => Ok(OffsetBy { lo: least.min(0.0), ..one }),
            }
        }
        shape => {
            totals.push(lo);
            // (a distance from a set is never less than nothing, so says nothing of the set shrunk)
            let shrunk = matches!(shape, RegionShape::Measured { .. }) && lo < 0.0;
            match moves(&totals, bulk(sk, shape)?).len() {
                0 | 1 if !shrunk => Ok(one),
                _ => Err(t.not_one()),
            }
        }
    }
}

/// What is known of the set `shape` bounds at nothing: of a body's faces read as a set, or as what a
/// distance is measured from, what the body shows (`BodyFaces::is_convex`).
fn bulk(sk: &Sketch, shape: &RegionShape) -> Result<Bulk, String> {
    use crate::solid::faces::{reading, Bound, Level};
    let (face, side) = match shape {
        RegionShape::FaceSide { face } => (face, true),
        RegionShape::Measured { of } => match &of[..] {
            [(Target::Face(face), c)] if *c > 0.0 => (face, false),
            _ => return Ok(Bulk::Neither),
        },
        _ => return Ok(Bulk::Neither),
    };
    if !crate::solid::EVALUATES {
        return Err(crate::solid::UNEVALUATED.to_string());
    }
    let r = reading(sk, face, &mut Vec::new())?;
    let plane = r.half_space().is_some();
    if side && plane {
        return Ok(Bulk::Flat);
    }
    // on a plane, or on one face of a convex body's: what a plane touching it holds of it
    let whole = r.faces.len() == r.body.brep().0.faces().len();
    if (plane && face.surface) || ((whole || plane) && !face.surface && r.body.is_convex()) {
        return Ok(Bulk::Convex);
    }
    // the side of one surface: within a ball, a cylinder or a cone, or outside it
    let one = if side { r.levels(0.0, true) } else { None };
    Ok(match one.as_deref() {
        Some([Level::Bound(Bound::Ball { .. } | Bound::Cylinder { .. } | Bound::Cone { .. }, within)]) => {
            if *within { Bulk::Convex } else { Bulk::Hollow }
        }
        _ => Bulk::Neither,
    })
}
