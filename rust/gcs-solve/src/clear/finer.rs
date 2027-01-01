//! **A clearance the faceting leaves undecided, read again finer near the closest approach** (#904
//! A17): a gear's working backlash is hundredths of a millimetre and its faceting strays as far.
//!
//! Two exact solids' facets say which faces could hold the closest approach — those with a facet
//! within reach of the other solid's — and only those are meshed again, each to a quarter of the
//! sag of the round before (`EvaluatedSolid::finer`), until the claim is settled or the budget is
//! spent.  The faces left out are proved farther apart than the answer, so what the round reads is
//! read of the whole.

use super::{boundary_gap, nearest_on_piece, piece_bounds, piece_nearest, plane_apart, Interval};
use crate::csg::Piece;
use crate::envelope::Motion;
use crate::plane;
use crate::solid::{Csg, EvaluatedSolid};
use std::collections::BTreeSet;

/// How many rounds a claim is read finer for, each a quarter of the sag before it: 256 times finer
/// at the last, below a tenth of a micron for a solid a hundred millimetres across.
const ROUNDS: u32 = 4;
/// The most pieces a round may read of the two solids together: the round after one is expected to
/// hold up to four times as many (a face curved both ways), and is not begun where that is past it.
const PIECES: usize = 400_000;

/// One solid of the pair as a claim reads it: its evaluation and its facets in the pair's frame.
pub(super) struct Side<'s> {
    pub solid: &'s EvaluatedSolid,
    pub pieces: &'s [Piece],
    pub classifier: &'s Csg,
    pub error: f64,
}

/// What reading finer found, in the frame of the first solid.
pub(super) struct Reading {
    /// Whether the two share no point (`Some(true)`), share material (`Some(false)`), or neither
    /// is known.
    pub apart: Option<bool>,
    pub interval: Interval,
    /// Where they come nearest: the face of each and a point on it.
    pub nearest: Option<(String, String, [f64; 3], [f64; 3])>,
    /// How far the pieces last read may stand from the two surfaces, together.
    pub error: f64,
}

/// The faces of one solid a round reads, and their pieces in the pair's frame.
struct Round {
    pieces: Vec<Piece>,
    /// The B-rep face each piece is of; empty for a solid with no curved face, whose facets are
    /// its surface and are read as they are.
    faces: Vec<u32>,
    error: f64,
}

/// `a` and `b` read finer near their closest approach, `b` moved by `pose`, until `settled` says a
/// reading decides the claim; the last reading where none does, and why none could be made where a
/// solid has no surface to read finer.  `known` is what their facets measured.
pub(super) fn read(a: &Side, b: &Side, pose: Option<Motion>, known: Interval,
                   settled: &dyn Fn(&Reading) -> bool) -> Result<Reading, String> {
    let error = a.error + b.error;
    let (gap, _) = boundary_gap(a.pieces, b.pieces);
    // whatever the facets left out hold, it is farther than this from the other solid
    let mut beyond = gap + error;
    let whole = |s: &Side| -> Result<Vec<u32>, String> {
        if s.error == 0.0 { return Ok(Vec::new()); }
        (0..s.pieces.len()).map(|k| s.solid.brep_face(k)).collect::<Option<_>>().ok_or_else(|| {
            format!("`{}` is not read from an exact build", s.solid.called())
        })
    };
    let (fa, fb) = (whole(a)?, whole(b)?);
    let near = within(a.pieces, b.pieces, gap + 2.0 * error);
    let mut taken = (chosen(a, &fa, &near.0), chosen(b, &fb, &near.1));
    let mut held = None;
    let mut last = None;
    for round in 1..=ROUNDS {
        let ra = finer(a, a.solid, None, &taken.0, round)?;
        let rb = finer(b, a.solid, Some(pose), &taken.1, round)?;
        let error = ra.error + rb.error;
        let (gap, pair) = boundary_gap(&ra.pieces, &rb.pieces);
        let apart = if gap > error {
            // boundaries that never meet: one solid holds the other, or they share nothing
            *held.get_or_insert_with(|| clear_of(a, b))
        } else if gap == 0.0 && (shares(&ra, &rb, beyond) || shares(&rb, &ra, beyond)) {
            Some(false)
        } else {
            None
        };
        let interval = match apart {
            // common material, as thin as may be: no thicker than the facets measured it
            Some(false) => Interval::new(known.lower().min(-error), 0.0)?,
            _ => Interval::around(gap, error)?,
        };
        let nearest = pair.map(|(i, j, x, y)| {
            (ra.pieces[i].path.to_string(), rb.pieces[j].path.to_string(), x, y)
        });
        let reading = Reading { apart, interval, nearest, error };
        let done = settled(&reading) || round == ROUNDS
            || 4 * (ra.pieces.len() + rb.pieces.len()) > PIECES;
        last = Some(reading);
        if done { break; }
        // the next round reads the faces still within reach of this one's answer
        let near = within(&ra.pieces, &rb.pieces, gap + 2.0 * error);
        beyond = beyond.min(gap + error);
        taken = (narrowed(a, taken.0, &ra, &near.0), narrowed(b, taken.1, &rb, &near.1));
    }
    last.ok_or_else(|| "no round was read".to_string())
}

/// What a round is made from: a curved solid's faces, or a flat one's own facets.
enum Taken {
    Faces(BTreeSet<u32>),
    Flat(Vec<Piece>),
}

fn chosen(s: &Side, faces: &[u32], near: &[bool]) -> Taken {
    let marked = |k: &usize| near[*k];
    if s.error == 0.0 {
        return Taken::Flat((0..near.len()).filter(marked).map(|k| s.pieces[k].clone()).collect());
    }
    Taken::Faces((0..near.len()).filter(marked).map(|k| faces[k]).collect())
}

fn narrowed(s: &Side, was: Taken, r: &Round, near: &[bool]) -> Taken {
    match was {
        Taken::Flat(p) => Taken::Flat(p),
        Taken::Faces(_) => chosen(s, &r.faces, near),
    }
}

/// The faces `taken` of side `s` at round `round`, in the frame of `frame` (moved by `pose` first
/// for the second solid; `None` for the first, which is `frame`).
fn finer(s: &Side, frame: &EvaluatedSolid, pose: Option<Option<Motion>>, taken: &Taken, round: u32)
    -> Result<Round, String> {
    let faces = match taken {
        Taken::Flat(p) => return Ok(Round { pieces: p.clone(), faces: Vec::new(), error: 0.0 }),
        Taken::Faces(f) => f,
    };
    let mut out = Round { pieces: Vec::new(), faces: Vec::new(), error: 0.0 };
    for &f in faces {
        let read = s.solid.finer(f, round).ok_or_else(|| {
            format!("a face of `{}` could not be meshed finer", s.solid.called())
        })?;
        out.error = out.error.max(read.error);
        out.faces.extend(std::iter::repeat_n(f, read.pieces.len()));
        match pose {
            None => out.pieces.extend(read.pieces.iter().cloned()),
            Some(pose) => out.pieces.extend(frame.rebased(s.solid, pose, read.pieces.iter())),
        }
    }
    Ok(out)
}

/// Which pieces of `a` and of `b` come within `reach` of one of the other.
fn within(a: &[Piece], b: &[Piece], reach: f64) -> (Vec<bool>, Vec<bool>) {
    let tree = crate::bvh::Bvh::new(b.iter().map(piece_bounds));
    let (mut of_a, mut of_b) = (vec![false; a.len()], vec![false; b.len()]);
    for (i, p) in a.iter().enumerate() {
        let at = piece_bounds(p);
        tree.query(|q| q.gap(at) <= reach, |k| {
            if of_a[i] && of_b[k] { return; }
            if plane_apart(p, &b[k]) <= reach && piece_nearest(p, &b[k]).0 <= reach {
                (of_a[i], of_b[k]) = (true, true);
            }
        });
    }
    (of_a, of_b)
}

/// The point's distance from `pieces` and the piece it is read at, looking no farther than `most`.
fn nearest_piece(x: [f64; 3], tree: &crate::bvh::Bvh<3>, pieces: &[Piece], most: f64)
    -> Option<(f64, usize)> {
    let best = std::cell::Cell::new((most, None));
    let at = crate::bvh::Bounds { lo: x, hi: x };
    tree.query_nearest(|b| b.gap(at), || best.get().0, |k| {
        let d = nearest_on_piece(x, &pieces[k]).0;
        if d < best.get().0 { best.set((d, Some(k))); }
    });
    let (d, k) = best.get();
    k.map(|k| (d, k))
}

/// Whether two solids whose boundaries nowhere meet share no point: a corner of each connected part
/// of either's boundary, farther from the other's facets than they stray, is outside it — of each,
/// for one lump of a body may stand in the other where the next does not.  `None` where a part has
/// no such corner.
fn clear_of(a: &Side, b: &Side) -> Option<bool> {
    let error = a.error + b.error;
    let outside = |s: &Side, o: &Side| {
        let tree = crate::bvh::Bvh::new(o.pieces.iter().map(piece_bounds));
        s.solid.parts().iter().map(|part| {
            part.iter().step_by((part.len() / 64).max(1)).map(|&k| s.pieces[k].pts[0])
                .find(|&x| nearest_piece(x, &tree, o.pieces, error).is_none())
                .map(|x| !o.classifier.inside(x))
        }).try_fold(true, |all, one| Some(all && one?))
    };
    // both within the other's reach of each other everywhere: neither side is known
    Some(outside(a, b)? && outside(b, a)?)
}

/// Whether a corner of `a`, a point of its surface, stands inside `b` by more than the pieces
/// stray: behind the piece of `b` nearest it, squarely, and nearer than any face left out
/// (`beyond`).  Then the two share material.
fn shares(a: &Round, b: &Round, beyond: f64) -> bool {
    let tree = crate::bvh::Bvh::new(b.pieces.iter().map(piece_bounds));
    a.pieces.iter().flat_map(|p| p.pts.iter()).any(|&x| {
        let Some((d, k)) = nearest_piece(x, &tree, &b.pieces, beyond) else { return false };
        let q = &b.pieces[k];
        let h = plane::dot(q.n, std::array::from_fn(|i| x[i] - q.pts[0][i]));
        h < 0.0 && -h > a.error + b.error && (d + h).abs() <= 1e-9 * d
    })
}
