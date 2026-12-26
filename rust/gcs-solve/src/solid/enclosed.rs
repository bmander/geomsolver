//! **The inside of a closed shell** (#953): `hull := solid({ p | p in shell.side })`, `shell :=
//! { q | q in bottom or q in port or … }` — the points a shell of developable panels and faces of
//! the drawing encloses (`RegionShape::Enclosed`).  Built exactly to a stated tolerance, never read
//! point by point: each face of the drawing its planar face, each panel the sheet through its
//! rulings at the stations that draw it to that tolerance (`Developable::stations`, as a band's
//! are), every piece named by the set it is in, and all sewn where their boundaries are one curve
//! into the solid they bound (the kernel's `sewn` node, `sew::sewn`).  A shell that does not close
//! is refused by the kernel, the edge that bounds one face alone said.

use super::*;
use crate::developable::Ruling;
use crate::model::{Member, RegionShape};
use crate::brep::recipe::Writer;
use crate::brep::recipe::{Node, SewnPiece};
use crate::space::{norm, sub};
use std::rc::Rc;

/// The most stations a panel of a shell is drawn at.
const MAX_STATIONS: usize = 2048;

/// **A closed shell, read**: its pieces in the order its set names them, and the tolerance its
/// panels are drawn to (model units).
#[derive(Debug)]
pub struct Shell {
    pieces: Vec<Piece>,
    tol: f64,
}

/// One piece of a shell: a face of the drawing, or a panel's rulings — each named.
#[derive(Debug)]
enum Piece {
    Face { face: u32, name: String },
    Panel { stations: Vec<Ruling>, name: String },
}

/// The members of region solid `si`'s shell, where its one term is the inside of one.
pub fn members(sk: &Sketch, si: usize) -> Option<&[Member]> {
    let Some(SolidDef::Region { terms, .. }) = sk.solids.get(si).map(|s| &s.def) else {
        return None;
    };
    match terms.as_slice() {
        [t] => match &t.shape {
            RegionShape::Enclosed { members } => Some(members),
            _ => None,
        },
        _ => None,
    }
}

/// **Region solid `si`'s shell read to `unit`**, where it is the inside of one — remembered
/// against what it reads (`Caches::shell`) — or why it cannot be: a panel that cannot be read; a
/// term beside it (the inside of a shell is a solid alone, kept or cut with others by the body
/// words); `None` where it is none.
pub fn built(sk: &Sketch, si: usize, unit: f64) -> Option<Result<Rc<Shell>, String>> {
    let members = members(sk, si)?;
    let unit = unit.min(REPORT_UNIT);
    let tol = crate::curve::flatness(unit);
    let read = || -> Result<Shell, String> {
        let mut pieces = Vec::with_capacity(members.len());
        for m in members {
            pieces.push(match m {
                Member::Face { face, name } => Piece::Face { face: *face, name: name.clone() },
                Member::Sheet { rails, name } => {
                    let panel = crate::model::developed::built(sk, rails)
                        .map_err(|e| format!("its panel `{name}`: {e}"))?;
                    let stations = super::sheet::stations(&panel, tol, MAX_STATIONS)
                        .ok_or_else(|| format!("its panel `{name}` has too few rulings to draw"))?;
                    Piece::Panel { stations, name: name.clone() }
                }
            });
        }
        Ok(Shell { pieces, tol })
    };
    Some(sk.caches.shell.get_or(si, MemoKey::at(sk, si, unit), || read().map(Rc::new)))
}

impl Shell {
    /// **The recipe's node, written by `w`**: `sewn`, each face its profile, each panel its runs
    /// of stations (`runs`), each the sheet straight along its rulings and smooth across them —
    /// cubic through its stations' rulings' ends (`smooth`), each ruling on it exactly, no crease
    /// between them for a plane's trace to break at — sewn to the tolerance its panels are drawn
    /// to.  A run is laid so that where it shrinks to a point it is a pole along `u`, as a cone's
    /// apex is, the one way the kernel reads a pole: its stations run along `u` (a fan's corner
    /// the column of one point), but a run ending where the rails meet (`Developable::meeting`)
    /// along `v`, that end the row of one point.
    pub fn node(&self, sk: &Sketch, w: &Writer) -> Result<Node, String> {
        let mm = |p: [f64; 3]| w.point(p);
        let ends = || vec![0.0, 0.0, 1.0, 1.0];
        let mut pieces = Vec::with_capacity(self.pieces.len());
        for p in &self.pieces {
            match p {
                Piece::Face { face, name } => pieces.push(SewnPiece::Face {
                    profile: super::cad::profile(sk, *face as usize, w)?, face: name.clone() }),
                Piece::Panel { stations, name } => {
                    for (run, pointed) in runs(stations) {
                        let (degree, knots, [ms, ns]) = smooth(run);
                        let line = |q: &[[f64; 3]]| q.iter().map(|&q| mm(q)).collect::<Vec<_>>();
                        let (du, dv, uknots, vknots, poles) = match pointed {
                            // rows its stations, columns a ruling's two ends
                            false => (degree, 1, knots, ends(), ms.iter().zip(&ns)
                                .map(|(&m, &n)| vec![mm(m), mm(n)]).collect()),
                            // rows a ruling's two ends, columns its stations
                            true => (1, degree, ends(), knots, vec![line(&ms), line(&ns)]),
                        };
                        let net = crate::brep::nurbs::Net::of(du,dv,uknots,vknots,poles,None);
                        pieces.push(SewnPiece::Net { net, face: name.clone() });
                    }
                }
            }
        }
        // a panel's rail drawn through its stations stands off the rail, and off a face or a
        // panel beside it drawn through other stations, by the chords' sag, `tol` at most
        let tol = (self.tol * w.scale).max(crate::brep::geom::tolerance(1.0));
        Ok(Node::Sewn { pieces, tol })
    }

    /// **The triangles panel `name` is drawn with** (#953): each strip between neighbouring
    /// stations two — what a row's nodes on a held panel slide over (`interior::Sheet::Facets`),
    /// the sheet it is built of drawn through the same rulings.
    pub fn triangles(&self, name: &str) -> Vec<[f64; 9]> {
        let mut out = Vec::new();
        for p in &self.pieces {
            let Piece::Panel { stations, name: n } = p else { continue };
            if n != name {
                continue;
            }
            for w in stations.windows(2) {
                let (a, b) = (&w[0], &w[1]);
                for t in [[a.m, a.n, b.n], [a.m, b.n, b.m]] {
                    out.push([t[0][0], t[0][1], t[0][2], t[1][0], t[1][1], t[1][2], t[2][0],
                              t[2][1], t[2][2]]);
                }
            }
        }
        out
    }
}

/// **A run's two rails through its stations' rulings' ends**, each a B-spline at one parameter a
/// station (the chord length along the rulings' middles), cubic where there are four stations or
/// more: its degree, its knots and each rail's poles.  Where the middles do not run apart (a
/// station twice over), each rail through its stations' ends straight, as their chords.
fn smooth(run: &[Ruling]) -> (usize, Vec<f64>, [Vec<[f64; 3]>; 2]) {
    use crate::brep::nurbs::interpolate;
    use crate::space::{add, scale};
    let ends = [run.iter().map(|r| r.m).collect::<Vec<_>>(), run.iter().map(|r| r.n).collect()];
    let middle = |r: &Ruling| scale(add(r.m, r.n), 0.5);
    let mut t = vec![0.0];
    for w in run.windows(2) {
        t.push(t[t.len() - 1] + norm(sub(middle(&w[1]), middle(&w[0]))));
    }
    let fitted = (run.len() >= 3).then(|| {
        let [a, b] = [interpolate(&ends[0], &t, 3)?, interpolate(&ends[1], &t, 3)?];
        (a.knots == b.knots).then_some((a.degree, a.knots, [a.poles, b.poles]))
    }).flatten();
    fitted.unwrap_or_else(|| {
        // clamped, degree one: a knot at every station
        let n = run.len();
        let mut k = vec![0.0];
        k.extend((0..n).map(|k| k as f64));
        k.push((n - 1) as f64);
        (1, k, ends)
    })
}

/// **A panel's stations in runs**, each drawn as one sheet, neighbouring runs sharing their
/// station: a fan about a corner — one end of every ruling the same point, the corner a panel
/// turns about where a rail breaks or ends, or the apex a flat triangle's rulings meet at — or the
/// rulings between, each beside whether it ends in a station that is a point
/// (`Developable::meeting`).  Drawn whole, a fan's corner would be a stretch of the sheet's edge
/// standing still, which no curve of the neighbouring panel along that rail can be read back onto.
/// **A fan is about one end**: where the end that stands changes a run ends too, as where a square
/// to a round goes from a triangle, its apex on the round, to a cone about a corner (#1670) — drawn
/// as one, the sheet is smooth across the break and leaves both rails.
fn runs(stations: &[Ruling]) -> Vec<(&[Ruling], bool)> {
    let size = stations.iter().map(|r| norm(sub(r.n, r.m))).fold(1.0, f64::max);
    let same = |p: [f64; 3], q: [f64; 3]| norm(sub(p, q)) <= 1e-9 * size;
    // which end stands from one station to the next, where one does alone; a station twice over
    // goes on as the step before it
    let mut steps: Vec<Option<bool>> = Vec::with_capacity(stations.len());
    for w in stations.windows(2) {
        steps.push(match (same(w[0].m, w[1].m), same(w[0].n, w[1].n)) {
            (true, true) => steps.last().copied().flatten(),
            (true, false) => Some(true),
            (false, true) => Some(false),
            (false, false) => None,
        });
    }
    let point = |r: &Ruling| same(r.m, r.n);
    let mut out = Vec::new();
    let mut start = 0;
    for k in 1..stations.len() {
        let step = steps[k - 1];
        if steps.get(k) != Some(&step) {
            let run = &stations[start..=k];
            out.push((run, step.is_none() && (point(&run[0]) || point(&run[run.len() - 1]))));
            start = k;
        }
    }
    out
}
