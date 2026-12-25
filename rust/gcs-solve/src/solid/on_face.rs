//! **Whether a drawn curve lies on a face, read off the exact face** (#1394, `model::OnFace`).
//!
//! Two questions, each answered for the whole curve and not at samples of it:
//!
//! * *Does it lie in the face's surface?*  A line, a conic or one span of a spline is rational of
//!   some degree `d`, and a plane, a quadric or a torus is the zero set of a polynomial of degree
//!   `s`: along the curve that polynomial is one of degree `s·d`, so it vanishes everywhere where
//!   it vanishes at `s·d + 1` places (Bézout).  A surface of another kind has no such count, and
//!   the question is left undecided there rather than answered from samples.
//! * *Does it stay within the face's edges?*  The curve is divided until each piece lies in a ball
//!   about one of its points that no edge of the face reaches: a piece lying in the surface and
//!   crossing no edge is on the face wherever that one point is.  The face is closed, so its edges
//!   are of it: a piece lying along an edge — known by the same count of places — is on it.
//!
//! What is off is off by more than `tol`, and says where: the place the curve leaves the face, the
//! edge it leaves over by the face beyond it, and how far off it comes.

use super::faces::BodyFaces;
use crate::brep::geom::{Curve, Frame, Surface};
use crate::brep::nurbs::BSpline;
#[allow(unused_imports)]
use crate::fmath::Det;
use crate::model::{EntKind, EntRef, OnFace, Sketch};
use crate::space::{distance, scale, sub, unit, norm};
use std::collections::BTreeSet;

type V = [f64; 3];

/// How far off a face a curve may be read and still lie on it, against the size of the two: past
/// what a settled solve leaves, and under what any output states.
const SLACK: f64 = 1e-7;

/// The most pieces a curve is divided into before the question is left undecided.
const PIECES: usize = 40_000;

/// Where a curve said to lie on a face is off it.
#[derive(Clone, Debug, PartialEq)]
pub struct Off {
    /// Where it leaves the face — a point on the face's edge — or, with no point of it on the
    /// face, its point farthest off (model units).
    pub at: V,
    /// The face beyond the edge it leaves over, by the name the document gives it; `None` where
    /// it does not leave over an edge (it is off the surface, or nowhere on the face).
    pub over: Option<String>,
    /// How far off the face it comes, at the most read (model units).
    pub by: f64,
    /// Whether it lies in the face's surface at all.
    pub in_surface: bool,
    /// Whether some of it is on the face.
    pub partly: bool,
}

/// What reading one of `Sketch::on_faces` came to.
#[derive(Clone, Debug)]
pub struct FaceVerdict {
    /// What was said: the curve, its face, and whether it is claimed or stated.
    pub on: OnFace,
    /// The curve and the face as the document names them (`plate.score in plate.body.far`).
    pub text: String,
    /// Off the face, where it is; or why that could not be read.
    pub off: Result<Option<Off>, String>,
}

impl FaceVerdict {
    /// Whether the curve lies on the face; `None` where that could not be read.
    pub fn holds(&self) -> Option<bool> { self.off.as_ref().ok().map(Option::is_none) }

    /// **A statement the drawing breaks**: the curve is stated to lie on the face, and does not —
    /// so what is built of the drawing is not what it says, where a claim refuted is a finding.
    pub fn broken(&self) -> bool { !self.on.claim && self.holds() == Some(false) }
}

/// Every curve said to lie on a face, read where the drawing stands, in the order said.
pub fn judge(sk: &Sketch) -> Vec<FaceVerdict> {
    let _holding = sk.caches.held.open();
    sk.on_faces.iter().map(|m| verdict(sk, m)).collect()
}

/// One of them read where the drawing stands.
pub fn verdict(sk: &Sketch, m: &OnFace) -> FaceVerdict {
    let off = if crate::solid::EVALUATES { read(sk, m) } else {
        Err(crate::solid::UNEVALUATED.into())
    };
    FaceVerdict { on: m.clone(), text: m.text(sk), off }
}

/// A drawn curve where the drawing stands, in space, `scale` to the model unit: the curve and the
/// stretch of it drawn.
pub fn drawn(sk: &Sketch, e: EntRef, k: f64) -> Result<(Curve, [f64; 2]), String> {
    // the plane it is drawn in, that a round or a spline is read in
    let plane = |p: u32| match sk.points[p as usize].z {
        None => Ok(sk.frame_drawn_in(p as usize)
            .map_or_else(crate::plane::Basis::world, |f| sk.basis(f))),
        Some(_) => Err(format!("{} standing in space is not read on a face: draw it in a plane",
                               e.kind.a())),
    };
    let (curve, span) = match e.kind {
        EntKind::Line => {
            let l = &sk.lines[e.i()];
            let (a, b) = (sk.world_point(l.p1 as usize), sk.world_point(l.p2 as usize));
            let (a, b) = (scale(a, k), scale(b, k));
            let long = distance(a, b);
            if !(long > 0.0) {
                return Err("it is a line of no length".into());
            }
            (Curve::Line { p: a, d: unit(sub(b, a)) }, [0.0, long])
        }
        EntKind::Circle | EntKind::Arc => {
            let (center, radius, span) = if e.kind == EntKind::Circle {
                let c = &sk.circles[e.i()];
                (c.center, c.radius, [0.0, std::f64::consts::TAU])
            } else {
                let a = &sk.arcs[e.i()];
                let (t0, t1) = sk.arc_angles(e.i());
                (a.center, a.radius, [t0, t1])
            };
            let b = plane(center)?;
            let o = scale(sk.world_point(center as usize), k);
            let f = Frame { o, x: b.u, y: b.v, z: b.normal() };
            let r = sk.params[radius as usize].value.abs() * k;
            if !(r > 0.0) {
                return Err("its radius is nothing".into());
            }
            (Curve::Circle(f, r), span)
        }
        EntKind::Spline => {
            let s = &sk.splines[e.i()];
            let poles = s.ctrl.iter().map(|&p| scale(sk.world_point(p as usize), k)).collect();
            let (d, knots) = (crate::curve::DEGREE, s.knots.clone());
            let b = match &s.weights {
                Some(w) => BSpline::rational(d, knots, poles, w.clone()),
                None => BSpline::new(d, knots, poles),
            }.map_err(String::from)?;
            let span = b.domain();
            (Curve::BSpline(std::sync::Arc::new(b)), span)
        }
        _ => return Err(format!("{} is not read on a face yet: a line, an arc, a circle or a \
                                 spline is", e.kind.a())),
    };
    Ok((curve, span))
}

/// `drawn`, a curve a mirrored instance's body draws read as its image (#578): what the instance
/// publishes, as its solids are.
fn published(sk: &Sketch, e: EntRef, k: f64) -> Result<(Curve, [f64; 2]), String> {
    drawn(sk, sk.images().of.get(&e).copied().unwrap_or(e), k)
}

/// **The curves a file of solid `i` carries with it** (`Sketch::marks_on`): each its name, its
/// curve and the stretch of it, as the drawing stands, at `k` to the model's unit.  Refused where
/// one is not on the face it is stated on, or where that is not decided: no file has a mark on a
/// part the part does not have.
pub fn marks(sk: &Sketch, i: usize, k: f64) -> Result<Vec<(String, Curve, [f64; 2])>, String> {
    sk.marks_on(i).map(|m| {
        let refused = |why: &str| {
            format!("`{}` is stated to lie on `{}`, {why}", m.name, m.face_said(sk))
        };
        match read(sk, m) {
            Ok(None) => {}
            Ok(Some(_)) => return Err(refused("and does not")),
            Err(why) => return Err(refused(&format!("which is not decided: {why}"))),
        }
        let (curve, span) = published(sk, m.curve, k)
            .map_err(|why| refused(&format!("but {why}")))?;
        Ok((m.name.clone(), curve, span))
    }).collect()
}

/// `curve` over `span` as the points of a polyline, for an output that draws chords: a line's
/// ends, a turn in steps of 3.75° or less, a spline in 16 chords to each stretch of its knots.
pub fn chords(curve: &Curve, span: [f64; 2]) -> Vec<V> {
    let even = |a: f64, b: f64, n: usize| across([a, b], n + 1).collect::<Vec<f64>>();
    let ts = match curve {
        Curve::Line { .. } => span.to_vec(),
        Curve::BSpline(b) => {
            let mut knots = vec![span[0]];
            knots.extend(b.knots.iter().copied().filter(|&t| span[0] < t && t < span[1]));
            knots.push(span[1]);
            knots.dedup();
            let mut ts = vec![span[0]];
            for w in knots.windows(2) { ts.extend(even(w[0], w[1], 16).into_iter().skip(1)); }
            ts
        }
        _ => {
            let turn = (span[1] - span[0]) / std::f64::consts::TAU;
            even(span[0], span[1], ((96.0 * turn).ceil() as usize).max(2))
        }
    };
    ts.into_iter().map(|t| curve.point(t)).collect()
}

/// The degree of a surface as the zero set of a polynomial, where it is one.
fn order(s: &Surface) -> Option<usize> {
    match s {
        Surface::Plane(_) => Some(1),
        Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) => Some(2),
        Surface::Torus(..) => Some(4),
        _ => None,
    }
}

/// The degree of a curve as a rational one, on each of its spans.
fn degree(c: &Curve) -> Option<usize> {
    match c {
        Curve::Line { .. } => Some(1),
        Curve::Circle(..) | Curve::Ellipse(..) => Some(2),
        Curve::BSpline(b) => Some(b.degree),
        _ => None,
    }
}

/// `n` places across `[a, b]`, its ends among them.
fn across([a, b]: [f64; 2], n: usize) -> impl Iterator<Item = f64> {
    let last = n.max(2) - 1;
    (0..=last).map(move |i| if i == last { b } else { a + (b - a) * i as f64 / last as f64 })
}

/// Whether curve `m.curve` lies on face `m.face` where the drawing stands: `Ok(None)` where it
/// does, `Ok(Some(off))` where it does not, and `Err` where that cannot be read — the body does
/// not build, the face is none of its, or the face is on a surface no count of places decides.
pub fn read(sk: &Sketch, m: &OnFace) -> Result<Option<Off>, String> {
    let solid = m.face.solid as usize;
    let body = BodyFaces::whole(sk, solid)?;
    let faces = body.faces(&m.face);
    if faces.is_empty() {
        return Err(format!("there is no {} left: what the solid is made of leaves none of \
                            it", crate::vocab::face_quoted(&m.face_key(sk))));
    }
    let (curve, span) = published(sk, m.curve, 1.0)?;
    // a mirrored solid's faces are read where its body was solved (`Sketch::exact_preimage`), so
    // the curve is taken there and what is found of it brought back
    let mirror = sk.mirror_of(solid);
    let curve = match &mirror {
        Some(r) => curve.reflected(&crate::brep::geom::Rigid { r: r.r, t: r.t })
            .map_err(String::from)?,
        None => curve,
    };
    let (lo, hi) = body.bounds();
    let near = curve.bounds(span);
    let size = distance(lo, hi).max(distance(near.0, near.1));
    let said = |fi: usize| {
        crate::vocab::face_said(&format!("{}.{}", sk.solid_name(solid), body.paths()[fi].text()))
    };
    within(&body, &faces, &curve, SLACK * size, span, &said).map(|off| match (off, &mirror) {
        (Some(off), Some(r)) => Some(Off { at: r.point(off.at), ..off }),
        (off, _) => off,
    })
}

/// `curve` read against `faces`, the patches of one face or of a set of them (§6.21), whose
/// surfaces may be several.
///
/// A rational piece lying in a union of surfaces lies in one of them, so the curve is on the faces
/// where each of its pieces is on those of one surface.  What is off is said of the faces it comes
/// least off, and how far is from the nearest of them all.
fn within(body: &BodyFaces, faces: &[usize], curve: &Curve, tol: f64, span: [f64; 2],
          said: &dyn Fn(usize) -> String) -> Result<Option<Off>, String> {
    let mut surfaces: Vec<Vec<usize>> = Vec::new();
    for &f in faces {
        match surfaces.iter_mut().find(|s| body.same_surface(s[0], f)) {
            Some(s) => s.push(f),
            None => surfaces.push(vec![f]),
        }
    }
    let on = |s: &[usize], span| On { body, faces: s, curve, tol }.read(span, said);
    if let [one] = &surfaces[..] {
        return on(one, span);
    }
    let mut worst: Option<Off> = None;
    for piece in pieces(curve, span) {
        let (mut least, mut unread): (Option<Off>, Option<String>) = (None, None);
        let mut held = false;
        for s in &surfaces {
            match on(s, piece) {
                Ok(None) => { held = true; break; }
                // (one lying in a face's surface has run off that face, however near another's is)
                Ok(Some(off)) => if least.as_ref().is_none_or(|l| {
                    (!off.in_surface, off.by) < (!l.in_surface, l.by)
                }) {
                    least = Some(off);
                },
                Err(why) => { unread.get_or_insert(why); }
            }
        }
        if held {
            continue;
        }
        // (off those that were read, it may be on one that was not)
        if let Some(why) = unread {
            return Err(why);
        }
        let mut off = least.expect("a face");
        let ts: Vec<f64> = across(piece, 33).collect();
        off.by = farthest(&ts, &|t| body.nearest_distance(faces, curve.point(t))).1;
        // (off each surface's faces and never off them all: along a line two surfaces share)
        if !(off.by > tol) {
            return Err("it passes from one of the faces to another along a line their surfaces \
                        share, which is not read yet".into());
        }
        if worst.as_ref().is_none_or(|w| off.by > w.by) {
            worst = Some(off);
        }
    }
    Ok(worst)
}

/// The place among the ascending `ts` and between them where `gap` is most, and how much: the most
/// of them, closed on between its neighbours.
fn farthest(ts: &[f64], gap: &dyn Fn(f64) -> f64) -> (f64, f64) {
    let gaps: Vec<f64> = ts.iter().map(|&t| gap(t)).collect();
    let k = (0..ts.len()).fold(0, |w, k| if gaps[k] > gaps[w] { k } else { w });
    let (mut a, mut b) = (ts[k.saturating_sub(1)], ts[(k + 1).min(ts.len() - 1)]);
    let mut most = (ts[k], gaps[k]);
    for _ in 0..60 {
        let (c, d) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
        let (at_c, at_d) = (gap(c), gap(d));
        for m in [(c, at_c), (d, at_d)] {
            if m.1 > most.1 { most = m }
        }
        if at_c < at_d { a = c } else { b = d }
    }
    most
}

/// The spans of `curve` over `span`, each one rational piece.
fn pieces(curve: &Curve, span: [f64; 2]) -> Vec<[f64; 2]> {
    let mut cuts = vec![span[0]];
    cuts.extend(curve.breaks(span).into_iter().filter(|t| *t > span[0] && *t < span[1]));
    cuts.push(span[1]);
    cuts.dedup();
    cuts.windows(2).map(|w| [w[0], w[1]]).collect()
}

/// One curve against the patches of one surface.
struct On<'a> {
    body: &'a BodyFaces,
    faces: &'a [usize],
    curve: &'a Curve,
    tol: f64,
}

impl On<'_> {
    fn gap(&self, t: f64) -> f64 { self.body.nearest_distance(self.faces, self.curve.point(t)) }

    fn read(&self, span: [f64; 2], said: &dyn Fn(usize) -> String) -> Result<Option<Off>, String> {
        let brep = self.body.brep().0;
        let first = self.faces[0];
        let surface = &brep.faces()[first].surface;
        let count = order(surface).zip(degree(self.curve)).map(|(s, d)| s * d + 1);
        let Some(count) = count else {
            return Err(format!("whether a curve lies on a face on a {} is not read yet",
                               surface.kind()));
        };
        let pieces = pieces(self.curve, span);
        // in the surface
        let off = |t: f64| self.body.side(first, self.curve.point(t)).abs();
        let ts: Vec<f64> = pieces.iter().flat_map(|&p| across(p, count.max(9))).collect();
        let worst = ts.iter().map(|&t| (t, off(t)))
            .fold((span[0], 0.0), |a, b| if b.1 > a.1 { b } else { a });
        // (`>` negated: a distance that is no number is no evidence of lying there)
        if !(worst.1 <= self.tol) {
            let (t, by) = farthest(&ts, &off);
            return Ok(Some(Off { at: self.curve.point(t), over: None, by,
                                 in_surface: false, partly: false }));
        }
        // within the edges: those with material of the face on one side alone
        let own: BTreeSet<usize> = self.faces.iter().copied().collect();
        let mut edges: Vec<u32> = self.faces.iter().flat_map(|&f| self.body.edges_of(f)).copied()
            .filter(|&e| self.body.faces_of(e).iter().any(|f| !own.contains(f))).collect();
        edges.sort_unstable();
        edges.dedup();
        let mut left: Vec<[f64; 2]> = pieces.iter().rev().copied().collect();
        let mut read = 0;
        while let Some([a, b]) = left.pop() {
            read += 1;
            if read > PIECES {
                return Err("it runs too near the face's edge to be read".into());
            }
            let m = 0.5 * (a + b);
            let at = self.curve.point(m);
            if !(self.gap(m) <= self.tol) {
                return Ok(Some(self.leaves(&pieces, m, &edges, said)));
            }
            // everything of the piece is within `reach` of its middle
            // (a spline's own box is its control polygon's, the whole curve's however short the
            // piece: the piece's own polygon closes on it)
            let (lo, hi) = match self.curve {
                Curve::BSpline(c) => {
                    let poles = c.segment([a, b]).poles;
                    let most = |pick: fn(f64, f64) -> f64, from: f64| -> V {
                        std::array::from_fn(|i| poles.iter().map(|p| p[i]).fold(from, pick))
                    };
                    (most(f64::min, f64::INFINITY), most(f64::max, f64::NEG_INFINITY))
                }
                c => c.bounds([a, b]),
            };
            let far: V = std::array::from_fn(|i| (at[i] - lo[i]).abs().max((hi[i] - at[i]).abs()));
            let reach = norm(far);
            let Some((e, _, clear)) = self.body.nearest_edge(&edges, at) else { continue };
            if reach <= clear + self.tol || self.along(e, [a, b]) || !(a < m && m < b) {
                continue;
            }
            left.push([m, b]);
            left.push([a, m]);
        }
        Ok(None)
    }

    /// Whether the piece runs along edge `e`: at more places than two curves of their degrees
    /// meet.
    fn along(&self, e: u32, piece: [f64; 2]) -> bool {
        use crate::brep::topo::EdgeCurve;
        let EdgeCurve::Curve(edge) = &self.body.brep().0.edges()[e as usize].curve else {
            return false;
        };
        let Some(count) = degree(self.curve).zip(degree(edge)).map(|(a, b)| a * b + 1) else {
            return false;
        };
        across(piece, count.max(5)).all(|t| {
            self.body.nearest_edge(&[e], self.curve.point(t)).is_some_and(|(_, _, d)| d <= self.tol)
        })
    }

    /// What is said of a curve found off the face at `out`.
    fn leaves(&self, pieces: &[[f64; 2]], out: f64, edges: &[u32], said: &dyn Fn(usize) -> String)
        -> Off {
        let mut at: Vec<f64> = pieces.iter().flat_map(|&p| across(p, 33)).chain([out]).collect();
        at.sort_by(f64::total_cmp);
        at.dedup();
        let gaps: Vec<f64> = at.iter().map(|&t| self.gap(t)).collect();
        let on = |k: usize| gaps[k] <= self.tol;
        let (worst, by) = farthest(&at, &|t| self.gap(t));
        let off = Off { at: self.curve.point(worst), over: None, by,
                        in_surface: true, partly: false };
        // the first place it passes between on and off
        let Some(k) = (1..at.len()).find(|&k| on(k) != on(k - 1)) else { return off };
        let (mut a, mut b) = if on(k) { (at[k], at[k - 1]) } else { (at[k - 1], at[k]) };
        for _ in 0..60 {
            let m = 0.5 * (a + b);
            if self.gap(m) <= self.tol { a = m } else { b = m }
        }
        let leaves = self.curve.point(a);
        // on the edge itself, where the search ends within its tolerance of it
        let edge = self.body.nearest_edge(edges, leaves);
        let leaves = edge.map_or(leaves, |(_, at, _)| self.body.back(at));
        let over = edge.and_then(|(e, ..)| {
            self.body.faces_of(e).iter().find(|f| !self.faces.contains(f)).map(|&f| said(f))
        });
        Off { at: leaves, over, partly: true, ..off }
    }
}
