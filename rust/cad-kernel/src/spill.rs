//! **A section against a smooth chain, beyond the seam's normal surface** (#422): where a ring's
//! section — a chamfer's flat, a round's ball — reaches across a seam where the face it stands on
//! goes on tangent into another (a plate's far face into its rim's round) and the seam is no circle
//! about the ring's axis, the section against the chain is the one against whichever face of it is
//! nearest, and changes face where it crosses the seam's normal surface (the cylinder through a
//! plane's and a torus's seam, along their common normal).  Short of that surface the ring stands
//! against its own face, a revolution kept within it (`solid::lowering`'s `Ring` and its `Kept`);
//! beyond it, the piece here: what the section sweeps against the next face, sectioned in the
//! planes square to its edge — the face's meeting with the wall, whose square planes are a ring's
//! half-planes through its axis where that meeting is the ring's circle — and fitted, as
//! `fillet::flat_along` fits a flat along a traced run.  The two are glued on the normal surface
//! (`boolean::glued`), where both are the same set: there a point's distance from either face is
//! its distance from the seam.
//!
//! A flat's piece beyond is a lens: on the next face the strip between the seam and the leg, the
//! flat between the leg and its crossing with the normal surface, and on that surface the cap
//! between the crossing and the seam, the three meeting where the leg on the ring's own face
//! crosses the seam (`ends`).  What is only fitted is the flat beyond; the cap's and the strip's
//! surfaces are the faces' own, and the seam is the circle it is.  An edge is kept exact wherever
//! `ssi::intersect` gives the surfaces' meeting in closed form (a ring's crease its circle, a
//! cap's line down a cylinder's wall), and fitted only where the meeting must be traced.
use crate::KernelError;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::fillet::{column, crossing_plane, face_out};
use super::geom::{Curve, Frame, Surface, Traced, V};
use super::nurbs::{fit_curve, fit_net};
use super::tolerant::ON_CURVE;
use super::topo::{Brep, EdgeCurve, Editor, VertexId};
use crate::util::space::{add, cross, distance, dot, norm, scale, sub, unit};
use std::sync::Arc;

/// A chamfer's flat or a round beyond a seam's normal surface (all in the boundary's units): the
/// face it stands on (`face`), whose meeting with the wall is the edge it runs along, read in the
/// planes square to it; which way from that face the region lies (`toward`, unit); the chain's
/// next face (`chain`) and the other face (`wall`), with which way each one's signed distance runs
/// toward the piece (`sides`, ±1); the seam (`seam`); what it is across the seam (`section`); and
/// where the leg on the face it stands on crosses the seam, or where the ball touches it (`ends`).
#[derive(Clone, Debug)]
pub struct Beyond {
    pub face: Surface,
    pub toward: V,
    pub chain: Surface,
    pub wall: Surface,
    pub sides: [f64; 2],
    pub seam: Seam,
    pub section: Across<Surface>,
    pub ends: [V; 2],
    /// **A piece the whole length of a straight edge beside a seam along it** (#962): where the
    /// seam is a line along the edge and the next face no cylinder along it (a drafted side's plane
    /// going on into its rounded corner's cone), the section reaches across the seam all along the
    /// edge, so the piece runs the whole of it — `ends` the edge's ends — carried on past each end
    /// until its whole section lies past the planes the run is kept behind there (each a point of
    /// one and its unit normal out of what is kept), and cut off by them.  None: the piece runs
    /// between where the leg or the ball's touch crosses the seam (`ends`).
    pub run: Option<Vec<(V, V)>>,
    /// **A piece along a straight edge that starts where the ball's touch crosses the seam** (#994):
    /// where the seam is a line crossing the edge's footprint aslant (a foot leaning against a
    /// drafted side, or one standing upright against it beside its rounded corner, the side's plane
    /// going on into the corner's cone along a generator its edge is not along), the ball's touch
    /// on the face it stands on crosses the seam once, at the section through the edge's point
    /// `ends[k]` where this is set: the piece runs from there, its cap that section — square to the
    /// edge, where the ball's centre's path is, the touch on the seam — and the edge's own run takes
    /// the other side, glued to it there.  Only with `run` (an end not set is carried past and cut
    /// off as there); none set, the piece runs the whole length of the edge.
    pub seamed: [bool; 2],
}

/// What a piece beyond a seam's normal surface is across the seam (#426), its surfaces `S` (the
/// model's, or the boundary's): a chamfer's flat — its legs, on the chain from the wall and on the
/// wall from the chain, and the seam's normal surface it starts at (`split`), whose signed distance
/// runs from the edge's own piece toward it (a plane's normal turned so; the edge within a
/// cylinder) — or a round's ball of `radius`, glued to the edge's own piece where it touches the
/// seam (`round_beyond`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Across<S> {
    Flat { legs: [f64; 2], split: S },
    Round { radius: f64 },
}

impl<S> Across<S> {
    /// Its size: a flat's longer leg, a round's radius.
    pub fn size(&self) -> f64 {
        match self { Across::Flat { legs, .. } => legs[0].max(legs[1]), Across::Round { radius } => *radius }
    }
}

/// A seam a chain's face goes on across: a circle (centre, unit normal, radius) or a line (a point
/// of it, its unit direction).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Seam {
    Circle(V, V, f64),
    Line(V, V),
}

/// A piece's sections between its ends: each `u` in [0, 1] the edge's point and the unit normal of
/// the section's plane through it (the way `u` runs), whether the stretch runs from `through[1]`
/// to `through[0]` (`flipped`); and the edge whole where `ssi::intersect` gives it in closed form
/// (a ring's circle, a slope's ellipse).
struct Sections<'a> {
    at: Box<dyn Fn(f64) -> (V, V) + 'a>,
    flipped: bool,
    exact: Option<Curve>,
}

impl Sections<'_> {
    /// `pair` in the order the stretch runs.
    fn ordered(&self, pair: [V; 2]) -> [V; 2] { if self.flipped { [pair[1], pair[0]] } else { pair } }
}

/// Where the seam crosses the plane through `o` square to `n`: a line seam's point there (none for a
/// circle, or a line along the plane).
fn seam_in(seam: Seam, o: V, n: V) -> Option<V> {
    let Seam::Line(q, d) = seam else { return None };
    let along = dot(d, n);
    (along.abs() > 1e-12).then(|| add(q, scale(d, dot(sub(o, q), n) / along)))
}

/// `p` stepped onto `s` along its gradient, by Newton's steps on its signed distance.
fn onto(s: &Surface, mut p: V) -> V {
    for _ in 0..16 {
        let g = s.gradient(p);
        let gg = dot(g, g);
        if gg == 0.0 {
            break;
        }
        let step = s.implicit(p) / gg;
        p = sub(p, scale(g, step));
        if step.abs() * gg.sqrt() <= 1e-15 * (1.0 + norm(p)) {
            break;
        }
    }
    p
}

/// **How far a piece the whole length of an edge is carried** (`Beyond::run`): the edge from
/// `ends[0]` to `ends[1]` (a line) stretched past each end until its section through the edge's
/// point there (`hull`: the section's corners, a point of each curved side between) lies wholly
/// past every plane it is kept behind standing at that end by `margin` — a plane whose outward
/// normal runs along the edge cuts its far end, one running back its near end — as a run's prism
/// is (`solid::lowering`'s `run_piece`); a plane through neither end (where an edge a run-out runs
/// along ends) cuts it without carrying it.  The two points of the edge's line it is carried to.
/// Refused where a plane at an end runs along the edge (the run carried on along the face it ends
/// on); `None` where the section never lies past it.
fn carried_past(ends: [V; 2], halves: &[(V, V)], margin: f64, hull: &dyn Fn(V) -> Result<Vec<V>,KernelError>)
    -> Result<Option<[V; 2]>,KernelError> {
    let length = distance(ends[0], ends[1]);
    let d = unit(sub(ends[1], ends[0]));
    let at = |s: f64| add(ends[0], scale(d, s));
    let (mut lo, mut hi) = (0.0_f64, length);
    let standing = |o: V, n: V| ends.iter().any(|&e| dot(n, sub(e, o)).abs() <= 1e-9 * (1.0 + norm(e) + length));
    for &(o, n) in halves.iter().filter(|&&(o, n)| standing(o, n)) {
        let slope = dot(n, d);
        if slope.abs() < 1e-6 {
            return Err(KernelError::failed("a piece beyond a seam carried on along the face it ends on"));
        }
        let mut s = if slope > 0.0 { length } else { 0.0 };
        let mut past = false;
        for _ in 0..64 {
            // how far short of lying past the plane by `margin` the section stands
            let short = hull(at(s))?.iter().map(|&x| margin - dot(n, sub(x, o))).fold(f64::NEG_INFINITY, f64::max);
            if short <= 0.0 {
                past = true;
                break;
            }
            s += 1.01 * short / slope + slope.signum() * 1e-9 * (1.0 + length);
        }
        if !past {
            return Ok(None);
        }
        if slope > 0.0 { hi = hi.max(s) } else { lo = lo.min(s) }
    }
    Ok(Some([at(lo), at(hi)]))
}

/// `b`'s sections between the two through `through` (its ends, or the ball's centres there): the
/// planes square to the face's meeting with the wall, along the stretch of it between them whose
/// middle stands nearer theirs.
fn sections<'a>(b: &'a Beyond, through: [V; 2], tol: f64) -> Result<Sections<'a>,KernelError> {
    let face = &b.face;
    let meet = Traced::new(face.clone(), b.wall.clone(), Vec::new(), false);
    let feet = through.map(|q| meet.project(q));
    let size = distance(b.ends[0], b.ends[1]) + b.section.size();
    let (curves, exact) = match super::ssi::intersect(face, &b.wall, tol) {
        super::ssi::Ssi::Curves(cs) => (cs, true),
        super::ssi::Ssi::Same => return Err(KernelError::failed("a face and a wall on one surface")),
        super::ssi::Ssi::Traced => {
            let lo = [0, 1, 2].map(|k| feet[0][k].min(feet[1][k]) - 4.0 * size);
            let hi = [0, 1, 2].map(|k| feet[0][k].max(feet[1][k]) + 4.0 * size);
            (super::ssi::trace(face, &b.wall, &feet, lo, hi, tol)?, false)
        }
    };
    let curve = nearest(curves, &feet).ok_or_else(|| KernelError::failed("a face and a wall that meet nowhere"))?;
    // the stretch between the ends' sections — each end's nearest point of the meeting, the plane
    // square to it there through the end — the one whose middle stands nearer the ends'
    let t = through.map(|p| curve.inverse(p));
    let mid = scale(add(through[0], through[1]), 0.5);
    let (t0, span) = match curve.period() {
        Some(period) => {
            let fwd = (t[1] - t[0]).rem_euclid(period);
            let near = |t0: f64, span: f64| distance(meet.project(curve.point(t0 + 0.5 * span)), mid);
            if near(t[0], fwd) <= near(t[1], period - fwd) { (t[0], fwd) } else { (t[1], period - fwd) }
        }
        None => (t[0].min(t[1]), (t[1] - t[0]).abs()),
    };
    if span <= 1e-9 * (1.0 + t0.abs()) {
        return Err(KernelError::failed("a piece beyond a seam whose ends stand at one section"));
    }
    let flipped = (t0 - t[0]).abs() > 1e-12 * (1.0 + t0.abs());
    let guide = super::fillet::smooth_guide(&curve, t0, span).ok_or_else(|| KernelError::failed("the meeting could not be read smoothly"))?;
    let (fa, wall) = (face.clone(), b.wall.clone());
    Ok(Sections {
        at: Box::new(move |u: f64| {
            let u = u.clamp(0.0, 1.0);
            let e = meet.project(guide.point(u));
            let d = cross(fa.gradient(e), wall.gradient(e));
            (e, if dot(d, guide.d2(u).1) < 0.0 { scale(unit(d), -1.0) } else { unit(d) })
        }),
        flipped,
        exact: exact.then_some(curve),
    })
}

/// Of `curves`, the one passing nearest the points `by`.
fn nearest(curves: Vec<Curve>, by: &[V]) -> Option<Curve> {
    let off = |c: &Curve| by.iter().map(|&p| distance(c.point(c.inverse(p)), p)).sum::<f64>();
    curves.into_iter().min_by(|x, y| off(x).total_cmp(&off(y)))
}

/// The stretch of the closed-form curve `c` from `a` to `z` as an edge of `out`, from `va` to `vz`:
/// a line's segment, or a circle's or an ellipse's arc, the way round passing nearer `near`.
/// Nothing for any other curve, or where `a` or `z` stands off it by more than `tol`.
fn exact_edge(out: &mut Editor, c: &Curve, [a, z]: [V; 2], [va, vz]: [VertexId; 2], near: V, tol: f64)
    -> Option<usize> {
    if [a, z].iter().any(|&p| distance(c.point(c.inverse(p)), p) > tol) {
        return None;
    }
    let tau = std::f64::consts::TAU;
    // a frame turned over (its second and third axes reversed): the same conic run the other way
    let over = |f: &Frame| Frame { o: f.o, x: f.x, y: scale(f.y, -1.0), z: scale(f.z, -1.0) };
    let e = match *c {
        Curve::Line { .. } => out.edge(EdgeCurve::Curve(Curve::Line { p: a, d: unit(sub(z, a)) }),
            [0.0, distance(a, z)], [va, vz]),
        Curve::Circle(f, r) => {
            // from `a` itself: its frame's first axis through it
            let x = unit(sub(a, f.o));
            let f = Frame { o: f.o, x, y: cross(f.z, x), z: f.z };
            let at = |f: &Frame| { let w = sub(z, f.o); dot(w, f.y).datan2(dot(w, f.x)).rem_euclid(tau) };
            let off = |f: &Frame, t: f64| distance(f.at([r * t.dcos(), r * t.dsin(), 0.0]), near);
            let f = if off(&f, 0.5 * at(&f)) <= off(&over(&f), 0.5 * at(&over(&f))) { f } else { over(&f) };
            out.edge(EdgeCurve::Curve(Curve::Circle(f, r)), [0.0, at(&f)], [va, vz])
        }
        Curve::Ellipse(f, ma, mi) => {
            let run = |f: Frame| {
                let e = Curve::Ellipse(f, ma, mi);
                let t0 = e.inverse(a);
                let span = (e.inverse(z) - t0).rem_euclid(tau);
                let off = distance(e.point(t0 + 0.5 * span), near);
                (e, [t0, t0 + span], off)
            };
            let (fwd, back) = (run(f), run(over(&f)));
            let (e, t, _) = if fwd.2 <= back.2 { fwd } else { back };
            out.edge(EdgeCurve::Curve(e), t, [va, vz])
        }
        _ => return None,
    };
    Some(e.index())
}

/// Where the surfaces `s` and `t` meet from `a` to `z`, as an edge of `out` from `va` to `vz`, the
/// way passing nearer `near`: the meeting's closed form where `ssi::intersect` gives one through
/// both, else nothing.
fn exact_meeting(out: &mut Editor, s: &Surface, t: &Surface, ends: [V; 2], vs: [VertexId; 2], near: V, tol: f64)
    -> Option<usize> {
    let super::ssi::Ssi::Curves(cs) = super::ssi::intersect(s, t, tol) else { return None };
    exact_edge(out, &nearest(cs, &ends)?, ends, vs, near, tol)
}

/// The seam's stretch between the ends `q` as an edge of `out`, from `vq[0]` to `vq[1]`: a circle's
/// arc (the shorter, nearer the edge `near`), or a line's.
fn seam_edge(out: &mut Editor, seam: Seam, q: [V; 2], vq: [VertexId; 2], near: V) -> usize {
    let curve = match seam {
        Seam::Line(p, d) => Curve::Line { p, d },
        Seam::Circle(o, n, r) => Curve::Circle(Frame::about(o, n), r),
    };
    exact_edge(out, &curve, q, vq, near, f64::INFINITY).expect("a line's or a circle's stretch")
}

/// The edge of `out` from `a` to `z` (vertices `va`, `vz`) where `s` meets the plane through `o`
/// square to `n`: their meeting's closed form where `ssi::intersect` gives one, else fitted through
/// points of the straight line between projected onto both; and how far the fit misses.
#[allow(clippy::too_many_arguments)]
fn in_plane(out: &mut Editor, s: &Surface, o: V, n: V, [a, z]: [V; 2], [va, vz]: [VertexId; 2], tol: f64)
    -> Result<(usize, f64),KernelError> {
    let cap = Surface::Plane(Frame::about(o, n));
    let mid = crate::util::space::lerp(a, z, 0.5);
    if let Some(e) = exact_meeting(out, s, &cap, [a, z], [va, vz], mid, tol) {
        return Ok((e, 0.0));
    }
    let on = Traced::new(s.clone(), cap, Vec::new(), false);
    let at = |t: f64| if t <= 0.0 { a } else if t >= 1.0 { z } else { on.project(crate::util::space::lerp(a, z, t)) };
    let (curve, err) = fit_curve(&at, 3, 16, tol).ok_or_else(|| KernelError::failed("an edge of a piece beyond a seam could not be fitted"))?;
    let e = out.edge(EdgeCurve::Curve(Curve::BSpline(Arc::new(curve))), [0.0, 1.0], [va, vz]).index();
    Ok((e, err))
}

/// The piece of a chamfer's flat beyond the seam's normal surface (`Beyond`), fitted within `tol`;
/// glued to the edge's own piece on that surface (`split`).  Between where its leg crosses the seam,
/// a lens; the whole length of an edge beside a seam along it (`Beyond::run`), a tube of three
/// faces — the chain's strip from the seam to the leg, the flat from the leg to where it crosses the
/// normal surface, that surface back to the seam — capped in the sections square to the edge where
/// it is carried to, and cut off by the planes its run is kept behind.
pub(crate) fn flat_beyond(b: &Beyond, tol: f64) -> Result<Brep,KernelError> {
    let Across::Flat { legs: [lc, lw], ref split } = b.section else {
        return Err(KernelError::failed("a round's piece built as a flat's"));
    };
    if b.run.is_some() && b.seamed.iter().any(|&x| x) {
        return Err(KernelError::failed("a flat's piece starting where its leg crosses a seam aslant its edge"));
    }
    let [sc, sw] = b.sides;
    let size = lc.max(lw);
    // the flat's sum of distances, nothing on it, and its gradient
    let dc = |p: V| sc * b.chain.implicit(p);
    let dw = |p: V| sw * b.wall.implicit(p);
    let sum = |p: V| dc(p) / lw + dw(p) / lc - 1.0;
    let grad = |p: V| add(scale(b.chain.gradient(p), sc / lw), scale(b.wall.gradient(p), sw / lc));
    // each leg in a section: the chain's point `lc` from the wall, the wall's `lw` from the chain —
    // each where the face meets the other's offset, crossing the section's plane, from the edge's
    // point stepped out along each face
    let leg_meetings = [
        Traced::new(b.chain.clone(), b.wall.offset_surface(sw * lc, tol, "a leg", "the wall")?, Vec::new(), false),
        Traced::new(b.wall.clone(), b.chain.offset_surface(sc * lw, tol, "a leg", "the chain")?, Vec::new(), false),
    ];
    let legs_in = |p: V, n: V| -> [V; 2] {
        let along_chain = scale(unit(b.wall.gradient(p)), sw);
        [crossing_plane(&leg_meetings[0], p, n, add(p, scale(along_chain, lc))),
            crossing_plane(&leg_meetings[1], p, n, add(p, scale(b.toward, lw)))]
    };
    // where the flat crosses the normal surface in the plane through `o` square to `n`, from `guess`
    let crossing_in = |o: V, n: V, guess: V| -> Option<V> {
        let settled = |at: &[(V, f64); 3]| at.iter().all(|(_, m)| m.abs() <= 1e-13 * (size + norm(o)));
        crate::util::roots::newton_onto::<3>(guess, size, |p| Some([
            (split.gradient(p), split.implicit(p)), (grad(p), sum(p)), (n, dot(n, sub(p, o))),
        ]), settled)
    };
    // the section through the edge's point `p`: square to the face's meeting with the wall there
    let square = |p: V| unit(cross(b.face.gradient(p), b.wall.gradient(p)));
    let along = b.run.is_some();
    // the whole length of an edge: carried past each end until the seam, the leg on the chain, the
    // chain's strip between them and where the flat crosses the normal surface lie past its planes
    let through = match &b.run {
        None => b.ends,
        Some(halves) => carried_past(b.ends, halves, 0.1 * size, &|p: V| {
            let n = square(p);
            let s = seam_in(b.seam, p, n).ok_or_else(|| KernelError::failed("a piece the length of an edge beside a seam no line along it"))?;
            let [pa, pb] = legs_in(p, n);
            let x = crossing_in(p, n, crate::util::space::lerp(s, pb, 0.5))
                .ok_or_else(|| KernelError::failed("the flat beyond the seam never crosses its normal surface"))?;
            Ok(vec![s, onto(&b.chain, crate::util::space::lerp(s, pa, 0.5)), pa, x])
        })?.ok_or_else(|| KernelError::failed("a piece beyond a seam whose section never lies past the face it ends on"))?,
    };
    let secs = sections(b, through, tol)?;
    let section = &secs.at;
    let q = secs.ordered(b.ends);
    let frames = std::cell::RefCell::new(std::collections::BTreeMap::<u64, (V, [V; 2])>::new());
    let frame_at = |u: f64| -> (V, [V; 2]) {
        let u = u.clamp(0.0, 1.0);
        if let Some(&fr) = frames.borrow().get(&u.to_bits()) {
            return fr;
        }
        let (p, n) = section(u);
        let fr = (n, legs_in(p, n));
        frames.borrow_mut().insert(u.to_bits(), fr);
        fr
    };
    // the flat in each section: from `pa` to `pb`, pulled onto the sum's level across the chord
    let pulled = |t: V, pa: V, pb: V, v: f64| -> V {
        if v <= 0.0 {
            return pa;
        }
        if v >= 1.0 {
            return pb;
        }
        let across = unit(cross(t, sub(pb, pa)));
        let mut p = crate::util::space::lerp(pa, pb, v);
        for _ in 0..32 {
            let (fv, g) = (sum(p), dot(grad(p), across));
            if g.abs() < 1e-300 {
                break;
            }
            let step = fv / g;
            p = sub(p, scale(across, step));
            if step.abs() <= 1e-15 * (1.0 + norm(p)) {
                break;
            }
        }
        p
    };
    // each end of the leg is the seam's point there, read again from the leg: the two are one
    // vertex, so they agree within the reach a vertex is on a curve by (`tolerant::ON_CURVE`) —
    // to rounding, where the sections are right — or the piece is refused
    if !along {
        for (k, &end) in q.iter().enumerate() {
            let leg = frame_at(k as f64).1[0];
            if distance(leg, end) > ON_CURVE * tol {
                return Err(KernelError::failed(format!("the leg on the chain's next face misses the seam where the flat crosses it ({:.2e} off)",
                    distance(leg, end))));
            }
        }
    }
    // where the flat crosses the normal surface, in each section, each from the last's: from the
    // seam's end on, between where the leg crosses the seam; from the seam's point and the wall's
    // leg, along an edge's whole length
    let steps = 256;
    let first_guess = || {
        let (o, n) = section(0.0);
        seam_in(b.seam, o, n).map(|s| crate::util::space::lerp(s, frame_at(0.0).1[1], 0.5)).unwrap_or(o)
    };
    let mut table: Vec<V> = Vec::with_capacity(steps + 1);
    let mut last = if along { first_guess() } else { q[0] };
    for k in 0..=steps {
        let u = k as f64 / steps as f64;
        let (o, n) = section(u);
        let p = if !along && k == 0 { q[0] } else if !along && k == steps { q[1] } else {
            // (a step up off the seam, toward the region, so the march leaves the end it starts at)
            let guess = if !along { add(last, scale(b.toward, 1e-3 * size / steps as f64)) } else { last };
            crossing_in(o, n, guess).ok_or_else(|| KernelError::failed("the flat beyond the seam never crosses its normal surface"))?
        };
        table.push(p);
        last = p;
    }
    let cut_at = |s: f64| -> V {
        let x = s.clamp(0.0, 1.0) * steps as f64;
        let k = (x.floor() as usize).min(steps - 1);
        if !along && s <= 0.0 {
            return q[0];
        }
        if !along && s >= 1.0 {
            return q[1];
        }
        let guess = crate::util::space::lerp(table[k], table[k + 1], x - k as f64);
        let (o, n) = section(s);
        crossing_in(o, n, guess).unwrap_or(guess)
    };
    let cuts = std::cell::RefCell::new(std::collections::BTreeMap::<u64, V>::new());
    let cut_cached = |u: f64| -> V {
        let u = u.clamp(0.0, 1.0);
        if let Some(&p) = cuts.borrow().get(&u.to_bits()) {
            return p;
        }
        let p = cut_at(u);
        cuts.borrow_mut().insert(u.to_bits(), p);
        p
    };
    // the flat: between the legs, or along an edge's whole length from the chain's leg to where it
    // crosses the normal surface
    let flat = |u: f64, v: f64| -> V {
        let (t, [pa, pb]) = frame_at(u);
        if along { pulled(t, pa, cut_cached(u), v) } else { pulled(t, pa, pb, v) }
    };
    let bar = tol.max(1e-7 * size);
    let (net, net_err) = fit_net(&flat, 3, 3, 64, 4, tol).ok_or_else(|| KernelError::failed("the flat beyond the seam could not be fitted"))?;
    if net_err > bar {
        return Err(KernelError::failed(format!("the flat beyond the seam misses its fit by {net_err:e}")));
    }
    let mut out = Brep::editor();
    let middle = flat(0.5, 0.0);
    let chain = turned_from(&b.chain, middle);
    let split_face = turned_from(split, middle);
    let sheet = Surface::BSpline(Frame::new([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]), Arc::new(net.clone()));
    let [[u0, u1], [v0, v1]] = net.domain();
    if along {
        // the tube: its seam, the chain's leg and the flat's crossing along it, and a cap at each end
        // in the section there — the chain's meeting with it, the flat's row, the normal surface's line
        let ends = [0.0, 1.0].map(|u| section(u));
        let seams = ends.map(|(o, n)| seam_in(b.seam, o, n));
        let [Some(s0), Some(s1)] = seams else {
            return Err(KernelError::failed("a piece the length of an edge beside a seam no line along it"));
        };
        let s = [s0, s1];
        let vs = s.map(|p| out.vertex(p));
        let vl = [u0, u1].map(|u| out.vertex(net.point(u, v0)));
        let vx = [u0, u1].map(|u| out.vertex(net.point(u, v1)));
        let seam = seam_edge(&mut out, b.seam, s, vs, section(0.5).0);
        let leg = out.edge(EdgeCurve::Curve(column(&net, 0)), [u0, u1], vl).index();
        let cut = out.edge(EdgeCurve::Curve(column(&net, net.poles[0].len() - 1)), [u0, u1], vx).index();
        let mut fit_err: f64 = 0.0;
        let mut caps = Vec::new();
        for k in 0..2 {
            let (o, n) = ends[k];
            let (leg_at, cut_at) = (out.vertices()[vl[k].index()].p, out.vertices()[vx[k].index()].p);
            let (chainside, err) = in_plane(&mut out, &b.chain, o, n, [s[k], leg_at], [vs[k], vl[k]], tol)?;
            fit_err = fit_err.max(err);
            let i = if k == 0 { 0 } else { net.poles.len() - 1 };
            let row = out.edge(EdgeCurve::Curve(Curve::BSpline(Arc::new(net.row(i)))), [v0, v1], [vl[k], vx[k]]).index();
            let back = out.edge(EdgeCurve::Curve(Curve::Line { p: cut_at, d: unit(sub(s[k], cut_at)) }),
                [0.0, distance(cut_at, s[k])], [vx[k], vs[k]]).index();
            caps.push([chainside, row, back]);
        }
        let p = s[0];
        face_out(&mut out, chain, scale(b.chain.gradient(p), -sc), &[seam, caps[1][0], leg, caps[0][0]], "a")?;
        face_out(&mut out, sheet, grad(middle), &[leg, caps[1][1], cut, caps[0][1]], "flat")?;
        face_out(&mut out, split_face, scale(split.gradient(p), -1.0), &[cut, caps[1][2], seam, caps[0][2]], "split")?;
        for k in 0..2 {
            let (o, n) = ends[k];
            face_out(&mut out, Surface::Plane(Frame::about(o, n)), if k == 0 { scale(n, -1.0) } else { n }, &caps[k],
                ["start", "end"][k])?;
        }
        out.measure_tolerances();
        return out.finish_checked(10.0 * tol.max(net_err).max(fit_err)).map_err(|e| e.saying(|e| format!("the flat beyond the seam: {e}")));
    }
    let (cut_curve, cut_err) = fit_curve(&cut_at, 3, 64, tol).ok_or_else(|| KernelError::failed("the flat's crossing could not be fitted"))?;
    if cut_err > bar {
        return Err(KernelError::failed(format!("the flat's crossing with the seam's normal surface misses its fit by {cut_err:e}")));
    }
    let vq = q.map(|p| out.vertex(p));
    let seam = seam_edge(&mut out, b.seam, q, vq, section(0.5).0);
    let leg = out.edge(EdgeCurve::Curve(column(&net, 0)), [u0, u1], vq).index();
    let cut = out.edge(EdgeCurve::Curve(Curve::BSpline(Arc::new(cut_curve))), [0.0, 1.0], vq).index();
    // each face's surface with its seam turned away from the piece
    let p = q[0];
    face_out(&mut out, chain, scale(b.chain.gradient(p), -sc), &[seam, leg], "a")?;
    face_out(&mut out, sheet, grad(p), &[leg, cut], "flat")?;
    face_out(&mut out, split_face, scale(split.gradient(p), -1.0), &[cut, seam], "split")?;
    out.measure_tolerances();
    out.finish_checked(10.0 * tol.max(net_err).max(cut_err)).map_err(|e| e.saying(|e| format!("the flat beyond the seam: {e}")))
}

/// **A round's piece beyond a seam's normal surface** (#422's rung 3): the ball of its `radius` beside
/// the wall touches the chain's next face (the torus) where its centre stands past the seam's
/// offset — between the sections through its centres where it touches the seam (over `ends`, its
/// touches there) — and the edge's own face elsewhere: a ring's stretch glued to this at both
/// ends, or along a traced edge the ball rolled along it with that stretch cut away.  Its centre runs
/// where the wall's offset meets the chain's, read in the edge's sections (the planes square to
/// it; a ring's half-planes through its axis, where at its ends the ball's arc lies, its centre's
/// path square to them there); its canal is the ball's arc between where it touches the chain and
/// the wall, fitted.  The piece: the canal; on the chain's face the lens between the seam and the
/// touch; on the edge's own face (a plane) the strip from the edge to the seam; on the wall the
/// strip from the edge to the touch; and at each end the cap in the plane of the ball's arc, square
/// to its centre's path.  The edge and each cap's line down the wall are the meetings
/// `ssi::intersect` gives in closed form (a ring's circle, a line down a cylinder), fitted where
/// it gives none.  The whole length of an edge beside a seam along it (`Beyond::run`, #962: a foot
/// standing against a drafted side by its rounded corner, the ball touching the corner's cone all
/// along), the ball touches the chain past the seam everywhere: the chain's strip runs from the
/// seam to the touch, each cap meets it in a fourth side, and the piece is carried past the edge's
/// ends and cut off by the planes its run is kept behind, and by the planes square to the edge it
/// was carried to (the second of what it returns; none between seam crossings): its caps stand in
/// the planes of the ball's arc, which are not those.  Where the edge's own line meets the seam
/// before it is carried so far (a rib whose end stands a hair short of its wall's rounded corner,
/// #1656), a cap would stand across the seam: carried a quarter as far, and so on, while its caps
/// lie past the planes that cut it.
pub(crate) fn round_beyond(b: &Beyond, tol: f64) -> Result<(Brep, Vec<(V, V)>),KernelError> {
    for share in [1.0, 0.25, 0.0625, 0.015625] {
        if let Some(piece) = round_carried(b, share, tol)? { return Ok(piece) }
    }
    Err(KernelError::failed("a ball beyond a seam whose touch comes back short of the seam where its piece is carried past the edge's end"))
}

/// `round_beyond`, its piece carried past the edge's ends by `share` of the most it is: `None` where
/// a cap of it stands across the seam, the edge's own line past it there, or it does not lie past a
/// plane that is to cut it.
fn round_carried(b: &Beyond, share: f64, tol: f64) -> Result<Option<(Brep, Vec<(V, V)>)>,KernelError> {
    let Across::Round { radius: r } = b.section else { return Err(KernelError::failed("a flat's piece built as a round's")) };
    let [sc, sw] = b.sides;
    // the ball's centre in each section: where the wall's offset meets the chain's, from the edge's
    // point stepped off both faces
    let spine = Traced::new(
        b.wall.offset_surface(sw * r, tol, "a ball", "the wall")?,
        b.chain.offset_surface(sc * r, tol, "a ball", "the chain's face")?,
        Vec::new(), false,
    );
    let toward = |s: &Surface, side: f64, p: V| scale(unit(s.gradient(p)), -side);
    let ball_in = |p: V, n: V| -> (V, [V; 2]) {
        let guess = add(add(p, scale(scale(unit(b.wall.gradient(p)), sw), r)), scale(b.toward, r));
        let c = crossing_plane(&spine, p, n, guess);
        (c, [toward(&b.chain, sc, c), toward(&b.wall, sw, c)])
    };
    let along = b.run.is_some();
    // the sections through the ball's centres at the ends, over the plane the edge stands on; along
    // an edge's whole length, carried past each end until the edge's point, the seam, the chain's
    // strip, the ball's arc and its centre lie past its planes — and there, as a run's prism, ending
    // square to the edge (`square`): the caps, in the planes of the ball's arc, carried on past
    // those planes too, to be cut off by them
    let hull = |p: V| -> Result<Vec<V>,KernelError> {
        let n = unit(cross(b.face.gradient(p), b.wall.gradient(p)));
        let s = seam_in(b.seam, p, n).ok_or_else(|| KernelError::failed("a piece the length of an edge beside a seam no line along it"))?;
        let (c, e) = ball_in(p, n);
        let touch = add(c, scale(e[0], r));
        let mut pts = vec![p, s, onto(&b.chain, crate::util::space::lerp(s, touch, 0.5)), c];
        pts.extend((0..=8).map(|k| add(c, scale(crate::util::space::slerp(e[0], e[1], k as f64 / 8.0), r))));
        Ok(pts)
    };
    // (an end where the touch crosses the seam, #994: no further, and nothing carried past it)
    let seamed = if along { b.seamed } else { [false; 2] };
    let (through, square) = match &b.run {
        None => (b.ends.map(|q| add(q, scale(b.toward, r))), Vec::new()),
        Some(halves) => {
            let Some([a, z]) = carried_past(b.ends, halves, 0.1 * r * share, &hull)? else { return Ok(None) };
            let d = unit(sub(z, a));
            let square: Vec<(V, V)> = [(a, scale(d, -1.0)), (z, d)].into_iter().enumerate()
                .filter(|&(k, _)| !seamed[k]).map(|(_, h)| h).collect();
            let Some(through) = carried_past([a, z], &square, r * share, &hull)? else { return Ok(None) };
            (through, square)
        }
    };
    let secs = sections(b, through, tol)?;
    let (section, exact) = (&secs.at, secs.exact.clone());
    let q = secs.ordered(b.ends);
    let frames = std::cell::RefCell::new(std::collections::BTreeMap::<u64, (V, [V; 2])>::new());
    let frame_at = |u: f64| -> (V, [V; 2]) {
        let u = u.clamp(0.0, 1.0);
        if let Some(&fr) = frames.borrow().get(&u.to_bits()) {
            return fr;
        }
        let (p, n) = section(u);
        let fr = ball_in(p, n);
        frames.borrow_mut().insert(u.to_bits(), fr);
        fr
    };
    let size = r + distance(q[0], q[1]);
    // (which end starts where the touch crosses the seam, in the order the stretch runs)
    let seamed = if secs.flipped { [seamed[1], seamed[0]] } else { seamed };
    // (the ball's touch at each end is the seam's point there, within the reach, as the leg's is)
    if !along {
        for (k, &end) in q.iter().enumerate() {
            let (c, [et, _]) = frame_at(k as f64);
            let touch = add(c, scale(et, r));
            if distance(touch, end) > ON_CURVE * tol {
                return Err(KernelError::failed(format!("the ball beyond the seam misses the seam at its end ({:.2e} off)", distance(touch, end))));
            }
        }
    }
    let bar = tol.max(1e-7 * size);
    let canal = |u: f64, v: f64| { let (c, e) = frame_at(u); add(c, scale(crate::util::space::slerp(e[0], e[1], v), r)) };
    let super::fillet::Canal { net, err: net_err, .. } =
        super::fillet::canal_fitted(&|u| { let (c, e) = frame_at(u); (c, e, r) }, tol, size, &[])
            .ok_or_else(|| KernelError::failed("the canal beyond the seam could not be fitted"))?;
    if net_err > bar {
        return Err(KernelError::failed(format!("the canal beyond the seam misses its fit by {net_err:e}")));
    }
    let [[u0, u1], [v0, v1]] = net.domain();
    let last_v = net.poles[0].len() - 1;
    // each cap: the plane of the ball's arc at an end, square to its centre's path there
    // (the way the centre's path runs at `c`, where both offsets meet)
    let path = |c: V| unit(cross(spine.a.gradient(c), spine.b.gradient(c)));
    // each end's centre, where the ball touches the wall, and its cap's normal along the path
    let caps_at: [(V, V, V); 2] = [0, 1].map(|k| {
        let (c, [_, ew]) = frame_at(k as f64);
        // (where the touch crosses the seam the path runs along the edge, #994: the section itself,
        // the edge's own run's end)
        let d = if seamed[k] { section(k as f64).1 } else { path(c) };
        let ahead = sub(frame_at(if k == 0 { 1e-3 } else { 1.0 }).0, frame_at(if k == 0 { 0.0 } else { 1.0 - 1e-3 }).0);
        (c, add(c, scale(ew, r)), if dot(d, ahead) < 0.0 { scale(d, -1.0) } else { d })
    });
    // where the seam crosses each cap (along an edge's whole length), else where the ball touches it
    let seam_at = if along {
        let at = caps_at.map(|(c, _, d)| seam_in(b.seam, c, d));
        let [Some(a), Some(z)] = at else {
            return Err(KernelError::failed("a piece the length of an edge beside a seam no line along it"));
        };
        // an end where the touch crosses the seam (#994): the touch itself, on the seam within the
        // reach a vertex is on a curve by
        let mut at = [a, z];
        for k in (0..2).filter(|&k| seamed[k]) {
            let (c, [et, _]) = frame_at(k as f64);
            let touch = add(c, scale(et, r));
            if distance(touch, at[k]) > ON_CURVE * tol {
                return Err(KernelError::failed(format!("the ball beyond the seam misses the seam where it starts ({:.2e} off)",
                    distance(touch, at[k]))));
            }
            at[k] = touch;
        }
        at
    } else { q };
    // the edge's point in the plane through `c` square to `d`: where the face, the wall and that
    // plane meet, from the corner the ball stands in
    let plane_of = |p: V| dot(b.toward, sub(p, seam_at[0]));
    let crease_in = |c: V, d: V| -> Option<V> {
        let ew = toward(&b.wall, sw, c);
        let guess = sub(add(c, scale(ew, r)), scale(b.toward, r));
        crate::util::roots::newton_onto::<3>(guess, r, |p| Some([
            (b.toward, plane_of(p)), (b.wall.gradient(p), b.wall.implicit(p)), (d, dot(d, sub(p, c))),
        ]), |at| at.iter().all(|(_, m)| m.abs() <= 1e-13 * (size + norm(c))))
    };
    let crease = [0, 1].map(|k| crease_in(caps_at[k].0, caps_at[k].2));
    let [Some(k0), Some(k1)] = crease else { return Err(KernelError::failed("the round's caps meet no edge")) };
    let crease = [k0, k1];
    let mut out = Brep::editor();
    let vc = [0, 1].map(|k| out.vertex(crease[k]));
    let vq = [0, 1].map(|k| out.vertex(net.point([u0, u1][k], v0)));
    let vw = [0, 1].map(|k| out.vertex(net.point([u0, u1][k], v1)));
    // the seam's own vertices where it runs past the touch (an edge's whole length); else the touch's
    let vs = if along { [0, 1].map(|k| if seamed[k] { vq[k] } else { out.vertex(seam_at[k]) }) } else { vq };
    for k in (0..2).filter(|&k| along && !seamed[k]) {
        let touch = out.vertices()[vq[k].index()].p;
        if distance(seam_at[k], touch) <= 10.0 * tol {
            return Err(KernelError::failed("a ball beyond a seam along its edge touching the chain on the seam"));
        }
        // the chain's strip from the seam on to the touch, away from the edge (#994: a seam crossing
        // the edge's footprint aslant comes back past the touch somewhere along the line)
        if dot(sub(touch, seam_at[k]), sub(seam_at[k], crease[k])) <= 0.0 {
            return Ok(None);
        }
        // (the cap in the plane of the ball's arc, tilted from the square one it is cut off by)
        let (c, e) = frame_at(k as f64);
        let cap = (0..=8).map(|i| add(c, scale(crate::util::space::slerp(e[0], e[1], i as f64 / 8.0), r))).chain([crease[k], seam_at[k]]);
        let out_there = caps_at[k].2;
        let short = |o: V, n: V| dot(n, out_there) * [-1.0, 1.0][k] > 0.0 && cap.clone().any(|p| dot(n, sub(p, o)) <= 10.0 * tol);
        if square.iter().any(|&(o, n)| short(o, n)) { return Ok(None) }
    }
    // a circle's arc from `a` to `z_` the short way about `c`, turning about `n` or against it
    let arc = |out: &mut Editor, c: V, n: V, a: V, z_: V, va: VertexId, vz: VertexId| -> usize {
        let x = unit(sub(a, c));
        let n = if dot(cross(x, sub(z_, c)), n) < 0.0 { scale(n, -1.0) } else { n };
        let frame = Frame { o: c, x, y: cross(n, x), z: n };
        let w = sub(z_, c);
        let end = dot(w, frame.y).datan2(dot(w, frame.x));
        out.edge(EdgeCurve::Curve(Curve::Circle(frame, distance(a, c))), [0.0, end], [va, vz]).index()
    };
    // a curve through `at(s)` from its start to its end, fitted, its ends exactly those
    let fitted = |out: &mut Editor, at: &dyn Fn(f64) -> V, va: VertexId, vz: VertexId| -> Result<(usize, f64),KernelError> {
        let (curve, err) = fit_curve(at, 3, 16, tol).ok_or_else(|| KernelError::failed("a round's edge could not be fitted"))?;
        let e = out.edge(EdgeCurve::Curve(Curve::BSpline(Arc::new(curve))), [0.0, 1.0], [va, vz]).index();
        Ok((e, err))
    };
    let mut fit_err: f64 = 0.0;
    // the edge between the caps: the meeting's closed form, else the meeting read through the
    // planes square to the centre's path along the way
    let crease_edge = match exact.and_then(|c| exact_edge(&mut out, &c, crease, vc, section(0.5).0, tol)) {
        Some(e) => e,
        None => {
            let at = |s: f64| -> V {
                if s <= 0.0 { return crease[0] }
                if s >= 1.0 { return crease[1] }
                let (c, _) = frame_at(s);
                crease_in(c, path(c)).unwrap_or(c)
            };
            let (e, err) = fitted(&mut out, &at, vc[0], vc[1])?;
            fit_err = fit_err.max(err);
            e
        }
    };
    let seam_arc = seam_edge(&mut out, b.seam, seam_at, vs, section(0.5).0);
    let touch_chain = out.edge(EdgeCurve::Curve(column(&net, 0)), [u0, u1], vq).index();
    let touch_wall = out.edge(EdgeCurve::Curve(column(&net, last_v)), [u0, u1], vw).index();
    // each cap: along the face from the edge to the seam, (along the chain from the seam to the
    // touch,) the ball's arc, back down the wall
    let mut caps: Vec<Vec<usize>> = Vec::new();
    for k in 0..2 {
        let (c, w, d) = caps_at[k];
        let bottom = out.edge(EdgeCurve::Curve(Curve::Line { p: crease[k], d: unit(sub(seam_at[k], crease[k])) }),
            [0.0, distance(crease[k], seam_at[k])], [vc[k], vs[k]]).index();
        let touch = out.vertices()[vq[k].index()].p;
        // where the cap's plane cuts the chain, from the seam to the ball's touch
        let chainside = if along && !seamed[k] {
            let (e, err) = in_plane(&mut out, &b.chain, c, d, [seam_at[k], touch], [vs[k], vq[k]], tol)?;
            fit_err = fit_err.max(err);
            Some(e)
        } else { None };
        // where the cap's plane cuts the wall, from the edge to the wall's touch
        let (side, err) = in_plane(&mut out, &b.wall, c, d, [crease[k], w], [vc[k], vw[k]], tol)?;
        fit_err = fit_err.max(err);
        let ball = arc(&mut out, c, d, touch, w, vq[k], vw[k]);
        caps.push([Some(bottom), chainside, Some(ball), Some(side)].into_iter().flatten().collect());
    }
    // (each cap's edges by name: its line on the face, its arc and its line down the wall)
    let (ball_of, side_of) = (|k: usize| caps[k][caps[k].len() - 2], |k: usize| caps[k][caps[k].len() - 1]);
    let middle = canal(0.5, 0.0);
    let plane = Surface::Plane(Frame::about(seam_at[0], b.toward));
    let wall = turned_from(&b.wall, middle);
    let chain = turned_from(&b.chain, middle);
    let sheet = Surface::BSpline(Frame::new([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]), Arc::new(net));
    // outward from the piece at each face's first vertex
    face_out(&mut out, plane, scale(b.toward, -1.0), &[crease_edge, caps[1][0], seam_arc, caps[0][0]], "a")?;
    if along {
        // (an end where the touch crosses the seam has no strip there, #994)
        let strip = |k: usize| (!seamed[k]).then(|| caps[k][1]);
        let loop_: Vec<usize> = [Some(seam_arc), strip(1), Some(touch_chain), strip(0)].into_iter().flatten().collect();
        face_out(&mut out, chain, toward(&b.chain, sc, middle), &loop_, "a")?;
    } else {
        face_out(&mut out, chain, toward(&b.chain, sc, q[0]), &[seam_arc, touch_chain], "a")?;
    }
    face_out(&mut out, wall, toward(&b.wall, sw, crease[0]), &[crease_edge, side_of(1), touch_wall, side_of(0)], "b")?;
    let first = out.vertices()[vq[0].index()].p;
    face_out(&mut out, sheet, sub(caps_at[0].0, first), &[touch_chain, ball_of(1), touch_wall, ball_of(0)], "round")?;
    for k in 0..2 {
        let (c, _, d) = caps_at[k];
        let cap = Surface::Plane(Frame::about(c, d));
        face_out(&mut out, cap, if k == 0 { scale(d, -1.0) } else { d }, &caps[k], ["start", "end"][k])?;
    }
    out.measure_tolerances();
    let out = out.finish_checked(10.0 * tol.max(net_err).max(fit_err)).map_err(|e| e.saying(|e| format!("the round beyond the seam: {e}")))?;
    Ok(Some((out, square)))
}

/// A torus's or a cylinder's frame turned so its seam (first parameter nought) stands opposite
/// `p` about its axis, away from a piece about `p`; any other surface as it is.
fn turned_from(s: &Surface, p: V) -> Surface {
    let frame = |f: &Frame| {
        let w = sub(p, f.o);
        let radial = sub(w, scale(f.z, dot(w, f.z)));
        (norm(radial) > 1e-12).then(|| { let x = scale(unit(radial), -1.0); Frame { x, y: cross(f.z, x), ..*f } })
    };
    match s {
        Surface::Torus(f, big, r) => frame(f).map_or(s.clone(), |g| Surface::Torus(g, *big, *r)),
        Surface::Cylinder(f, r) => frame(f).map_or(s.clone(), |g| Surface::Cylinder(g, *r)),
        _ => s.clone(),
    }
}
