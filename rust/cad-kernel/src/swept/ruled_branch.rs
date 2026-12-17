//! Recover a branch lost where two edge fans share a vertex trajectory.
//!
//! At times t and s the two rulings are P(t)+xD(t), P(s)+yE(s).
//! The ordinary intersection equation has a whole known component s=t.
//! Divide its scalar triple product by s-t before continuing beside the
//! common rail. See lean/RuledBranch.lean for the incidence equivalence.
//! Used for dense polygonal traces and after a failed trim and witness search.

use crate::family::{Rail, Rim, Run, Sheet};
use crate::geom::{Curve, Surface};
use crate::nurbs::{interpolate, BSpline};
use crate::topo::{Brep, Given};
use crate::util::space::{add, cross, distance, dot, norm, scale, sub};
use std::sync::Arc;

pub(super) mod returning;
type V = [f64; 3];

struct Pair<'a> {
    a: &'a Surface,
    b: &'a Surface,
    tol: f64,
}

/// A known junction and the end of each ruling used as its origin.
/// At a rail contact t=s. A third sheet may also supply a junction
/// at distinct times, including on a separate run of a folded fan.
#[derive(Clone, Copy)]
struct Junction {
    point: V,
    t: f64,
    s: f64,
    ua: f64,
    ub: f64,
}

impl Pair<'_> {
    /// Solve for the other time with t fixed. Reconstruct both points
    /// by projecting onto the two rulings. The divided difference tends
    /// to the rail velocity at equal times. Do not accept the diagonal
    /// itself as a solution away from the supplied junction.
    fn solve(&self, j: Junction, t: f64, mut s: f64) -> Option<V> {
        let (p, d, v) = self.a.d1([j.ua, t]);
        let equation = |s: f64| {
            let (q, e, _) = self.b.d1([j.ub, s]);
            let w = if t == s { v } else { scale(sub(q, p), 1. / (s - t)) };
            let n = cross(d, e);
            (dot(w, n), w, n, q, e)
        };
        let scale_time = (s - t).abs().max((t - j.t).abs());
        if scale_time == 0. {
            return None;
        }
        for _ in 0..16 {
            let (h, w, n, q, e) = equation(s);
            let nn = dot(n, n);
            if !h.is_finite() || nn <= 1e-16 * dot(d, d) * dot(e, e) {
                return None;
            }
            if h.abs() <= 0.005 * self.tol * nn.sqrt() / scale_time.max(1.) {
                let x = (s - t) * dot(cross(w, e), n) / nn;
                let y = (s - t) * dot(cross(w, d), n) / nn;
                let first = add(p, scale(d, x));
                let second = add(q, scale(e, y));
                if s == t
                    || (j.s - j.t) * (s - t) < 0.
                    || !(0. ..=1.).contains(&(j.ua + x))
                    || !(0. ..=1.).contains(&(j.ub + y))
                    || distance(first, second) > self.tol * 0.1
                {
                    return None;
                }
                return Some(first);
            }
            let step = 1e-5 * scale_time;
            let slope = (equation(s + step).0 - equation(s - step).0) / (2. * step);
            let correction = h / slope;
            if !correction.is_finite() || correction.abs() > scale_time {
                return None;
            }
            s -= correction;
        }
        None
    }

    /// Connect to an independently checked point on the regular part
    /// of the old trace. Keep the rest of its spline exactly. At a
    /// shallow contact parameter error can greatly exceed normal error,
    /// so check the new spans against both sheets in space.
    fn continue_to(&self, j: Junction, c: &BSpline, start: f64, end: f64) -> Option<[Curve; 2]> {
        let join = (1..=24).find_map(|i| {
            let u = start + (end - start) * (i as f64 / 32.);
            let p = c.point(u);
            let t = self.a.inverse(p)[1];
            let s = self.b.inverse(p)[1];
            if (t - s).abs() <= 0.01 * (t - j.t).abs() {
                return None;
            }
            let q = self.solve(j, t, s)?;
            (distance(q, p) <= 0.4 * self.tol).then_some((u, t, s))
        })?;
        let (u, t, s) = join;
        let span = self.span_to(j, c.point(u), t, s)?;
        Some([
            Curve::BSpline(Arc::new(span)),
            Curve::BSpline(Arc::new(c.segment([u.min(end), u.max(end)]))),
        ])
    }

    fn span_to(&self, j: Junction, anchor: V, t: f64, s: f64) -> Option<BSpline> {
        if distance(anchor, j.point) <= self.tol {
            return None;
        }
        for n in [8, 16, 32, 64, 128] {
            let at: Vec<_> = (0..=n).map(|i| i as f64 / n as f64).collect();
            let mut points = vec![j.point];
            for &v in &at[1..n] {
                let p = self.solve(j, j.t + (t - j.t) * v, j.s + (s - j.s) * v)?;
                points.push(p);
            }
            points.push(anchor);
            let span = interpolate(&points, &at, 3)?;
            // A proposed extension to a triple point must advance all
            // the way to the anchor. For a nonrational spline the
            // derivative is a convex combination of scaled successive
            // pole differences. Check its projection on the chord.
            if j.t != j.s && !span.poles.windows(2).all(|w| {
                dot(sub(w[1], w[0]), sub(anchor, j.point)) > 0.
            }) {
                continue;
            }
            let on = |p: V| {
                [self.a, self.b]
                    .iter()
                    .all(|a| distance(a.point(a.inverse(p)), p) <= self.tol)
            };
            if (0..=4 * n).all(|i| on(span.point(i as f64 / (4 * n) as f64))) {
                return Some(span);
            }
        }
        None
    }

    fn rail_contact(&self, rail: &Curve, point: V) -> Option<Junction> {
        let t = rail.inverse(point);
        if distance(rail.point(t), point) > self.tol {
            return None;
        }
        let ua = self.a.inverse(point)[0].round();
        let ub = self.b.inverse(point)[0].round();
        let (p, d, velocity) = self.a.d1([ua, t]);
        let (q, e, _) = self.b.d1([ub, t]);
        let n = cross(d, e);
        if distance(p, point).max(distance(q, point)) > self.tol
            || dot(n, velocity).abs() > 1e-6 * norm(n) * norm(velocity)
        {
            return None;
        }
        Some(Junction { point, t, s: t, ua, ub })
    }

    /// A branch which switches onto the rail must pass through a
    /// stationary contact. Recover the event from a shared vertex and
    /// the time velocity, independently of the drifting trace.
    fn diagonal(&self, a: &Brep, b: &Brep, rail: &Curve, curve: &Curve, c: &BSpline) -> Option<[Curve; 2]> {
        let size = a.size().max(b.size());
        let tol = self.tol;
        for v in a.vertices() {
            let point = v.p;
            if !b.vertices().iter().any(|w| distance(point, w.p) <= tol) {
                continue;
            }
            let Some(j) = self.rail_contact(rail, point) else { continue };
            let [lo, hi] = c.domain();
            let u = curve.inverse(point).clamp(lo, hi);
            let gap = distance(point, c.point(u));
            if gap <= tol || gap > 8. * (tol * size).sqrt() {
                continue;
            }
            // The rail already supplies the coincident part. Only
            // replace a trace which follows it on exactly one side.
            let follows = |end| {
                [0.2, 0.5, 0.8].iter().all(|&f| {
                    let x = c.point(u + (end - u) * f);
                    distance(rail.point(rail.inverse(x)), x) <= tol
                })
            };
            let end = match (follows(lo), follows(hi)) {
                (true, false) => hi,
                (false, true) => lo,
                _ => continue,
            };
            if let Some(branch) = self.continue_to(j, c, u, end) {
                return Some(branch);
            }
        }
        None
    }

    /// A march can follow the common trajectory past the contact.
    /// The lost part is sometimes the *whole* branch to an end pose.
    /// An intersection with that pose supplies an independent anchor
    /// on the end ruling. Only accept one on both fans, away from the
    /// diagonal, on the side of the event followed by the trace.
    fn to_rim(&self, j: Junction, toward: f64, given: &[Given]) -> Option<Curve> {
        let at_end = |s: &Surface, uv: [f64; 2], x| {
            s.defined::<Sheet>().is_some_and(|h| {
                h.span()
                    .iter()
                    .any(|&t| distance(s.point([uv[0], t]), x) <= self.tol)
            })
        };
        for g in given {
            if !g.surfaces.contains(self.a) && !g.surfaces.contains(self.b) {
                continue;
            }
            if !g.surfaces.iter().any(|s| matches!(s, Surface::Plane(_))) {
                continue;
            }
            for c in &g.curves {
                let Curve::BSpline(c) = c else { continue };
                for x in c.domain().map(|u| c.point(u)) {
                    let p = self.a.inverse(x);
                    let q = self.b.inverse(x);
                    if ![p, q].iter().all(|uv| {
                        (0. ..=1.).contains(&uv[0]) && (uv[1] - j.t) * (toward - j.t) > 0.
                    }) || !(at_end(self.a, p, x) || at_end(self.b, q, x))
                        || distance(self.a.point(p), x).max(distance(self.b.point(q), x)) > self.tol
                        || distance(self.a.point([j.ua, p[1]]), x) <= self.tol
                        || (p[1] - q[1]).abs() <= 0.01 * (p[1] - j.t).abs()
                    {
                        continue;
                    }
                    if let Some(span) = self.span_to(j, x, p[1], q[1]) {
                        if span
                            .poles
                            .windows(2)
                            .all(|w| dot(sub(w[1], w[0]), sub(x, j.point)) > 0.)
                        {
                            return Some(Curve::BSpline(Arc::new(span)));
                        }
                    }
                }
            }
        }
        None
    }

    /// Locate the stationary corner by identity, not by angular
    /// agreement of the two inverted normals near a tangency. Only
    /// discard a tail confined to the common rail's uncertainty band.
    fn reattach(
        &self,
        a: &Brep,
        b: &Brep,
        rail: &Curve,
        curve: &Curve,
        c: &BSpline,
        given: &[Given],
    ) -> Option<Vec<Curve>> {
        let radius = 8. * (self.tol * a.size().max(b.size())).sqrt();
        let [lo, hi] = c.domain();
        for v in a.vertices() {
            if !b.vertices().iter().any(|w| distance(v.p, w.p) <= self.tol) {
                continue;
            }
            let Some(j) = self.rail_contact(rail, v.p) else {
                continue;
            };
            let u = curve.inverse(v.p).clamp(lo, hi);
            let gap = distance(v.p, c.point(u));
            if gap > radius {
                continue;
            }
            let (near, far) = if u - lo < hi - u { (lo, hi) } else { (hi, lo) };
            let along = |end: f64| {
                (1..=16).all(|i| {
                    let x = c.point(u + (end - u) * i as f64 / 16.);
                    distance(x, rail.point(rail.inverse(x))) <= radius
                })
            };
            if !along(near) {
                continue;
            }
            if gap > self.tol && !along(far) {
                if let Some(pair) = self.continue_to(j, c, u, far) {
                    return Some(pair.into());
                }
            }
            let mid = 0.5 * (u + far);
            if along(mid) {
                let toward = rail.inverse(c.point(mid));
                if let Some(span) = self.to_rim(j, toward, given) {
                    return Some(vec![curve.clone(), span]);
                }
            }
        }
        None
    }

    /// A trace ending in the interior of both fans can stop short of
    /// an already known triple point on a ruling endpoint. Only
    /// continue forward to a point incident to both original surfaces.
    /// An intervening rim can shorten the trace arbitrarily. Its
    /// length therefore gives no bound on the missing portion.
    fn triple(&self, given: &[Given], c: &BSpline) -> Option<[Curve; 2]> {
        let [lo, hi] = c.domain();
        for (start, end, sign) in [(lo, hi, -1.), (hi, lo, 1.)] {
            let (p, d) = c.d1(start);
            let interior = |a: &Surface| {
                let uv = a.inverse(p);
                (0. ..1.).contains(&uv[0])
                    && distance(a.point(uv), p) <= self.tol
                    && distance(a.point([uv[0].round(), uv[1]]), p) > self.tol
            };
            if !interior(self.a) || !interior(self.b) {
                continue;
            }
            for g in given
                .iter()
                .filter(|g| g.surfaces.contains(self.b) && !g.surfaces.contains(self.a))
            {
                for curve in &g.curves {
                    let Curve::BSpline(other) = curve else { continue };
                    for point in other.domain().map(|u| other.point(u)) {
                        let v = sub(point, p);
                        let gap = norm(v);
                        if gap <= self.tol || norm(d) == 0. || sign * dot(v, d) < 0.99 * norm(d) * gap {
                            continue;
                        }
                        let [x, t] = self.a.inverse(point);
                        let [y, s] = self.b.inverse(point);
                        let (ua, ub) = (x.round(), y.round());
                        if distance(self.a.point([ua, t]), point) > self.tol
                            || distance(self.b.point([y, s]), point) > self.tol
                            || t == s
                        {
                            continue;
                        }
                        let j = Junction { point, t, s, ua, ub };
                        if let Some(branch) = self.continue_to(j, c, start, end) {
                            return Some(branch);
                        }
                    }
                }
            }
        }
        None
    }
}

/// The parameter march can oscillate between the rail and its
/// neighbouring branch near tangency. Once the end has been located
/// on the rail, use the divided equation all the way to the other
/// endpoint. Only replace a dense polygonal fallback on a single
/// advancing branch. Keep both ends and check the old trace too.
pub(super) fn compact(a: &Surface, b: &Surface, rail: &Curve, curve: &Curve, tol: f64) -> Option<Curve> {
    let Curve::BSpline(c) = curve else { return None };
    if c.degree != 1 || c.poles.len() < 1024 {
        return None;
    }
    let [lo, hi] = c.domain();
    for (start, end) in [(lo, hi), (hi, lo)] {
        let point = c.point(start);
        let pair = Pair { a, b, tol };
        let Some(j) = pair.rail_contact(rail, point) else { continue };
        let anchor = c.point(end);
        let t = a.inverse(anchor)[1];
        let s = b.inverse(anchor)[1];
        let span = pair.span_to(j, anchor, t, s)?;
        if !span.poles.windows(2).all(|w| dot(sub(w[1], w[0]), sub(anchor, point)) > 0.) {
            return None;
        }
        let out = Curve::BSpline(Arc::new(if start == lo { span } else { span.reversed() }));
        // The old march can double back inside the unresolved contact.
        // Require ordered feet on its regular part, and bound even
        // the unresolved tail by the contact's local length scale.
        let limit = (tol * distance(point, anchor)).sqrt();
        let mut last = 0.;
        for i in 1..64 {
            let x = c.point(lo + (hi - lo) * i as f64 / 64.);
            let u = out.inverse(x);
            let sine = norm(cross(a.gradient(x), b.gradient(x)));
            let reach = crate::tolerant::on_meeting(tol, sine).min(limit);
            if distance(out.point(u), x) > reach {
                return None;
            }
            if distance(x, point) <= reach {
                if (start == lo && i > 8) || (start == hi && i < 56) {
                    return None;
                }
            } else {
                if u <= last {
                    return None;
                }
                last = u;
            }
        }
        if crate::debug() { eprintln!("general: replaced a polyline of {} points by a divided branch", c.poles.len()) }
        return Some(out);
    }
    None
}

/// A line family's intersection with an end plane can turn into its
/// rim. Near the turn a march can stop inside both faces. For each
/// intervening ruling solve the affine signed-distance equation instead
/// (RuledBranch.planeParameter). Use the shared corner at the rim itself,
/// where the numerator and denominator vanish together.
fn to_corner(g: &Given, tol: f64) -> Option<Curve> {
    let [wall, plane] = &g.surfaces;
    if !matches!(plane, Surface::Plane(_)) {
        return None;
    }
    let sheet = wall.defined::<Sheet>()?;
    if !matches!(sheet.run, Run::Line) {
        return None;
    }
    let rim = g.curves.iter().find_map(|c| c.defined::<Rim>())?;
    let end = rim.s;
    let [a, b] = sheet.span();
    if end != a && end != b {
        return None;
    }
    let crossing = |t: f64| {
        let p = wall.point([0., t]);
        let q = wall.point([1., t]);
        let (x, y) = (plane.implicit(p), plane.implicit(q));
        let u = x / (x - y);
        (0. ..=1.).contains(&u).then(|| wall.point([u, t]))
    };
    for curve in &g.curves {
        let Curve::BSpline(c) = curve else { continue };
        for u in c.domain() {
            let p = c.point(u);
            let uv = wall.inverse(p);
            let t = uv[1];
            if !(0. < uv[0] && uv[0] < 1.)
                || (end - t).abs() > (b - a) / 16.
                || distance(p, wall.point(uv)) > tol
                || plane.implicit(p).abs() > tol
            {
                continue;
            }
            let q = wall.point([uv[0].round(), end]);
            let chord = sub(q, p);
            let (_, dir) = curve.d1(u);
            let along = if u == c.domain()[0] { -1. } else { 1. };
            if norm(chord) <= tol
                || along * dot(dir, chord) < 0.99 * norm(dir) * norm(chord)
                || plane.implicit(q).abs() > tol
            {
                continue;
            }
            for n in [8, 16, 32, 64] {
                let at: Vec<_> = (0..=n).map(|i| i as f64 / n as f64).collect();
                let mut points = vec![p];
                for &v in &at[1..n] {
                    points.push(crossing(t + v * (end - t))?);
                }
                points.push(q);
                let span = interpolate(&points, &at, 3)?;
                if span
                    .poles
                    .windows(2)
                    .all(|w| dot(sub(w[1], w[0]), chord) > 0.)
                    && (0..=4 * n).all(|i| {
                        let x = span.point(i as f64 / (4 * n) as f64);
                        plane.implicit(x).abs() <= tol
                            && distance(x, wall.point(wall.inverse(x))) <= tol
                    })
                {
                    return Some(Curve::BSpline(Arc::new(span)));
                }
            }
        }
    }
    None
}

/// Restrict the retry to meetings incident to the witness surface.
/// Do not change any other meeting or the trim's face selection.
pub(super) fn complete(
    surface: &Surface,
    candidates: &[&Brep],
    given: &mut [Given],
    tol: f64,
    recover: bool,
) -> bool {
    let owner = |s: &Surface| {
        candidates
            .iter()
            .copied()
            .find(|b| b.faces().iter().any(|f| f.surface == *s))
    };
    for (i, g) in given.iter().enumerate() {
        if !g.surfaces.contains(surface) {
            continue;
        }
        if recover {
            if let Some(span) = to_corner(g, tol) {
                given[i].curves.push(span);
                return true;
            }
        }
        let [a, b] = &g.surfaces;
        if ![a, b].iter().all(|s| {
            s.defined::<Sheet>()
                .is_some_and(|s| matches!(s.run, Run::Line))
        }) {
            continue;
        }
        let Some(rail) = g.curves.iter().find(|c| c.defined::<Rail>().is_some()) else {
            continue;
        };
        let (Some(left), Some(right)) = (owner(a), owner(b)) else {
            continue;
        };
        let pair = Pair { a, b, tol };
        for (k, curve) in g.curves.iter().enumerate() {
            let Curve::BSpline(c) = curve else { continue };
            let branch = if recover {
                pair.reattach(left, right, rail, curve, c, given)
                    .or_else(|| {
                        Pair { a: b, b: a, tol }.reattach(right, left, rail, curve, c, given)
                    })
            } else {
                pair.diagonal(left, right, rail, curve, c)
                    .or_else(|| pair.triple(given, c))
                    .or_else(|| Pair { a: b, b: a, tol }.triple(given, c))
                    .map(Vec::from)
            };
            if let Some(curves) = branch {
                given[i].curves.splice(k..=k, curves);
                return true;
            }
        }
    }
    false
}
