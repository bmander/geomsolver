//! A self-intersection can leave a ruling through the moving vertex.
//! The next trim then belongs to an adjacent edge. It joins two known
//! points: the exit, and a stationary contact on the shared rail.
//! Follow the signed separation h of the two poses, not either time
//! alone (one of them may turn). See RuledBranch.exitOnRail, gapSlope.
use super::*;

impl Pair<'_> {
    fn at_gap(&self, j: Junction, h: f64, mut t: f64) -> Option<V> {
        let (a, b) = (self.a.defined::<Sheet>()?, self.b.defined::<Sheet>()?);
        let inside = |s: &Sheet, t: f64| {
            let [l, r] = s.span();
            l <= t && t <= r
        };
        for _ in 0..12 {
            let s = t + h;
            if !inside(a, t) || !inside(b, s) {
                return None;
            }
            let (p, d, v) = a.d1([j.ua, t]);
            let (q, e, w) = b.d1([j.ub, s]);
            let n = cross(d, e);
            let nn = dot(n, n);
            if !(nn > 1e-16 * dot(d, d) * dot(e, e)) {
                return None;
            }
            let delta = sub(q, p);
            let x = dot(cross(delta, e), n) / nn;
            let y = dot(cross(delta, d), n) / nn;
            let u = j.ua + x;
            let z = j.ub + y;
            // The residual of the two projected points is parallel
            // to n. Its dot product with the derivative of the unit
            // normal vanishes. The common normalization cancels
            // from the Newton step on signed line distance.
            let (first, _, va) = a.d1([u, t]);
            let (second, _, vb) = b.d1([z, s]);
            let slope = dot(sub(vb, va), n);
            if !slope.is_finite() || slope.abs() <= 1e-12 * norm(n) * (norm(v) + norm(w)) {
                return None;
            }
            let step = dot(delta, n) / slope;
            if step.abs() <= 1e-11 * h.abs().max(1.) && distance(first, second) <= 0.05 * self.tol {
                return ((0. ..=1.).contains(&u) && (0. ..=1.).contains(&z)).then_some(first);
            }
            if step.abs() > h.abs() {
                return None;
            }
            t -= step;
        }
        None
    }

    fn link(&self, j: Junction, exit: V, t: f64, s: f64) -> Option<Curve> {
        let delta = sub(exit, j.point);
        let solve = |v: f64| self.at_gap(j, (s - t) * v, j.t + (t - j.t) * v);
        for n in [8, 16, 32, 64] {
            let at: Vec<_> = (0..=n).map(|i| i as f64 / n as f64).collect();
            let mut pts = vec![j.point];
            for &v in &at[1..n] {
                pts.push(solve(v)?);
            }
            pts.push(exit);
            let curve = interpolate(&pts, &at, 3)?;
            if !curve
                .poles
                .windows(2)
                .all(|w| dot(sub(w[1], w[0]), delta) > 0.)
            {
                return None;
            }
            if (1..4 * n).filter(|i| i % 4 != 0).all(|i| {
                let v = i as f64 / (4 * n) as f64;
                solve(v)
                    .is_some_and(|p| distance(curve.point(curve.refined(p, v)), p) < self.tol * 0.5)
            }) {
                return Some(Curve::BSpline(Arc::new(curve)));
            }
        }
        None
    }
}

// Classify the common-rail event before allowing continuation.
// G(t,0)=P'(t)·(D(t)×E(t)). A strict change of sign and nonzero
// derivative throughout one polynomial bracket isolate a simple zero.
// A repeated root, parallel rulings, a station boundary or an
// inconclusive interval must leave the existing construction alone.
fn simple(a: &Sheet, b: &Sheet, j: Junction, width: f64) -> bool {
    use crate::enclose::{add3, cross3, dot3, sub3, I3};
    use crate::util::interval::Iv;
    let piece = |s: &Sheet| {
        s.stations
            .spans
            .iter()
            .position(|&[l, r]| l < j.t && j.t < r)
    };
    let (Some(i), Some(k)) = (piece(a), piece(b)) else {
        return false;
    };
    let jets = |sheet: &Sheet, index: usize, time: Iv| {
        let [l, r] = sheet.stations.spans[index].map(Iv::point);
        let half = (r - l).times(0.5);
        let x = (time - (l + r).times(0.5)) / half;
        let coeff = sheet.coefficients(index);
        let end = |offset: usize, order: usize| -> I3 {
            std::array::from_fn(|axis| {
                let mut sum = Iv::point(0.);
                for n in (order..=5).rev() {
                    let mut c = coeff[offset + axis][n];
                    for m in 0..order {
                        c = c.times((n - m) as f64) / half;
                    }
                    sum = sum * x + c;
                }
                sum
            })
        };
        let d = |order| sub3(end(3, order), end(0, order));
        (
            d(0),
            d(1),
            end(3 * j.ua as usize, 1),
            end(3 * j.ua as usize, 2),
        )
    };
    let read = |x: Iv| {
        let (d, dd, v, w) = jets(a, i, x);
        let (e, de, _, _) = jets(b, k, x);
        let n = cross3(d, e);
        (
            dot3(v, n),
            dot3(w, n) + dot3(v, add3(cross3(dd, e), cross3(d, de))),
            dot3(n, n),
        )
    };
    let [l, r] = a.stations.spans[i];
    let [p, q] = b.stations.spans[k];
    let radius = (j.t - l.max(p)).min(r.min(q) - j.t).min(width.abs()) / 64.;
    let (lo, hi) = (j.t - radius, j.t + radius);
    if !(lo < j.t && hi > j.t && lo > l.max(p) && hi < r.min(q)) {
        return false;
    }
    let (_, slope, area) = read(Iv::new(lo, hi));
    let left = read(Iv::point(lo)).0;
    let right = read(Iv::point(hi)).0;
    area.lo() > 0.
        && ((left.hi() < 0. && right.lo() > 0. && slope.lo() > 0.)
            || (left.lo() > 0. && right.hi() < 0. && slope.hi() < 0.))
}

// Identify the two endpoints independently of the march. Only
// replace the portion near this branch, retaining the remainder
// exactly from a point back on the known rail.
fn replace(
    trace: &BSpline,
    link: &Curve,
    rail: &Curve,
    corner: V,
    exit: V,
    tol: f64,
) -> Option<Vec<Curve>> {
    let [l, r] = trace.domain();
    // A search radius at a tangency, never a fitting tolerance.
    let band = 12. * (tol * distance(exit, corner)).sqrt();
    let (start, end) = [(l, r), (r, l)]
        .into_iter()
        .find(|&(u, _)| distance(trace.point(u), exit) <= band)?;
    let at = trace.nearest(corner);
    if distance(trace.point(at), corner) > band {
        return None;
    }
    let gap = |p| distance(rail.point(rail.inverse(p)), p);
    let stop = (1..=100)
        .map(|i| at + (end - at) * (i as f64 / 100.))
        .find(|&u| gap(trace.point(u)) <= tol)?;
    // Refuse a trace that takes a different route to the junction.
    for i in 0..=64 {
        let f = i as f64 / 64.;
        let p = trace.point(start + (at - start) * f);
        if distance(link.point(link.inverse(p)), p) > band
            || gap(trace.point(at + (stop - at) * f)) > band
        {
            return None;
        }
    }
    let mut parts = Vec::new();
    if stop != end {
        parts.push(Curve::BSpline(Arc::new(
            trace.segment([stop.min(end), stop.max(end)]),
        )))
    }
    Some(parts)
}

fn connect_one(
    a: &Surface,
    b: &Surface,
    wa: &Brep,
    wb: &Brep,
    curves: &mut Vec<Curve>,
    exit: V,
    tol: f64,
) -> Option<()> {
    let sa = a.defined::<Sheet>()?;
    let sb = b.defined::<Sheet>()?;
    if !matches!((&sa.run, &sb.run), (Run::Line, Run::Line)) {
        return None;
    }
    let rail = curves.iter().find(|c| c.defined::<Rail>().is_some())?;
    let [x, t] = sa.refine_line(exit, sa.inverse_cold(exit));
    let ua = x.round();
    let ub = sb.inverse_cold(exit)[0].round();
    let s = sb.rail_inverse(ub, exit);
    if distance(sb.d1([ub, s]).0, exit) > 4. * tol
        || distance(sa.d1([x, t]).0, exit) > 4. * tol
        || distance(sa.d1([ua, t]).0, exit) < tol
        || t == s
    {
        return None;
    }
    let pair = Pair { a, b, tol };
    for p in wa.vertices().iter().map(|v| v.p) {
        if !wb.vertices().iter().any(|v| distance(v.p, p) < tol) {
            continue;
        }
        let Some(j) = pair.rail_contact(rail, p) else {
            continue;
        };
        if j.ua != ua || j.ub != ub || (j.t - t).abs().max((j.t - s).abs()) > 2. * (s - t).abs() {
            continue;
        }
        if !simple(sa, sb, j, s - t) {
            continue;
        }
        let Some(link) = pair.link(j, exit, t, s) else {
            continue;
        };
        // Independent seeds can trace the same link in opposite
        // directions. Replace all such portions with a single curve.
        // Leave the decision which parts are exposed to the trim.
        let mut matches = Vec::new();
        for (k, c) in curves.iter().enumerate() {
            let Curve::BSpline(c) = c else { continue };
            if let Some(mut parts) = replace(c, &link, rail, p, exit, tol) {
                if matches.is_empty() {
                    parts.insert(0, link.clone())
                }
                matches.push((k, parts));
            }
        }
        if !matches.is_empty() {
            for (k, parts) in matches.into_iter().rev() {
                curves.splice(k..=k, parts);
            }
            return Some(());
        }
    }
    None
}

/// Use the self-crossing supplied between runs to identify the
/// return onto an adjacent fan. The caller retains the unmodified
/// candidates and intersections if the new trim refuses.
pub(in crate::swept) fn connect(candidates: &[Brep], given: &mut [Given], tol: f64) -> bool {
    let mut changed = false;
    let mut exits = Vec::new();
    for g in given.iter() {
        if !g.curves.iter().any(|c| c.defined::<Rim>().is_some()) {
            continue;
        }
        let [Some(left), Some(right)] = g.surfaces.each_ref().map(|s| s.defined::<Sheet>()) else {
            continue;
        };
        if !matches!((&left.run, &right.run), (Run::Line, Run::Line))
            || left.span()[1] != right.span()[0]
        {
            continue;
        }
        for c in &g.curves {
            let Curve::BSpline(c) = c else { continue };
            for p in c.domain().map(|u| c.point(u)) {
                for [a, b] in [[0, 1], [1, 0]] {
                    let Some(sheet) = g.surfaces[b].defined::<Sheet>() else {
                        continue;
                    };
                    let [u, _] = sheet.inverse_cold(p);
                    let t = sheet.rail_inverse(u.round(), p);
                    if distance(sheet.d1([u.round(), t]).0, p) < 4. * tol {
                        exits.push((g.surfaces[a].clone(), p));
                    }
                }
            }
        }
    }
    let owner = |s: &Surface| {
        candidates
            .iter()
            .find(|c| c.faces().iter().any(|f| &f.surface == s))
    };
    for (a, exit) in exits {
        let Some(wa) = owner(&a) else { continue };
        for g in given.iter_mut().filter(|g| g.surfaces.contains(&a)) {
            let b = &g.surfaces[usize::from(g.surfaces[0] == a)];
            let Some(wb) = owner(b) else { continue };
            changed |= connect_one(&a, b, wa, wb, &mut g.curves, exit, tol).is_some();
        }
    }
    changed
}
