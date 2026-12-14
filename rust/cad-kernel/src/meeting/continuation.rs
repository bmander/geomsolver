//! Local graph certificate for one step of a surface intersection.
//! See lean/Continuation.lean and lean/DerivativeBounds.lean.
//! A step covers untrimmed charts only. The caller still handles turns,
//! topology, trim crossings and the singular cases for which we return None.
pub mod discovery;
use crate::enclose::{c3, cross3, dot3, sub3, Enclosed, Patch, I3};
use crate::geom::{Surface, V};
use crate::util::interval::Iv;
use crate::util::space::{add, cross, dot, norm, scale, sub};
use std::array::from_fn;

type X = [f64; 4];
type Matrix = [V; 3];

/// A local section of the intersection. The exact point has the given
/// free coordinate, with each other coordinate within `error[k]` of `uv[k]`.
#[derive(Clone, Copy, Debug)]
pub struct Landing {
    pub uv: X,
    pub free: usize,
    pub error: X,
    pub point: V,
    pub contraction: f64,
    /// Upper bound on (endpoint error + bend + q*r) / r.
    pub load: f64,
}

impl Landing {
    /// Largest proposed length on the local doubling ladder. On a smooth
    /// branch the defect is first order and the bow is second order in h.
    /// Extrapolate the normalized budget linearly for scheduling only.
    /// The next box, including the handoff, must certify independently.
    pub fn next_step(&self, h: f64, nominal: f64, cosine: f64) -> f64 {
        use crate::ssi::STEP_STRAIGHT;
        if cosine <= STEP_STRAIGHT {
            return if h > nominal { (0.5 * h).max(nominal) } else { h };
        }
        // Recover from a turn before trying a longer than nominal step.
        if h < nominal {
            return (h * 1.5).min(nominal);
        }
        let limit = 4. * nominal;
        for factor in [4., 2.] {
            if factor * h <= limit
                && factor * self.load <= 1.
                && factor * factor * (1. - cosine) <= 4. * (1. - STEP_STRAIGHT)
            {
                return factor * h;
            }
        }
        h
    }
}

/// On large polynomial nets the local corrector can avoid expensive
/// repeated inverse searches. Use the same size policy as discovery.
pub(crate) fn dense_sheet(s: &Surface) -> bool {
    matches!(s, Surface::BSpline(_, n) if n.weights.is_none() && discovery::large(n))
}

pub(crate) fn automatic(a: &Surface, b: &Surface) -> bool {
    let supported = |s: &Surface| match s {
        Surface::BSpline(_, n) => n.weights.is_none(),
        Surface::Plane(_) | Surface::Cylinder(..) | Surface::Torus(..) | Surface::Sphere(..) => true,
        _ => false,
    };
    (dense_sheet(a) || dense_sheet(b)) && supported(a) && supported(b)
}

fn chart(s: &Surface, bounds: [[f64; 2]; 2]) -> Option<()> {
    match s {
        Surface::BSpline(_, n) => {
            // Do not certify across a jump or over a clamped extension.
            for (i, knots, degree) in [(0, &n.uknots, n.du), (1, &n.vknots, n.dv)] {
                let [l, h] = bounds[i];
                let [a, b] = n.domain()[i];
                if l < a || h > b {
                    return None;
                }
                let first = knots.partition_point(|&x| x < l);
                let last = knots.partition_point(|&x| x <= h);
                let active = &knots[first..last];
                // Limit span work independently of the discontinuity test.
                if active.len() > 16
                    || active
                        .windows(degree + 1)
                        .any(|w| w[0] > a && w[0] < b && w[0] == w[degree])
                {
                    return None;
                }
            }
        }
        Surface::Defined(_, d) => {
            for (i, [lo, hi]) in bounds.into_iter().enumerate() {
                let [a, b] = d.domain()[i];
                if lo < a || hi > b || (lo < hi && !d.breaks(i, [lo, hi]).is_empty()) {
                    return None;
                }
            }
        }
        Surface::Plane(_) | Surface::Cylinder(..) | Surface::Torus(..) | Surface::Sphere(..) => {}
        _ => return None,
    }
    Some(())
}

fn patch(s: &Surface, bounds: [[f64; 2]; 2]) -> Option<Patch<2>> {
    chart(s, bounds)?;
    let e = s.enclose(bounds);
    (e.proved && e.bounded()).then_some(e)
}

fn pair(a: &Surface, b: &Surface, bx: [[f64; 2]; 4]) -> Option<[Patch<2>; 2]> {
    Some([patch(a, [bx[0], bx[1]])?, patch(b, [bx[2], bx[3]])?])
}

fn parts(a: &Surface, b: &Surface, x: X) -> (V, [V; 4], V) {
    let (p, u, v) = a.d1([x[0], x[1]]);
    let (q, w, z) = b.d1([x[2], x[3]]);
    (sub(p, q), [u, v, scale(w, -1.), scale(z, -1.)], p)
}

fn inverse([a, b, c]: Matrix) -> Option<Matrix> {
    let bc = cross(b, c);
    let d = dot(a, bc);
    if !d.is_finite() || d == 0. {
        return None;
    }
    Some([bc, cross(c, a), cross(a, b)].map(|v| scale(v, 1. / d)))
}

fn residual(inverse: Matrix, f: I3, units: V) -> Option<f64> {
    inverse.into_iter().zip(units).try_fold(0f64, |e, (row, u)| {
        Some(e.max((dot3(c3(row), f) / Iv::point(u)).most()?))
    })
}

struct Window {
    free: usize,
    axes: [usize; 3],
    units: X,
    inverse: Matrix,
    q: f64,
    load: f64,
    speed: f64,
}

impl Window {
    // Use the same frozen inverse that certified the graph.
    fn error(&self, at: &[Patch<2>; 2], point: V, tol: f64) -> Option<X> {
        let e = residual(
            self.inverse,
            sub3(at[0].at, at[1].at),
            self.axes.map(|k| self.units[k]),
        )?;
        let err = Iv::point(e) / (Iv::point(1.) - Iv::point(self.q));
        let offset = sub3(at[0].at, c3(point))
            .map(Iv::mag)
            .into_iter()
            .fold(0f64, f64::max);
        let world = Iv::point(offset) + err.times(self.speed);
        // sqrt(3) < 2 converts max norm to Euclidean distance.
        (world.times(2.).hi() <= tol).then_some(from_fn(|k| {
            if k == self.free {
                0.
            } else {
                err.times(self.units[k]).hi()
            }
        }))
    }

    fn certify(
        a: &Surface,
        b: &Surface,
        x: X,
        free: usize,
        y: X,
        p: V,
        tol: f64,
        previous_error: X,
        units: X,
    ) -> Option<(Self, [Patch<2>; 2])> {
        let axes = [(free + 1) % 4, (free + 2) % 4, (free + 3) % 4];
        // The free axis parameterizes the chord x + t (y - x), 0 ≤ t ≤ 1.
        // Only the deviation from that chord needs room on dependent axes.
        let delta: [Iv; 4] = from_fn(|k| Iv::point(y[k]) - Iv::point(x[k]));
        let r = 0.25 * delta[free].most()?;
        if !(r > 0. && r.is_finite()) || previous_error[free] != 0. {
            return None;
        }
        let mut bx = [[0.; 2]; 4];
        for k in 0..4 {
            let span = Iv::new(x[k], y[k]);
            if k == free {
                bx[k] = span.bounds()?;
                continue;
            }
            // Round inward for handoff, outward for the enclosing hull.
            let width = Iv::point(r).times(units[k]);
            if !(previous_error[k] >= 0. && previous_error[k] <= width.lo()) {
                return None;
            }
            bx[k] = (span + Iv::new(-width.hi(), width.hi())).bounds()?;
        }
        let [sa, sb] = pair(a, b, bx)?;
        let start = pair(a, b, x.map(|v| [v, v]))?;
        let end = pair(a, b, y.map(|v| [v, v]))?;
        let columns = |u: Patch<2>, v: Patch<2>| [u.d[0], u.d[1], v.d[0].map(|i| -i), v.d[1].map(|i| -i)];
        let j = columns(sa, sb);
        // The inverse is a proposal. Use the middle of the enclosed
        // derivatives to balance the defect at the two ends.
        let inv = inverse(axes.map(|k| j[k].map(Iv::mid)))?;
        // P is stored in binary64. Prove its actual determinant excludes zero.
        let rows = inv.map(c3);
        if dot3(rows[0], cross3(rows[1], rows[2])).has_zero() {
            return None;
        }
        let mut q = 0f64;
        let mut bend = 0f64;
        for (i, row) in rows.into_iter().enumerate() {
            let scale = Iv::point(units[axes[i]]);
            let projected = j.map(|column| dot3(row, column));
            let mut sum = Iv::point(0.);
            for (k, &axis) in axes.iter().enumerate() {
                let d =
                    (Iv::point(if i == k { 1. } else { 0. }) - projected[axis]).times(units[axis]) / scale;
                sum = sum + Iv::point(d.most()?);
            }
            q = q.max(sum.hi());
            if q >= 1. {
                return None;
            }
            // On the chord the correction's derivative is -D⁻¹ P J₄ (y-x).
            // Its secants on either side of t differ by at most its range.
            let rate = (0..4).fold(Iv::point(0.), |s, k| s + projected[k] * delta[k]) / scale;
            let [lo, hi] = rate.bounds()?;
            bend = bend.max((Iv::point(hi) - Iv::point(lo)).times(0.25).hi());
        }
        let e = |at: &[Patch<2>; 2]| residual(inv, sub3(at[0].at, at[1].at), axes.map(|k| units[k]));
        let ends = e(&start)?.max(e(&end)?);
        // Moving.chord: the worst interior correction is bounded by
        // the worse endpoint plus one quarter of the rate range.
        let cost = Iv::point(ends) + Iv::point(bend) + Iv::point(q).times(r);
        if cost.hi() > r {
            return None;
        }
        let speed = (0..3)
            .map(|i| {
                (Iv::point(sa.d[0][i].mag()).times(units[0]) + Iv::point(sa.d[1][i].mag()).times(units[1]))
                    .hi()
            })
            .fold(0f64, f64::max);
        let w = Window {
            free,
            axes,
            units,
            inverse: inv,
            q,
            load: (cost / Iv::point(r)).hi(),
            speed,
        };
        w.error(&start, p, tol)?;
        Some((w, end))
    }
}

/// Fraction of the geometric tolerance allowed in Newton's endpoint residual.
/// Keep the correction small to leave room for the certified chord error.
const CORRECTION_FRACTION: f64 = 1e-4;

// Newton only proposes the other end of the chord. Stay near the
// tangent predictor, without evaluating outside a bounded chart.
// The certificate checks the entire segment including both endpoints.
fn correct(a: &Surface, b: &Surface, guess: X, free: usize, units: X, h: f64, tol: f64) -> Option<(X, V)> {
    let axes = [(free + 1) % 4, (free + 2) % 4, (free + 3) % 4];
    let mut y = guess;
    for _ in 0..8 {
        if !y.iter().all(|v| v.is_finite()) || axes.iter().any(|&k| (y[k] - guess[k]).abs() > h * units[k]) {
            return None;
        }
        let bx = y.map(|v| [v, v]);
        chart(a, [bx[0], bx[1]])?;
        chart(b, [bx[2], bx[3]])?;
        let (f, j, p) = parts(a, b, y);
        if norm(f) <= CORRECTION_FRACTION * tol {
            return Some((y, p));
        }
        let inv = inverse(axes.map(|k| j[k]))?;
        for (i, &k) in axes.iter().enumerate() {
            y[k] -= dot(inv[i], f)
        }
    }
    None
}

/// Advance a local intersection from parameters x near p in unit
/// world direction t. A previous landing fixes the pivot and transfers
/// its endpoint enclosure on the same pair of charts. The caller must
/// supply an unmodified landing from that pair or None for a fresh seed.
/// A new chain identifies a root within tol of p on the starting slice.
pub fn advance(
    a: &Surface,
    b: &Surface,
    x: X,
    p: V,
    t: V,
    h: f64,
    tol: f64,
    prior: Option<&Landing>,
) -> Option<Landing> {
    if !(h > 0. && tol > 0. && h.is_finite() && tol.is_finite())
        || !x.iter().chain(&p).chain(&t).all(|v| v.is_finite())
    {
        return None;
    }
    let (_, j, _) = parts(a, b, x);
    let det = |i, k, l| dot(j[i], cross(j[k], j[l]));
    let v = [det(1, 2, 3), -det(0, 2, 3), det(0, 1, 3), -det(0, 1, 2)];
    // Omit the parameter moving furthest in local length units.
    // The scale only proposes coordinates. The proof uses its stored value.
    let speeds = j.map(norm);
    if !speeds.iter().all(|&s| s > 0. && s.is_finite()) {
        return None;
    }
    let travel = |k: usize| v[k].abs() * speeds[k];
    let free = match prior {
        Some(last) if last.uv == x && last.free < 4 => last.free,
        Some(_) => return None,
        None => (0..4).max_by(|&i, &k| travel(i).total_cmp(&travel(k)))?,
    };
    let along = add(scale(j[0], v[0]), scale(j[1], v[1]));
    let length = norm(along);
    if !(length > 0. && length.is_finite() && dot(along, t).abs() > 0.) {
        return None;
    }
    let step = (h / length).copysign(dot(along, t));
    let y: X = from_fn(|i| x[i] + step * v[i]);
    if y[free] == x[free] || !y.iter().all(|v| v.is_finite()) {
        return None;
    }
    let units = speeds.map(|s| speeds[free] / s);
    if !units.iter().all(|&s| s > 0. && s.is_finite()) {
        return None;
    }
    let (uv, point) = correct(a, b, y, free, units, (y[free] - x[free]).abs(), tol)?;
    let (w, end) = Window::certify(
        a,
        b,
        x,
        free,
        uv,
        p,
        tol,
        prior.map_or([0.; 4], |l| l.error),
        units,
    )?;
    let error = w.error(&end, point, tol)?;
    Some(Landing {
        uv,
        free,
        error,
        point,
        contraction: w.q,
        load: w.load,
    })
}
