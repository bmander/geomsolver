//! Local graph certificate for one step of a surface intersection.
//! See lean/Continuation.lean and lean/DerivativeBounds.lean.
//! A step covers untrimmed charts only. The caller still handles turns,
//! topology, trim crossings and the singular cases for which we return None.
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
}

fn patch(s: &Surface, bounds: [[f64; 2]; 2]) -> Option<Patch<2>> {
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
    center: X,
    radius: X,
    units: X,
    inverse: Matrix,
    q: f64,
    speed: f64,
}

impl Window {
    fn contains(&self, x: X) -> bool {
        self.axes
            .iter()
            .all(|&k| (Iv::point(x[k]) - Iv::point(self.center[k])).mag() <= self.radius[k])
    }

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
        end: f64,
        p: V,
        tol: f64,
        previous_error: X,
        units: X,
    ) -> Option<Self> {
        let axes = [(free + 1) % 4, (free + 2) % 4, (free + 3) % 4];
        let h = (Iv::point(end) - Iv::point(x[free])).most()?;
        let r = 2. * h;
        if !(h > 0. && r.is_finite()) {
            return None;
        }
        // Work in coordinates x_k + units[k]*z_k. Enclose the full
        // scaled box outward, but test containment against its inner radii.
        let widths = units.map(|u| Iv::point(r).times(u));
        let radius = widths.map(|w| w.lo());
        let mut bx = [[0.; 2]; 4];
        for k in 0..4 {
            if !(previous_error[k] >= 0. && previous_error[k] <= radius[k]) {
                return None;
            }
            let width = if k == free { h } else { widths[k].hi() };
            bx[k] = (Iv::point(x[k]) + Iv::new(-width, width)).bounds()?;
        }
        let [sa, sb] = pair(a, b, bx)?;
        let center = pair(a, b, x.map(|v| [v, v]))?;
        let columns = |u: Patch<2>, v: Patch<2>| [u.d[0], u.d[1], v.d[0].map(|i| -i), v.d[1].map(|i| -i)];
        let j = columns(sa, sb);
        let mid = columns(center[0], center[1]);
        let inv = inverse(axes.map(|k| mid[k].map(Iv::mid)))?;
        // P is stored in binary64. Prove its actual determinant excludes zero.
        let rows = inv.map(c3);
        if dot3(rows[0], cross3(rows[1], rows[2])).has_zero() {
            return None;
        }
        let (mut q, mut drift) = (0f64, 0f64);
        for (i, row) in rows.into_iter().enumerate() {
            let mut sum = Iv::point(0.);
            for (k, &axis) in axes.iter().enumerate() {
                let d = (Iv::point(if i == k { 1. } else { 0. }) - dot3(row, j[axis])).times(units[axis])
                    / Iv::point(units[axes[i]]);
                sum = sum + Iv::point(d.most()?);
            }
            q = q.max(sum.hi());
            drift = drift.max((dot3(row, j[free]) / Iv::point(units[axes[i]])).most()?);
        }
        if !(q < 1.) {
            return None;
        }
        let e = residual(inv, sub3(center[0].at, center[1].at), axes.map(|k| units[k]))?;
        // Window.slice, with the defect enclosed directly over the box.
        if (Iv::point(e) + Iv::point(drift).times(h) + Iv::point(q).times(r)).hi() > r {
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
            center: x,
            radius,
            units,
            inverse: inv,
            q,
            speed,
        };
        w.error(&center, p, tol)?;
        Some(w)
    }

    fn land(&self, a: &Surface, b: &Surface, mut x: X, tol: f64) -> Option<Landing> {
        // Newton is only a proposal. Fix the free parameter throughout,
        // require membership, then verify the residual in intervals.
        for _ in 0..8 {
            if !self.contains(x) {
                return None;
            }
            let (f, j, p) = parts(a, b, x);
            if norm(f) <= 1e-4 * tol {
                let at = pair(a, b, x.map(|v| [v, v]))?;
                let error = self.error(&at, p, tol)?;
                return Some(Landing {
                    uv: x,
                    free: self.free,
                    error,
                    point: p,
                    contraction: self.q,
                });
            }
            let inv = inverse(self.axes.map(|k| j[k]))?;
            for (i, &k) in self.axes.iter().enumerate() {
                x[k] -= dot(inv[i], f)
            }
        }
        None
    }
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
    let w = Window::certify(
        a,
        b,
        x,
        free,
        y[free],
        p,
        tol,
        prior.map_or([0.; 4], |l| l.error),
        units,
    )?;
    w.land(a, b, y, tol)
}
