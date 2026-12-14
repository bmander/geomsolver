//! Find seeds for closed interior intersection components on smooth
//! spline charts and planes. At a minimum of the first coordinate the other three
//! columns of the residual Jacobian must be dependent. Open trim crossings
//! are handled separately by the arrangement.
mod dense;
use super::{correct, inverse, pair, Window};
use crate::enclose::{c3, cross3, dot3, sub3, Enclosed, Patch, I3};
use crate::geom::{Box3, Surface, V};
use crate::nurbs::Net;
use crate::util::interval::Iv;
use std::array::from_fn;

type Cell = [[f64; 2]; 4];

// Switch to per-sheet trees once scanning the whole net becomes costly.
const DIRECT_POLES: usize = 4096;
const MAX_CELLS: usize = 2048;

pub(super) fn large(n: &Net) -> bool {
    n.poles.len().saturating_mul(n.poles[0].len()) > DIRECT_POLES
}

fn smooth(n: &Net) -> bool {
    n.weights.is_none()
        && [(n.du, &n.uknots), (n.dv, &n.vknots)]
            .iter()
            .all(|&(p, k)| {
                p > 0
                    && k[p] < k[k.len() - 1 - p]
                    && !k
                        .windows(p)
                        .any(|w| w[0] > k[p] && w[0] < k[k.len() - 1 - p] && w[0] == w[p - 1])
            })
}

// Exclude disjoint images and regular points where u is a local coordinate.
fn possible(a: Patch<2>, b: Patch<2>, shared: Box3) -> bool {
    (0..3).all(|k| {
        a.at[k].lo().max(b.at[k].lo()).max(shared.0[k])
            <= a.at[k].hi().min(b.at[k].hi()).min(shared.1[k])
    }) && dot3(a.d[1], cross3(b.d[0], b.d[1])).has_zero()
}

fn columns(a: Patch<2>, b: Patch<2>) -> [I3; 4] {
    [a.d[0], a.d[1], b.d[0].map(|x| -x), b.d[1].map(|x| -x)]
}

// Prove an entire interval of slices is a single graph. Enlarge
// the dependent coordinates so that the graph can cross a cell wall.
// A Newton proposal alone is never a reason to retire a box.
fn graph(a: &Surface, b: &Surface, bx: Cell, domain: Cell, j: [I3; 4], tol: f64) -> Option<V> {
    let units = bx.map(|[l, h]| h - l);
    let axes_of = |f: usize| [(f + 1) % 4, (f + 2) % 4, (f + 3) % 4];
    let score = |f| {
        let [u, v, w] = axes_of(f).map(|k| j[k]);
        dot3(u, cross3(v, w)).mid().abs() / units[f]
    };
    let free = (0..4).max_by(|&i, &k| score(i).total_cmp(&score(k)))?;
    let axes = axes_of(free);
    let mid = bx.map(|[l, h]| l + (h - l) * 0.5);
    let mut wide = bx;
    for k in axes {
        wide[k] = [
            (bx[k][0] - units[k]).max(domain[k][0]),
            (bx[k][1] + units[k]).min(domain[k][1]),
        ];
    }
    let [pa, pb] = pair(a, b, wide)?;
    let j = columns(pa, pb);
    let inv = inverse(axes.map(|k| j[k].map(Iv::mid)))?;
    let rows = inv.map(c3);
    if dot3(rows[0], cross3(rows[1], rows[2])).has_zero() {
        return None;
    }
    let (x, point) = correct(a, b, mid, free, units, 2., tol)?;
    if (0..4).any(|k| x[k] < wide[k][0] || x[k] > wide[k][1]) {
        return None;
    }
    let at = pair(a, b, x.map(|v| [v, v]))?;
    let f = sub3(at[0].at, at[1].at);
    let delta: [Iv; 4] = from_fn(|k| Iv::new(wide[k][0], wide[k][1]) - Iv::point(x[k]));
    let mut q = 0f64;
    for (i, row) in rows.into_iter().enumerate() {
        let k = axes[i];
        let mut image = Iv::point(x[k]) - dot3(row, f) - dot3(row, j[free]) * delta[free];
        let mut sum = Iv::point(0.);
        for l in axes {
            let d = Iv::point(if k == l { 1. } else { 0. }) - dot3(row, j[l]);
            image = image + d * delta[l];
            sum = sum + Iv::point(d.most()?).times(units[l]);
        }
        if image.lo() < wide[k][0] || image.hi() > wide[k][1] {
            return None;
        }
        q = q.max((sum / Iv::point(units[k])).most()?);
    }
    if q >= 1. {
        return None;
    }
    let speed = (0..3)
        .map(|i| {
            (Iv::point(pa.d[0][i].mag()).times(units[0])
                + Iv::point(pa.d[1][i].mag()).times(units[1]))
            .hi()
        })
        .fold(0., f64::max);
    // Only the contraction and speed enter the a posteriori error bound.
    let w = Window {
        free,
        axes,
        units,
        inverse: inv,
        q,
        load: 1.,
        speed,
    };
    w.error(&at, point, tol)?;
    Some(point)
}

// Return None only when a projected equation excludes every root.
fn tighten(a: &Surface, b: &Surface, mut bx: Cell, j: [I3; 4]) -> Option<Cell> {
    // The boxes overlap in world axes. Test the centered mean-value
    // enclosure along both normals, where tangent motion cancels.
    let mid = bx.map(|[l, h]| l + 0.5 * (h - l));
    let Some(center) = pair(a, b, mid.map(|t| [t, t])) else {
        return Some(bx);
    };
    let residual = sub3(center[0].at, center[1].at);
    let normals = center.map(|p| cross3(p.d[0], p.d[1]).map(|x| Iv::point(x.mid())));
    // For any root, n.F(mid) + sum (n.J_k)(x_k-mid_k) contains zero.
    // Isolate each parameter with a sign-definite coefficient, reusing
    // previous reductions. Keep a little width for the graph test.
    let mut delta: [Iv; 4] = from_fn(|k| Iv::new(bx[k][0], bx[k][1]) - Iv::point(mid[k]));
    for n in normals
        .into_iter()
        .chain([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(c3))
    {
        let d = j.map(|col| dot3(n, col));
        let f = dot3(n, residual);
        if !(0..4).fold(f, |s, k| s + d[k] * delta[k]).has_zero() {
            return None;
        }
        for k in 0..4 {
            if d[k].has_zero() {
                continue;
            }
            let rest = (0..4)
                .filter(|&l| l != k)
                .fold(f, |s, l| s + d[l] * delta[l]);
            let interval = Iv::point(mid[k]) - rest / d[k];
            let [lo, hi] = bx[k];
            let (l, h) = (lo.max(interval.lo()), hi.min(interval.hi()));
            if l > h {
                return None;
            }
            if h - l < 0.875 * (hi - lo) {
                let margin = 0.125 * (hi - lo);
                let bounds = [lo.max(l - margin), hi.min(h + margin)];
                if bounds[0] < bounds[1] {
                    bx[k] = bounds;
                    delta[k] = Iv::new(bounds[0], bounds[1]) - Iv::point(mid[k]);
                }
            }
        }
    }
    Some(bx)
}

/// Seeds on every closed interior component entirely inside the shared
/// box, or None if the search needs the general fallback. A component
/// can have multiple seeds. This does not classify tangencies or trims.
pub fn interior(a: &Surface, b: &Surface, shared: Box3, tol: f64) -> Option<Vec<V>> {
    let Surface::BSpline(_, na) = a else {
        return if matches!((a, b), (Surface::Plane(_), Surface::BSpline(..))) {
            interior(b, a, shared, tol)
        } else {
            None
        };
    };
    if !smooth(na)
        || !(tol > 0. && tol.is_finite())
        || !(0..3).all(|k| {
            shared.0[k].is_finite() && shared.1[k].is_finite() && shared.0[k] <= shared.1[k]
        })
    {
        return None;
    }
    let [u, v] = na.domain();
    let [w, z] = match b {
        Surface::BSpline(_, nb) if smooth(nb) => nb.domain(),
        Surface::Plane(f) => {
            // Project the entire spline hull onto the plane basis using
            // its dual (even a stored unit frame can have rounding error).
            let (x, y) = (c3(f.x), c3(f.y));
            let normal = cross3(x, y);
            let det = dot3(normal, normal);
            let hull = if large(na) {
                crate::enclose::tiles::Tile::root(na)?.patch
            } else {
                na.enclose([u, v])
            };
            let delta = sub3(hull.at, c3(f.o));
            let range = |row| (dot3(row, delta) / det).bounds();
            [range(cross3(y, normal))?, range(cross3(normal, x))?]
        }
        _ => return None,
    };
    let domain = [u, v, w, z];
    if !domain.iter().all(|&[l, h]| l < h && (h - l).is_finite()) {
        return None;
    }
    if large(na) || matches!(b, Surface::BSpline(_, n) if large(n)) {
        let start = crate::util::clock::Instant::now();
        let result = dense::search(a, b, domain, shared, tol);
        if crate::timing() {
            let count = |s: &Surface| {
                if let Surface::BSpline(_, n) = s {
                    n.poles.len() * n.poles[0].len()
                } else {
                    0
                }
            };
            let outcome = match &result {
                Some(points) => format!("{} seeds", points.len()),
                None => "grid fallback".to_owned(),
            };
            eprintln!(
                "time: dense discovery {} × {} poles in {:.3} s: {outcome}",
                count(a),
                count(b),
                start.elapsed().as_secs_f64()
            );
        }
        return result;
    }
    let mut stack = vec![domain];
    let mut seeds = Vec::new();
    let mut work = 0;
    while let Some(bx) = stack.pop() {
        work += 1;
        if work > MAX_CELLS {
            return None;
        }
        let pa = a.enclose([bx[0], bx[1]]);
        let pb = b.enclose([bx[2], bx[3]]);
        if !pa.proved || !pb.proved || !pa.bounded() || !pb.bounded() {
            return None;
        }
        if !possible(pa, pb, shared) {
            continue;
        }
        let j = columns(pa, pb);
        let Some(bx) = tighten(a, b, bx, j) else {
            continue;
        };
        if let Some(p) = graph(a, b, bx, domain, j, tol) {
            seeds.push(p);
            continue;
        }
        let reach =
            |k: usize| (bx[k][1] - bx[k][0]) * j[k].map(Iv::mag).into_iter().fold(0., f64::max);
        let k = (0..4).max_by(|&i, &k| reach(i).total_cmp(&reach(k)))?;
        let [l, h] = bx[k];
        let m = l + 0.5 * (h - l);
        if !(l < m && m < h) {
            return None;
        }
        stack.extend([[l, m], [m, h]].map(|side| {
            let mut child = bx;
            child[k] = side;
            child
        }));
    }
    Some(seeds)
}
