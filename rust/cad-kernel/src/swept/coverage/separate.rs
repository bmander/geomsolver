//! Sufficient separation tests on pairs of tensor quadratic patches.
//! Subdivision tightens each convex hull. When a test remains undecided,
//! relax the local displacement from the embedded dual grid and retest.
use super::raster::Lines;
use crate::swept::arranged::patches::{regular, Grid};
use crate::util::space::{add, cross, dot, norm, scale, sub};
use crate::{KernelError, V};

type Net = [[V; 3]; 3];
type Bounds = [V; 2];
fn bounds(p: &Net) -> Bounds {
    let mut lo = p[0][0];
    let mut hi = lo;
    for q in p.iter().flatten() {
        for i in 0..3 {
            lo[i] = lo[i].min(q[i]);
            hi[i] = hi[i].max(q[i]);
        }
    }
    [lo, hi]
}
fn apart(a: Bounds, b: Bounds) -> bool {
    (0..3).any(|k| a[1][k] < b[0][k] || b[1][k] < a[0][k])
}
fn mean(a: V, b: V) -> V {
    scale(add(a, b), 0.5)
}
fn split([a, b, c]: [V; 3]) -> [[V; 3]; 2] {
    let (l, r) = (mean(a, b), mean(b, c));
    let m = mean(l, r);
    [[a, l, m], [m, r, c]]
}
fn quarters(net: &Net) -> [Net; 4] {
    let rows = net.map(split);
    let mut out = [[[[0.; 3]; 3]; 3]; 4];
    for i in 0..2 {
        for j in 0..3 {
            let [a, b] = split(rows.map(|r| r[i][j]));
            for k in 0..3 {
                out[i][k][j] = a[k];
                out[i + 2][k][j] = b[k]
            }
        }
    }
    out
}

// Find a direction strictly positive on a finite set. Success is
// witnessed by the dot products, failure only requests subdivision.
fn hemisphere(v: &mut [V]) -> bool {
    let mut axis = [0.; 3];
    for p in v.iter_mut() {
        let length = norm(*p);
        if length == 0. {
            return false;
        }
        *p = scale(*p, 1. / length);
        axis = add(axis, *p);
    }
    for _ in 0..20 {
        let mut ok = true;
        for &p in v.iter() {
            if dot(axis, p) < 1e-8 {
                axis = add(axis, p);
                ok = false
            }
        }
        if ok {
            return true;
        }
    }
    false
}

fn separated(a: &Net, b: &Net, depth: u32) -> bool {
    if apart(bounds(a), bounds(b)) {
        return true;
    }
    let mut common = None;
    for i in [0, 2] {
        for j in [0, 2] {
            for k in [0, 2] {
                for l in [0, 2] {
                    if a[i][j] == b[k][l] {
                        common = Some((i, j, k, l));
                    }
                }
            }
        }
    }
    if let Some((i, j, k, l)) = common {
        let reorder = |p: &Net, i: usize, j: usize| -> Net {
            std::array::from_fn(|u: usize| {
                std::array::from_fn(|v: usize| p[i.abs_diff(u)][j.abs_diff(v)])
            })
        };
        let (mut x, mut y) = (reorder(a, i, j), reorder(b, k, l));
        let transpose = |p: Net| [0, 1, 2].map(|i| p.map(|row| row[i]));
        if x[2][0] == y[2][0] || x[2][0] == y[0][2] {
            x = transpose(x)
        }
        if x[0][2] == y[2][0] {
            y = transpose(y)
        }
        if x[0] == y[0] {
            // Both start on C(u). A difference of points is a sum
            // of a secant of C, an inward displacement on x and a
            // negated inward displacement on y. Cross with the
            // direction of that secant to remove its term. Every
            // secant direction lies in the derivative control cone.
            let mut tests = [[0.; 3]; 24];
            let mut n = 0;
            for u in 0..2 {
                let d = sub(x[0][u + 1], x[0][u]);
                for j in 0..3 {
                    for i in 1..3 {
                        tests[n] = cross(d, sub(x[i][j], x[0][j]));
                        tests[n + 1] = cross(d, sub(y[0][j], y[i][j]));
                        n += 2;
                    }
                }
            }
            if hemisphere(&mut tests) {
                return true;
            }
        } else {
            let mut tests = [[0.; 3]; 16];
            for t in 1..9 {
                tests[t - 1] = sub(x[t / 3][t % 3], x[0][0]);
                tests[t + 7] = sub(y[0][0], y[t / 3][t % 3]);
            }
            if hemisphere(&mut tests) {
                return true;
            }
        }
    } else {
        let direction = |p: &Net| cross(sub(p[2][2], p[0][0]), sub(p[0][2], p[2][0]));
        for axis in [sub(a[1][1], b[1][1]), direction(a), direction(b)] {
            let span = |p: &Net| {
                let mut l = f64::INFINITY;
                let mut h = f64::NEG_INFINITY;
                for &point in p.iter().flatten() {
                    let t = dot(sub(point, a[0][0]), axis);
                    l = l.min(t);
                    h = h.max(t)
                }
                [l, h]
            };
            let ([l, h], [r, s]) = (span(a), span(b));
            if l > s || r > h {
                return true;
            }
        }
    }
    if depth == 0 {
        return false;
    }
    let (x, y) = (quarters(a), quarters(b));
    x.iter()
        .all(|p| y.iter().all(|q| separated(p, q, depth - 1)))
}

fn conflicts(nets: &[Net]) -> Vec<usize> {
    let boxes = nets.iter().map(bounds).collect::<Vec<_>>();
    let mut order = (0..nets.len()).collect::<Vec<_>>();
    order.sort_unstable_by(|&i, &j| boxes[i][0][0].total_cmp(&boxes[j][0][0]));
    let mut bad = vec![false; nets.len()];
    for (pos, &i) in order.iter().enumerate() {
        if !regular(&nets[i]) {
            bad[i] = true
        }
        for &j in &order[pos + 1..] {
            if boxes[j][0][0] > boxes[i][1][0] {
                break;
            }
            if !apart(boxes[i], boxes[j]) && !separated(&nets[i], &nets[j], 3) {
                bad[i] = true;
                bad[j] = true
            }
        }
    }
    bad.iter()
        .enumerate()
        .filter_map(|(i, &b)| b.then_some(i))
        .collect()
}

impl Lines {
    pub fn prepare(&self, nets: &mut [Net], grid: &Grid) -> Result<(), KernelError> {
        let d = grid.d;
        let base = nets
            .iter()
            .map(|p| {
                let snap = |q: V| {
                    [0, 1, 2]
                        .map(|i| grid.origin[i] + (((q[i] - grid.origin[i]) / d).floor() + 0.5) * d)
                };
                let row = |p: [V; 3]| {
                    let (a, b) = (snap(p[0]), snap(p[2]));
                    [a, mean(a, b), b]
                };
                let (a, b) = (row(p[0]), row(p[2]));
                [a, [0, 1, 2].map(|i| mean(a[i], b[i])), b]
            })
            .collect::<Vec<_>>();
        for pass in 0..20 {
            let bad = conflicts(nets);
            if bad.is_empty() {
                break;
            }
            if pass == 19 {
                return Err(KernelError::failed(
                    "unable to separate fitted sweep charts",
                ));
            }
            let key = |x: V| x.map(f64::to_bits);
            let affected = bad
                .iter()
                .flat_map(|&i| base[i].iter().flatten().copied().map(key))
                .collect::<std::collections::BTreeSet<_>>();
            for (net, flat) in nets.iter_mut().zip(&base) {
                let weight = |i: usize, j: usize| {
                    if affected.contains(&key(flat[i][j])) {
                        0.5
                    } else {
                        0.
                    }
                };
                for i in 0usize..3 {
                    for j in 0usize..3 {
                        // Bilinear fade on the one-ring so moving a corner
                        // also moves the controls on every incident seam.
                        let mut w = 0.;
                        for u in [0usize, 2] {
                            for v in [0usize, 2] {
                                w += weight(u, v)
                                    * ((2 - i.abs_diff(u)) * (2 - j.abs_diff(v))) as f64
                                    / 4.;
                            }
                        }
                        let x = net[i][j];
                        net[i][j] = add(x, scale(sub(flat[i][j], x), w))
                    }
                }
            }
        }
        for _ in 0..3 {
            let mut mid = nets
                .iter()
                .map(|p| {
                    (
                        mean(mean(p[0][0], p[2][0]), mean(p[0][2], p[2][2])),
                        p[1][1],
                    )
                })
                .collect::<Vec<_>>();
            self.conserve(nets, &mut mid, d);
            for (p, (_, q)) in nets.iter_mut().zip(&mut mid) {
                std::mem::swap(&mut p[1][1], q)
            }
            loop {
                let bad = conflicts(nets);
                if bad.is_empty() {
                    break;
                }
                for i in bad {
                    nets[i][1][1] = mid[i].1
                }
            }
        }
        Ok(())
    }
}
