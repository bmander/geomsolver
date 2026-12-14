//! Experimental multilevel compression of a clamped polynomial spline.
//! Only the decoder and coefficient comparison are used for the bound.
//! The floating point least-squares solves are proposals.
use cad_kernel::{nurbs::Net, util::interval::Iv};
use std::array::from_fn;

type V = [f64; 3];
type Box3 = [Iv; 3];
type Grid<T> = Vec<Vec<T>>;
type Row = Vec<(usize, Iv)>;
fn mid(x: Iv) -> f64 {
    x.0.expect("finite interval").mid()
}
fn zero() -> Iv {
    Iv::point(0.)
}

// Rows of the knot insertion matrix from a subset of the fine knots.
// Insert each omitted knot exactly once by blending consecutive rows.
struct Axis {
    knots: Vec<f64>,
    rows: Vec<Row>,
    degree: usize,
}
impl Axis {
    fn new(fine: &[f64], p: usize) -> Self {
        Self::subset(fine, p, |i| (i - p) % 2 == 1)
    }
    fn subset(fine: &[f64], p: usize, omit: impl Fn(usize) -> bool) -> Self {
        let n = fine.len() - 1 - p;
        assert!(p > 0 && n > p && fine.windows(2).all(|k| k[0] <= k[1]));
        assert!(fine[p + 1] > fine[p] && fine[n - 1] < fine[n]);
        assert!(fine[p] == fine[0] && fine[n] == fine[n + p] && fine[p] < fine[n]);
        let (mut knots, mut add) = (vec![], vec![]);
        for (i, &t) in fine.iter().enumerate() {
            if i > p && i < n && omit(i) {
                add.push(t)
            } else {
                knots.push(t)
            }
        }
        let mut rows: Vec<Row> = (0..knots.len() - p - 1)
            .map(|i| vec![(i, Iv::point(1.))])
            .collect();
        let mut k = knots.clone();
        for x in add {
            let span = k.partition_point(|&t| t <= x) - 1;
            assert!(span >= p && span < rows.len());
            rows.insert(span + 1, rows[span].clone());
            for i in (span + 1 - p..=span).rev() {
                let alpha =
                    (Iv::point(x) - Iv::point(k[i])) / (Iv::point(k[i + p]) - Iv::point(k[i]));
                let mut row = rows[i - 1].clone();
                for (_, w) in &mut row {
                    *w = *w * (Iv::point(1.) - alpha)
                }
                for &(j, w) in &rows[i] {
                    if let Some((_, a)) = row.iter_mut().find(|(l, _)| *l == j) {
                        *a = *a + w * alpha
                    } else {
                        row.push((j, w * alpha))
                    }
                }
                rows[i] = row;
            }
            k.insert(span + 1, x);
        }
        assert_eq!(k, fine);
        Self {
            knots,
            rows,
            degree: p,
        }
    }

    // Solve (PᵀP)X = PᵀY by banded Cholesky, then transpose for
    // processing the other direction. Only proposals use rounded P.
    fn reduce(&self, src: &Grid<V>) -> Grid<V> {
        let p = self.degree;
        let n = self.knots.len() - 1 - p;
        let mut a = vec![vec![0.; p + 1]; n];
        let mut out = vec![vec![[0.; 3]; n]; src[0].len()];
        for (row, data) in self.rows.iter().zip(src) {
            for &(i, wi) in row {
                let u = mid(wi);
                for &(j, wj) in row {
                    if j <= i {
                        a[i][i - j] += u * mid(wj)
                    }
                }
                for (x, y) in out.iter_mut().zip(data) {
                    for c in 0..3 {
                        x[i][c] += u * y[c]
                    }
                }
            }
        }
        for i in 0..n {
            for j in i.saturating_sub(p)..=i {
                let mut v = a[i][i - j];
                for k in i.saturating_sub(p)..j {
                    v -= a[i][i - k] * a[j][j - k]
                }
                a[i][i - j] = if i == j {
                    assert!(v > 0.);
                    v.sqrt()
                } else {
                    v / a[j][0]
                };
            }
        }
        for x in &mut out {
            for i in 0..n {
                for j in i.saturating_sub(p)..i {
                    for c in 0..3 {
                        x[i][c] -= a[i][i - j] * x[j][c]
                    }
                }
                for v in &mut x[i] {
                    *v /= a[i][0]
                }
            }
            for i in (0..n).rev() {
                for j in i + 1..n.min(i + p + 1) {
                    for c in 0..3 {
                        x[i][c] -= a[j][j - i] * x[j][c]
                    }
                }
                for v in &mut x[i] {
                    *v /= a[i][0]
                }
            }
        }
        out
    }

    // Apply P, enclosing every real coefficient. Again transpose.
    fn expand(&self, src: &Grid<Box3>) -> Grid<Box3> {
        let mut out = vec![vec![[zero(); 3]; self.rows.len()]; src[0].len()];
        for (j, row) in self.rows.iter().enumerate() {
            for &(i, w) in row {
                for (x, y) in out.iter_mut().zip(&src[i]) {
                    for c in 0..3 {
                        x[j][c] = x[j][c] + w * y[c]
                    }
                }
            }
        }
        out
    }
}

struct Level {
    u: Axis,
    v: Axis,
}
impl Level {
    fn expand(&self, x: &Grid<Box3>) -> Grid<Box3> {
        self.v.expand(&self.u.expand(x))
    }
}

// Full coarse grid plus sparse vector corrections in the finer bases.
// Knot vectors are shared with the source. No hierarchy of new faces.
pub struct Compact {
    base: Grid<V>,
    details: Vec<Vec<(usize, usize, V)>>,
}

fn error2(x: Box3, y: V) -> f64 {
    (0..3)
        .fold(zero(), |total, c| {
            let d = x[c] - Iv::point(y[c]);
            total + d * d
        })
        .hi()
}

pub struct Pyramid<'a> {
    net: &'a Net,
    levels: Vec<Level>,
    targets: Vec<Grid<V>>,
}

impl<'a> Pyramid<'a> {
    pub fn new(net: &'a Net) -> Self {
        assert!(net.weights.is_none());
        let mut targets = vec![net.poles.clone()];
        let mut levels = vec![];
        let (mut uk, mut vk) = (net.uknots.clone(), net.vknots.clone());
        while uk.len() > 2 * (net.du + 1) || vk.len() > 2 * (net.dv + 1) {
            let u = Axis::new(&uk, net.du);
            let v = Axis::new(&vk, net.dv);
            let next = v.reduce(&u.reduce(targets.last().unwrap()));
            targets.push(next);
            (uk, vk) = (u.knots.clone(), v.knots.clone());
            levels.push(Level { u, v });
        }
        Self {
            net,
            levels,
            targets,
        }
    }

    pub fn encode(&self, tol: f64) -> Compact {
        assert!(tol > 0. && tol.is_finite());
        let limit = (Iv::point(tol) * Iv::point(tol)).lo();
        let base = self.targets.last().unwrap().clone();
        let mut x = boxes(&base);
        let mut details = vec![];
        for (step, target) in self.levels.iter().zip(&self.targets).rev() {
            x = step.expand(&x);
            let mut edits = vec![];
            for (i, row) in x.iter_mut().enumerate() {
                for (j, q) in row.iter_mut().enumerate() {
                    let y = target[i][j];
                    if error2(*q, y) > limit {
                        let d = from_fn(|c| y[c] - mid(q[c]));
                        edits.push((i, j, d));
                        for c in 0..3 {
                            q[c] = q[c] + Iv::point(d[c])
                        }
                    }
                }
            }
            details.push(edits);
        }
        Compact { base, details }
    }

    // Independent replay. Intermediate fitted targets are irrelevant.
    // Bound the entire parameter domain using convexity (SplineBudget.lean).
    pub fn verify(&self, code: &Compact, tol: f64) -> bool {
        let net = self.net;
        if !(tol > 0. && tol.is_finite())
            || net.weights.is_some()
            || code.details.len() != self.levels.len()
        {
            return false;
        }
        let mut x = boxes(&code.base);
        for (step, edits) in self.levels.iter().rev().zip(&code.details) {
            x = step.expand(&x);
            for &(i, j, d) in edits {
                for c in 0..3 {
                    x[i][j][c] = x[i][j][c] + Iv::point(d[c])
                }
            }
        }
        let limit = (Iv::point(tol) * Iv::point(tol)).lo();
        x.len() == net.poles.len()
            && x.iter().zip(&net.poles).all(|(r, s)| {
                r.len() == s.len() && r.iter().zip(s).all(|(&a, &b)| error2(a, b) <= limit)
            })
    }
}
fn boxes(g: &Grid<V>) -> Grid<Box3> {
    g.iter()
        .map(|r| r.iter().map(|x| x.map(Iv::point)).collect())
        .collect()
}
impl Compact {
    pub fn count(&self) -> usize {
        self.base.len() * self.base[0].len() + self.details.iter().map(Vec::len).sum::<usize>()
    }
}

// A constructive upper bound within the same tensor-product class.
// Begin with one in four interior knots. Where the fit misses, restore
// nearby knots. The proposal uses a little under half the budget in
// each direction. Only the final interval replay can accept it.
fn select(src: &Grid<V>, knots: &[f64], degree: usize, tol: f64) -> (Axis, Grid<V>) {
    let n = src.len();
    let mut remove: Vec<_> = (0..knots.len())
        .map(|i| i > degree && i < n && (i - degree) % 4 != 0)
        .collect();
    let limit = (0.45 * tol).powi(2);
    loop {
        let axis = Axis::subset(knots, degree, |i| remove[i]);
        let x = axis.reduce(src);
        let mut bad = vec![];
        for (i, row) in axis.rows.iter().enumerate() {
            let worst = x
                .iter()
                .enumerate()
                .map(|(j, col)| {
                    let mut q = [0.; 3];
                    for &(k, w) in row {
                        let a = mid(w);
                        for c in 0..3 {
                            q[c] += a * col[k][c]
                        }
                    }
                    (0..3).map(|c| (q[c] - src[i][j][c]).powi(2)).sum::<f64>()
                })
                .fold(0., f64::max);
            if worst > limit {
                bad.push((i, worst))
            }
        }
        if bad.is_empty() {
            return (axis, x);
        }
        let mut restored = false;
        // One bad knot can affect several neighbouring poles. Repair
        // the largest errors first, then remeasure their neighbours.
        bad.sort_by(|a, b| b.1.total_cmp(&a.1));
        let mut nearby = vec![false; n];
        for (i, _) in bad {
            if nearby[i] {
                continue;
            }
            // A control point sees the knots in its support.
            if let Some(k) = (i + 1..=i + degree)
                .filter(|&k| remove[k])
                .min_by_key(|&k| (2 * k).abs_diff(2 * i + degree + 1))
            {
                remove[k] = false;
                nearby[i.saturating_sub(degree)..n.min(i + degree + 1)].fill(true);
                restored = true;
            }
        }
        if !restored {
            assert!(remove.iter().any(|&x| x), "identity fit failed");
            remove.fill(false);
        }
    }
}

pub fn tensor(net: &Net, tol: f64) -> Net {
    assert!(net.weights.is_none() && tol > 0. && tol.is_finite());
    let (u, x) = select(&net.poles, &net.uknots, net.du, tol);
    let (v, poles) = select(&x, &net.vknots, net.dv, tol);
    let y = v.expand(&u.expand(&boxes(&poles)));
    let limit = (Iv::point(tol) * Iv::point(tol)).lo();
    assert!(
        y.len() == net.poles.len()
            && y.iter().zip(&net.poles).all(|(r, s)| {
                r.len() == s.len() && r.iter().zip(s).all(|(&a, &b)| error2(a, b) <= limit)
            })
    );
    Net::of(net.du, net.dv, u.knots, v.knots, poles, None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::knot_witness::required;
    use cad_kernel::util::space::distance;

    // A bilinear patch with nonuniform knots, optionally disturbed at
    // a single interior pole. The undisturbed sheet is one polynomial.
    fn sheet(bump: f64) -> Net {
        let axis = |n: usize| {
            let mut knots = vec![0.; 5];
            knots.extend((0..=n).map(|i| (i as f64 / n as f64).powi(2)));
            knots.extend([1.; 5]);
            let sites: Vec<_> = (0..n + 5)
                .map(|i| knots[i + 1..=i + 5].iter().sum::<f64>() / 5.)
                .collect();
            (knots, sites)
        };
        let ((u, x), (v, y)) = (axis(32), axis(23));
        let mut poles: Grid<V> = x
            .iter()
            .map(|&a| y.iter().map(|&b| [a, b, a * b]).collect())
            .collect();
        poles[14][11][2] += bump;
        Net::of(5, 5, u, v, poles, None)
    }

    #[test]
    fn coarsening_and_witnesses() {
        let tol = 1e-7;
        for bump in [0., 1.] {
            let net = sheet(bump);
            let p = Pyramid::new(&net);
            let mut code = p.encode(tol);
            assert!(p.verify(&code, tol));
            if bump == 0. {
                assert_eq!(code.count(), 36)
            }
            code.base[0][0][2] += 1.;
            assert!(!p.verify(&code, tol));
            let small = tensor(&net, tol);
            small.check().unwrap();
            for (way, n) in [small.poles.len(), small.poles[0].len()]
                .into_iter()
                .enumerate()
            {
                let count = required(&net, way, tol, |_, _, _, _, _| {});
                assert_eq!(count == 6, bump == 0.);
                assert!(count <= n);
            }
            for i in 0..=41 {
                for j in 0..=37 {
                    let (u, v) = (i as f64 / 41., j as f64 / 37.);
                    assert!(distance(net.point(u, v), small.point(u, v)) < tol);
                }
            }
        }
    }
}
