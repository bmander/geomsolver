//! A clamped spline carried on past its ends. Each end span's polynomial
//! runs on, so inside the old domain nothing moves. A trim along the edge
//! of a surface's domain then lies within the domain.
use super::tensor::least;
use crate::{
    geom::{Curve, Surface},
    nurbs::{BSpline, Net},
    util::space::{cross, dot, scale},
    V,
};
use std::sync::Arc;

type H = [f64; 4];

/// The polar form at 'args' of the polynomial on the span from knot k.
fn blossom(knots: &[f64], poles: &[H], p: usize, k: usize, args: &[f64]) -> H {
    let mut d: Vec<H> = poles[k - p..=k].to_vec();
    for r in 1..=p {
        for j in (r..=p).rev() {
            let (a, b) = (knots[k - p + j], knots[k + 1 + j - r]);
            let f = (args[r - 1] - a) / (b - a);
            d[j] = std::array::from_fn(|c| (1. - f) * d[j - 1][c] + f * d[j][c]);
        }
    }
    d[p]
}

/// New knots and poles with the ends moved out by 'reach'.
fn run_on(knots: &[f64], poles: &[H], p: usize, reach: [f64; 2]) -> (Vec<f64>, Vec<H>) {
    let n = poles.len();
    let mut wide = knots.to_vec();
    wide[..=p].iter_mut().for_each(|k| *k -= reach[0]);
    wide[n..].iter_mut().for_each(|k| *k += reach[1]);
    let last = knots.partition_point(|&k| k < knots[n]) - 1;
    let out = (0..n)
        .map(|i| {
            let args = &wide[i + 1..=i + p];
            // Only a pole whose own knots moved moves.
            if i < p {
                blossom(knots, poles, p, p, args)
            } else if i >= n - p {
                blossom(knots, poles, p, last, args)
            } else {
                poles[i]
            }
        })
        .collect();
    (wide, out)
}

/// How far an end may run on, in parameters. 'unit' is the length of a unit
/// of parameter.
fn reach(knots: &[f64], p: usize, unit: f64) -> [f64; 2] {
    let n = knots.len() - p - 1;
    let last = knots.partition_point(|&k| k < knots[n]) - 1;
    [knots[p + 1] - knots[p], knots[n] - knots[last]].map(|span| (0.25 * span * unit).clamp(2e-3, 0.05) / unit)
}

/// How far one runs on that folds there. The trims bulge past the stations
/// the domain is read from by less.
const FOLDED: f64 = 1e-4;

/// Whether the sheet folds over within 'reach' of an end, or all but at it.
/// Past the fold it runs back beside its own trims, where a point of one
/// would have a second foot on it.
fn folds(wide: &Net, k: usize, high: bool, reach: f64, unit: [f64; 2]) -> bool {
    let d = wide.domain();
    let (end, inward) = if high { (d[k][1], -reach) } else { (d[k][0], reach) };
    let other = d[1 - k];
    (0..=16).map(|i| other[0] + (other[1] - other[0]) * i as f64 / 16.).any(|b| {
        let at = |f: f64| {
            let a = end + f * inward;
            let (_, u, v) = if k == 0 { wide.d1(a, b) } else { wide.d1(b, a) };
            let (u, v) = (scale(u, 1. / unit[0]), scale(v, 1. / unit[1]));
            (least([u, v]), cross(u, v))
        };
        let here = at(1.);
        here.0 < 0.05 || [0.75, 0.5, 0.25, 0.].iter().any(|&f| dot(at(f).1, here.1) <= 0.)
    })
}

fn lift(p: V, w: f64) -> H {
    [p[0] * w, p[1] * w, p[2] * w, w]
}

fn same(a: &H, b: &H) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-7)
}

/// Every line of poles run on at both ends, unless they close on themselves.
fn along(knots: &[f64], lines: &[Vec<H>], p: usize, r: [f64; 2]) -> Option<(Vec<f64>, Vec<Vec<H>>)> {
    let n = knots.len() - p - 1;
    let clamped = knots[0] == knots[p] && knots[n] == knots[n + p];
    if !clamped || lines.iter().all(|l| same(&l[0], &l[n - 1])) {
        return None;
    }
    // One end at a time, for a pole near both.
    let mut wide = vec![];
    let lines: Vec<Vec<H>> = lines
        .iter()
        .map(|l| {
            let (k, q) = run_on(knots, l, p, [r[0], 0.]);
            let (k, q) = run_on(&k, &q, p, [0., r[1]]);
            wide = k;
            q
        })
        .collect();
    lines.iter().flatten().all(|h| h[3] > 0.).then_some((wide, lines))
}

/// A net run on past all four ends, but hardly past one it folds at.
pub fn net(n: &Net, unit: [f64; 2]) -> Net {
    let mut r = [reach(&n.uknots, n.du, unit[0]), reach(&n.vknots, n.dv, unit[1])];
    let wide = wider(n, r);
    let mut any = false;
    for (k, high) in [(0, false), (0, true), (1, false), (1, true)] {
        let by = &mut r[k][usize::from(high)];
        if wide.domain()[k] != n.domain()[k] && folds(&wide, k, high, *by, unit) {
            *by = FOLDED / unit[k];
            any = true;
        }
    }
    if any { wider(n, r) } else { wide }
}

fn wider(n: &Net, r: [[f64; 2]; 2]) -> Net {
    let weight = |i: usize, j: usize| n.weights.as_ref().map_or(1., |w| w[i][j]);
    let mut rows: Vec<Vec<H>> =
        n.poles.iter().enumerate().map(|(i, r)| r.iter().enumerate().map(|(j, p)| lift(*p, weight(i, j))).collect()).collect();
    let (mut uknots, mut vknots) = (n.uknots.clone(), n.vknots.clone());
    if let Some((k, r)) = along(&vknots, &rows, n.dv, r[1]) {
        (vknots, rows) = (k, r);
    }
    let turned: Vec<Vec<H>> = (0..rows[0].len()).map(|j| rows.iter().map(|r| r[j]).collect()).collect();
    if let Some((k, r)) = along(&uknots, &turned, n.du, r[0]) {
        uknots = k;
        rows = (0..rows.len()).map(|i| r.iter().map(|c| c[i]).collect()).collect();
    }
    let poles = rows.iter().map(|r| r.iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3]]).collect()).collect();
    let weights = n.weights.as_ref().map(|_| rows.iter().map(|r| r.iter().map(|h| h[3]).collect()).collect());
    Net::of(n.du, n.dv, uknots, vknots, poles, weights)
}

pub fn surface(s: &Surface, unit: [f64; 2]) -> Surface {
    match s {
        Surface::BSpline(f, n) => Surface::BSpline(*f, Arc::new(net(n, unit))),
        Surface::Extrusion(f, c) => {
            let Curve::BSpline(b) = &**c else { return s.clone() };
            if b.periodic {
                return s.clone();
            }
            let line: Vec<H> = b.poles.iter().enumerate().map(|(i, p)| lift(*p, b.weights.as_ref().map_or(1., |w| w[i]))).collect();
            let Some((knots, lines)) = along(&b.knots, &[line], b.degree, reach(&b.knots, b.degree, unit[0])) else { return s.clone() };
            let poles = lines[0].iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3]]).collect();
            let weights = b.weights.as_ref().map(|_| lines[0].iter().map(|h| h[3]).collect());
            Surface::Extrusion(*f, Arc::new(Curve::BSpline(Arc::new(BSpline::of(b.degree, knots, poles, weights, false)))))
        }
        _ => s.clone(),
    }
}

// A sheet that comes back over itself at u = 0, the cusp (u², u³). Read
// from beside that it is not run on there, and at its other end it is.
#[test]
fn a_sheet_runs_on_only_where_it_does_not_fold() {
    let sheet = |from: f64| {
        let (a, b) = (from, 1.);
        // The polar form of (u², v, u³).
        let at = |x: f64, y: f64, z: f64| [(x * y + y * z + z * x) / 3., x * y * z];
        let u = [at(a, a, a), at(a, a, b), at(a, b, b), at(b, b, b)];
        let poles = u.iter().map(|p| vec![[p[0], 0., p[1]], [p[0], 1., p[1]]]).collect();
        Net::of(3, 1, vec![a, a, a, a, b, b, b, b], vec![0., 0., 1., 1.], poles, None)
    };
    // The fold passes the corners of the other two ends as well.
    for (from, by) in [(1e-3, FOLDED), (0.03, FOLDED), (0.2, 0.05)] {
        let n = sheet(from);
        let w = net(&n, [1.; 2]);
        let [u, v] = w.domain();
        assert!((from - u[0] - by).abs() < 1e-12 && (u[1] - 1.05).abs() < 1e-12, "{from}: {u:?}");
        assert!((v[0] + by).abs() < 1e-12 && (v[1] - 1. - by).abs() < 1e-12);
        assert!(crate::util::space::distance(w.point(0.5, 0.5), n.point(0.5, 0.5)) < 1e-12);
    }
}
