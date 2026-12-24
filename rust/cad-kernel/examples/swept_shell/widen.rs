//! A clamped spline carried on past its ends. Each end span's polynomial
//! runs on, so inside the old domain nothing moves. A trim along the edge
//! of a surface's domain then lies within the domain.
use cad_kernel::{
    geom::{Curve, Surface},
    nurbs::{BSpline, Net},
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

/// How far an end may run on. 'unit' is the length of a unit of parameter.
fn reach(knots: &[f64], p: usize, unit: f64) -> [f64; 2] {
    let n = knots.len() - p - 1;
    let last = knots.partition_point(|&k| k < knots[n]) - 1;
    [knots[p + 1] - knots[p], knots[n] - knots[last]].map(|span| (0.25 * span * unit).clamp(2e-3, 0.05) / unit)
}

fn lift(p: V, w: f64) -> H {
    [p[0] * w, p[1] * w, p[2] * w, w]
}

fn same(a: &H, b: &H) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-7)
}

/// Every line of poles run on at both ends, unless they close on themselves.
fn along(knots: &[f64], lines: &[Vec<H>], p: usize, unit: f64) -> Option<(Vec<f64>, Vec<Vec<H>>)> {
    let n = knots.len() - p - 1;
    let clamped = knots[0] == knots[p] && knots[n] == knots[n + p];
    if !clamped || lines.iter().all(|l| same(&l[0], &l[n - 1])) {
        return None;
    }
    let r = reach(knots, p, unit);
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

pub fn net(n: &Net, unit: [f64; 2]) -> Net {
    let weight = |i: usize, j: usize| n.weights.as_ref().map_or(1., |w| w[i][j]);
    let mut rows: Vec<Vec<H>> =
        n.poles.iter().enumerate().map(|(i, r)| r.iter().enumerate().map(|(j, p)| lift(*p, weight(i, j))).collect()).collect();
    let (mut uknots, mut vknots) = (n.uknots.clone(), n.vknots.clone());
    if let Some((k, r)) = along(&vknots, &rows, n.dv, unit[1]) {
        (vknots, rows) = (k, r);
    }
    let turned: Vec<Vec<H>> = (0..rows[0].len()).map(|j| rows.iter().map(|r| r[j]).collect()).collect();
    if let Some((k, r)) = along(&uknots, &turned, n.du, unit[0]) {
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
            let Some((knots, lines)) = along(&b.knots, &[line], b.degree, unit[0]) else { return s.clone() };
            let poles = lines[0].iter().map(|h| [h[0] / h[3], h[1] / h[3], h[2] / h[3]]).collect();
            let weights = b.weights.as_ref().map(|_| lines[0].iter().map(|h| h[3]).collect());
            Surface::Extrusion(*f, Arc::new(Curve::BSpline(Arc::new(BSpline::of(b.degree, knots, poles, weights, false)))))
        }
        _ => s.clone(),
    }
}
