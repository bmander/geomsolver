//! Lower bound for a continuous polynomial tensor spline of degree
//! five in the same parameters. See lean/SplineBudget.lean.
use cad_kernel::{nurbs::Net, util::interval::Iv};
const NODES: [u64; 7] = [0, 1, 4, 8, 12, 15, 16];
const WEIGHTS: [f64; 7] = [539., -1024., 980., -990., 980., -1024., 539.];
const SCALE: f64 = (1u64 << 40) as f64;

fn basis(t: f64, knots: &[f64]) -> (usize, [Iv; 6]) {
    let s = (knots.partition_point(|&x| x <= t) - 1).min(knots.len() - 7);
    let mut b = [Iv::point(0.); 6];
    b[0] = Iv::point(1.);
    for j in 1..=5 {
        let mut saved = Iv::point(0.);
        for r in 0..j {
            let lo = Iv::point(knots[s + 1 - j + r]);
            let hi = Iv::point(knots[s + 1 + r]);
            let a = (Iv::point(t) - lo) / (hi - lo);
            let next = b[r] * a;
            b[r] = saved + b[r] * (Iv::point(1.) - a);
            saved = next;
        }
        b[j] = saved;
    }
    (s - 5, b)
}

// Endpoints are multiples of 2^-40. Every test abscissa is exact in
// binary64, including the sixteenths between the endpoints.
fn sites(l: u64, h: u64) -> [f64; 7] {
    NODES.map(|i| ((16 - i) * l + i * h) as f64 / (16. * SCALE))
}

// The control coefficients of a univariate spline bound its range.
// Use them to propose a transverse parameter. Only an interval
// evaluation at an actual parameter can certify a witness.
fn witness(net: &Net, way: usize, l: u64, h: u64, tol: f64) -> Option<(f64, usize, f64)> {
    let [a, b] = if way == 0 {
        [&net.uknots, &net.vknots]
    } else {
        [&net.vknots, &net.uknots]
    };
    let rows = sites(l, h).map(|x| basis(x, a));
    let pole = |i: usize, j: usize| {
        if way == 0 {
            net.poles[i][j]
        } else {
            net.poles[j][i]
        }
    };
    let mut best = 6076. * tol;
    let mut proposal = None;
    let coeff =
        std::array::from_fn::<_, 7, _>(|k| rows[k].1.map(|x| x.0.unwrap().mid() * WEIGHTS[k]));
    for j in 0..b.len() - 6 {
        let mut d = [0.; 3];
        for k in 0..7 {
            for i in 0..6 {
                let q = pole(rows[k].0 + i, j);
                for c in 0..3 {
                    d[c] += coeff[k][i] * q[c]
                }
            }
        }
        for c in 0..3 {
            if d[c].abs() > best {
                best = d[c].abs();
                proposal = Some((j, c))
            }
        }
    }
    let (index, c) = proposal?;
    let t = (b[index + 1..=index + 5].iter().sum::<f64>() / 5.).clamp(0., 1.);
    let (j0, y) = basis(t, b);
    let mut total = Iv::point(0.);
    for k in 0..7 {
        let mut point = Iv::point(0.);
        for i in 0..6 {
            for j in 0..6 {
                point = point + (rows[k].1[i] * y[j]).times(pole(rows[k].0 + i, j0 + j)[c]);
            }
        }
        total = total + point.times(WEIGHTS[k]);
    }
    let lower = total.lo().max(-total.hi());
    (lower > Iv::point(tol).times(6076.).hi()).then_some((t, c, lower))
}

pub fn required(
    net: &Net,
    way: usize,
    tol: f64,
    mut emit: impl FnMut(f64, f64, f64, usize, f64),
) -> usize {
    assert_eq!((net.du, net.dv), (5, 5));
    assert!(net.weights.is_none() && net.domain() == [[0., 1.]; 2]);
    let knots = if way == 0 { &net.uknots } else { &net.vknots };
    let mut l = 0;
    let mut count = 0;
    for &x in knots {
        let h = (x * SCALE).round() as u64;
        if h <= l {
            continue;
        }
        if let Some((t, c, gap)) = witness(net, way, l, h, tol) {
            emit(l as f64 / SCALE, h as f64 / SCALE, t, c, gap);
            l = h;
            count += 1;
        }
    }
    6 + count
}
