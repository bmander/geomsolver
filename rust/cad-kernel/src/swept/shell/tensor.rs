//! Least squares tensor splines on a masked grid plus scattered points.
use super::spline::*;
type V = [f64; 3];

pub struct Fit {
    pub bases: [Basis; 2],
    /// Row-major controls, first axis outermost.
    pub poles: Vec<V>,
}

impl Fit {
    pub fn tangents(&self, x: [f64; 2]) -> [V; 2] {
        [0, 1].map(|k| {
            let b = &self.bases[k];
            let (lo, hi) = (b.knots[b.degree], b.knots[b.len()]);
            let h = 1e-5 * (hi - lo);
            let (mut p, mut q) = (x, x);
            p[k] = (x[k] + h).min(hi);
            q[k] = (x[k] - h).max(lo);
            let (u, v) = (self.eval(p), self.eval(q));
            [0, 1, 2].map(|c| (u[c] - v[c]) / (p[k] - q[k]))
        })
    }
    pub fn eval(&self, [a, b]: [f64; 2]) -> V {
        let mut x = [0.; 16];
        let mut y = [0.; 16];
        let i = self.bases[0].eval(a, &mut x);
        let j = self.bases[1].eval(b, &mut y);
        let n = self.bases[1].len();
        let mut p = [0.; 3];
        for (k, &x) in x[..=self.bases[0].degree].iter().enumerate() {
            for (l, &y) in y[..=self.bases[1].degree].iter().enumerate() {
                let q = self.poles[(i + k) * n + j + l];
                for c in 0..3 {
                    p[c] += x * y * q[c];
                }
            }
        }
        p
    }
}

/// How many times nearer than elsewhere a sheet is held where its least
/// rate is small. A point 'e' off the sheet has its place there off by 'e'
/// over that rate.
pub fn firm(t: [V; 2]) -> f64 {
    (0.3 / least(t)).clamp(1., FIRMEST)
}
/// The smaller singular value of a sheet's two tangents.
pub fn least([p, q]: [V; 2]) -> f64 {
    let dot = |a: V, b: V| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let (e, f, g) = (dot(p, p), dot(p, q), dot(q, q));
    (0.5 * (e + g) - (0.25 * (e - g) * (e - g) + f * f).sqrt()).max(0.).sqrt()
}
pub const FIRMEST: f64 = 30.;

pub struct Data<'a> {
    pub xs: [&'a [f64]; 2],
    /// Row-major over xs[0] by xs[1].
    pub grid: &'a [Option<V>],
    pub scattered: &'a [([f64; 2], V)],
    pub weight: f64,
}

/// Penalised least squares by a banded factorisation of the normal
/// matrix. The weak bending term only fixes controls whose data do not.
pub fn fit(bases: [Basis; 2], data: &Data) -> Fit {
    // The shorter direction is innermost, for the narrower band.
    let inner = usize::from(bases[1].len() * bases[0].degree <= bases[0].len() * bases[1].degree);
    let outer = 1 - inner;
    let [no, ni] = [bases[outer].len(), bases[inner].len()];
    let (po, pi) = (bases[outer].degree, bases[inner].degree);
    let n = no * ni;
    let width = po * ni + pi + 1;
    let width = width.max(2 * ni + 1).min(n.max(1));
    let mut m = Band::new(n, width);
    let rows = [0, 1].map(|k| Rows::new(&bases[k], data.xs[k]));
    let extra = [0, 1].map(|k| Rows::new(&bases[k], &data.scattered.iter().map(|s| s.0[k]).collect::<Vec<_>>()));
    let mb = data.xs[1].len();
    let origin = data.grid.iter().flatten().next().copied().or(data.scattered.first().map(|s| s.1)).unwrap_or_default();
    let place = |row: [(usize, &[f64]); 2], idx: &mut Vec<usize>, val: &mut Vec<f64>| {
        idx.clear();
        val.clear();
        let ((fo, ro), (fi, ri)) = (row[outer], row[inner]);
        for (k, x) in ro.iter().enumerate() {
            for (l, y) in ri.iter().enumerate() {
                idx.push((fo + k) * ni + fi + l);
                val.push(x * y);
            }
        }
    };
    let (mut idx, mut val) = (vec![], vec![]);
    let mut scattered = |f: &mut dyn FnMut(&[usize], &[f64], V, f64)| {
        for (s, (_, v)) in data.scattered.iter().enumerate() {
            place([extra[0].row(s), extra[1].row(s)], &mut idx, &mut val);
            f(&idx, &val, *v, data.weight);
        }
    };
    // Along one grid line the outer factor is common, so its samples are
    // summed over the inner basis first.
    let lines = [data.xs[0].len(), mb];
    let (wo, wi) = (po + 1, pi + 1);
    let mut line = vec![0.; ni * wi];
    for i in 0..lines[outer] {
        line.fill(0.);
        let mut any = false;
        for j in 0..lines[inner] {
            let id = if outer == 0 { i * mb + j } else { j * mb + i };
            if data.grid[id].is_none() {
                continue;
            }
            any = true;
            let (first, row) = rows[inner].row(j);
            for (r, &x) in row.iter().enumerate() {
                for (c, &y) in row[..=r].iter().enumerate() {
                    line[(first + r) * wi + pi - r + c] += x * y;
                }
            }
        }
        if !any {
            continue;
        }
        let (fo, ro) = rows[outer].row(i);
        for p in 0..wo {
            for q in 0..=p {
                let x = ro[p] * ro[q];
                for r in 0..ni {
                    let row = (fo + p) * ni + r;
                    let own = (fo + q) * ni + r;
                    let below = r.min(pi);
                    let part = &line[r * wi + pi - below..(r + 1) * wi];
                    let at = row * width + width - 1 - row;
                    for (a, &v) in m.a[at + own - below..=at + own].iter_mut().zip(part) {
                        *a += x * v;
                    }
                    // Right of the diagonal of an off-diagonal block.
                    if q < p {
                        for s in 1..=pi.min(ni - 1 - r) {
                            m.a[at + own + s] += x * line[(r + s) * wi + pi - s];
                        }
                    }
                }
            }
        }
    }
    scattered(&mut |idx, val, _, weight| {
        for (i, (&r, &x)) in idx.iter().zip(val).enumerate() {
            let base = r * width + width - 1 - r;
            let wx = weight * x;
            for (&c, &y) in idx[..=i].iter().zip(val) {
                m.a[base + c] += wx * y;
            }
        }
    });
    let top = (0..n).map(|i| m.a[i * width + width - 1]).fold(0., f64::max);
    let l = 1e-7 * top.max(1e-300);
    for i in 0..n {
        m.a[i * width + width - 1] += 1e-12 * top.max(1e-300);
    }
    // Second differences of the controls over their own abscissae, which
    // are nothing on a straight continuation.
    let abscissae = [outer, inner].map(|k| {
        let b = &bases[k];
        (0..b.len()).map(|i| b.knots[i + 1..=i + b.degree].iter().sum::<f64>() / b.degree as f64).collect::<Vec<f64>>()
    });
    let turns = [0, 1].map(|k| {
        abscissae[k]
            .windows(3)
            .map(|x| {
                let (h, l) = (x[1] - x[0], x[2] - x[1]);
                // Of rates rather than of places where the spans are thin.
                let s = 2. * h.min(l) / (h + l) * (1. + (0.3 / h.min(l)).min(100.));
                [s * l / (h.max(l)), -s * (h + l) / h.max(l), s * h / h.max(l)]
            })
            .collect::<Vec<_>>()
    });
    let mut bend = |idx: &[usize], val: &[f64]| {
        for (k, &r) in idx.iter().enumerate() {
            for (j, &c) in idx[..=k].iter().enumerate() {
                m.a[r * width + width - 1 + c - r] += l * val[k] * val[j];
            }
        }
    };
    for i in 0..no {
        for j in 0..ni {
            if j + 2 < ni {
                let k = i * ni + j;
                bend(&[k, k + 1, k + 2], &turns[1][j]);
            }
            if i + 2 < no {
                let k = i * ni + j;
                bend(&[k, k + ni, k + 2 * ni], &turns[0][i]);
            }
            // And no rate across a thin strip runs away along it.
            if i + 1 < no && j + 1 < ni {
                let h = (abscissae[0][i + 1] - abscissae[0][i]).min(abscissae[1][j + 1] - abscissae[1][j]);
                let s = 0.1 * (0.3 / h).min(100.);
                let k = i * ni + j;
                bend(&[k, k + 1, k + ni, k + ni + 1], &[s, -s, -s, s]);
            }
        }
    }
    let m = m.factor();
    let mut x = vec![0.; 3 * n];
    for _ in 0..3 {
        // Residual correction also removes most of the penalty's bias.
        let mut rhs = vec![0.; 3 * n];
        for i in 0..lines[outer] {
            // The controls of this line, then its residuals over the inner
            // basis, then what they are to each control.
            let (fo, ro) = rows[outer].row(i);
            let mut here = vec![[0.; 3]; ni];
            for (p, &w) in ro.iter().enumerate() {
                for (h, q) in here.iter_mut().zip(x[3 * (fo + p) * ni..].chunks_exact(3)) {
                    (0..3).for_each(|c| h[c] += w * q[c]);
                }
            }
            let mut back = vec![[0.; 3]; ni];
            for j in 0..lines[inner] {
                let id = if outer == 0 { i * mb + j } else { j * mb + i };
                let Some(v) = data.grid[id] else { continue };
                let (first, row) = rows[inner].row(j);
                let mut r = sub3(v, origin);
                for (h, &w) in here[first..].iter().zip(row) {
                    (0..3).for_each(|c| r[c] -= w * h[c]);
                }
                for (b, &w) in back[first..].iter_mut().zip(row) {
                    (0..3).for_each(|c| b[c] += w * r[c]);
                }
            }
            for (p, &w) in ro.iter().enumerate() {
                for (b, y) in back.iter().zip(rhs[3 * (fo + p) * ni..].chunks_exact_mut(3)) {
                    (0..3).for_each(|c| y[c] += w * b[c]);
                }
            }
        }
        scattered(&mut |idx, val, v, weight| {
            let mut r = sub3(v, origin);
            for (&i, &w) in idx.iter().zip(val) {
                for c in 0..3 {
                    r[c] -= w * x[3 * i + c];
                }
            }
            for (&i, &w) in idx.iter().zip(val) {
                for c in 0..3 {
                    rhs[3 * i + c] += weight * w * r[c];
                }
            }
        });
        m.solve::<3>(&mut rhs);
        for (x, d) in x.iter_mut().zip(&rhs) {
            *x += d;
        }
    }
    let at = |i: usize, j: usize| if inner == 1 { i * ni + j } else { j * ni + i };
    let (na, nb) = (bases[0].len(), bases[1].len());
    let mut poles = vec![];
    for i in 0..na {
        for j in 0..nb {
            let k = at(i, j);
            poles.push([0, 1, 2].map(|c| x[3 * k + c] + origin[c]));
        }
    }
    Fit { bases, poles }
}

fn sub3(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
