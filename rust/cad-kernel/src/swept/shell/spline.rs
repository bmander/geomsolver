//! Clamped B-spline bases, banded least squares and knot densities.

use crate::util::fmath::Det;

/// Clamped knot vector over interior breaks with multiplicities.
#[derive(Clone, Debug)]
pub struct Basis {
    pub degree: usize,
    pub knots: Vec<f64>,
}

impl Basis {
    /// 'breaks' includes both ends. 'creases' lists interior breaks
    /// where only position is continuous.
    pub fn new(degree: usize, breaks: &[f64], creases: &[f64]) -> Self {
        let mut knots = vec![breaks[0]; degree + 1];
        for &b in &breaks[1..breaks.len() - 1] {
            let m = if creases.contains(&b) { degree } else { 1 };
            knots.extend(std::iter::repeat_n(b, m));
        }
        knots.extend(std::iter::repeat_n(breaks[breaks.len() - 1], degree + 1));
        Self { degree, knots }
    }
    pub fn len(&self) -> usize {
        self.knots.len() - self.degree - 1
    }
    /// First active index. Values are continued past either end.
    pub fn eval(&self, x: f64, out: &mut [f64]) -> usize {
        let p = self.degree;
        let n = self.len();
        let k = self.knots[p + 1..n].partition_point(|&k| k <= x) + p;
        let mut left = [0.; 16];
        let mut right = [0.; 16];
        out[0] = 1.;
        for j in 1..=p {
            left[j] = x - self.knots[k + 1 - j];
            right[j] = self.knots[k + j] - x;
            let mut saved = 0.;
            for r in 0..j {
                let temp = out[r] / (right[r + 1] + left[j - r]);
                out[r] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            out[j] = saved;
        }
        k - p
    }
}

/// Collocation rows at fixed abscissae.
#[derive(Clone)]
pub struct Rows {
    pub width: usize,
    pub first: Vec<usize>,
    pub values: Vec<f64>,
}
impl Rows {
    pub fn new(basis: &Basis, xs: &[f64]) -> Self {
        let width = basis.degree + 1;
        let mut values = vec![0.; width * xs.len()];
        let first = xs
            .iter()
            .zip(values.chunks_exact_mut(width))
            .map(|(&x, row)| basis.eval(x, row))
            .collect();
        Self { width, first, values }
    }
    #[inline]
    pub fn row(&self, i: usize) -> (usize, &[f64]) {
        (self.first[i], &self.values[i * self.width..(i + 1) * self.width])
    }
}

/// A sum of products over eight lanes, in one order on every machine.
#[inline]
fn inner(a: &[f64], b: &[f64]) -> f64 {
    let mut lanes = [0.; 8];
    let (x, y) = (a.chunks_exact(8), b.chunks_exact(8));
    let mut rest = 0.;
    for (p, q) in x.remainder().iter().zip(y.remainder()) {
        rest += p * q;
    }
    for (p, q) in x.zip(y) {
        for k in 0..8 {
            lanes[k] += p[k] * q[k];
        }
    }
    lanes.iter().sum::<f64>() + rest
}

/// Symmetric positive definite band matrix, lower rows: a[i][w-1-(i-j)].
pub struct Band {
    pub n: usize,
    pub w: usize,
    pub a: Vec<f64>,
}
impl Band {
    pub fn new(n: usize, w: usize) -> Self {
        Self { n, w, a: vec![0.; n * w] }
    }
    pub fn add_row(&mut self, first: usize, row: &[f64], weight: f64) {
        let w = self.w;
        for (i, &x) in row.iter().enumerate() {
            let base = (first + i) * w + w - 1 - i;
            for (j, &y) in row[..=i].iter().enumerate() {
                self.a[base + j] += weight * x * y;
            }
        }
    }
    /// Penalise second differences, scaled to the largest diagonal.
    pub fn smooth(&mut self, relative: f64) {
        let top = (0..self.n).map(|i| self.a[i * self.w + self.w - 1]).fold(0., f64::max);
        let l = relative * top.max(1e-300);
        for i in 0..self.n {
            self.a[i * self.w + self.w - 1] += l * 1e-3;
        }
        if self.w >= 3 {
            for i in 0..self.n.saturating_sub(2) {
                self.add_row(i, &[1., -2., 1.], l);
            }
        }
    }
    pub fn factor(mut self) -> Self {
        let w = self.w;
        for i in 0..self.n {
            let start = (i + 1).saturating_sub(w);
            let (done, rest) = self.a.split_at_mut(i * w);
            let row = &mut rest[..w];
            // Column j stands at j + w - 1 - i of this row and at
            // k + w - 1 - j of row j.
            for j in start..i {
                let other = &done[j * w..(j + 1) * w];
                let from = start.max((j + 1).saturating_sub(w));
                let at = w - 1 + from - i;
                let s = row[w - 1 + j - i] - inner(&row[at..at + j - from], &other[w - 1 + from - j..w - 1]);
                row[w - 1 + j - i] = s / other[w - 1];
            }
            let own = &row[w - 1 + start - i..w - 1];
            row[w - 1] = (row[w - 1] - inner(own, own)).max(1e-300).sqrt();
        }
        self
    }
    /// Solve in place on 'N' interleaved right hand sides.
    pub fn solve<const N: usize>(&self, x: &mut [f64]) {
        let (x, rest) = x.as_chunks_mut::<N>();
        debug_assert!(rest.is_empty());
        let w = self.w;
        for i in 0..self.n {
            let from = (i + 1).saturating_sub(w);
            let row = &self.a[i * w..(i + 1) * w];
            let mut y = x[i];
            for (z, &c) in x[from..i].iter().zip(&row[w - 1 + from - i..w - 1]) {
                (0..N).for_each(|k| y[k] -= c * z[k]);
            }
            x[i] = y.map(|y| y / row[w - 1]);
        }
        for i in (0..self.n).rev() {
            let from = (i + 1).saturating_sub(w);
            let row = &self.a[i * w..(i + 1) * w];
            let y = x[i].map(|y| y / row[w - 1]);
            x[i] = y;
            for (z, &c) in x[from..i].iter_mut().zip(&row[w - 1 + from - i..w - 1]) {
                (0..N).for_each(|k| z[k] -= c * y[k]);
            }
        }
    }
}

/// One direction of a masked grid: fibres of 3-vectors over common
/// abscissae, read once for however many bases are tried on them.
pub struct Fibres<'a> {
    xs: &'a [f64],
    alike: Vec<Alike>,
}

/// The fibres that lack the same samples, which share a factor: the
/// samples they have, and the fibres, four side by side while there are.
struct Alike {
    held: Vec<usize>,
    fours: Vec<Side<12>>,
    ones: Vec<Side<3>>,
}

/// Some fibres' coordinates side by side: their first, and each less it.
struct Side<const N: usize> {
    origin: [f64; N],
    at: Vec<[f64; N]>,
}

impl<'a> Fibres<'a> {
    /// 'count' fibres, sample 'i' of fibre 'k' at(k, i): None where missing.
    pub fn new(xs: &'a [f64], count: usize, at: impl Fn(usize, usize) -> Option<[f64; 3]>) -> Self {
        let mut by: std::collections::BTreeMap<Vec<usize>, Vec<Vec<[f64; 3]>>> = Default::default();
        for k in 0..count {
            let (held, values): (Vec<_>, Vec<_>) = (0..xs.len()).filter_map(|i| Some((i, at(k, i)?))).unzip();
            if !held.is_empty() {
                by.entry(held).or_default().push(values);
            }
        }
        let alike = by
            .into_iter()
            .map(|(held, fibres)| {
                let (fours, ones) = fibres.as_chunks::<4>();
                Alike {
                    fours: fours.iter().map(|f| Side::new(held.len(), |i, c| f[c / 3][i][c % 3])).collect(),
                    ones: ones.iter().map(|f| Side::new(held.len(), |i, c| f[i][c])).collect(),
                    held,
                }
            })
            .collect();
        Self { xs, alike }
    }
}

impl<const N: usize> Side<N> {
    fn new(n: usize, value: impl Fn(usize, usize) -> f64) -> Self {
        let at = (0..n).map(|i| std::array::from_fn(|c| value(i, c))).collect();
        Self { origin: std::array::from_fn(|c| value(0, c)), at }
    }
    /// The largest residual on each span of the fibres fitted by 'band',
    /// into 'err'.
    fn miss(&self, held: &[usize], rows: &Rows, band: &Band, home: &[usize], err: &mut [f64]) {
        let mut fit = vec![0.; N * band.n];
        let (at, _) = fit.as_chunks_mut::<N>();
        for (&i, v) in held.iter().zip(&self.at) {
            let (first, row) = rows.row(i);
            let d: [f64; N] = std::array::from_fn(|c| v[c] - self.origin[c]);
            for (y, &b) in at[first..].iter_mut().zip(row) {
                (0..N).for_each(|c| y[c] += b * d[c]);
            }
        }
        band.solve::<N>(&mut fit);
        let (at, _) = fit.as_chunks::<N>();
        for (&i, v) in held.iter().zip(&self.at) {
            let (first, row) = rows.row(i);
            let mut y = [0.; N];
            for (z, &b) in at[first..].iter().zip(row) {
                (0..N).for_each(|c| y[c] += b * z[c]);
            }
            let off = std::array::from_fn::<f64, N, _>(|c| y[c] + self.origin[c] - v[c]).map(|e| e * e);
            for e in off.chunks_exact(3) {
                err[home[i]] = err[home[i]].max((e[0] + e[1] + e[2]).sqrt());
            }
        }
    }
}

pub enum Knots {
    Fit(Vec<f64>),
    /// Sample density too low inside these intervals.
    Sparse(Vec<[f64; 2]>),
}

/// Largest residual and sample count on each span when every fibre is
/// fitted alone.
pub fn residuals(f: &Fibres, basis: &Basis, breaks: &[f64]) -> (Vec<f64>, Vec<usize>) {
    let spans = breaks.len() - 1;
    let n = basis.len();
    let rows = Rows::new(basis, f.xs);
    let mut err = vec![0f64; spans];
    let mut count = vec![0usize; spans];
    let span_of = |x: f64| breaks[1..spans].partition_point(|&b| b <= x);
    let home: Vec<usize> = f.xs.iter().map(|&x| span_of(x)).collect();
    for &s in &home {
        count[s] += 1;
    }
    for alike in &f.alike {
        let mut band = Band::new(n, basis.degree + 1);
        for &i in &alike.held {
            let (first, row) = rows.row(i);
            band.add_row(first, row, 1.);
        }
        band.smooth(1e-11);
        let band = band.factor();
        alike.fours.iter().for_each(|s| s.miss(&alike.held, &rows, &band, &home, &mut err));
        alike.ones.iter().for_each(|s| s.miss(&alike.held, &rows, &band, &home, &mut err));
    }
    (err, count)
}

/// Place breaks for a smooth spline of one degree so that each fibre
/// fits within 'tol'. A span of width h has error C h^(p+1), so the
/// break density follows the (p+1)-th root of the measured residual.
pub fn place(f: &Fibres, degree: usize, creases: &[f64], domain: [f64; 2], tol: f64, limit: usize) -> Option<Knots> {
    let [lo, hi] = domain;
    let mut anchors = vec![lo];
    anchors.extend(creases.iter().copied().filter(|&c| c > lo && c < hi));
    anchors.push(hi);
    let mut breaks = anchors.clone();
    let mut best: Option<Vec<f64>> = None;
    for _ in 0..14 {
        let basis = Basis::new(degree, &breaks, creases);
        let spans = breaks.len() - 1;
        let (err, count) = residuals(f, &basis, &breaks);
        let worst = err.iter().copied().fold(0., f64::max);
        // Interpolating a span says nothing about its error.
        let need = if degree == 1 { 2. } else { 1.25 };
        let mut sparse = vec![];
        for s in 0..spans {
            let crease = usize::from(s > 0 && creases.contains(&breaks[s])) * (degree - 1);
            if (count[s] as f64) < need * (1. + if spans == 1 { degree as f64 } else { crease as f64 * 0.5 }) + 0.5 {
                sparse.push([breaks[s], breaks[s + 1]]);
            }
        }
        if !sparse.is_empty() {
            return Some(Knots::Sparse(sparse));
        }
        if worst <= tol && best.as_ref().is_none_or(|b| breaks.len() < b.len()) {
            best = Some(breaks.clone());
        }
        // Errors on neighbouring spans interact, so smooth the density.
        let raw: Vec<f64> = (0..spans)
            .map(|s| (err[s] / tol).max(1e-4).dpowf(1. / (degree + 1) as f64) / (breaks[s + 1] - breaks[s]))
            .collect();
        let rho: Vec<f64> = (0..spans)
            .map(|s| {
                let l = raw[s.saturating_sub(1)];
                let r = raw[(s + 1).min(spans - 1)];
                raw[s].max(0.5 * l.min(4. * raw[s])).max(0.5 * r.min(4. * raw[s]))
            })
            .collect();
        let mut next = vec![lo];
        for w in anchors.windows(2) {
            // Cumulative density over the current spans in this panel.
            let mut cum = vec![(w[0], 0.)];
            for s in 0..spans {
                let (a, b) = (breaks[s], breaks[s + 1]);
                if a >= w[0] && b <= w[1] {
                    let last = cum[cum.len() - 1].1;
                    cum.push((b, last + rho[s] * (b - a)));
                }
            }
            let total = cum[cum.len() - 1].1;
            let m = ((total * 1.06).ceil() as usize).clamp(1, 8 * spans.max(4));
            let mut j = 0;
            for i in 1..m {
                let target = total * i as f64 / m as f64;
                while cum[j + 1].1 < target {
                    j += 1;
                }
                let ((a, x), (b, y)) = (cum[j], cum[j + 1]);
                next.push(a + (b - a) * (target - x) / (y - x));
            }
            next.push(w[1]);
        }
        if let Some(b) = &best {
            if next.len() >= b.len() {
                break;
            }
        }
        if next.len() > limit {
            return None;
        }
        if best.is_none() && next.len() <= breaks.len() {
            // Shifting breaks alone did not help.
            let k = (0..spans).max_by(|&a, &b| err[a].total_cmp(&err[b])).unwrap();
            next = breaks.clone();
            next.insert(k + 1, 0.5 * (breaks[k] + breaks[k + 1]));
        }
        breaks = next;
    }
    best.map(Knots::Fit)
}
