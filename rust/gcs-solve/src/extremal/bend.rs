//! **A curve whose energy reads its curvature** (#136): the elastica, `integral(kappa^2 over (p,
//! t, kappa))`, and every other integrand `f(p, t, κ)`.
//!
//! Its direction is part of the state, and what is chosen along it is how fast it turns: in arc
//! length, `p' = t(θ)`, `θ' = κ`, with `H = f + λ·t(θ) + mκ`.  The costate runs `λ' = −f_p`, `m'
//! = −f_θ − λ·t_θ` (`λ` the force the strip carries, `m` its moment), and the curvature is
//! wherever `H` is stationary in it, `f_κ + m = 0` — algebraic, by Newton from where it last was,
//! as the direction is of an energy that reads none (`flow`).  Legendre's condition is `f_κκ > 0`.
//!
//! So the directions the curve leaves its ends in are numbers of its problem beside where they are
//! and its length: the outer columns are `a`, `b`, `L`, `θ_a`, `θ_b`.  The energy's rate in them is
//! the moment there, `m(0)` and `−m(L)`, which is nothing where the end is free to turn.
//!
//! Solved by multiple shooting over `SEGMENTS` equal pieces, with no stop: from the circular arc
//! through the ends, whose own directions it starts in, the directions then walked to those asked.

#[allow(unused_imports)]
use crate::fmath::Det;
use super::flow::Lagrangian;
use super::shoot::{arc, Ends, SEGMENTS};
use super::six::{self, Law, COLD, N, W};
use crate::{ode, tape};

pub use super::six::OUTER;
const NN: usize = N * N;

/// The strip's problem: its state the point, the direction, the force and the moment, its outer
/// columns `a`, `b`, the length and the two directions.
pub struct Bend;

/// A solved strip.
pub type Bent = six::Shot<f64>;

impl Law for Bend {
    type Branch = f64;
    type Flow<'a> = Flow<'a>;
    const FROM: [usize; 3] = [0, 1, 5];
    const TO: [usize; 3] = [2, 3, 6];
    const LEN: usize = 4;

    fn flow(lag: &Lagrangian, kappa: f64) -> Flow<'_> {
        Flow::new(lag, kappa)
    }

    fn point(flow: &mut Flow<'_>, z: &[f64]) -> Option<six::Point> {
        let p = flow.at(z, false)?;
        Some(six::Point { f: p.flow(), h: p.h, hz: p.h_z() })
    }

    fn scales(z: &[f64], len: f64, h: f64) -> [f64; N] {
        let force = z[3].dhypot(z[4]).max(z[5].abs() / len).max(h.abs()).max(1e-300);
        [len, len, 1.0, force, force, force * len]
    }
}

fn turns(e: &Ends) -> [f64; 2] {
    e.turns.unwrap_or_default()
}

fn outer(e: &Ends) -> [f64; OUTER] {
    let t = turns(e);
    [e.a[0], e.a[1], e.b[0], e.b[1], e.len, t[0], t[1]]
}

fn walk(lag: &Lagrangian, e0: &Ends, b0: &Bent, e1: &Ends) -> Option<Bent> {
    six::walk::<Bend>(lag, &outer(e0), b0, &outer(e1))
}

/// The integrand's derivatives in `[κ, θ, x, y]`, to the second order.
#[derive(Clone, Copy, Debug, Default)]
struct Partials {
    f: f64,
    g: [f64; 4],
    h: [[f64; 4]; 4],
}

/// The flow at one state.
#[derive(Clone, Copy, Debug)]
pub struct Point {
    pub kappa: f64,
    pub h: f64,
    d: Partials,
    z: [f64; N],
}

/// Which of `[κ, θ, x, y]` each of a tape's variables is (`flow::BENDS`).
const SLOTS: [[usize; 4]; 4] = [[0, 1, 2, 3], [1, 0, 2, 3], [2, 0, 1, 3], [3, 0, 1, 2]];

/// The flow's evaluator, its branch the curvature.
pub struct Flow<'a> {
    lag: &'a Lagrangian,
    sc: tape::Scratch,
    pub kappa: f64,
}

const NEWTON: usize = 40;

impl<'a> Flow<'a> {
    pub fn new(lag: &'a Lagrangian, kappa: f64) -> Flow<'a> {
        Flow { lag, sc: tape::Scratch::new(), kappa }
    }

    fn partials(&mut self, kappa: f64, z: &[f64], full: bool) -> Partials {
        let v = [kappa, z[2], z[0], z[1]];
        let mut d = Partials::default();
        for (k, slots) in SLOTS.iter().enumerate().take(if full { 4 } else { 1 }) {
            let s = tape::eval_series_flat(&self.lag.tapes[k], 4, &slots.map(|i| v[i]), &mut self.sc);
            if k == 0 {
                d.f = s.c[0];
                d.g[0] = s.c[1];
                for i in 1..4 {
                    d.g[slots[i]] = s.g[0][i];
                }
            }
            d.h[k][k] = s.c[2];
            for i in 1..4 {
                d.h[k][slots[i]] = s.g[1][i];
            }
        }
        d
    }

    /// The curvature at `z`, `f_κ + m = 0`, where the energy is least in it.
    pub fn at(&mut self, z: &[f64], full: bool) -> Option<Point> {
        let mut k = self.kappa;
        for _ in 0..NEWTON {
            let d = self.partials(k, z, false);
            let (g, gp) = (d.g[0] + z[5], d.h[0][0]);
            if !(g.is_finite() && gp > 0.0) {
                return None;
            }
            let step = g / gp;
            k -= step;
            if step.abs() <= 1e-14 * (d.g[0].abs() + z[5].abs()) / gp {
                self.kappa = k;
                let d = self.partials(k, z, full);
                let (s, c) = z[2].dsin_cos();
                let z: [f64; N] = std::array::from_fn(|i| z[i]);
                return Some(Point { kappa: k, h: d.f + z[3] * c + z[4] * s + z[5] * k, d, z });
            }
        }
        None
    }
}

impl Point {
    pub fn flow(&self) -> [f64; N] {
        let (s, c) = self.z[2].dsin_cos();
        let [_, ft, fx, fy] = self.d.g;
        [c, s, self.kappa, -fx, -fy, -ft + self.z[3] * s - self.z[4] * c]
    }

    /// `dκ/dz = −(f_κx, f_κy, f_κθ, 0, 0, 1) / f_κκ`.
    pub fn kappa_z(&self) -> [f64; N] {
        let [kk, kt, kx, ky] = self.d.h[0];
        [-kx / kk, -ky / kk, -kt / kk, 0.0, 0.0, -1.0 / kk]
    }

    /// `∂H/∂z`, the curvature's own term vanishing.
    pub fn h_z(&self) -> [f64; N] {
        let (s, c) = self.z[2].dsin_cos();
        let [_, ft, fx, fy] = self.d.g;
        [fx, fy, ft - self.z[3] * s + self.z[4] * c, c, s, self.kappa]
    }
}

impl ode::Rate for Flow<'_> {
    type Branch = f64;

    fn width(&self) -> usize {
        N
    }

    fn rate(&mut self, _s: f64, z: &[f64], out: &mut [f64], jac: Option<&mut [f64]>) -> bool {
        let Some(p) = self.at(&z[..N], jac.is_some()) else { return false };
        out[..N].copy_from_slice(&p.flow());
        let Some(a) = jac else { return true };
        a[..NN].fill(0.0);
        let (s, c) = z[2].dsin_cos();
        let kz = p.kappa_z();
        // where `[κ, θ, x, y]` sit in the state, the curvature being solved for
        const AT: [usize; 3] = [2, 0, 1];
        a[2] = -s;
        a[N + 2] = c;
        a[2 * N..3 * N].copy_from_slice(&kz);
        for (row, of) in [(3, 2), (4, 3), (5, 1)] {
            for j in 0..N {
                a[row * N + j] = -p.d.h[of][0] * kz[j];
            }
            for (i, &j) in AT.iter().enumerate() {
                a[row * N + j] -= p.d.h[of][1 + i];
            }
        }
        a[5 * N + 2] += z[3] * c + z[4] * s;
        a[5 * N + 3] += s;
        a[5 * N + 4] -= c;
        true
    }

    fn branch(&self) -> f64 {
        self.kappa
    }

    fn set_branch(&mut self, kappa: f64) {
        self.kappa = kappa;
    }
}

/// The shape of a curve between `ends` in their directions: walked from `prev` where there is
/// one, else from the arc.
pub fn solve(lag: &Lagrangian, ends: &Ends, prev: Option<(&Ends, &Bent)>) -> Option<Bent> {
    if let Some(b) = prev.and_then(|(e, b)| walk(lag, e, b, ends)) {
        return Some(b);
    }
    let (from, seed) = seeded(lag, ends)?;
    walk(lag, &from, &seed, ends)
}

/// The arc of the curve's length through its ends, bowed to the side whose directions are nearer
/// those asked, settled in its own directions — the shape itself, for `κ²`.
fn seeded(lag: &Lagrangian, ends: &Ends) -> Option<(Ends, Bent)> {
    let want = turns(ends);
    let far = |t: [f64; 2]| (t[0] - want[0]).abs().max((t[1] - want[1]).abs());
    let (l, r) = (directions(ends, 1.0), directions(ends, -1.0));
    let side = if far(r) < far(l) - 1e-9 { -1.0 } else { 1.0 };
    let from = Ends { turns: Some(directions(ends, side)), ..ends.clone() };
    let (th0, k) = arc(ends.a, ends.b, ends.len, side);
    // the arc's costates: the force and the moment `f_κ + m = 0` asks along it, by least squares
    const SAMPLES: usize = 128;
    let ds = ends.len / SAMPLES as f64;
    let mut flow = Flow::new(lag, k);
    // ∫f_p, ∫f_θ, ∫sin θ, ∫cos θ along it, and those of the force's own part of the moment
    let (mut fp, mut run, mut last) = ([0.0f64; 2], [0.0f64; 3], None::<[f64; 5]>);
    let mut rows = crate::linalg::Mat::zeros(SAMPLES + 1, 3);
    let mut rhs = Vec::with_capacity(SAMPLES + 1);
    let mut along = Vec::with_capacity(SAMPLES + 1);
    let mut z = [ends.a[0], ends.a[1], th0, 0.0, 0.0, 0.0];
    for i in 0..=SAMPLES {
        let (p, th) = super::shoot::on_arc(ends.a, th0, k, i as f64 * ds);
        z[..3].copy_from_slice(&[p[0], p[1], th]);
        let d = flow.partials(k, &z, false);
        let (s, c) = th.dsin_cos();
        let [fk, ft, fx, fy] = d.g;
        // m = m₀ + λ₀ₓ∫sin − λ₀ᵧ∫cos − ∫(f_θ + F_x sin − F_y cos), F the force's own change
        let now = |fp: [f64; 2]| [fx, fy, ft + fp[0] * s - fp[1] * c, s, c];
        if let Some(l) = last {
            fp = [fp[0] + 0.5 * ds * (l[0] + fx), fp[1] + 0.5 * ds * (l[1] + fy)];
            let n = now(fp);
            for j in 0..3 {
                run[j] += 0.5 * ds * (l[2 + j] + n[2 + j]);
            }
        }
        last = Some(now(fp));
        rows.data[3 * i..3 * i + 3].copy_from_slice(&[run[1], -run[2], 1.0]);
        rhs.push(run[0] - fk);
        along.push((z, fp, run));
    }
    let (x, _) = crate::linalg::min_norm_solve(&rows, &rhs, 1e-12);
    let mut q = vec![x[0], x[1], x[2]];
    for m in 1..SEGMENTS {
        let (z, fp, run) = along[m * SAMPLES / SEGMENTS];
        q.extend([z[0], z[1], z[2], x[0] - fp[0], x[1] - fp[1],
                  x[2] + x[0] * run[1] - x[1] * run[2] - run[0]]);
    }
    let b = six::settle::<Bend>(lag, &outer(&from), q, &[k; SEGMENTS], COLD)?;
    Some((from, b))
}

/// The directions an arc through the ends leaves them in, bowed to `side`.
pub fn directions(ends: &Ends, side: f64) -> [f64; 2] {
    let (th0, k) = arc(ends.a, ends.b, ends.len, side);
    [th0, th0 + k * ends.len]
}

/// The directions of the arc bowed to the chord's `left` (1) or its right (−1).
pub fn bowed(lag: &Lagrangian, ends: &Ends, left: Option<f64>) -> [f64; 2] {
    left.map_or_else(|| least(lag, ends), |s| directions(ends, s))
}

/// The directions of the arc of less energy, the left one where they store the same.
pub fn least(lag: &Lagrangian, ends: &Ends) -> [f64; 2] {
    const SAMPLES: usize = 64;
    let mut flow = Flow::new(lag, 0.0);
    let mut energy = |side: f64| -> f64 {
        let (th0, k) = arc(ends.a, ends.b, ends.len, side);
        (0..SAMPLES).map(|i| {
            let s = ends.len * (i as f64 + 0.5) / SAMPLES as f64;
            let (p, th) = super::shoot::on_arc(ends.a, th0, k, s);
            flow.partials(k, &[p[0], p[1], th], false).f
        }).sum()
    };
    let (l, r) = (energy(1.0), energy(-1.0));
    directions(ends, if r < l - 1e-9 * l.abs() { -1.0 } else { 1.0 })
}

/// The directions in which the ends the drawing leaves free to turn (`free`) carry no moment, and
/// the shape there: Newton on the moments from the directions `ends` has, the others kept.
pub fn relaxed(lag: &Lagrangian, ends: &Ends, free: [bool; 2]) -> Option<(Ends, Bent)> {
    let mut e = ends.clone();
    let mut b = solve(lag, &e, None)?;
    let idx: Vec<usize> = (0..2).filter(|&i| free[i]).collect();
    if idx.is_empty() {
        return Some((e, b));
    }
    let moments = |e: &Ends, b: &Bent| -> Option<([f64; 2], [[f64; 2]; 2], f64)> {
        let end = at(lag, e, b, 1.0, true)?;
        let start = at(lag, e, b, 0.0, true)?;
        let g = |a: &At| std::array::from_fn(|c| a.dz[5 * (1 + OUTER) + 6 + c]);
        let w = Bend::scales(&start.z, e.scale(), start.point.h)[5];
        Some(([start.z[5], end.z[5]], [g(&start), g(&end)], w))
    };
    let (mut m, mut j, w) = moments(&e, &b)?;
    let size = |m: &[f64; 2]| idx.iter().map(|&i| m[i].abs()).fold(0.0, f64::max);
    for _ in 0..COLD.0 {
        if size(&m) <= 1e-11 * w {
            return Some((e, b));
        }
        let step = match idx[..] {
            [i] => {
                let mut s = [0.0; 2];
                s[i] = -m[i] / j[i][i];
                s
            }
            _ => {
                let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
                [(-m[0] * j[1][1] + m[1] * j[0][1]) / det, (-m[1] * j[0][0] + m[0] * j[1][0]) / det]
            }
        };
        // no more than a radian at once: past the root the moment turns over
        let mut t = (1.0 / step[0].abs().max(step[1].abs())).min(1.0);
        loop {
            if !(t > 1e-4) {
                return (size(&m) <= 1e-8 * w).then_some((e, b));
            }
            let th = turns(&e);
            let trial = Ends { turns: Some(std::array::from_fn(|i| th[i] + t * step[i])), ..e.clone() };
            if let Some(bt) = walk(lag, &e, &b, &trial) {
                let (mt, jt, _) = moments(&trial, &bt)?;
                if size(&mt) < size(&m) {
                    (e, b, m, j) = (trial, bt, mt, jt);
                    break;
                }
            }
            t *= 0.5;
        }
    }
    (size(&m) <= 1e-8 * w).then_some((e, b))
}

/* -- reading a shape ---------------------------------------------------------------------- */

/// The state at `u` in [0, 1], and — where asked — its derivative over `[u, a, b, L, θ_a, θ_b]`
/// (`N × W`, row-major).
pub struct At {
    pub z: [f64; N],
    pub dz: Vec<f64>,
    pub f: [f64; N],
    pub point: Point,
}

pub fn at(lag: &Lagrangian, e: &Ends, b: &Bent, u: f64, deriv: bool) -> Option<At> {
    let r = six::at::<Bend>(lag, &outer(e), b, u, deriv)?;
    let point = Flow::new(lag, r.branch).at(&r.z, deriv)?;
    Some(At { z: r.z, dz: r.dz, f: r.point.f, point })
}

/* -- the second order --------------------------------------------------------------------- */

/// Points conjugate to the strip's start before its end (`six::conjugate`).
pub fn conjugate(lag: &Lagrangian, e: &Ends, b: &Bent) -> Option<usize> {
    six::conjugate::<Bend>(lag, e.len, b)
}

/// The energy's Hessian in what the drawing leaves the curve to choose — the directions of its
/// ends (`free`) and its length (`free_len`) — by its eigenvalues.  Its gradient is the moments,
/// `m(0)` and `−m(L)`, and `H`, whose derivatives the shape carries.
pub fn choices(lag: &Lagrangian, e: &Ends, b: &Bent, free: [bool; 2], free_len: bool) -> Option<Vec<f64>> {
    let (s, t) = (at(lag, e, b, 0.0, true)?, at(lag, e, b, 1.0, true)?);
    let hz = t.point.h_z();
    // each choice's column, what a unit of it is worth in length, and the gradient's row in it
    let len = e.len;
    let mut rows: Vec<(usize, f64, Box<dyn Fn(usize) -> f64 + '_>)> = Vec::new();
    if free[0] {
        rows.push((6, 1.0, Box::new(|c| s.dz[5 * W + c])));
    }
    if free[1] {
        rows.push((7, 1.0, Box::new(|c| -t.dz[5 * W + c])));
    }
    if free_len {
        rows.push((5, len, Box::new(|c| (0..N).map(|q| hz[q] * t.dz[q * W + c]).sum())));
    }
    let n = rows.len();
    if n == 0 {
        return Some(Vec::new());
    }
    let h: Vec<f64> = (0..n * n).map(|ij| {
        let ((_, wr, row), (c, wc, _)) = (&rows[ij / n], &rows[ij % n]);
        row(*c) * wr * wc
    }).collect();
    let sym = (0..n * n).map(|ij| 0.5 * (h[ij] + h[(ij % n) * n + ij / n])).collect();
    Some(crate::linalg::sym_eigenvalues(&crate::linalg::Mat::from_vec(n, n, sym)))
}

