//! Truncated Taylor arithmetic in one direction, and the static kernels read in it: what lets a
//! traced curve give `C''` and `C'''` exactly (spec §6.5).
//!
//! A trace's point is `q(u)` where `r(q(u), u, w(u)) = 0`.  Its first derivative is one linear
//! solve with the block's Jacobian `Jq` (`locus::finish`).  Each further order is another solve
//! with the *same* factorisation (Wagner, Walther & Schaefer, "On the efficient computation of
//! high-order derivatives for implicitly defined functions", CPC 2010): put the path
//! `z(ε) = z₀ + z₁ε + … + z_{k−1}ε^{k−1}` (with `q_k` not yet known, so 0) through every row,
//! read off the ε^k coefficient `R_k`, and `Jq q_k = −R_k`, since `q_k` enters that coefficient
//! only through `Jq`.  So what is needed of a kernel is its residual over a [`Jet`] — a
//! polynomial path in, the Taylor coefficients of its residual out — and nothing else.
//!
//! A kernel's **form** here is that reading.  An affine kernel's is its Jacobian (`r_k = J·z_k`);
//! a nonlinear one's is written out over `Jet`s beside its `f64` residual in `kernels.rs`, and
//! `tests/taylor.rs` holds every form to its kernel: the constant term to `res`, the first
//! coefficient to `jac`, the higher ones to differences of `jac` along the path.  A kernel with
//! no form is named where a curvature against a trace that uses it is refused.

use crate::enclosure::{Row, RangedForm};
use crate::kernels::{KERNELS, MIN_LINE_LEN};

/// Coefficients kept: the value and four orders.  A curvature's Jacobian reads `C'''`
/// (`∂C''/∂u`), and a generated profile's third order reads the motion's translation one order
/// higher through its rate (`generate::at`), so a fourth is carried.
pub const ORDER: usize = 5;

/// `a₀ + a₁ε + a₂ε² + a₃ε³`, truncated: Taylor **coefficients**, not derivatives (`a_k` is the
/// `k`-th derivative over `k!`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Jet(pub [f64; ORDER]);

impl Jet {
    pub fn constant(v: f64) -> Jet {
        Jet::from(&[v])
    }

    /// `v + ε`: a variable moving at unit rate.
    pub fn var(v: f64) -> Jet {
        Jet::from(&[v, 1.0])
    }

    /// The leading coefficients given, the rest 0.
    pub fn from(c: &[f64]) -> Jet {
        let mut a = [0.0; ORDER];
        a[..c.len().min(ORDER)].copy_from_slice(&c[..c.len().min(ORDER)]);
        Jet(a)
    }

    /// The series with the given **derivatives** `f, f', f'', …` (each divided by `k!`).
    pub fn from_derivatives(d: &[f64]) -> Jet {
        let mut a = [0.0; ORDER];
        let mut fact = 1.0;
        for (k, &x) in d.iter().take(ORDER).enumerate() {
            fact *= k.max(1) as f64;
            a[k] = x / fact;
        }
        Jet(a)
    }

    /// The `k`-th derivative at ε = 0: the coefficient times `k!`.
    pub fn nth(self, k: usize) -> f64 {
        (1..=k).fold(self.0[k], |acc, j| acc * j as f64)
    }

    /// `Σ cₖ δᵏ` — this series read as a polynomial in the jet `delta` (no constant term): a
    /// function's Taylor series about `s₀` composed with a path `s(ε) = s₀ + δ(ε)`.
    pub fn compose(self, delta: Jet) -> Jet {
        let mut out = Jet::constant(self.0[0]);
        let mut pow = Jet::constant(1.0);
        for k in 1..ORDER {
            pow = pow * delta;
            out = out + pow * self.0[k];
        }
        out
    }

    /// `d/dε`, one order lost: the coefficients of the derivative series (the top one 0, since
    /// it is not known).
    pub fn derivative(self) -> Jet {
        let a = self.0;
        Jet(std::array::from_fn(|k| if k + 1 < ORDER { (k + 1) as f64 * a[k + 1] } else { 0.0 }))
    }

    /// The series whose derivative is `self` and whose constant term is `c0`.
    fn integral(self, c0: f64) -> Jet {
        let a = self.0;
        Jet(std::array::from_fn(|k| if k == 0 { c0 } else { a[k - 1] / k as f64 }))
    }

    pub fn sqrt(self) -> Jet {
        let a = self.0;
        let s0 = a[0].sqrt();
        let mut s = [0.0; ORDER];
        s[0] = s0;
        // s·s = a, order by order
        for k in 1..ORDER {
            let mut acc = a[k];
            for j in 1..k {
                acc -= s[j] * s[k - j];
            }
            s[k] = acc / (2.0 * s0);
        }
        Jet(s)
    }

    /// `|(x, y)|` held off zero as `kernels::line_len` is: below the floor the length is the
    /// floor, a constant.
    pub fn line_len(x: Jet, y: Jet) -> Jet {
        let h = (x * x + y * y).sqrt();
        if !(h.0[0] >= MIN_LINE_LEN) {
            return Jet::constant(MIN_LINE_LEN);
        }
        h
    }

    /// `atan2(y, x)`, its constant term the kernels' (`Det::datan2`), the rest integrated from
    /// `θ' = (x y' − y x') / (x² + y²)`.
    pub fn atan2(y: Jet, x: Jet) -> Jet {
        use crate::fmath::Det;
        let rate = (x * y.derivative() - y * x.derivative()) / (x * x + y * y);
        rate.integral(y.0[0].datan2(x.0[0]))
    }

    /// `(sin a, cos a)`, order by order: `s' = c a'` and `c' = −s a'`.
    pub fn sin_cos(self) -> (Jet, Jet) {
        use crate::fmath::Det;
        let a = self.0;
        let (mut s, mut c) = ([0.0; ORDER], [0.0; ORDER]);
        s[0] = a[0].dsin();
        c[0] = a[0].dcos();
        for k in 1..ORDER {
            let (mut sk, mut ck) = (0.0, 0.0);
            for j in 1..=k {
                sk += j as f64 * a[j] * c[k - j];
                ck -= j as f64 * a[j] * s[k - j];
            }
            s[k] = sk / k as f64;
            c[k] = ck / k as f64;
        }
        (Jet(s), Jet(c))
    }

    /// `|a|`, as the kernels read it: the sign of the constant term (`side_of`: zero is +).
    pub fn abs(self) -> Jet {
        if self.0[0] < 0.0 { -self } else { self }
    }

    /// The constant term moved by `d`, the rest kept — a wrap of a turn, a floor.
    pub fn shift(self, d: f64) -> Jet {
        let mut a = self.0;
        a[0] += d;
        Jet(a)
    }
}

impl std::ops::Add for Jet {
    type Output = Jet;
    fn add(self, o: Jet) -> Jet {
        Jet(std::array::from_fn(|k| self.0[k] + o.0[k]))
    }
}

impl std::ops::Sub for Jet {
    type Output = Jet;
    fn sub(self, o: Jet) -> Jet {
        Jet(std::array::from_fn(|k| self.0[k] - o.0[k]))
    }
}

impl std::ops::Neg for Jet {
    type Output = Jet;
    fn neg(self) -> Jet {
        Jet(self.0.map(|v| -v))
    }
}

impl std::ops::Mul for Jet {
    type Output = Jet;
    fn mul(self, o: Jet) -> Jet {
        let (a, b) = (self.0, o.0);
        Jet(std::array::from_fn(|k| (0..=k).map(|j| a[j] * b[k - j]).sum()))
    }
}

impl std::ops::Mul<f64> for Jet {
    type Output = Jet;
    fn mul(self, s: f64) -> Jet {
        Jet(self.0.map(|v| v * s))
    }
}

impl std::ops::Div for Jet {
    type Output = Jet;
    fn div(self, o: Jet) -> Jet {
        let (a, b) = (self.0, o.0);
        let mut q = [0.0; ORDER];
        for k in 0..ORDER {
            let mut acc = a[k];
            for j in 0..k {
                acc -= q[j] * b[k - j];
            }
            q[k] = acc / b[0];
        }
        Jet(q)
    }
}

/// A kernel's Taylor form, its rows over `Jet`s into `r`.
pub type JetForm = fn(&[Jet], &[f64], &mut [Jet]);

/// How a kernel is read over `Jet`s: what `Kernel::form` says, registered beside it.
#[derive(Clone, Copy)]
pub enum Form {
    /// Affine in its columns: `r₀ = res(z₀)` and `r_k = J·z_k`, with `J` constant.
    Affine,
    /// Written out: the residual rows, from the columns and the constants, over `Jet`s and, where
    /// the kernel reads no value of them, over `Ranged`s (`enclosure`).
    Rows(JetForm, Option<RangedForm>),
}

/// Kernel `kid`'s form, as it is registered (`Kernel::form`).
fn form_of(kid: usize) -> Option<Form> {
    KERNELS.get(kid).and_then(|kn| kn.form)
}

/// Whether kernel `kid`'s form is affine: its second order is zero, so a derivative of it along
/// any motion has no Hessian to read (`kernels::dual_kernel`).
pub fn is_affine(kid: usize) -> bool {
    matches!(form_of(kid), Some(Form::Affine))
}

/// Whether kernel `kid` has a form — what a trace's rows are asked before a curvature is stated
/// against it.
pub fn has_form(kid: usize) -> bool {
    form_of(kid).is_some()
}

/// One row of kernel `kid` along `x + wε`, into `r` (`n_res` jets) — the path built into `path`,
/// scratch the caller keeps; `false` where the kernel has no form.  What a derivative row reads a
/// row's second order through (`kernels::dual_kernel`).
pub fn along(kid: usize, x: &[f64], w: &[f64], k: &[f64], path: &mut Vec<Jet>, r: &mut [Jet],
             jrow: &mut Vec<f64>) -> bool {
    path.clear();
    path.extend(x.iter().zip(w).map(|(&xi, &wi)| Jet::from(&[xi, wi])));
    residual(kid, path, k, r, jrow)
}

/// One row of kernel `kid` over the path `v` (a `Jet` per column), into `r` (`n_res` jets).
/// `false` where the kernel has no form; `jrow` is scratch an affine form's Jacobian is read into.
pub fn residual(kid: usize, v: &[Jet], k: &[f64], r: &mut [Jet], jrow: &mut Vec<f64>) -> bool {
    let (Some(kn), Some(f)) = (KERNELS.get(kid), form_of(kid)) else { return false };
    if v.len() != kn.n_par || r.len() != kn.n_res {
        return false;
    }
    match f {
        Form::Rows(f, _) => f(v, k, r),
        Form::Affine => {
            // an affine kernel is a handful of columns: its point and residuals on the stack
            const W: usize = 16;
            if kn.n_par > W || kn.n_res > W {
                return false;
            }
            let (mut v0, mut r0) = ([0.0f64; W], [0.0f64; W]);
            for (x, j) in v0.iter_mut().zip(v) {
                *x = j.0[0];
            }
            let v0 = &v0[..kn.n_par];
            (kn.res)(1, v0, k, &mut r0[..kn.n_res]);
            jrow.clear();
            jrow.resize(kn.n_res * kn.n_par, 0.0);
            kn.jac_into(v0, k, jrow);
            for t in 0..kn.n_res {
                let mut out = [0.0; ORDER];
                out[0] = r0[t];
                for (c, col) in v.iter().enumerate() {
                    let g = jrow[t * kn.n_par + c];
                    for o in 1..ORDER {
                        out[o] += g * col.0[o];
                    }
                }
                r[t] = Jet(out);
            }
        }
    }
    true
}

/* -- the nonlinear forms, each beside the `f64` residual it reads ------------------------- */

/// `|(x, y)|` held off zero as `kernels::line_len` is: below the floor the length is the floor, a
/// constant.
fn line_len<T: Row>(x: T, y: T) -> T {
    (x * x + y * y).sqrt().floored(MIN_LINE_LEN)
}

fn dirs<T: Row>(v: &[T]) -> (T, T, T, T) {
    (v[2] - v[0], v[3] - v[1], v[6] - v[4], v[7] - v[5])
}

fn dist_sq<T: Row>(v: &[T]) -> T {
    let (dx, dy) = (v[0] - v[2], v[1] - v[3]);
    dx * dx + dy * dy
}

/// The free column's value, `m·a + c`.
fn free_dim<T: Row>(v: &[T], k: &[f64], at: usize) -> T {
    v[at].scaled(k[0]).shift(k[1])
}

/// The first line's direction's cross and dot with the second's: the directed angle between them
/// is their bearing, unwrapped.
fn cross_dot<T: Row>(v: &[T]) -> (T, T) {
    let (d1x, d1y, d2x, d2y) = dirs(v);
    (d1x * d2y - d1y * d2x, d1x * d2x + d1y * d2y)
}

fn angle_gap<T: Row>(v: &[T], theta: T) -> T {
    let (cross, dot) = cross_dot(v);
    (T::bearing(cross, dot) - theta).wrapped()
}

fn parallel_gap<T: Row>(v: &[T]) -> T {
    let (d1x, d1y) = (v[2] - v[0], v[3] - v[1]);
    let (wx, wy) = (v[4] - v[0], v[5] - v[1]);
    (d1x * wy - d1y * wx) / line_len(d1x, d1y)
}

fn point_line_gap<T: Row>(v: &[T]) -> T {
    let (dx, dy) = (v[4] - v[2], v[5] - v[3]);
    let (wx, wy) = (v[0] - v[2], v[1] - v[3]);
    (dx * wy - dy * wx) / line_len(dx, dy)
}

/// How far `q` stands from `p` along the line `a → b`, all four in one view: `ordinate_line`'s
/// columns (p, q, a, b).
fn ordinate_gap<T: Row>(v: &[T]) -> T {
    let (dx, dy) = (v[6] - v[4], v[7] - v[5]);
    ((v[2] - v[0]) * dx + (v[3] - v[1]) * dy) / line_len(dx, dy)
}

pub(crate) fn ordinate_line<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = ordinate_gap(v).shift(-k[0]);
}

pub(crate) fn ordinate_line_free<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = ordinate_gap(v) - free_dim(v, k, 8);
}

fn arc_sweep<T: Row>(v: &[T]) -> T {
    crate::kernels::arc_bearings(v).1
}

pub(crate) fn distance<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    let d = T::cst(k[0]);
    r[0] = dist_sq(v) - d * d;
}

pub(crate) fn distance_free<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    let d = free_dim(v, k, 4);
    r[0] = dist_sq(v) - d * d;
}

pub(crate) fn distance_found<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = dist_sq(v).sqrt().floored(0.0) - free_dim(v, k, 4);
}

pub(crate) fn parallel<T: Row>(v: &[T], _k: &[f64], r: &mut [T]) {
    let (d1x, d1y, d2x, d2y) = dirs(v);
    r[0] = (d1x * d2y - d1y * d2x) / (line_len(d1x, d1y) * line_len(d2x, d2y));
}

pub(crate) fn perpendicular<T: Row>(v: &[T], _k: &[f64], r: &mut [T]) {
    let (d1x, d1y, d2x, d2y) = dirs(v);
    r[0] = (d1x * d2x + d1y * d2y) / (line_len(d1x, d1y) * line_len(d2x, d2y));
}

pub(crate) fn angle<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = angle_gap(v, T::cst(k[0]));
}

pub(crate) fn angle_free<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = angle_gap(v, free_dim(v, k, 8));
}

pub(crate) fn equal_angle<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    let ((c12, d12), (c34, d34)) = (cross_dot(v), cross_dot(&v[8..]));
    // the second is scaled, so it is read on one side of its cut
    r[0] = (T::bearing(c12, d12) - T::atan2(c34, d34).scaled(k[0])).wrapped();
}

pub(crate) fn equal_length<T: Row>(v: &[T], _k: &[f64], r: &mut [T]) {
    let (d1x, d1y, d2x, d2y) = dirs(v);
    r[0] = d1x * d1x + d1y * d1y - d2x * d2x - d2y * d2y;
}

pub(crate) fn point_on_line<T: Row>(v: &[T], _k: &[f64], r: &mut [T]) {
    r[0] = point_line_gap(v);
}

pub(crate) fn point_on_circle<T: Row>(v: &[T], _k: &[f64], r: &mut [T]) {
    let (ux, uy) = (v[0] - v[2], v[1] - v[3]);
    r[0] = ux * ux + uy * uy - v[4] * v[4];
}

pub(crate) fn tangent_line_circle<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    let (dx, dy) = (v[2] - v[0], v[3] - v[1]);
    let (wx, wy) = (v[4] - v[0], v[5] - v[1]);
    r[0] = (dx * wy - dy * wx) / line_len(dx, dy) - v[6].scaled(k[0]);
}

pub(crate) fn tangent_line_circle_magnitude<T: Row>(v: &[T], _k: &[f64], r: &mut [T]) {
    let (dx, dy) = (v[2] - v[0], v[3] - v[1]);
    let (wx, wy) = (v[4] - v[0], v[5] - v[1]);
    r[0] = ((dx * wy - dy * wx) / line_len(dx, dy)).magnitude() - v[6];
}

pub(crate) fn tangent_circle_circle<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    let (ux, uy) = (v[0] - v[3], v[1] - v[4]);
    let rr = v[2] + v[5].scaled(k[0]);
    r[0] = ux * ux + uy * uy - rr * rr;
}

pub(crate) fn tangent_arc_line<T: Row>(v: &[T], _k: &[f64], r: &mut [T]) {
    let (dx, dy) = (v[6] - v[4], v[7] - v[5]);
    r[0] = ((v[0] - v[2]) * dx + (v[1] - v[3]) * dy) / line_len(dx, dy);
}

pub(crate) fn symmetric<T: Row>(v: &[T], _k: &[f64], r: &mut [T]) {
    let (dx, dy) = (v[6] - v[4], v[7] - v[5]);
    let mx = v[0] + v[2] - v[4].scaled(2.0);
    let my = v[1] + v[3] - v[5].scaled(2.0);
    let l = line_len(dx, dy);
    r[0] = (dx * my - dy * mx) / l;
    r[1] = ((v[2] - v[0]) * dx + (v[3] - v[1]) * dy) / l;
}

pub(crate) fn parallel_distance<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = parallel_gap(v).shift(-k[0]);
}

pub(crate) fn parallel_distance_free<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = parallel_gap(v) - free_dim(v, k, 8);
}

pub(crate) fn point_line_distance<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = point_line_gap(v).shift(-k[0]);
}

pub(crate) fn point_line_distance_free<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = point_line_gap(v) - free_dim(v, k, 6);
}

pub(crate) fn point_line_magnitude<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = point_line_gap(v).magnitude().shift(-k[0]);
}

pub(crate) fn point_line_magnitude_free<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = point_line_gap(v).magnitude() - free_dim(v, k, 6);
}

pub(crate) fn parallel_magnitude<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = parallel_gap(v).magnitude().shift(-k[0]);
}

pub(crate) fn parallel_magnitude_free<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = parallel_gap(v).magnitude() - free_dim(v, k, 8);
}

pub(crate) fn arc_length<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = (v[6] * arc_sweep(v)).shift(-k[0]);
}

pub(crate) fn arc_length_free<T: Row>(v: &[T], k: &[f64], r: &mut [T]) {
    r[0] = v[6] * arc_sweep(v) - free_dim(v, k, 7);
}

/* -- contacts on a spline (#121) ---------------------------------------------------------- */

/// `C`, `C'` and `C''` of one span along the path: the contact's parameter `t` (a jet) and the
/// span's four control points (jets, x and y interleaved), over the constants a spline contact
/// carries — its knot window, then its weights.  The basis about `t₀` is a cubic in `τ = t − t₀`,
/// so `B`, `B'` and `B''` there are polynomials in the jet `τ` (`Jet::compose`), exact to every
/// order; a weighted span divides by `W = Σ wB` by the quotient rule — `curve::weigh`'s, over
/// jets — so a conic's contact is exact too.
fn span_frame(t: Jet, ctrl: &[Jet], k: &[f64]) -> [[Jet; 2]; 3] {
    use crate::curve::{SPAN_K, SPAN_N};
    let t0 = t.0[0];
    let tau = t.shift(-t0);
    let (mut b, mut d, mut dd, mut d3) = ([0.0; SPAN_N], [0.0; SPAN_N], [0.0; SPAN_N], [0.0; SPAN_N]);
    crate::curve::basis(t0, k[..SPAN_K].try_into().expect("a span's knots"), &mut b, &mut d, &mut dd, &mut d3);
    let w = &k[SPAN_K..SPAN_K + SPAN_N];
    let poly = |d: &[f64]| Jet::from_derivatives(d).compose(tau);
    // `B`, `B'`, `B''` of each control point along the path, times its weight
    let n: [[Jet; 3]; SPAN_N] = std::array::from_fn(|a| {
        [
            poly(&[b[a], d[a], dd[a], d3[a]]) * w[a],
            poly(&[d[a], dd[a], d3[a]]) * w[a],
            poly(&[dd[a], d3[a]]) * w[a],
        ]
    });
    // weights all 1 divide nothing, as `curve::weigh` leaves the basis
    let r: [[Jet; 3]; SPAN_N] = if w.iter().all(|&x| x == 1.0) {
        n
    } else {
        let sum = |o: usize| n.iter().fold(Jet::constant(0.0), |acc, x| acc + x[o]);
        let (w0, w1, w2) = (sum(0), sum(1), sum(2));
        n.map(|[n0, n1, n2]| {
            let r0 = n0 / w0;
            let r1 = (n1 - r0 * w1) / w0;
            [r0, r1, (n2 - r1 * w1 * 2.0 - r0 * w2) / w0]
        })
    };
    let mut out = [[Jet::constant(0.0); 2]; 3];
    for (a, ra) in r.iter().enumerate() {
        for (o, &ro) in ra.iter().enumerate() {
            out[o][0] = out[o][0] + ro * ctrl[2 * a];
            out[o][1] = out[o][1] + ro * ctrl[2 * a + 1];
        }
    }
    out
}

/// (px, py, t, c0x … c3y): `p − C(t)`.
pub(crate) fn point_on_spline(v: &[Jet], k: &[f64], r: &mut [Jet]) {
    let [c, _, _] = span_frame(v[2], &v[3..], k);
    r[0] = v[0] - c[0];
    r[1] = v[1] - c[1];
}

/// (t, c0x … c3y, ax, ay, bx, by): the contact on the line, and the curve along it, each over
/// the line's length.
pub(crate) fn spline_tangent_line(v: &[Jet], k: &[f64], r: &mut [Jet]) {
    let [c, c1, _] = span_frame(v[0], &v[1..9], k);
    let (dx, dy) = (v[11] - v[9], v[12] - v[10]);
    r[0] = point_line_gap(&[c[0], c[1], v[9], v[10], v[11], v[12]]);
    r[1] = (c1[0] * dy - c1[1] * dx) / Jet::line_len(dx, dy);
}

/// (t, c0x … c3y, cx, cy, r): the centre is the centre of curvature, and the radius its
/// distance.
pub(crate) fn spline_curvature(v: &[Jet], k: &[f64], r: &mut [Jet]) {
    let [c, c1, c2] = span_frame(v[0], &v[1..9], k);
    let (tx, ty) = (c1[0], c1[1]);
    let (dx, dy) = (v[9] - c[0], v[10] - c[1]);
    let mut turn = tx * c2[1] - ty * c2[0];
    // the kernel's floor (`kernels::turn`): no finite circle where the curve does not turn
    let floor = crate::kernels::turn(turn.0[0]);
    if floor != turn.0[0] {
        turn = Jet::constant(floor);
    }
    let g = (tx * tx + ty * ty) / turn;
    r[0] = dx + g * ty;
    r[1] = dy - g * tx;
    r[2] = Jet::line_len(dx, dy) - v[11];
}
