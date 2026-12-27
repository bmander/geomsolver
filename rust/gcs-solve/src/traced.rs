//! **A traced body in space** (#326, R3 and R5): a point of a component as one or two of its
//! numeric formals run, where the component states relations in space.
//!
//! `k := trace(Helix(ax, r: 5, lead: 3).p over u in (0, 720))` is a **curve in space** and `S :=
//! trace(Element(P, L, …).X over (phi in (a, b), s in (c, d)))` a **surface**: §6.5's curve, the
//! component's body solved in space rather than in one plane, over one formal or two.  The body is
//! lowered once (`program::traced`) to **rows** — static kernels, each with a map from its columns
//! into one variable table, as a planar trace's are (`locus.rs`) — over `[formals, θ, values] ++ q
//! ++ w`: the running formals, the coordinates of the geometry the component is written over (each
//! point's lift, three numbers), the constants it was given, then the body's own points `q` and the
//! numbers it reads over the formals `w` (a tape each, read by its row's free twin). A point a
//! motion carries (`X coincident(under: m, t == −phi) x`, R4) is a row of its own, the motion's
//! steps its constants and its axes columns of the variable table.
//!
//! **Its point is a small Newton solve**, started at the body's seeds (tapes over the formals) at
//! the asked place and, where that fails, marched there from the body's home: no pose is
//! remembered, so a reading is a function of its place alone.  **Its derivatives are exact.**
//! Along any direction `d` of the outer variables the point is a Taylor series — the implicit
//! function's, one order a solve with the factorisation the root paid for (Wagner, Walther and
//! Schaefer, as `locus::higher_orders` reads one along `u`), every row read over `taylor::Jet`s
//! (each kernel's form) and every tape over them too (`tape::eval_num`).  A derivative across
//! directions is read by **polarisation**: `D²X[a, b] = (S(a + b) − S(a) − S(b))/2`, `S(v)` the
//! second order along `v`, and the third order likewise over seven series — so a surface's normal
//! `C_φ × C_s` and its curvature are exact, and their Jacobians in every column too.
//!
//! **Contacts** with a traced body own a place `[u, s]` (a curve's `s` held at none): a point on
//! it (three rows), a line along a curve's tangent (two), a line in a surface's tangent plane
//! (one), along its normal or a plane touching it (two each), and a circle osculating a surface's
//! section by the circle's plane (three, Meusnier, as an envelope's, `envelope::held`).  Each is
//! written once over `kernels::Num` from a `Frame` — the point and its derivatives in the formals —
//! read exact in every column, so a kernel's Jacobian is exact by forward differentiation.
//!
//! **A body may be read from a pose** (`Body::posed`, #398 F): the drawing's own moving part,
//! which a point followed along a declared parameter is lowered to.  The drawing stands at the
//! home, so its numbers there are the body's, and a place is reached by carrying them
//! (`View::carried`), never solved from the seeds.
//!
//! What this certifies is local: a root near where it was seeded, on the branch the seeds pick;
//! not that the body is regular over its whole domain (`regularity` says where it is not).

use crate::envelope::held::{cross, dot, unit};
use crate::envelope::{held, screw};
use crate::kernels::{Dual, Kernel, KernelFn, Num, KERNELS};
use crate::fmath::Det;
use crate::taylor::{self, Jet};

/// Bounds on what a document may ask for: a document is untrusted input, and the encoding is
/// range-checked as it is read.
pub const MAX_Q: usize = 96;
pub const MAX_ROWS: usize = 96;
pub const MAX_W: usize = 16;
/// A traced body runs over one formal (a curve) or two (a surface).
pub const MAX_FORMALS: usize = 2;
/// The place a contact owns: two numbers whatever the body, a curve's second held at none.
pub const PLACE: usize = 2;

const NEWTON_MAX: usize = 40;
const MARCH: usize = 32;

/* -- the compiled form -------------------------------------------------------------------- */

/// What a row of the body states.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RowKind {
    /// A static kernel of `KERNELS`, by its id.
    Kernel(usize),
    /// A point a motion carries (`screw::Reading::Carried`, its constants the motion's steps).
    Carried,
    /// A point on a spline over points in space (#363 S3), or in the plane it is drawn in, two
    /// coordinates a point (#339 D6): `X − Σ Rᵢ(u)·Pᵢ`, its columns
    /// `[u, P₀ … Pₙ₋₁, X]`, its constants the knot vector and the weights (`spline_res`,
    /// `spline_jets`).
    Spline,
    /// **A number the body places** (#378), held to an expression over the formals, the geometry
    /// and the body's own coordinates: `v − f(x…)`, its columns `[v, x…]`, its constants `f`'s
    /// tape over `x` (`number_res`, `number_jets`).  What a dimension that reads the body's own
    /// points is lowered to: the row it stands in reads `v` where it would read a tape over the
    /// formals alone.
    Number,
    /// A point in space on a curve drawn in a plane (#376): `X − (o + Cₓ(t)·u + C_y(t)·v)`, its
    /// columns `[t, θ…, X]` (`θ` the curve's own, `Sketch::entity_params`), its constants the
    /// curve's body (`kernels::FORMULA`, `TRACE`, `ENVELOPE`, `EXTREMAL`), its plane's basis `u`,
    /// `v`, `o`, then a contact's constants on it (`curve_res`, `curve_jac`).  It has no Taylor
    /// form: Cauchy data of a marched body alone, which its home reads to the first order.
    Curve,
    /// A point on a curve traced in space (#376): the contact `point_on_traced`, its columns
    /// `[X, t, s, θ…]` (`s` held at none), its constants the curve's (`consts_of`).  Cauchy data
    /// alone, as `Curve` is.
    Traced,
    /// A line along a spline's tangent at a place, both drawn in one plane (#1576): `C′(u) × (B −
    /// A)/‖B − A‖`, its columns `[u, P₀ … Pₙ₋₁, A, B]`, two coordinates a point, its constants the
    /// knot vector and the weights (`spline_rate_shape`).
    SplineRate,
}

impl RowKind {
    /// Its kernel at a row's widths.
    fn kernel(self, n_par: usize, n_const: usize) -> Option<Kernel> {
        match self {
            RowKind::Kernel(k) => KERNELS.get(k).copied(),
            kind => Some(kind.at_widths(n_par, n_const)),
        }
    }

    /// Its kernel at a row's widths, a static kernel's by its id (which must be one).
    pub(crate) fn at_widths(self, n_par: usize, n_const: usize) -> Kernel {
        match self {
            RowKind::Kernel(k) => KERNELS[k],
            RowKind::Carried => screw::kernel(screw::Reading::Carried, n_par, n_const),
            RowKind::Spline => Kernel { name: "spline_point", n_res: spline_dim(n_par, n_const),
                n_par, n_const,
                degree: 1, res: spline_res, jac: spline_jac, const_jac: None, form: None },
            RowKind::Number => number_kernel(n_par, n_const),
            RowKind::Curve => Kernel { name: "point_on_drawn", n_res: 3, n_par, n_const,
                degree: 1, res: curve_res, jac: curve_jac, const_jac: None, form: None },
            RowKind::Traced => kernel(Contact::Point, n_par, n_const),
            RowKind::SplineRate => Kernel { name: "spline_tangent", n_res: 1, n_par, n_const,
                degree: 1, res: spline_rate_res, jac: spline_rate_jac, const_jac: None, form: None },
        }
    }

    /// Its rows over jets (`v` its columns), into `r`: a static kernel's Taylor form, a carried
    /// point's, a spline's and a placed number's rows read over jets as they are written, and a
    /// point on a curve with no form to the first order (#376, `first_order`).  `false` where a
    /// row has no form or its constants describe nothing.
    pub(crate) fn jets(self, v: &[Jet], k: &[f64], r: &mut [Jet], jrow: &mut Vec<f64>) -> bool {
        match self {
            RowKind::Kernel(id) => taylor::residual(id, v, k, r, jrow),
            RowKind::Carried => screw::rows(screw::Reading::Carried, v, k, r).is_some(),
            RowKind::Spline => spline_jets(v, k, r).is_some(),
            RowKind::SplineRate => spline_rate_jets(v, k, r).is_some(),
            RowKind::Number => number_jets(v, k, r).is_some(),
            RowKind::Curve | RowKind::Traced => {
                first_order(&self.at_widths(v.len(), k.len()), v, k, r)
            }
        }
    }

    /// Whether it is a point on a curve the drawing has, which a marched body's `initially`
    /// alone may read (#376).
    pub fn drawn(self) -> bool {
        matches!(self, RowKind::Spline | RowKind::Curve | RowKind::Traced)
    }

    /// Its kernel's id in `KERNELS`, where it is a static kernel's.
    pub fn id(self) -> Option<usize> {
        match self {
            RowKind::Kernel(k) => Some(k),
            RowKind::Carried | RowKind::Spline | RowKind::Number | RowKind::Curve
            | RowKind::Traced | RowKind::SplineRate => None,
        }
    }

    /// How it is written in the encoding: a kernel's id, `-1` a carried point, `-2` a point on a
    /// spline, `-3` a placed number, `-4` a point on a curve drawn in a plane, `-5` on a curve
    /// traced in space, `-6` a line along a spline's tangent.
    pub(crate) fn code(self) -> f64 {
        match self {
            RowKind::Kernel(k) => k as f64,
            RowKind::Carried => -1.0,
            RowKind::Spline => -2.0,
            RowKind::Number => -3.0,
            RowKind::Curve => -4.0,
            RowKind::Traced => -5.0,
            RowKind::SplineRate => -6.0,
        }
    }
}

/// One row of the body: what it states (`kind`), the variable-table slot each of its columns
/// reads, and its constants.
#[derive(Clone, Debug)]
pub struct Row {
    pub kind: RowKind,
    pub cols: Vec<u32>,
    pub consts: Vec<f64>,
}

impl Row {
    /// How many residuals it makes: its kernel's, three for a point a motion carries or a point
    /// on a spline or a curve, one for a placed number; none for an id no kernel has, which the
    /// encoding refuses.
    pub fn n_res(&self) -> usize {
        match self.kind {
            RowKind::Kernel(k) => KERNELS.get(k).map_or(0, |kn| kn.n_res),
            RowKind::Spline => spline_dim(self.cols.len(), self.consts.len()),
            RowKind::Carried | RowKind::Curve | RowKind::Traced => 3,
            RowKind::Number | RowKind::SplineRate => 1,
        }
    }
}

/* -- a spline over points in space, or in a plane ----------------------------------------- */

/// A spline row's widths read back: how many coordinates its points have, three in space and two
/// in a plane, or none where the widths are no spline's (`[u, P×n, X]` and
/// `knots(n + DEGREE + 1) ++ weights(n)`).
fn spline_dim(n_par: usize, n_const: usize) -> usize {
    let n = n_const.saturating_sub(crate::curve::DEGREE + 1) / 2;
    if n_const != 2 * n + crate::curve::DEGREE + 1 {
        return 0;
    }
    [2, 3].into_iter().find(|d| d * (n + 1) + 1 == n_par).unwrap_or(0)
}

/// A spline row read back: its control points' count and their coordinates', or `None` where the
/// columns and constants describe no spline.
pub(crate) fn spline_shape(n_par: usize, n_const: usize, k: &[f64]) -> Option<(usize, usize)> {
    use crate::curve::{knots_valid, weights_valid, DEGREE};
    let dim = spline_dim(n_par, n_const);
    if dim == 0 || k.len() != n_const {
        return None;
    }
    let n = (n_const - DEGREE - 1) / 2;
    let (knots, weights) = k.split_at(n + DEGREE + 1);
    (knots_valid(knots, n) && weights_valid(weights, n)).then_some((n, dim))
}

/// The rational basis at `u`, on the span `u` falls in: the first control point it reads and
/// each one's value and first three derivatives (`curve::basis`, `weigh`).
fn spline_basis(n: usize, k: &[f64], u: f64) -> (usize, [[f64; 4]; crate::curve::SPAN_N]) {
    use crate::curve::{basis, local_knots, local_weights, span_index, weigh, DEGREE, SPAN_N};
    let (knots, weights) = k.split_at(n + DEGREE + 1);
    let span = span_index(knots, n, u);
    let lk = local_knots(knots, span);
    let (mut b, mut d) = ([0.0; SPAN_N], [0.0; SPAN_N]);
    let (mut dd, mut d3) = ([0.0; SPAN_N], [0.0; SPAN_N]);
    basis(u, &lk, &mut b, &mut d, &mut dd, &mut d3);
    weigh(&local_weights(Some(weights), span), &mut b, &mut d, &mut dd, &mut d3);
    (span - DEGREE, std::array::from_fn(|a| [b[a], d[a], dd[a], d3[a]]))
}

fn spline_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = crate::kernels::curve_widths(n, v, k);
    for i in 0..n {
        let (v, k) = (&v[i * n_par..(i + 1) * n_par], &k[i * n_const..(i + 1) * n_const]);
        let d = spline_dim(n_par, n_const);
        let r = &mut r[d * i..d * (i + 1)];
        let Some((m, _)) = spline_shape(n_par, n_const, k) else { r.fill(f64::NAN); continue };
        let (first, rb) = spline_basis(m, k, v[0]);
        for t in 0..d {
            let on: f64 = rb.iter().enumerate()
                .map(|(a, w)| w[0] * v[1 + d * (first + a) + t]).sum();
            r[t] = v[1 + d * m + t] - on;
        }
    }
}

fn spline_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (n_par, n_const) = crate::kernels::curve_widths(n, v, k);
    for i in 0..n {
        let (v, k) = (&v[i * n_par..(i + 1) * n_par], &k[i * n_const..(i + 1) * n_const]);
        let d = spline_dim(n_par, n_const);
        let j = &mut j[d * n_par * i..d * n_par * (i + 1)];
        j.fill(0.0);
        let Some((m, _)) = spline_shape(n_par, n_const, k) else { j.fill(f64::NAN); continue };
        let (first, rb) = spline_basis(m, k, v[0]);
        for t in 0..d {
            let row = &mut j[t * n_par..(t + 1) * n_par];
            for (a, w) in rb.iter().enumerate() {
                row[0] -= w[1] * v[1 + d * (first + a) + t];
                row[1 + d * (first + a) + t] = -w[0];
            }
            row[1 + d * m + t] = 1.0;
        }
    }
}

/// **A spline over jets as `N/W`**, both cubic on the span: the weighted control points and the
/// weights over the basis of a spline of weights one, whose three derivatives are all it has, so
/// each is exact to every order a jet carries — where a rational basis has orders past its third.
/// `N` and `N′` by coordinate, the first `d` of three, and `W` and `W′`.
fn weighted_jets((m, d): (usize, usize), v: &[Jet], k: &[f64]) -> ([[Jet; 3]; 2], [Jet; 2]) {
    let u0 = v[0].0[0];
    let (knots, weights) = k.split_at(m + crate::curve::DEGREE + 1);
    let (first, rb) = spline_basis(m, &[knots, &vec![1.0; m]].concat(), u0);
    let du = v[0] - Jet::constant(u0);
    let zero = Jet::constant(0.0);
    let (mut on, mut over) = ([[zero; 3]; 2], [zero; 2]);
    for (a, b) in rb.iter().enumerate() {
        let b = b.map(|x| x * weights[first + a]);
        let basis = [
            ((Jet::constant(b[3] / 6.0) * du + Jet::constant(b[2] / 2.0)) * du
                + Jet::constant(b[1])) * du + Jet::constant(b[0]),
            (Jet::constant(b[3] / 2.0) * du + Jet::constant(b[2])) * du + Jet::constant(b[1]),
        ];
        for (order, basis) in basis.into_iter().enumerate() {
            over[order] = over[order] + basis;
            for (t, on) in on[order].iter_mut().enumerate().take(d) {
                *on = *on + basis * v[1 + d * (first + a) + t];
            }
        }
    }
    (on, over)
}

/// The spline row over jets: each basis function the cubic `Σ B⁽ᵏ⁾(u₀)/k!·(u − u₀)ᵏ` of the
/// jet's offset, all the orders a polynomial span has; a weighted one by `weighted_jets`.
fn spline_jets(v: &[Jet], k: &[f64], r: &mut [Jet]) -> Option<()> {
    let (m, d) = spline_shape(v.len(), k.len(), k)?;
    if k[m + crate::curve::DEGREE + 1..].iter().any(|&w| w != 1.0) {
        let (on, over) = weighted_jets((m, d), v, k);
        for (t, out) in r.iter_mut().enumerate().take(d) {
            *out = v[1 + d * m + t] - on[0][t] / over[0];
        }
        return Some(());
    }
    let u0 = v[0].0[0];
    let (first, rb) = spline_basis(m, k, u0);
    let du = v[0] - Jet::constant(u0);
    for (t, out) in r.iter_mut().enumerate().take(d) {
        let mut acc = v[1 + d * m + t];
        for (a, w) in rb.iter().enumerate() {
            let basis = ((Jet::constant(w[3] / 6.0) * du + Jet::constant(w[2] / 2.0)) * du
                + Jet::constant(w[1])) * du + Jet::constant(w[0]);
            acc = acc - basis * v[1 + d * (first + a) + t];
        }
        *out = acc;
    }
    Some(())
}

/// A spline tangent's control points' count, or `None` where its columns and constants describe
/// none.
pub(crate) fn spline_rate_shape(n_par: usize, n_const: usize, k: &[f64]) -> Option<usize> {
    let (n, d) = spline_shape(n_par.checked_sub(2)?, n_const, k)?;
    (d == 2).then_some(n)
}

fn spline_rate_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = crate::kernels::curve_widths(n, v, k);
    for i in 0..n {
        let (v, k) = (&v[i * n_par..(i + 1) * n_par], &k[i * n_const..(i + 1) * n_const]);
        r[i] = spline_rate(v, k, None).unwrap_or(f64::NAN);
    }
}

fn spline_rate_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (n_par, n_const) = crate::kernels::curve_widths(n, v, k);
    for i in 0..n {
        let (v, k) = (&v[i * n_par..(i + 1) * n_par], &k[i * n_const..(i + 1) * n_const]);
        let j = &mut j[n_par * i..n_par * (i + 1)];
        j.fill(0.0);
        if spline_rate(v, k, Some(&mut *j)).is_none() {
            j.fill(f64::NAN);
        }
    }
}

/// The rate across the line, and its gradient into `j` where asked (zero as it is given).
fn spline_rate(v: &[f64], k: &[f64], j: Option<&mut [f64]>) -> Option<f64> {
    let m = spline_rate_shape(v.len(), k.len(), k)?;
    let (first, rb) = spline_basis(m, k, v[0]);
    // the curve's derivative of an order in its parameter there
    let rate = |order: usize| -> [f64; 2] {
        std::array::from_fn(|t| rb.iter().enumerate()
            .map(|(a, w)| w[order] * v[1 + 2 * (first + a) + t]).sum())
    };
    let ends = 1 + 2 * m;
    let l = [v[ends + 2] - v[ends], v[ends + 3] - v[ends + 1]];
    let len = l[0].dhypot(l[1]);
    let d = rate(1);
    let r = (d[0] * l[1] - d[1] * l[0]) / len;
    if let Some(j) = j {
        let dd = rate(2);
        j[0] = (dd[0] * l[1] - dd[1] * l[0]) / len;
        for (a, w) in rb.iter().enumerate() {
            let at = 1 + 2 * (first + a);
            j[at] = w[1] * l[1] / len;
            j[at + 1] = -w[1] * l[0] / len;
        }
        let by = [-d[1] / len - r * l[0] / (len * len), d[0] / len - r * l[1] / (len * len)];
        for t in 0..2 {
            j[ends + t] = -by[t];
            j[ends + 2 + t] = by[t];
        }
    }
    Some(r)
}

/// The same over jets: the rate of `N/W` is `(N′W − NW′)/W²` (`weighted_jets`).
fn spline_rate_jets(v: &[Jet], k: &[f64], r: &mut [Jet]) -> Option<()> {
    let m = spline_rate_shape(v.len(), k.len(), k)?;
    let (on, over) = weighted_jets((m, 2), v, k);
    let d: [Jet; 2] = std::array::from_fn(|t| {
        (on[1][t] * over[0] - on[0][t] * over[1]) / (over[0] * over[0])
    });
    let ends = 1 + 2 * m;
    let l = [v[ends + 2] - v[ends], v[ends + 3] - v[ends + 1]];
    r[0] = (d[0] * l[1] - d[1] * l[0]) / (l[0] * l[0] + l[1] * l[1]).sqrt();
    Some(())
}

/* -- a curve drawn in a plane, read in space (#376) --------------------------------------- */

/// What a point on a drawn curve's constants open with: the body's code and the plane's basis.
const CURVE_LEAD: usize = 1 + crate::kernels::EXTRUSION_FRAME;

/// The contact kernel on a drawn curve's definition a row's widths and constants name, and how
/// many columns the curve reads: `None` where they describe none.
fn curve_inner(n_par: usize, k: &[f64]) -> Option<(Kernel, usize)> {
    use crate::kernels::{curve_kernel, point_on_body_kernel, ENVELOPE, EXTREMAL, FORMULA, TRACE};
    let n_theta = n_par.checked_sub(4)?;
    let n_const = k.len().checked_sub(CURVE_LEAD)?;
    if n_const < 2 || !k[..CURVE_LEAD].iter().all(|x| x.is_finite()) {
        return None;
    }
    let inner = match k[0] {
        b if b == FORMULA as f64 => curve_kernel(n_theta, n_const),
        b if [TRACE, ENVELOPE, EXTREMAL].iter().any(|&c| b == c as f64) => {
            point_on_body_kernel(n_theta, n_const, k[0] as u8)
        }
        _ => return None,
    };
    Some((inner, n_theta))
}

/// The drawn curve's contact at `[0, 0, t, θ…]`: `−C(t)` and, where asked, its Jacobian (two rows
/// over `[px, py, t, θ…]`).
fn curve_at(v: &[f64], k: &[f64], jac: bool) -> Option<([f64; 2], Vec<f64>)> {
    let (inner, n_theta) = curve_inner(v.len(), k)?;
    let mut w = vec![0.0; 3 + n_theta];
    w[2..].copy_from_slice(&v[..1 + n_theta]);
    let kc = &k[CURVE_LEAD..];
    let mut r = [0.0; 2];
    (inner.res)(1, &w, kc, &mut r);
    let mut j = Vec::new();
    if jac {
        j.resize(2 * inner.n_par, 0.0);
        inner.jac_into(&w, kc, &mut j);
    }
    Some((r, j))
}

fn curve_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let (n_par, n_const) = crate::kernels::curve_widths(n, v, k);
    for i in 0..n {
        let (v, k, r) = (&v[i * n_par..(i + 1) * n_par], &k[i * n_const..(i + 1) * n_const],
                         &mut r[3 * i..3 * i + 3]);
        let Some((m, _)) = curve_at(v, k, false) else { r.fill(f64::NAN); continue };
        let (u, w, o) = (&k[1..4], &k[4..7], &k[7..10]);
        let x = &v[n_par - 3..];
        // `m` is `−C`: the point less where the curve stands in its plane
        for t in 0..3 {
            r[t] = x[t] - o[t] + m[0] * u[t] + m[1] * w[t];
        }
    }
}

fn curve_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let (n_par, n_const) = crate::kernels::curve_widths(n, v, k);
    for i in 0..n {
        let (v, k) = (&v[i * n_par..(i + 1) * n_par], &k[i * n_const..(i + 1) * n_const]);
        let j = &mut j[3 * n_par * i..3 * n_par * (i + 1)];
        j.fill(0.0);
        let Some((_, jm)) = curve_at(v, k, true) else { j.fill(f64::NAN); continue };
        let (u, w) = (&k[1..4], &k[4..7]);
        // the contact's columns are ours less the point, past its own two
        let row1 = n_par - 1;
        for t in 0..3 {
            let row = &mut j[t * n_par..(t + 1) * n_par];
            for c in 0..n_par - 3 {
                row[c] = jm[2 + c] * u[t] + jm[row1 + 2 + c] * w[t];
            }
            row[n_par - 3 + t] = 1.0;
        }
    }
}

/// A row with no Taylor form over jets to the first order: its residual at the jets' values, and
/// its Jacobian along their first order; every higher order NaN, so nothing that reads one can
/// take it for a number.  All a marched body's home reads of a point on a curve (#376).
fn first_order(kn: &Kernel, v: &[Jet], k: &[f64], out: &mut [Jet]) -> bool {
    let x: Vec<f64> = v.iter().map(|j| j.0[0]).collect();
    let (mut r, mut j) = (vec![0.0; kn.n_res], vec![0.0; kn.n_res * kn.n_par]);
    (kn.res)(1, &x, k, &mut r);
    kn.jac_into(&x, k, &mut j);
    for (t, o) in out.iter_mut().enumerate() {
        let d: f64 = (0..kn.n_par).map(|c| j[t * kn.n_par + c] * v[c].0[1]).sum();
        let mut a = [f64::NAN; taylor::ORDER];
        a[0] = r[t];
        a[1] = d;
        *o = Jet(a);
    }
    out.iter().all(|o| o.0[0].is_finite() && o.0[1].is_finite())
}

/// A compiled body, held only as its encoding — what rides in a contact's constants.  The
/// variable table its rows index is `[formals, θ, values] ++ q ++ w`.
#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    pub flat: Vec<f64>,
}

impl Body {
    /// Whether it is a surface marched out from its start, a line of samples at a time (`lines`).
    pub fn marched(&self) -> bool {
        self.flat.first() != Some(&HUNG) && self.flat.get(PIECES_AT).is_some_and(|n| *n != 0.0)
    }
}

const HEADER: usize = 17;
/// Where the encoding holds the pieces a marched body is sampled on: negated where they do not
/// hold its march (`lines::settle`), whose surface is then not read (#379).
pub(crate) const PIECES_AT: usize = 15;
/// Whether the encoding ends with a pose, its `q` at the home (#398 F, `Body::posed`).
const POSED_AT: usize = 16;

/// What heads the encoding of a free curve in space, where any other body's formals are counted.
const HUNG: f64 = -1.0;

/// How many formals an encoding runs over, and how many columns it has past the place.
fn widths(flat: &[f64]) -> Option<(usize, usize)> {
    if flat.first() == Some(&HUNG) {
        return Some((1, crate::extremal::space::OUTER));
    }
    view(flat).map(|v| (v.nf, v.n_theta))
}

/// What a body that states a rate adds (#339 D2, D4): the rows that read a rate, those that hold
/// at its home alone (`initially { … }`), the interval its curve runs over, which its march
/// reaches, and over two formals the sampled formal's interval, what a rate along each is per
/// (`lines::Body::per`) and the pieces it is sampled on.  Empty for every other body.
#[derive(Clone, Debug, Default)]
pub struct Rates {
    pub rows: Vec<Row>,
    pub init: Vec<Row>,
    pub domain: [f64; 2],
    pub second: [f64; 2],
    pub per: [f64; 2],
    pub pieces: usize,
}

impl Body {
    /// Validate and encode.  An `Err` is a diagnostic for the body, not a panic.  `rates` is what
    /// a body that states a rate adds (#339 D2).
    #[allow(clippy::too_many_arguments)]
    pub fn new(n_formals: usize, n_outer: usize, n_theta: usize, n_q: usize, traced: usize,
               w: Vec<crate::tape::Tape>, seeds: Vec<crate::tape::Tape>, rows: Vec<Row>,
               rates: Rates) -> Result<Body, String> {
        let stated = !rates.rows.is_empty();
        if !stated && !rates.init.is_empty() {
            return Err("`initially { … }` says what holds at a home, and only a body that \
                states a rate has one: its rates are integrated from it".into());
        }
        // a point on a curve the drawing has is Cauchy data (#376): read at a marched body's home
        // to the first order, and nowhere else — a spline over points in space aside, which is a
        // body of its own (#363 S3)
        let misplaced = |r: &Row| match r.kind {
            RowKind::Spline => stated,
            k => k.drawn(),
        };
        let marched = stated && n_formals == 2;
        if rows.iter().chain(&rates.rows).any(misplaced)
            || (!marched && rates.init.iter().any(|r| r.kind.drawn())) {
            return Err("a point on a curve the drawing has, `p coincident(t == u) k`, is Cauchy \
                data: it is read in `initially { … }` of a body marched over two formals".into());
        }
        if !(1..=MAX_FORMALS).contains(&n_formals) || n_formals + n_theta > n_outer {
            return Err("a traced body runs over one formal or two".into());
        }
        if n_q == 0 || n_q > MAX_Q {
            return Err(format!("a traced body in space places between 1 and {MAX_Q} numbers"));
        }
        if rows.len() > MAX_ROWS || w.len() > MAX_W {
            return Err(format!("a traced body may state at most {MAX_ROWS} relations and \
                                {MAX_W} expressions"));
        }
        if seeds.len() != n_q || traced + 3 > n_q {
            return Err("traced body shape mismatch".into());
        }
        let mut n_res = 0;
        for r in &rows {
            let kn = r.kind.kernel(r.cols.len(), r.consts.len()).ok_or("no such kernel")?;
            if let RowKind::Kernel(k) = r.kind {
                if !taylor::has_form(k) {
                    return Err(format!("a body traced in space reads its rows' derivatives \
                                        exactly, and `{}` has no Taylor form", KERNELS[k].name));
                }
            }
            n_res += kn.n_res;
        }
        if !stated && n_res != n_q {
            return Err(format!("a traced body must determine its points: {n_q} unknowns against \
                                {n_res} equations"));
        }
        let per = if stated { rates.per } else { [1.0; 2] };
        let mut f = vec![n_formals as f64, n_outer as f64, n_theta as f64, n_q as f64,
                         w.len() as f64, rows.len() as f64, traced as f64,
                         rates.rows.len() as f64, rates.init.len() as f64,
                         rates.domain[0], rates.domain[1], rates.second[0], rates.second[1],
                         per[0], per[1], rates.pieces as f64, 0.0];
        for t in &w {
            f.push(t.flat.len() as f64);
            f.extend_from_slice(&t.flat);
        }
        for r in rows.iter().chain(&rates.rows).chain(&rates.init) {
            f.push(r.kind.code());
            f.push(r.cols.len() as f64);
            f.push(r.consts.len() as f64);
            f.extend(r.cols.iter().map(|&c| c as f64));
            f.extend_from_slice(&r.consts);
        }
        for t in &seeds {
            f.push(t.flat.len() as f64);
            f.extend_from_slice(&t.flat);
        }
        // every row's shape and column is checked once, as any encoding is read
        let v = view(&f).ok_or("traced body shape mismatch")?;
        match (stated, n_formals) {
            (true, 1) => v.rate_body().check()?,
            (true, _) => {
                v.lines_body().plan()?;
            }
            _ => {}
        }
        Ok(Body { flat: f })
    }

    /// **A free curve in space** (#138): its energy's Lagrangian, `None` until one is stated, read
    /// by `extremal::space` over its ends' lifts and its length.
    pub fn hung(lag: Option<&crate::extremal::Lagrangian>) -> Body {
        let mut flat = vec![HUNG];
        if let Some(l) = lag {
            l.write(&mut flat);
        }
        Body { flat }
    }

    /// **The body read from a pose** (#398 F): its encoding ends with its `q` at the home, a zero
    /// each until the drawing gives them (`consts_of`), and it is solved from there and marched to
    /// a place, never from its seeds: where the drawing stands is what picks the branch.
    pub fn posed(mut self) -> Body {
        let n_q = view(&self.flat).map_or(0, |v| v.n_q);
        if n_q > 0 {
            self.flat[POSED_AT] = 1.0;
            self.flat.extend(std::iter::repeat(0.0).take(n_q));
        }
        self
    }

    /// Whether the body is a free curve's in space.
    pub fn is_hung(&self) -> bool {
        self.flat.first() == Some(&HUNG)
    }

    /// Whether the body states a rate (#339 D2).
    pub fn states_rate(&self) -> bool {
        view(&self.flat).is_some_and(|v| !v.rates.is_empty())
    }

    /// How many formals it runs over.
    pub fn n_formals(&self) -> usize {
        widths(&self.flat).map_or(0, |w| w.0)
    }

    /// How many coordinates of geometry it is written over (its columns past the place).
    pub fn n_theta(&self) -> usize {
        widths(&self.flat).map_or(0, |w| w.1)
    }
}

/// A row as the encoding is read back: its kernel, what it states, its columns and constants.
type Decoded<'a> = (Kernel, RowKind, Vec<usize>, &'a [f64]);

/// The encoding, decoded to borrowed slices, every length and column checked on the way in.
struct View<'a> {
    nf: usize,
    n_outer: usize,
    n_theta: usize,
    n_q: usize,
    traced: usize,
    w: Vec<&'a [f64]>,
    rows: Vec<Decoded<'a>>,
    seeds: Vec<&'a [f64]>,
    /// A body that states a rate (#339 D2, D4): its rate rows, its home's, its intervals, what a
    /// rate along each formal is per and the pieces the second is sampled on.
    rates: Vec<Decoded<'a>>,
    init: Vec<Decoded<'a>>,
    domain: [f64; 2],
    second: [f64; 2],
    per: [f64; 2],
    pieces: usize,
    /// Whether those pieces hold its march (`PIECES_AT`).
    held: bool,
    /// Its `q` at the home, where the drawing gives them (`Body::posed`).
    pose: Option<&'a [f64]>,
}

/// Rows as an integrator reads them: a static kernel's, a point a motion carries (#377), a
/// placed number (#378), or a point on a curve the drawing has, which a marched body's home reads
/// (#376).
fn rate_rows<'a>(rs: &[Decoded<'a>]) -> Vec<crate::rates::Row<'a>> {
    rs.iter().map(|(_, kind, cols, consts)| crate::rates::Row {
        kind: *kind,
        cols: cols.clone(),
        consts,
    }).collect()
}

impl<'a> View<'a> {
    /// The body over two formals as the method of lines reads it (`lines.rs`, #339 D4).
    fn lines_body(&self) -> crate::lines::Body<'a> {
        crate::lines::Body {
            n_outer: self.n_outer,
            n_theta: self.n_theta,
            n_q: self.n_q,
            traced: self.traced,
            w: self.w.clone(),
            seeds: self.seeds.clone(),
            alg: rate_rows(&self.rows),
            rate: rate_rows(&self.rates),
            init: rate_rows(&self.init),
            domain: [self.domain, self.second],
            per: self.per,
            pieces: self.pieces,
        }
    }

    /// The body as the integrator reads it (`rates.rs`): over one formal, in space.
    fn rate_body(&self) -> crate::rates::Body<'a> {
        crate::rates::Body {
            n_outer: self.n_outer,
            n_theta: self.n_theta,
            n_q: self.n_q,
            pose: false,
            traced: self.traced,
            dim: 3,
            w: self.w.clone(),
            seeds: self.seeds.clone(),
            alg: rate_rows(&self.rows),
            rate: rate_rows(&self.rates),
            init: rate_rows(&self.init),
        }
    }
}

fn view(flat: &[f64]) -> Option<View<'_>> {
    let g = |i: usize| flat.get(i).copied()
        .filter(|v| v.is_finite() && *v >= 0.0 && v.fract() == 0.0).map(|v| v as usize);
    let (nf, n_outer, n_theta, n_q, n_w, n_rows, traced) =
        (g(0)?, g(1)?, g(2)?, g(3)?, g(4)?, g(5)?, g(6)?);
    let (n_rates, n_init) = (g(7)?, g(8)?);
    let domain = [*flat.get(9)?, *flat.get(10)?];
    let second = [*flat.get(11)?, *flat.get(12)?];
    let per = [*flat.get(13)?, *flat.get(14)?];
    let count = flat.get(PIECES_AT).copied().filter(|v| v.is_finite() && v.fract() == 0.0)?;
    let (pieces, held) = (count.abs() as usize, count >= 0.0);
    if !(1..=MAX_FORMALS).contains(&nf) || n_q > MAX_Q || n_w > MAX_W || n_rows > MAX_ROWS
        || n_rates > MAX_ROWS || n_init > MAX_ROWS
        || traced + 3 > n_q || nf + n_theta > n_outer || n_outer > 4096 {
        return None;
    }
    // a body that states a rate has its rates as columns past `w` (#339 D2), over two formals
    // the rates along the second past those (D4)
    let width = n_outer + n_q + n_w + if n_rates > 0 { n_q * nf } else { 0 };
    let mut at = HEADER;
    let take = |n: usize, at: &mut usize| -> Option<&[f64]> {
        let s = flat.get(*at..*at + n)?;
        *at += n;
        Some(s)
    };
    let mut w = Vec::with_capacity(n_w);
    for _ in 0..n_w {
        let n = g(at)?;
        at += 1;
        w.push(take(n, &mut at)?);
    }
    let mut all = Vec::with_capacity(n_rows + n_rates + n_init);
    for _ in 0..n_rows + n_rates + n_init {
        let kind = match flat.get(at).copied()? {
            -1.0 => RowKind::Carried,
            -2.0 => RowKind::Spline,
            -3.0 => RowKind::Number,
            -4.0 => RowKind::Curve,
            -5.0 => RowKind::Traced,
            -6.0 => RowKind::SplineRate,
            _ => RowKind::Kernel(g(at)?),
        };
        let (n_cols, n_consts) = (g(at + 1)?, g(at + 2)?);
        at += 3;
        let cols: Vec<usize> = take(n_cols, &mut at)?.iter().map(|&c| c as usize).collect();
        if cols.iter().any(|&c| c >= width) {
            return None;
        }
        let consts = take(n_consts, &mut at)?;
        let kn = kind.kernel(n_cols, n_consts)?;
        match kind {
            RowKind::Kernel(_) => {
                if kn.n_par != n_cols || kn.n_const != n_consts {
                    return None;
                }
            }
            RowKind::Carried => {
                let (steps, _) = held::read_motion(consts)?;
                if n_cols != 7 + held::steps_width(&steps) {
                    return None;
                }
            }
            RowKind::Spline => {
                // over points in space, or in a view the drawing's own rows are read in (#1576)
                spline_shape(n_cols, n_consts, consts)?;
            }
            RowKind::SplineRate => {
                spline_rate_shape(n_cols, n_consts, consts)?;
            }
            RowKind::Number => {
                if !number_shape(n_cols, consts) {
                    return None;
                }
            }
            RowKind::Curve => {
                curve_inner(n_cols, consts)?;
            }
            RowKind::Traced => {
                let (_, _, inner) = parts(consts)?;
                let (nf, n_theta) = widths(inner)?;
                if nf != 1 || n_cols != Contact::Point.lead() + PLACE + n_theta {
                    return None;
                }
            }
        }
        all.push((kn, kind, cols, consts));
    }
    let init = all.split_off(n_rows + n_rates);
    let rates = all.split_off(n_rows);
    let rows = all;
    let mut seeds = Vec::with_capacity(n_q);
    for _ in 0..n_q {
        let n = g(at)?;
        at += 1;
        seeds.push(take(n, &mut at)?);
    }
    let pose = match *flat.get(POSED_AT)? {
        1.0 => Some(take(n_q, &mut at)?),
        _ => None,
    };
    if rates.is_empty() && rows.iter().map(|r| r.0.n_res).sum::<usize>() != n_q {
        return None;
    }
    Some(View { nf, n_outer, n_theta, n_q, traced, w, rows, seeds, rates, init, domain, second,
                per, pieces, held, pose })
}

/* -- a number the body places ------------------------------------------------------------- */

/// The most columns a placed number's row reads, the number first.
pub const NUMBER_COLS: usize = 16;

/// A placed number's kernel at its widths: `v − f(x…)`, one row.
pub(crate) fn number_kernel(n_par: usize, n_const: usize) -> Kernel {
    Kernel { name: "placed_number", n_res: 1, n_par, n_const, degree: 1, res: number_res,
             jac: number_jac, const_jac: None, form: None }
}

/// Whether a placed number's columns and constants describe one: the number and what its tape
/// reads, within `NUMBER_COLS`, the tape whole instructions reading no variable past its columns.
pub(crate) fn number_shape(n_par: usize, k: &[f64]) -> bool {
    (1..=NUMBER_COLS).contains(&n_par) && !k.is_empty()
        && crate::tape::reads_within(k, n_par - 1)
}

fn number_res(_: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    r[0] = v[0] - crate::tape::eval_num::<f64>(k, &v[1..]).unwrap_or(f64::NAN);
}

fn number_jac(_: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let x: [Dual<NUMBER_COLS>; NUMBER_COLS] =
        std::array::from_fn(|i| Dual::var(v.get(i + 1).copied().unwrap_or(0.0), i));
    let f = crate::tape::eval_num::<Dual<NUMBER_COLS>>(k, &x[..v.len() - 1]);
    j[0] = 1.0;
    for (i, j) in j[1..v.len()].iter_mut().enumerate() {
        *j = f.map_or(f64::NAN, |f| -f.g[i]);
    }
}

/// A placed number's row over jets: exact to the third order, as every tape over jets is
/// (`tape::eval_num`).
pub(crate) fn number_jets(v: &[Jet], k: &[f64], r: &mut [Jet]) -> Option<()> {
    r[0] = v[0] - crate::tape::eval_num::<Jet>(k, &v[1..])?;
    Some(())
}

/* -- solving the body at a place ---------------------------------------------------------- */

/// The body solved at one place: the variable table there and the factorised `∂r/∂q`.
#[derive(Clone)]
struct Solved {
    z: Vec<f64>,
    lu: Vec<f64>,
    piv: Vec<usize>,
}

impl View<'_> {
    /// The derived values over the outer variables.
    fn derived(&self, outer: &[f64]) -> Option<Vec<f64>> {
        self.w.iter().map(|t| crate::tape::eval_num::<f64>(t, outer)).collect()
    }

    /// The rows that hold a point on a spline: the variable its place on the spline is, and the
    /// spline's knots.
    fn spline_rows(&self) -> impl Iterator<Item = (usize, &[f64])> {
        self.rows.iter().filter(|(_, kind, ..)| *kind == RowKind::Spline).filter_map(|(_, _, cols, k)| {
            let (n, _) = spline_shape(cols.len(), k.len(), k)?;
            Some((cols[0], &k[..n + crate::curve::DEGREE + 1]))
        })
    }

    /// The body's residuals over the whole variable table `z`, into `r`.
    fn residual(&self, z: &[f64], r: &mut Vec<f64>) {
        r.resize(self.n_q, 0.0);
        let mut at = 0;
        for (kn, _, cols, consts) in &self.rows {
            let x: Vec<f64> = cols.iter().map(|&c| z[c]).collect();
            (kn.res)(1, &x, consts, &mut r[at..at + kn.n_res]);
            at += kn.n_res;
        }
    }

    /// `∂r/∂q`, row-major `n_q × n_q`.
    fn jacobian(&self, z: &[f64]) -> Vec<f64> {
        let n = self.n_q;
        let mut j = vec![0.0; n * n];
        let mut row = 0;
        for (kn, _, cols, consts) in &self.rows {
            let x: Vec<f64> = cols.iter().map(|&c| z[c]).collect();
            let mut jr = vec![0.0; kn.n_res * kn.n_par];
            kn.jac_into(&x, consts, &mut jr);
            for t in 0..kn.n_res {
                for (c, &col) in cols.iter().enumerate() {
                    if (self.n_outer..self.n_outer + n).contains(&col) {
                        j[(row + t) * n + col - self.n_outer] += jr[t * kn.n_par + c];
                    }
                }
            }
            row += kn.n_res;
        }
        j
    }

    /// The seeds' places at the outer variables.
    fn seeded(&self, outer: &[f64]) -> Option<Vec<f64>> {
        self.seeds.iter().map(|t| crate::tape::eval_num::<f64>(t, outer)).collect()
    }

    /// Damped Newton on `q` at `outer`, from `q`.  The root, or `None`.
    fn newton(&self, outer: &[f64], q: &[f64]) -> Option<Solved> {
        let w = self.derived(outer)?;
        let mut z: Vec<f64> = outer.iter().chain(q).chain(&w).copied().collect();
        let scale = z.iter().fold(1.0f64, |a, x| a.max(x.abs()));
        let tol = 1e-12 * scale;
        let mut r = Vec::with_capacity(self.n_q);
        self.residual(&z, &mut r);
        let norm = |r: &[f64]| r.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        let mut now = norm(&r);
        for _ in 0..NEWTON_MAX {
            if !now.is_finite() {
                return None;
            }
            let mut lu = self.jacobian(&z);
            let mut piv = Vec::new();
            let regular = crate::linalg::lu_factor(self.n_q, &mut lu, &mut piv);
            if now <= tol {
                return regular.then_some(Solved { z, lu, piv });
            }
            if !regular {
                return None;
            }
            let mut step: Vec<f64> = r.iter().map(|x| -x).collect();
            crate::linalg::lu_apply(self.n_q, &lu, &piv, &mut step);
            let mut lambda = 1.0;
            let at = self.n_outer;
            loop {
                let mut trial = z.clone();
                for (k, s) in step.iter().enumerate() {
                    trial[at + k] += lambda * s;
                }
                self.residual(&trial, &mut r);
                let next = norm(&r);
                if next.is_finite() && (next < now || lambda < 1e-4) {
                    z = trial;
                    now = next;
                    break;
                }
                lambda *= 0.5;
                if lambda < 1e-6 {
                    return None;
                }
            }
        }
        None
    }

    /// The body at `outer`: from its seeds there, else marched from `home` (the formals' anchor,
    /// the rest of the outer variables as asked) in steps, each from the last.
    fn solve(&self, outer: &[f64], home: &[f64]) -> Option<Solved> {
        if let Some(pose) = self.pose {
            return self.carried(outer, &home[..self.nf], pose).ok();
        }
        if let Some(s) = self.seeded(outer).and_then(|q| self.newton(outer, &q)) {
            return Some(s);
        }
        let mut at = outer.to_vec();
        at[..self.nf].copy_from_slice(&home[..self.nf]);
        let mut s = self.seeded(&at).and_then(|q| self.newton(&at, &q))?;
        for k in 1..=MARCH {
            let f = k as f64 / MARCH as f64;
            for i in 0..self.nf {
                at[i] = home[i] + f * (outer[i] - home[i]);
            }
            let q = s.z[self.n_outer..self.n_outer + self.n_q].to_vec();
            s = self.newton(&at, &q)?;
        }
        Some(s)
    }

    /// A posed body at `outer`, carried there from `pose` at `home`: a step along
    /// the tangent and corrected, taken where the correction is one of the same branch's
    /// (`newton::continues`) and the body keeps its orientation, and halved where not.  An `Err`
    /// where the branch does not reach: how much of the way it came, and the body there — none
    /// where it is not had at `home`.
    fn carried(&self, outer: &[f64], home: &[f64], pose: &[f64])
        -> Result<Solved, Option<(f64, Solved)>> {
        let q0 = self.n_outer;
        let mut at = outer.to_vec();
        at[..self.nf].copy_from_slice(home);
        let mut s = self.newton(&at, pose).ok_or(None)?;
        // straight from the home to the place: over one formal along it, over two across both
        let mut whole_way = vec![0.0; q0];
        for (d, (to, from)) in whole_way.iter_mut().zip(outer.iter().zip(home)) {
            *d = to - from;
        }
        let whole = 1.0 / MARCH as f64;
        let (mut done, mut step) = (0.0, whole);
        let sense = |s: &Solved| crate::newton::orientation(self.n_q, &s.lu, &s.piv);
        while done < 1.0 && outer[..self.nf] != *home {
            let next = if done + step > 1.0 - 1e-9 { 1.0 } else { done + step };
            let far = next - done;
            let Some(path) = self.path(&s, &whole_way, 1) else { return Err(Some((done, s))) };
            let ahead: Vec<f64> = path.iter().map(|j| j.0[1] * far).collect();
            let guess: Vec<f64> =
                s.z[q0..q0 + self.n_q].iter().zip(&ahead).map(|(q, d)| q + d).collect();
            for a in 0..self.nf {
                at[a] = if next == 1.0 { outer[a] } else { home[a] + next * whole_way[a] };
            }
            let length = |d: &mut dyn Iterator<Item = f64>| d.map(|x| x * x).sum::<f64>().sqrt();
            let scale = guess.iter().fold(1.0f64, |a, x| a.max(x.abs()));
            let found = self.newton(&at, &guess).filter(|r| {
                let off = length(&mut r.z[q0..].iter().zip(&guess).map(|(a, b)| a - b));
                sense(r) == sense(&s)
                    && crate::newton::continues(off, length(&mut ahead.iter().copied()), scale)
            });
            match found {
                Some(r) => {
                    s = r;
                    done = next;
                    step = (2.0 * step).min(whole);
                }
                None if step < whole * crate::newton::SHORTEST => {
                    return Err(Some((done, s)));
                }
                None => step *= 0.5,
            }
        }
        Ok(s)
    }

    /// The traced point's Taylor series along `dir` (one entry per outer variable), to `order`:
    /// `order + 1` coefficients of each coordinate.  `None` where a row or a tape cannot be read
    /// over jets.
    fn series(&self, s: &Solved, dir: &[f64], order: usize) -> Option<[Jet; 3]> {
        let (q, t) = (self.path(s, dir, order)?, self.traced);
        Some([q[t], q[t + 1], q[t + 2]])
    }

    /// Every number the body places as a series along `dir`, as `series` reads the traced point.
    fn path(&self, s: &Solved, dir: &[f64], order: usize) -> Option<Vec<Jet>> {
        let (no, nq) = (self.n_outer, self.n_q);
        let outer: Vec<Jet> = (0..no).map(|i| Jet::from(&[s.z[i], dir[i]])).collect();
        let w: Vec<Jet> = self.w.iter().map(|t| crate::tape::eval_num::<Jet>(t, &outer))
            .collect::<Option<_>>()?;
        let mut q: Vec<Jet> = (0..nq).map(|i| Jet::constant(s.z[no + i])).collect();
        let mut jrow = Vec::new();
        // the tapes over jets are exact to the third order (`tape::eval_num`)
        for k in 1..=order.min(taylor::ORDER - 2) {
            let z: Vec<Jet> = outer.iter().chain(&q).chain(&w).copied().collect();
            let mut rk = Vec::with_capacity(nq);
            for (kn, kind, cols, consts) in &self.rows {
                let v: Vec<Jet> = cols.iter().map(|&c| z[c]).collect();
                let mut r = vec![Jet::default(); kn.n_res];
                if !kind.jets(&v, consts, &mut r, &mut jrow) {
                    return None;
                }
                rk.extend(r.iter().map(|j| -j.0[k]));
            }
            crate::linalg::lu_apply(nq, &s.lu, &s.piv, &mut rk);
            for (i, x) in rk.into_iter().enumerate() {
                q[i].0[k] = x;
            }
        }
        Some(q)
    }
}

/* -- the frame a contact reads ------------------------------------------------------------- */

/// The traced point and its derivatives in the formals, at a place: `x`, `d[a] = ∂x/∂a` and
/// `dd[a][b] = ∂²x/∂a∂b` (zero past the body's formals, and where not asked for).
#[derive(Clone, Copy, Debug)]
pub struct Frame<T> {
    pub x: [T; 3],
    pub d: [[T; 3]; MAX_FORMALS],
    pub dd: [[[T; 3]; MAX_FORMALS]; MAX_FORMALS],
}

/// How much of the frame to read.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Need {
    /// The point.
    Point,
    /// And its first derivatives.
    Tangent,
    /// And its second.
    Curvature,
}

/// A frame read exactly, and — where asked — its Jacobian in the body's columns: the place (two)
/// then `θ`, each a `[f64; 3]` per entry, so `grad[c]` is the derivative along column `c`.
pub struct Read {
    pub frame: Frame<f64>,
    /// `x`, then `d[a]`, then `dd[a][b]` (in the frame's order), each against every column.
    grad: Option<Vec<[[f64; 3]; SLOTS]>>,
}

/// A frame's entries: `x`, `d[a]`, `dd[a][b]`.
const SLOTS: usize = 1 + MAX_FORMALS + MAX_FORMALS * MAX_FORMALS;

/// One coordinate set's `k`-th derivative from a series: the coefficient times `k!`.
fn nth(s: &[Jet; 3], k: usize) -> [f64; 3] {
    s.map(|j| j.nth(k))
}

/// A memo of series along directions, keyed by the direction's coefficients — a frame reads many
/// directions more than once.
struct Series<'a, 'b> {
    v: &'a View<'b>,
    s: &'a Solved,
    order: usize,
    memo: Vec<(Vec<f64>, [Jet; 3])>,
}

impl Series<'_, '_> {
    fn along(&mut self, dir: Vec<f64>) -> Option<[Jet; 3]> {
        if let Some((_, j)) = self.memo.iter().find(|(d, _)| *d == dir) {
            return Some(*j);
        }
        let j = self.v.series(self.s, &dir, self.order)?;
        self.memo.push((dir, j));
        Some(j)
    }

    /// The unit direction of outer variable `i`, and sums of them.
    fn dir(&self, terms: &[usize]) -> Vec<f64> {
        let mut d = vec![0.0; self.v.n_outer];
        for &i in terms {
            d[i] += 1.0;
        }
        d
    }

    /// `D^k X` along the sum of the unit directions `terms`.
    fn power(&mut self, terms: &[usize], k: usize) -> Option<[f64; 3]> {
        let d = self.dir(terms);
        Some(nth(&self.along(d)?, k))
    }

    /// The symmetric `k`-linear derivative `D^k X[e_terms…]` by polarisation over the series along
    /// the sums of every subset of `terms` (`k` of them, two or three).
    fn mixed(&mut self, terms: &[usize]) -> Option<[f64; 3]> {
        let k = terms.len();
        let mut acc = [0.0; 3];
        // Σ over subsets S of (−1)^(k − |S|) D^k X[Σ_S e]^k / k!
        for mask in 1u32..(1 << k) {
            let sub: Vec<usize> =
                (0..k).filter(|i| mask & (1 << i) != 0).map(|i| terms[i]).collect();
            let sign = if (k - sub.len()) % 2 == 0 { 1.0 } else { -1.0 };
            let p = self.power(&sub, k)?;
            for c in 0..3 {
                acc[c] += sign * p[c];
            }
        }
        let fact: f64 = (1..=k).map(|x| x as f64).product();
        Some(acc.map(|x| x / fact))
    }
}

/// How many readings of posed bodies are remembered.
const CARRIED: usize = 8;

thread_local! {
    /// The last places posed bodies were carried to, each against all it read: its encoding (the
    /// pose in it), its outer variables and its home.
    static LAST: std::cell::RefCell<std::collections::VecDeque<([Vec<f64>; 3], Carried)>> =
        const { std::cell::RefCell::new(std::collections::VecDeque::new()) };
}

/// Where a posed body's march came to: the place asked for, or the last it stands at short of it.
type Carried = Result<Solved, Option<(f64, Solved)>>;

/// A posed body's march, made once for a reading asked again of the very same numbers — a
/// contact's Jacobian where its residual was just read.  A march is a function of what it is
/// keyed by, so what is remembered is what it would come to.
fn carried_once(v: &View, pose: &[f64], flat: &[f64], outer: &[f64], home: &[f64]) -> Carried {
    let was = LAST.with(|c| c.borrow().iter()
        .find(|([f, o, h], _)| h == home && o == outer && f == flat).map(|e| e.1.clone()));
    if let Some(s) = was {
        return s;
    }
    let s = v.carried(outer, &home[..v.nf], pose);
    LAST.with(|c| {
        let mut c = c.borrow_mut();
        c.truncate(CARRIED - 1);
        c.push_front(([flat.to_vec(), outer.to_vec(), home.to_vec()], s.clone()));
    });
    s
}

/// The body over its constants at the outer variables `outer` (`[place, θ, values]`): the frame
/// `need` asks for, and with `grad` its derivative in every column of the place and `θ`.  `home`
/// is where a march starts.  `None` where the body cannot be solved there.
pub fn read(flat: &[f64], outer: &[f64], home: &[f64], need: Need, grad: bool) -> Option<Read> {
    if flat.first() == Some(&HUNG) {
        return hung_read(&flat[1..], outer, need, grad);
    }
    let v = view(flat)?;
    if outer.len() != v.n_outer || home.len() < v.nf {
        return None;
    }
    if !v.rates.is_empty() && v.nf == 2 {
        return lines_read(flat, &v, outer, home[0], need, grad);
    }
    if !v.rates.is_empty() {
        return rate_read(flat, &v, outer, home[0], need, grad);
    }
    let s = match v.pose {
        Some(pose) => carried_once(&v, pose, flat, outer, home).ok()?,
        None => v.solve(outer, home)?,
    };
    let order = match need {
        Need::Point => 1,
        Need::Tangent => 2,
        Need::Curvature => 3,
    } - usize::from(!grad);
    let nf = v.nf;
    let mut ser = Series { v: &v, s: &s, order: order.max(1), memo: Vec::new() };
    let t = v.traced;
    let x = [s.z[v.n_outer + t], s.z[v.n_outer + t + 1], s.z[v.n_outer + t + 2]];
    let zero = [0.0; 3];
    let mut frame = Frame { x, d: [zero; MAX_FORMALS], dd: [[zero; MAX_FORMALS]; MAX_FORMALS] };
    if need >= Need::Tangent {
        for a in 0..nf {
            frame.d[a] = ser.power(&[a], 1)?;
        }
    }
    if need >= Need::Curvature {
        for a in 0..nf {
            for b in a..nf {
                let m = if a == b { ser.power(&[a], 2)? } else { ser.mixed(&[a, b])? };
                frame.dd[a][b] = m;
                frame.dd[b][a] = m;
            }
        }
    }
    let grad = if grad {
        // every column of the place and the geometry: the formals are the first outer
        // variables, θ the next; a curve's second place column moves nothing
        let n_c = PLACE + v.n_theta;
        let mut g = vec![[zero; SLOTS]; n_c];
        for (c, gc) in g.iter_mut().enumerate() {
            let k = match c {
                c if c < PLACE && c >= nf => continue,
                c if c < PLACE => c,
                c => nf + c - PLACE,
            };
            gc[0] = ser.power(&[k], 1)?;
            if need >= Need::Tangent {
                for a in 0..nf {
                    gc[1 + a] = ser.mixed(&[a, k])?;
                }
            }
            if need >= Need::Curvature {
                for a in 0..nf {
                    for b in 0..nf {
                        gc[1 + MAX_FORMALS + a * MAX_FORMALS + b] = ser.mixed(&[a, b, k])?;
                    }
                }
            }
        }
        Some(g)
    } else {
        None
    };
    Some(Read { frame, grad })
}

/// **Where a posed body stands short of the place asked for** (#1636), with no gradient, as a trace in
/// its plane is read (`locus::kernel_eval_to`): a solve on its way may ask for such a place and go on,
/// and one that ends there is judged by it (`solve::unreached`).
fn stopped(flat: &[f64], outer: &[f64], home: &[f64]) -> Option<Read> {
    let v = view(flat).filter(|v| v.rates.is_empty())?;
    if outer.len() != v.n_outer || home.len() < v.nf {
        return None;
    }
    let (_, s) = carried_once(&v, v.pose?, flat, outer, home).err()??;
    let t = v.n_outer + v.traced;
    let zero = [0.0; 3];
    Some(Read {
        frame: Frame { x: [s.z[t], s.z[t + 1], s.z[t + 2]], d: [zero; MAX_FORMALS],
                       dd: [[zero; MAX_FORMALS]; MAX_FORMALS] },
        grad: Some(vec![[zero; SLOTS]; PLACE + v.n_theta]),
    })
}

/// A free curve in space read at `outer[0]` of its length (#138): the shape its ends and its
/// length come to, its derivatives in them exact, a second derivative's by difference.
fn hung_read(k: &[f64], outer: &[f64], need: Need, grad: bool) -> Option<Read> {
    use crate::extremal::space;
    let o: [f64; space::OUTER] = outer.get(1..)?.try_into().ok()?;
    let (lag, shape) = space::shape_for(k, &o)?;
    let at = space::at(&lag, &o, &shape, outer[0], grad)?;
    let zero = [0.0; 3];
    let mut frame =
        Frame { x: at.c[0], d: [zero; MAX_FORMALS], dd: [[zero; MAX_FORMALS]; MAX_FORMALS] };
    frame.d[0] = at.c[1];
    frame.dd[0][0] = at.c[2];
    let grad = if grad {
        let mut g = vec![[zero; SLOTS]; PLACE + space::OUTER];
        let second = if need >= Need::Curvature {
            Some(space::bending(&lag, &o, &shape, outer[0])?)
        } else {
            None
        };
        // the place's second column moves nothing
        for c in 0..=space::OUTER {
            let gc = &mut g[if c == 0 { 0 } else { PLACE + c - 1 }];
            gc[0] = std::array::from_fn(|i| at.g[0][i][c]);
            gc[1] = std::array::from_fn(|i| at.g[1][i][c]);
            if let Some(s) = &second {
                gc[1 + MAX_FORMALS] = s[c];
            }
        }
        Some(g)
    } else {
        None
    };
    Some(Read { frame, grad })
}

/// A body that states a rate, read at `outer[0]` (#339 D2): the flow from its home, its frame
/// and, with `grad`, the frame's derivative in its place and every `θ` column — along the formal
/// the flow's own higher orders, along a column its sensitivities.
fn rate_read(flat: &[f64], v: &View, outer: &[f64], home: f64, need: Need, grad: bool)
    -> Option<Read> {
    let body = v.rate_body();
    let u = outer[0];
    let (lo, hi) = (v.domain[0], v.domain[1]);
    let m = crate::rates::remembered(&body, flat, outer, home,
                                     crate::rates::reach(home, u, Some((lo, hi)))).ok()?;
    // a Jacobian reads one order past the frame
    let order = match need {
        Need::Point => 1,
        Need::Tangent => 2,
        Need::Curvature => 3,
    } + u8::from(grad);
    let r = body.read(&m, u, order.min(3), grad, grad)?;
    let zero = [0.0; 3];
    let mut frame =
        Frame { x: r.d[0], d: [zero; MAX_FORMALS], dd: [[zero; MAX_FORMALS]; MAX_FORMALS] };
    if need >= Need::Tangent {
        frame.d[0] = r.d[1];
    }
    if need >= Need::Curvature {
        frame.dd[0][0] = r.d[2];
    }
    let grad = grad.then(|| {
        let mut g = vec![[zero; SLOTS]; PLACE + v.n_theta];
        g[0][0] = r.d[1];
        g[0][1] = r.d[2];
        if r.orders >= 3 {
            g[0][1 + MAX_FORMALS] = r.d[3];
        }
        for (c, gc) in g.iter_mut().enumerate().skip(PLACE) {
            let j = c - PLACE;
            gc[0] = r.dc[j];
            if let Some(d) = r.dd1.get(j) {
                gc[1] = *d;
            }
            if let Some(d) = r.dd2.get(j) {
                gc[1 + MAX_FORMALS] = *d;
            }
        }
        g
    });
    Some(Read { frame, grad })
}

/// A body over two formals that states a rate, read at `outer[..2]` (#339 D4): the march along
/// the first from its home, the surface the method of lines makes of it there, and with `grad`
/// the frame's derivative in its place and every `θ` column.  A Jacobian of a curvature (a third
/// order) is not read.
fn lines_read(flat: &[f64], v: &View, outer: &[f64], home: f64, need: Need, grad: bool)
    -> Option<Read> {
    // pieces that do not hold it make a coarse surface, which is not read (#379)
    if !v.held {
        return None;
    }
    let body = v.lines_body();
    let plan = body.plan().ok()?;
    let u = outer[0];
    let to = crate::rates::reach(home, u, Some((v.domain[0], v.domain[1])));
    let m = crate::lines::remembered(&body, flat, outer, home, to, body.pieces, grad).ok()?;
    let r = body.read(&plan, &m, u, outer[1], need as u8, grad)?;
    let frame = Frame { x: r.x, d: r.d, dd: r.dd };
    let grad = r.grad.map(|g| g.into_iter().map(|[x, d0, d1]| {
        let mut slot = [[0.0; 3]; SLOTS];
        slot[0] = x;
        slot[1] = d0;
        slot[2] = d1;
        slot
    }).collect());
    Some(Read { frame, grad })
}

impl Read {
    /// The frame over numbers carrying derivatives, linearised: `x + Σ δ_c ∂x/∂c` over the body's
    /// columns `c` (place then `θ`), `δ_c` the caller's motion of column `c` (`None` where it has
    /// none) — exact to first order, all a Jacobian reads.
    fn linear<T: Num>(&self, delta: impl Fn(usize) -> Option<T>) -> Frame<T> {
        let n = self.grad.as_ref().map_or(0, |g| g.len());
        let deltas: Vec<Option<T>> = (0..n).map(&delta).collect();
        let lift = |v: [f64; 3], slot: usize| -> [T; 3] {
            std::array::from_fn(|i| {
                let mut acc = T::cst(v[i]);
                for (g, d) in self.grad.iter().flatten().zip(&deltas) {
                    if let (Some(d), true) = (d, g[slot][i] != 0.0) {
                        acc = acc + *d * T::cst(g[slot][i]);
                    }
                }
                acc
            })
        };
        let f = &self.frame;
        Frame {
            x: lift(f.x, 0),
            d: std::array::from_fn(|a| lift(f.d[a], 1 + a)),
            dd: std::array::from_fn(|a| std::array::from_fn(|b| {
                lift(f.dd[a][b], 1 + MAX_FORMALS + a * MAX_FORMALS + b)
            })),
        }
    }
}

/* -- the contacts ---------------------------------------------------------------------------- */

/// Which statement a contact with a traced body makes: a point on it.  What is read at a point
/// a contact holds — a curve's tangent, a surface's normal, a plane or a line touching it, a
/// section's osculating circle — is the contact's frame, read by a rate of it (`contact_rate`,
/// #365; `frame` here).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Contact {
    /// `p coincident k`: `p − X`.  Lead: the point's lift.
    Point = 0,
}

impl Contact {
    pub const ALL: [Contact; 1] = [Contact::Point];

    pub fn rows(self) -> usize {
        3
    }

    pub fn lead(self) -> usize {
        3
    }

    fn name(self) -> &'static str {
        "point_on_traced"
    }

    /// A point's rows are lengths.
    fn degree(self) -> u32 {
        1
    }
}

/// A contact's constants: `[n_values, values…, home…(2), body…]`.
pub fn consts(values: &[f64], home: [f64; 2], body: &Body) -> Vec<f64> {
    let mut k = vec![values.len() as f64];
    k.extend_from_slice(values);
    k.extend(home);
    k.extend_from_slice(&body.flat);
    k
}

/// The constants read back: the values, the home and the body's encoding.
fn parts(k: &[f64]) -> Option<(&[f64], [f64; 2], &[f64])> {
    let n = k.first().copied().filter(|v| v.is_finite() && *v >= 0.0 && *v <= 4096.0)? as usize;
    let values = k.get(1..1 + n)?;
    let home = [*k.get(1 + n)?, *k.get(2 + n)?];
    Some((values, home, k.get(3 + n..)?))
}

/// A contact's rows from its lead columns and the frame, into `out`.
fn rows<T: Num>(c: Contact, lead: &[T], f: &Frame<T>, out: &mut [T]) {
    match c {
        Contact::Point => {
            for i in 0..3 {
                out[i] = lead[i] - f.x[i];
            }
        }
    }
}

/// **The body's frame at a place** (#365, `contact_rate`), over columns `[u, s, θ…]` and a
/// contact's constants: the rate along formal `slot`, a direction a normal is read across (the
/// first formal's), and of a surface its unit normal and — where `second` — its two rates and its
/// second fundamental form along them; where `grad`, its derivative in each column, exact.
pub(crate) fn frame(cols: &[f64], k: &[f64], slot: usize, second: bool, grad: bool)
    -> Option<crate::contact_rate::Read> {
    use crate::contact_rate::Read as Rated;
    let (values, home, flat) = parts(k)?;
    let (nf, n_theta) = widths(flat)?;
    if cols.len() != PLACE + n_theta || slot >= nf {
        return None;
    }
    let mut outer = cols[..nf].to_vec();
    outer.extend_from_slice(&cols[PLACE..]);
    outer.extend_from_slice(values);
    let need = if second { Need::Curvature } else { Need::Tangent };
    let r = read(flat, &outer, &home, need, grad)?;
    let surface = nf == 2;
    let derive = |f: Frame<f64>| derived(&f, slot, surface, second);
    if !grad {
        return Some(Rated::value(derive(r.frame)));
    }
    Rated::by_passes(cols, |c, _| {
        let f = r.linear(|q| c.get(q).map(|&x| x - Dual::<{ held::PASS }>::cst(x.val())));
        Some(derived(&f, slot, surface, second))
    })
}

/// The contact frame of a body's frame: its rate along formal `slot`, its second rate there where
/// `second`, and of a surface its normal and second order.
fn derived<T: Num>(f: &Frame<T>, slot: usize, surface: bool, second: bool)
    -> crate::contact_rate::Frame<T> {
    let mut out = crate::contact_rate::Frame::zero();
    out.x = f.x;
    out.rate = f.d[slot];
    out.across = f.d[0];
    if second {
        out.accel = f.dd[slot][slot];
    }
    if surface {
        let n = unit(cross(f.d[0], f.d[1]));
        out.n = n;
        if second {
            out.tan = [f.d[0], f.d[1]];
            out.second = [dot(f.dd[0][0], n), dot(f.dd[0][1], n), dot(f.dd[1][1], n)];
        }
    }
    out
}

/// The body's outer variables at a contact's columns: its place, its `θ` and the values.
fn outer_of(c: Contact, cols: &[f64], values: &[f64], nf: usize) -> Vec<f64> {
    let at = c.lead();
    let mut o = cols[at..at + nf].to_vec();
    o.extend_from_slice(&cols[at + PLACE..]);
    o.extend_from_slice(values);
    o
}

/// A contact's residual over its columns and constants, into `out`; `None` where they do not
/// describe one or the body cannot be solved there.
fn residual(c: Contact, cols: &[f64], k: &[f64], out: &mut [f64]) -> Option<()> {
    let (values, home, flat) = parts(k)?;
    let (nf, n_theta) = widths(flat)?;
    if cols.len() != c.lead() + PLACE + n_theta || out.len() != c.rows()
        || c != Contact::Point {
        return None;
    }
    let outer = outer_of(c, cols, values, nf);
    let r = read(flat, &outer, &home, Need::Point, false)
        .or_else(|| stopped(flat, &outer, &home))?;
    rows(c, &cols[..c.lead()], &r.frame, out);
    out.iter().all(|x| x.is_finite()).then_some(())
}

/// The same, its Jacobian row-major into `j`: the lead by `Dual` directly, the place and `θ`
/// through the frame's exact derivatives.
fn jacobian(c: Contact, cols: &[f64], k: &[f64], j: &mut [f64]) -> Option<()> {
    const P: usize = held::PASS;
    let (values, home, flat) = parts(k)?;
    let (nf, n_theta) = widths(flat)?;
    let w = cols.len();
    if w != c.lead() + PLACE + n_theta || j.len() != c.rows() * w
        || c != Contact::Point {
        return None;
    }
    let outer = outer_of(c, cols, values, nf);
    let r = read(flat, &outer, &home, Need::Point, true)
        .or_else(|| stopped(flat, &outer, &home))?;
    let mut lead = vec![Dual::<P>::cst(0.0); c.lead()];
    let mut out = vec![Dual::<P>::cst(0.0); c.rows()];
    for start in (0..w).step_by(P) {
        for (q, x) in lead.iter_mut().enumerate() {
            *x = if (start..start + P).contains(&q) {
                Dual::var(cols[q], q - start)
            } else {
                Dual::cst(cols[q])
            };
        }
        let from = c.lead();
        let f = r.linear(|q| (start..start + P).contains(&(from + q))
            .then(|| Dual::<P>::var(0.0, from + q - start)));
        rows(c, &lead, &f, &mut out);
        held::scatter_pass(&out, j, start);
    }
    Some(())
}

fn res<const C: u8>(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let c = Contact::ALL[C as usize];
    held::block_res(n, v, k, r, c.rows(), |x, kc, out| residual(c, x, kc, out));
}

fn jac<const C: u8>(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let c = Contact::ALL[C as usize];
    let (n_par, _) = crate::kernels::curve_widths(n, v, k);
    held::block_res(n, v, k, j, c.rows() * n_par, |x, kc, out| jacobian(c, x, kc, out));
}

/// The kernel of contact `c` at a block's widths (`system::build_kernel`).
pub fn kernel(c: Contact, n_par: usize, n_const: usize) -> Kernel {
    let (res, jac): (KernelFn, KernelFn) = match c {
        Contact::Point => (res::<0>, jac::<0>),
    };
    Kernel { name: c.name(), n_res: c.rows(), n_par, n_const, degree: c.degree(), res, jac,
             const_jac: None, form: None }
}

/* -- reading a body apart from the solve --------------------------------------------------- */

/// The traced point at a place `[u, s]` over the body's columns' values `theta` and constants:
/// its position, its derivatives in the formals and, on a surface, its unit normal.  What a
/// seed, a report and a check read.
#[derive(Clone, Copy, Debug)]
pub struct Reading {
    pub position: [f64; 3],
    pub d: [[f64; 3]; MAX_FORMALS],
    pub dd: [[[f64; 3]; MAX_FORMALS]; MAX_FORMALS],
    pub normal: Option<[f64; 3]>,
}

/// The body over a contact's constants `k` (`consts`), at `place` and over `theta`.
pub fn at(k: &[f64], theta: &[f64], place: [f64; 2], need: Need) -> Option<Reading> {
    let (values, home, flat) = parts(k)?;
    let (nf, n_theta) = widths(flat)?;
    if theta.len() != n_theta {
        return None;
    }
    let mut outer = place[..nf].to_vec();
    outer.extend_from_slice(theta);
    outer.extend_from_slice(values);
    let r = read(flat, &outer, &home, need, false)?;
    let f = r.frame;
    let normal = (nf == 2 && need >= Need::Tangent).then(|| {
        let n = crate::space::cross(f.d[0], f.d[1]);
        let l = crate::space::norm(n);
        if l > 0.0 { n.map(|x| x / l) } else { n }
    });
    Some(Reading { position: f.x, d: f.d, dd: f.dd, normal })
}

/// Where a point `p` sits nearest on the body over a domain: a coarse grid of places, then
/// Gauss–Newton on `|X − p|²` — a seed, not a projection.  A curve's second place is 0.
pub fn nearest(k: &[f64], theta: &[f64], p: [f64; 3], domain: [[f64; 2]; 2]) -> Option<[f64; 2]> {
    // asked again for the same thing — each place slot of a contact seeds itself alike — the
    // answer is the last one: a body read by a march pays for every place it reads
    let key: Vec<u64> = k.iter().chain(theta).chain(&p).chain(domain.iter().flatten())
        .map(|x| x.to_bits()).collect();
    if let Some(found) = NEAREST.with(|c| c.borrow().as_ref().filter(|(k, _)| *k == key)
        .map(|(_, f)| *f)) {
        return found;
    }
    let found = nearest_of(k, theta, p, domain);
    NEAREST.with(|c| *c.borrow_mut() = Some((key, found)));
    found
}

thread_local! {
    /// The last `nearest` asked, and its answer.
    static NEAREST: std::cell::RefCell<Option<(Vec<u64>, Option<[f64; 2]>)>> =
        const { std::cell::RefCell::new(None) };
}

fn nearest_of(k: &[f64], theta: &[f64], p: [f64; 3], domain: [[f64; 2]; 2]) -> Option<[f64; 2]> {
    let (_, _, flat) = parts(k)?;
    let nf = widths(flat)?.0;
    let grid = |i: usize, n: usize| -> Vec<f64> {
        if i >= nf {
            return vec![0.0];
        }
        let [a, b] = domain[i];
        (0..=n).map(|j| a + (b - a) * j as f64 / n as f64).collect()
    };
    // (a posed surface is carried to every place from its home, so its grid is the coarser)
    let (n, m) = if nf == 2 && view(flat)?.pose.is_some() { (8, 8) } else { (24, 12) };
    let mut best: Option<([f64; 2], f64)> = None;
    for &u in &grid(0, n) {
        for &s in &grid(1, m) {
            let Some(r) = at(k, theta, [u, s], Need::Point) else { continue };
            let d = crate::space::distance(r.position, p);
            if best.is_none_or(|(_, b)| d < b) {
                best = Some(([u, s], d));
            }
        }
    }
    let (mut place, _) = best?;
    for _ in 0..30 {
        let r = at(k, theta, place, Need::Tangent)?;
        let e = crate::space::sub(r.position, p);
        // the normal equations in the formals
        let g: Vec<f64> = (0..nf).map(|a| crate::space::dot(r.d[a], e)).collect();
        let h = |a: usize, b: usize| crate::space::dot(r.d[a], r.d[b]);
        let step = if nf == 1 {
            let d = h(0, 0);
            if d <= 0.0 { break }
            [-g[0] / d, 0.0]
        } else {
            let det = h(0, 0) * h(1, 1) - h(0, 1) * h(0, 1);
            if det.abs() <= 1e-300 { break }
            [-(h(1, 1) * g[0] - h(0, 1) * g[1]) / det, -(h(0, 0) * g[1] - h(0, 1) * g[0]) / det]
        };
        place = [place[0] + step[0], place[1] + step[1]];
        if step[0].abs() + step[1].abs() < 1e-13 {
            break;
        }
    }
    place.iter().all(|x| x.is_finite()).then_some(place)
}

/// Whether the body is **regular** at a place: its derivatives in the formals independent
/// (`rank [C_φ, C_s] = 2` on a surface, `C_u ≠ 0` on a curve), read as the sine between them —
/// the undercut check of a flank seen from its member (#326 R5).  `None` where it cannot be read.
pub fn regularity(k: &[f64], theta: &[f64], place: [f64; 2]) -> Option<f64> {
    let r = at(k, theta, place, Need::Tangent)?;
    match r.normal {
        Some(_) => {
            let (a, b) = (r.d[0], r.d[1]);
            let (na, nb) = (crate::space::norm(a), crate::space::norm(b));
            Some(crate::space::norm(crate::space::cross(a, b)) / (na * nb).max(1e-300))
        }
        None => Some(crate::space::norm(r.d[0])),
    }
}

/* -- reading the sketch ---------------------------------------------------------------------- */

use crate::model::{EntKind, Sketch, TracedE};

/// Frame `f`'s motion, its joint's: `None` at rest, the world, which reads no column (#383).
fn moving(sk: &Sketch, f: usize) -> Option<held::Moving> {
    let m = sk.frames.get(f)?.joint.as_ref()?.motion?;
    held::Moving::of_any(sk, m as usize).ok()
}

/// The points whose lifts a traced body's columns read: its points, its lines' ends, and every
/// point its motions' axes read.
pub fn lifted(sk: &Sketch, t: &TracedE) -> Vec<usize> {
    if t.followed().is_some() {
        return Vec::new();
    }
    t.args.iter().flat_map(|e| match e.kind {
        EntKind::Point => vec![e.i()],
        EntKind::Line => {
            let l = &sk.lines[e.i()];
            vec![l.p1 as usize, l.p2 as usize]
        }
        EntKind::Frame => moving(sk, e.i()).map(|m| m.lifted()).unwrap_or_default(),
        // a spline's control points, and what a curve traced in space reads (#376)
        EntKind::Spline => sk.splines[e.i()].ctrl.iter().map(|&p| p as usize).collect(),
        EntKind::Traced => sk.traced.get(e.i()).map(|t| lifted(sk, t)).unwrap_or_default(),
        // a free curve in space runs between its two ends (#138)
        EntKind::Curve if t.body.is_hung() => sk.curves[e.i()].args.iter().map(|p| p.i()).collect(),
        _ => Vec::new(),
    }).collect()
}

/// A traced body's columns past a contact's place, every point's lift minted: `θ` in the
/// variable table's order.
pub fn columns(sk: &Sketch, t: &TracedE) -> Vec<u32> {
    let lift = |p: usize| -> Vec<u32> {
        let k = sk.lift_of(p).expect("a traced body's points are lifted at the add");
        sk.lifts[k].x.to_vec()
    };
    t.args.iter().flat_map(|e| match e.kind {
        // a point a moving frame holds is read by its place in it (#398 F)
        EntKind::Point if t.followed().is_some() => sk.own_params(*e),
        EntKind::Point => lift(e.i()),
        EntKind::Line => {
            let l = &sk.lines[e.i()];
            [lift(l.p1 as usize), lift(l.p2 as usize)].concat()
        }
        EntKind::Frame => moving(sk, e.i()).map(|m| m.columns(sk)).unwrap_or_default(),
        // a spline's control points' lifts, a drawn curve's own columns, and a curve traced in
        // space's (#376)
        EntKind::Spline => sk.splines[e.i()].ctrl.iter().flat_map(|&p| lift(p as usize)).collect(),
        EntKind::Curve => sk.entity_params(*e),
        EntKind::Traced => sk.traced.get(e.i()).map(|t| columns(sk, t)).unwrap_or_default(),
        _ => Vec::new(),
    }).collect()
}

/// The columns' values as the drawing stands, a point not lifted yet read where it is.
pub fn theta(sk: &Sketch, t: &TracedE) -> Vec<f64> {
    t.args.iter().flat_map(|e| match e.kind {
        EntKind::Point if t.followed().is_some() => {
            sk.own_params(*e).into_iter().map(|q| sk.params[q as usize].value).collect()
        }
        EntKind::Point => sk.lifted(e.i()).to_vec(),
        EntKind::Line => {
            let l = &sk.lines[e.i()];
            [sk.lifted(l.p1 as usize), sk.lifted(l.p2 as usize)].concat()
        }
        EntKind::Frame => moving(sk, e.i()).map(|m| m.values(sk)).unwrap_or_default(),
        EntKind::Spline => {
            sk.splines[e.i()].ctrl.iter().flat_map(|&p| sk.lifted(p as usize)).collect()
        }
        EntKind::Curve if t.body.is_hung() => sk.hung_columns(e.i()).to_vec(),
        EntKind::Curve => {
            sk.entity_params(*e).into_iter().map(|q| sk.params[q as usize].value).collect()
        }
        EntKind::Traced => sk.traced.get(e.i()).map(|t| theta(sk, t)).unwrap_or_default(),
        _ => Vec::new(),
    }).collect()
}

/// A contact's constants over traced body `t` — a followed drawing's (`TracedE::pose`, #398 F)
/// anchored where the drawing stands: the instant its parameter is held at, and its pose there.
pub fn consts_of(sk: &Sketch, t: &TracedE) -> Vec<f64> {
    let Some(curve) = t.followed() else { return consts(&t.values, t.home, &t.body) };
    let mut k = consts(&t.values, sk.followed_home(curve), &t.body);
    let at = k.len() - t.pose.len();
    for (x, &p) in k[at..].iter_mut().zip(&t.pose) {
        *x = sk.params[p as usize].value;
    }
    k
}

/// Traced body `i` at a place, as the drawing stands.
pub fn reading(sk: &Sketch, i: usize, place: [f64; 2], need: Need) -> Option<Reading> {
    let t = sk.traced.get(i)?;
    let mut k = consts_of(sk, t);
    if let Some(n) = lines_count(sk, i) {
        let at = k.len() - t.body.flat.len() + PIECES_AT;
        k[at] = n;
    }
    at(&k, &theta(sk, t), place, need)
}

/// The splines traced body `i` holds a point on, each by its knots, in its rows' order: where the
/// place on one passes a knot of it (`on_spline`), what the body traces is smooth to either side
/// and no further.
pub(crate) fn spline_knots(sk: &Sketch, i: usize) -> Vec<Vec<f64>> {
    let flat = &sk.traced[i].body.flat;
    let Some(v) = (flat.first() != Some(&HUNG)).then(|| view(flat)).flatten() else {
        return Vec::new();
    };
    v.spline_rows().map(|(_, k)| k.to_vec()).collect()
}

/// Where along the `row`th of those splines the body stands at a place, as the drawing stands: one
/// of its formals, or a number the body is solved for.  `None` where it does not solve there, or is
/// integrated and the place is none of its formals'.
pub(crate) fn on_spline(sk: &Sketch, i: usize, place: [f64; 2], row: usize) -> Option<f64> {
    let t = &sk.traced[i];
    let col = view(&t.body.flat)?.spline_rows().nth(row)?.0;
    if col < t.formals() {
        return Some(place[col]);
    }
    let k = consts_of(sk, t);
    let (values, home, flat) = parts(&k)?;
    let v = view(flat)?;
    let mut outer = place[..v.nf].to_vec();
    outer.extend(theta(sk, t));
    outer.extend_from_slice(values);
    if col < outer.len() {
        return Some(outer[col]);
    }
    if !v.rates.is_empty() {
        return None;
    }
    let s = match v.pose {
        Some(pose) => carried_once(&v, pose, flat, &outer, &home).ok()?,
        None => v.solve(&outer, &home)?,
    };
    s.z.get(col).copied()
}

/// **Where followed body `i` stops short of its place `u`** (#1636), and why, as `locus::halt` says of
/// a trace in its plane: `None` where it comes there, where it is not had where the drawing stands,
/// and for every body no pose anchors, or that runs over a second number.
pub(crate) fn halt(sk: &Sketch, i: usize, u: f64) -> Option<crate::follow::Singular> {
    use crate::follow::{Kind, Singular};
    let t = sk.traced.get(i)?;
    let k = consts_of(sk, t);
    let (values, home, flat) = parts(&k)?;
    let v = view(flat)?;
    let pose = v.pose.filter(|_| v.nf == 1 && v.rates.is_empty())?;
    let outer = [vec![u], theta(sk, t), values.to_vec()].concat();
    if outer.len() != v.n_outer {
        return None;
    }
    let (done, s) = v.carried(&outer, &home[..1], pose).err()??;
    let at = home[0] + done * (u - home[0]);
    let mut past = outer;
    past[0] = at + crate::locus::PROBE * (u - home[0]);
    let q = &s.z[v.n_outer..v.n_outer + v.n_q];
    let kind = if v.newton(&past, q).is_some() { Kind::Branch } else { Kind::Limit };
    Some(Singular { at, kind })
}

/// How far traced body `i`, where it states a rate (#339 D2), is integrated across its interval
/// from its home: `None` for any other body, else each way's refusal (`locus::rate_reach`).
pub fn rate_reach(sk: &Sketch, i: usize) -> Option<[crate::rates::Reached; 2]> {
    let t = sk.traced.get(i)?;
    let v = view(&t.body.flat).filter(|v| !v.rates.is_empty() && v.nf == 1)?;
    let k = consts_of(sk, t);
    let (values, home, flat) = parts(&k)?;
    let mut outer = vec![home[0]];
    outer.extend(theta(sk, t));
    outer.extend_from_slice(values);
    Some(crate::rates::reaches(&v.rate_body(), flat, &outer, home[0], v.domain))
}

/// How far traced body `i`, where it runs over two formals and states a rate (#339 D4), is
/// marched along its first from its home: `None` for any other body, else each way's refusal and
/// why.
pub fn lines_reach(sk: &Sketch, i: usize) -> Option<[crate::lines::Reached; 2]> {
    let (flat, outer, home) = lines_of(sk, i)?;
    let v = view(&flat)?;
    let (Ok(pieces) | Err(pieces)) = lines_pieces(sk, i)?;
    let body = crate::lines::Body { pieces, ..v.lines_body() };
    Some(crate::lines::reaches(&body, &flat, &outer, home, v.domain))
}

/// The pieces traced body `i` is marched on where the drawing stands (#379, `lines::settle`): those
/// its encoding was sampled on by the solve (`Sketch::resample`), or more where the march wants
/// them — a surface no row reads is no solve's to sample.  `Err` where the most do not hold it and
/// its surface is refused; `None` for a body that is not marched over two formals.
pub fn lines_pieces(sk: &Sketch, i: usize) -> Option<Result<usize, usize>> {
    let (flat, outer, home) = lines_of(sk, i)?;
    let v = view(&flat)?;
    let settled = crate::lines::settle(&v.lines_body(), &flat, &outer, home, v.domain);
    Some(settled.map(|n| if v.held { n.max(v.pieces) } else { n }))
}

/// The count `lines_pieces` gives traced body `i`, as its encoding holds it (`PIECES_AT`).
pub(crate) fn lines_count(sk: &Sketch, i: usize) -> Option<f64> {
    Some(match lines_pieces(sk, i)? {
        Ok(n) => n as f64,
        Err(n) => -(n as f64),
    })
}

/// Traced body `i`, where it runs over two formals and states a rate, as the method of lines
/// reads it (#339 D4): its body and encoding, and the outer variables at its home.
fn lines_of(sk: &Sketch, i: usize) -> Option<(Vec<f64>, Vec<f64>, f64)> {
    let t = sk.traced.get(i)?;
    view(&t.body.flat).filter(|v| !v.rates.is_empty() && v.nf == 2)?;
    let k = consts_of(sk, t);
    let (values, home, flat) = parts(&k)?;
    let mut outer = vec![home[0], home[1]];
    outer.extend(theta(sk, t));
    outer.extend_from_slice(values);
    Some((flat.to_vec(), outer, home[0]))
}

/// Traced body `i` marched on `pieces` pieces toward `to` along its first formal, read at `place`
/// to `need` — how the gate measures the method of lines' convergence in its nodes.  `None` for
/// any other body, or where it is not read there.
pub fn lines_at(sk: &Sketch, i: usize, pieces: usize, to: f64, place: [f64; 2], need: Need)
    -> Option<crate::lines::Reading> {
    let (flat, outer, home) = lines_of(sk, i)?;
    let body = view(&flat)?.lines_body();
    let plan = body.plan().ok()?;
    let m = crate::lines::remembered(&body, &flat, &outer, home, to, pieces, false).ok()?;
    body.read(&plan, &m, place[0], place[1], need as u8, false)
}

/// How far traced body `i`, marched on `pieces` pieces toward `to`, is from the same march on
/// twice the pieces at `places` along its first formal (`lines::check`).
pub fn lines_check(sk: &Sketch, i: usize, pieces: usize, to: f64, places: &[f64]) -> Option<f64> {
    let (flat, outer, home) = lines_of(sk, i)?;
    let body = view(&flat)?.lines_body();
    crate::lines::check(&body, &flat, &outer, home, to, pieces, places)
}

/// How far traced body `i`, marched on `pieces` pieces, reaches toward `to`: there, or refused
/// and why.
pub fn lines_reached(sk: &Sketch, i: usize, pieces: usize, to: f64)
    -> Option<crate::lines::Reached> {
    let (flat, outer, home) = lines_of(sk, i)?;
    let body = view(&flat)?.lines_body();
    Some(crate::lines::remembered(&body, &flat, &outer, home, to, pieces, false)
        .and_then(|m| m.refused.map_or(Ok(()), |r| Err(Some(r)))))
}

/// Where point `p` (in space) sits nearest on traced body `i`, as the drawing stands.
pub fn place_of(sk: &Sketch, i: usize, p: [f64; 3]) -> Option<[f64; 2]> {
    let t = sk.traced.get(i)?;
    nearest(&consts_of(sk, t), &theta(sk, t), p, t.domain())
}

/* -- a traced surface as a meshing's flank --------------------------------------------------- */

/// What marks a meshing flank's constants as a traced surface's (`envelope::meshing`): where a
/// held flank's carry its source's code.
pub const FLANK: f64 = 100.0;

/// A meshing flank's constants over traced surface `t`: `[0, FLANK, domain×4, consts…]`.
pub fn flank_consts(sk: &Sketch, t: &TracedE) -> Vec<f64> {
    let d = t.domain();
    [vec![0.0, FLANK, d[0][0], d[0][1], d[1][0], d[1][1]], consts_of(sk, t)].concat()
}

/// A traced flank's constants read back: its domain and a contact's constants.
pub(crate) fn flank_parts(k: &[f64]) -> Option<([[f64; 2]; 2], &[f64])> {
    if k.len() < 6 || k[0] != 0.0 || k[1] != FLANK {
        return None;
    }
    let rest = &k[6..];
    let (_, _, flat) = parts(rest)?;
    (view(flat)?.nf == 2).then_some(([[k[2], k[3]], [k[4], k[5]]], rest))
}

/// How many columns a traced flank reads past its place.
pub(crate) fn flank_width(k: &[f64]) -> usize {
    flank_parts(k).and_then(|(_, c)| parts(c)).and_then(|(_, _, f)| view(f))
        .map_or(0, |v| v.n_theta)
}

/// What a meshing reads of a traced flank over its columns `c` — `[u, s, t, θ…]`, the roll `t`
/// held at none — as numbers of any kind: its point, its unit normal `C_u × C_s` and `C_u`, each
/// exact in every column where the numbers carry derivatives (the frame's, linearised: a `Dual`'s
/// first order is all a meshing's Jacobian reads).  `None` where the body cannot be solved there.
pub(crate) fn seen<T: Num>(k: &[f64], c: &[T]) -> Option<([T; 3], [T; 3], [T; 3])> {
    let (values, home, flat) = parts(k)?;
    let v = view(flat)?;
    if v.nf != 2 || c.len() != 3 + v.n_theta {
        return None;
    }
    let vals: Vec<f64> = c.iter().map(|x| x.val()).collect();
    let mut outer = vec![vals[0], vals[1]];
    outer.extend_from_slice(&vals[3..]);
    outer.extend_from_slice(values);
    // a marched surface whose own columns stand still (a meshing traced after the solve) moves in
    // its place alone, and there its derivatives are its next order, read off the march itself:
    // the march of their sensitivities to every column is many times as long
    let marched = !v.rates.is_empty();
    let r = if marched && !c[PLACE + 1..].iter().any(|x| x.moves()) {
        let r = read(flat, &outer, &home, Need::Curvature, false)?;
        let mut grad = vec![[[0.0; 3]; SLOTS]; PLACE + v.n_theta];
        for a in 0..PLACE {
            grad[a][..3].copy_from_slice(&[r.frame.d[a], r.frame.dd[0][a], r.frame.dd[1][a]]);
        }
        Read { grad: Some(grad), ..r }
    } else {
        read(flat, &outer, &home, Need::Tangent, c.iter().any(|x| x.moves()))?
    };
    // the place's two columns, then the body's, past the held roll
    let f = r.linear(|q| {
        let at = if q < PLACE { q } else { q + 1 };
        Some(c[at] - T::cst(vals[at]))
    });
    Some((f.x, unit(cross(f.d[0], f.d[1])), f.d[0]))
}

// Object file schema.
crate::record!(Body { flat });
