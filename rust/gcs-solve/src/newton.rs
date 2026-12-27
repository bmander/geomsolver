//! Powell's DogLeg (the default) and Levenberg–Marquardt, both minimising ½‖r(z)‖².
//!
//! The Gauss–Newton step is the *minimum-norm* least-squares solution of J p = −r, so
//! under-constrained sketches (the normal case while editing) move as little as possible —
//! least-change behaviour is what users expect from dragging.
//!
//! Dense path: the complete orthogonal decomposition in `linalg`, which also reports the rank.
//! Sparse path: the regularized normal equations (JᵀJ + εI) p = −g factored by LDLᵀ, which keeps
//! rank-deficient systems solvable; a document's solve refines that step toward the Gauss–Newton
//! step where ε holds it back (`refine`).
//!
//! Reference: Nocedal & Wright ch. 4 & 10; PlaneGCS's DogLeg.

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::linalg::{absmax, dot, lu_solve, min_norm_lstsq, norm, Mat};
use crate::sparse::Ata;
use crate::system::{System, DENSE_MAX};

const EPS_REL: f64 = 1e-12;
/// How far the regularisation may hold a document solve's step back — `ε‖d‖` against `‖g‖`, the
/// regularised step's error in the normal equations (`refine`) — and how many corrections may
/// take it there.
const REFINE_TOL: f64 = 1e-6;
const REFINE_MAX: usize = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    DogLeg,
    Lm,
}

impl Method {
    pub fn parse(s: &str) -> Option<Method> {
        match s {
            "dogleg" => Some(Method::DogLeg),
            "lm" => Some(Method::Lm),
            _ => None,
        }
    }
    pub fn as_str(self) -> &'static str {
        match self {
            Method::DogLeg => "dogleg",
            Method::Lm => "lm",
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Info {
    /// 0 ftol, 1 xtol, 2 gtol, 3 trust region collapsed, 4 max iterations, -1 failed.
    pub status: i32,
    pub nfev: i32,
    pub njev: i32,
    pub iterations: i32,
    /// Numerical rank of J at the solution, or -1 (sparse path).
    pub rank: i32,
}

pub fn status_message(status: i32) -> &'static str {
    match status {
        0 => "residual tolerance reached",
        1 => "step size below xtol",
        2 => "gradient below gtol",
        3 => "trust region collapsed / damping exhausted",
        4 => "max iterations reached",
        5 => "a bound does not hold",
        6 => "a line a relation reads only by its direction has no length",
        7 => "a stated orientation does not hold",
        8 => "a radius comes out negative",
        9 => "the drawing ran off, and holds only by the size it ran to",
        10 => "a limit along a parameter does not hold",
        11 => "no least of a number the drawing states is found",
        12 => "a place asked for on a trace is past where its motion stops",
        -1 => "failed",
        _ => "unknown",
    }
}

/// The Jacobian, dense or sparse, behind one interface.
struct JacCtx {
    dense: bool,
    /// Whether the sparse step is refined (`refine`): a document's solve, not a drag's frame.
    refine: bool,
    m: usize,
    n: usize,
    j: Mat,
    rank: i32,
}

impl JacCtx {
    fn eval(&mut self, sys: &mut System, z: &[f64]) {
        if self.dense {
            self.j = sys.jacobian_dense(z);
        } else {
            sys.compute_csr(z);
        }
    }

    fn jt_mul(&self, sys: &System, v: &[f64], out: &mut [f64]) {
        if self.dense {
            let r = self.j.mul_t_vec(v);
            out.copy_from_slice(&r);
        } else {
            sys.jt_mul_sparse(v, out);
        }
    }

    fn j_mul(&self, sys: &System, v: &[f64], out: &mut [f64]) {
        if self.dense {
            let r = self.j.mul_vec(v);
            out.copy_from_slice(&r);
        } else {
            sys.j_mul_sparse(v, out);
        }
    }

    /// p <- the Gauss–Newton step solving J p ≈ −r (minimum norm on the dense path).
    fn gn_step(&mut self, sys: &mut System, r: &[f64], g: &[f64], p: &mut [f64]) {
        if self.dense {
            self.rank = min_norm_step(&self.j, r, p);
            return;
        }
        let values: Vec<f64> = sys.csr_values().to_vec();
        self.rank = -1;
        let eps = normal_step(sys.ata_mut(), &values, g, p);
        if self.refine {
            refine(sys.ata_mut(), eps, g, p);
        }
    }
}

/// p <- the minimum-norm least-squares step solving J p ≈ −r, J dense — the dense path's
/// Gauss–Newton step; returns J's numerical rank.
pub(crate) fn min_norm_step(j: &Mat, r: &[f64], p: &mut [f64]) -> i32 {
    let b = Mat::from_vec(r.len(), 1, r.iter().map(|v| -v).collect());
    let (x, rank) = min_norm_lstsq(j, &b, 1e-12);
    p.copy_from_slice(&x.data);
    rank as i32
}

/// p <- the step solving the regularized normal equations (JᵀJ + εI) p = −g, J's values over
/// the structure `ata` was built on — the sparse path's Gauss–Newton step, which keeps a
/// rank-deficient system solvable.  ε is `EPS_REL` of JᵀJ's largest diagonal entry, and is
/// returned; NaN where the factorisation met a zero pivot.
pub(crate) fn normal_step(ata: &mut Ata, values: &[f64], g: &[f64], p: &mut [f64]) -> f64 {
    let n = p.len();
    let mut work = vec![0.0; n];
    ata.fill(values);
    ata.diag(&mut work);
    let mut dmax = 0.0f64;
    for i in 0..n {
        if work[i] > dmax {
            dmax = work[i];
        }
    }
    let mut eps = EPS_REL * dmax;
    if eps <= 0.0 {
        eps = 1e-30;
    }
    for i in 0..n {
        work[i] = eps;
        p[i] = -g[i];
    }
    if ata.solve(&work, p) { eps } else { f64::NAN }
}

/// **The regularised step, refined toward the Gauss–Newton step** (iterated Tikhonov): `ε` holds
/// back each direction of JᵀJ by `λ / (λ + ε)`, and one whose `λ` is near `ε` — a near-singular
/// combination in a drawing whose columns span eight orders (a spiral bevel's cutter lean beside
/// its lengths) — is taken a seventh of the way, so a DogLeg converging on it creeps the rest
/// of its iterations.  After `(JᵀJ + εI) p = −g`, the normal equations' error is `ε p`
/// exactly, and the correction that solves it, `(JᵀJ + εI) d = ε p`, leaves `ε d`: each round
/// one solve with the factorisation in hand, `p` taking `d`, while `ε‖d‖` is more than
/// `REFINE_TOL` of `‖g‖`, at most `REFINE_MAX` rounds.  A step `ε` barely holds back is left as
/// it was, to the bit; and as `g` has nothing along JᵀJ's null space, neither has a correction,
/// so the step stays the least change that `normal_step` makes it.
pub(crate) fn refine(ata: &Ata, eps: f64, g: &[f64], p: &mut [f64]) {
    if !eps.is_finite() {
        return;
    }
    let bar = REFINE_TOL * norm(g);
    let mut d: Vec<f64> = p.iter().map(|v| eps * v).collect();
    for _ in 0..REFINE_MAX {
        if !(norm(&d) > bar) {
            return;
        }
        ata.resolve(&mut d);
        for (pi, di) in p.iter_mut().zip(&d) {
            *pi += di;
        }
        for di in d.iter_mut() {
            *di *= eps;
        }
    }
}

/// What DogLeg needs of a system, so the trust-region loop is written once.
///
/// Two quite different things are minimised by it: the sketch's compiled `System` (sparse or
/// dense, thousands of rows) and the tiny rigid-motion systems a cluster merge produces (3k
/// unknowns, dense).  The loop below is the same for both — the only thing that differs is how a
/// Jacobian is applied and how a Gauss–Newton step is obtained.
pub trait TrustRegion {
    /// Unknowns.
    fn n(&self) -> usize;
    /// Residual rows.
    fn m(&self) -> usize;
    fn residuals_into(&mut self, z: &[f64], out: &mut [f64]);
    /// Prepare the Jacobian at `z` for the three operations below.
    fn jacobian_at(&mut self, z: &[f64]);
    /// out <- Jᵀ v
    fn jt_mul(&mut self, v: &[f64], out: &mut [f64]);
    /// out <- J v
    fn j_mul(&mut self, v: &[f64], out: &mut [f64]);
    /// p <- the Gauss–Newton step solving J p ≈ −r (minimum norm where the path reports a rank).
    fn gn_step(&mut self, r: &[f64], g: &[f64], p: &mut [f64]);
    /// Restrict a proposed step to a known domain before evaluating it. The default has
    /// no bounds. Implementations must not increase the step norm; convergence still
    /// requires the original residuals, including at a domain boundary.
    fn restrict_step(&self, _z: &[f64], _p: &mut [f64]) {}
    /// Numerical rank of J, or -1 where the path does not produce one.
    fn rank(&self) -> i32 {
        -1
    }
}

/// The Gauss–Newton step of a small dense `TrustRegion` whose `jacobian_at` filled `j`: the
/// minimum-norm solution of `J p ≈ −r` at `rcond`, or no step where `J` is not finite.
pub(crate) fn dense_gn_step(j: &crate::linalg::Mat, r: &[f64], p: &mut [f64], rcond: f64) {
    if !j.data.iter().all(|x| x.is_finite()) {
        p.fill(0.0);
        return;
    }
    let neg: Vec<f64> = r.iter().map(|v| -v).collect();
    let (step, _) = crate::linalg::min_norm_solve(j, &neg, rcond);
    p.copy_from_slice(&step);
}

/* -- a square block, by plain Newton ----------------------------------------------------------- */

/// A block with as many rows as unknowns, solved by `square` — a trace block at one place along
/// its curve (`locus.rs`).  Its rows are judged in their own units, so one tolerance serves a
/// block at any size.
pub trait Square {
    /// Unknowns, and rows.
    fn n(&self) -> usize;
    /// The unknowns as they stand, into `q`.
    fn get(&self, q: &mut Vec<f64>);
    /// Set the unknowns.
    fn put(&mut self, q: &[f64]);
    /// The residuals at the unknowns as they stand and, with `jac`, the Jacobian against them
    /// (`n × n`, row-major), read back through `residual` and `jacobian`.  Returns the worst
    /// residual in its own row's units; anything not finite where a row cannot be read.
    fn assemble(&mut self, jac: bool) -> f64;
    fn residual(&self) -> &[f64];
    fn jacobian(&self) -> &[f64];
}

/// When `square` stops, each in the rows' own units.
#[derive(Clone, Copy, Debug)]
pub struct SquareTol {
    /// Below this the block is solved outright.
    pub done: f64,
    /// A solve that ran out of downhill or of step is still accepted under this.
    pub ok: f64,
    /// A stall above this is a failure; at or below it the block is as solved as it need be.
    pub stall: f64,
    /// A step smaller than this fraction of the unknowns is no step.
    pub step_min: f64,
    pub max_iter: usize,
}

impl SquareTol {
    /// A trace block's and a boundary's: `ok` comfortably inside the outer system's own 1e-6, so
    /// a contact never reads as satisfied off the back of a sloppy inner solve.
    pub const BLOCK: SquareTol =
        SquareTol { done: 1e-12, ok: 1e-8, stall: 1e-10, step_min: 1e-14, max_iter: 30 };
}

/// A resumed solve's correction against the tangent that predicted it.  Below this fraction of
/// the predicted move the step is the continuation of the pose it started from; above it, the
/// step is something else.
pub const PREDICTED: f64 = 0.5;

/// Whether a resumed solve *continues* the pose it started from, or is a different branch Newton
/// happened to fall into: the correction it made against the move the tangent predicted (both
/// lengths), the one absolute term the inner solve's own accuracy at `scale`.  On the same branch
/// the correction is second order in the step; onto another it is the distance between them.
pub fn continues(corrected: f64, predicted: f64, scale: f64) -> bool {
    corrected <= PREDICTED * predicted + SquareTol::BLOCK.ok * scale
}

/// Which way round a square block stands, from its Jacobian factored (`linalg::lu_factor`): whether
/// its determinant is positive.  An assembly keeps it, so a step that turned it passed a place where
/// two assemblies meet, or a stretch with none (#1636): beside a fold the tangent is steep, and
/// `continues` alone takes the mirrored assembly across a narrow one for the branch it left.
pub fn orientation(n: usize, lu: &[f64], piv: &[usize]) -> bool {
    let turned = (0..n).filter(|&k| (lu[k * n + k] < 0.0) != (piv[k] != k)).count();
    turned % 2 == 0
}

/// The shortest step a traced body is carried by from where it is anchored, as a share of the
/// steps it sets out with: where one that short is not the same branch's (`continues`), the
/// body goes no further.
pub const SHORTEST: f64 = 1.0 / 1048576.0;

/// What `square` works in, held by the caller and reused, so a solve allocates nothing once warm.
#[derive(Default)]
pub struct SquareWork {
    lu: Vec<f64>,
    piv: Vec<usize>,
    rhs: Vec<f64>,
    q: Vec<f64>,
    trial: Vec<f64>,
}

/// Solve a square block by Newton from the unknowns it holds, each step backtracked when the
/// full one overshoots.  `true` when it converged; the unknowns are then the solution.
///
/// Not `dogleg`: the block is square, so the plain Newton step *is* the Gauss–Newton step; it
/// runs per residual evaluation inside a kernel (a trace contact), where dogleg's per-call
/// allocations are what `SquareWork` exists to avoid; and its convergence test is unit-relative
/// where dogleg's is absolute.
pub fn square<T: Square + ?Sized>(t: &mut T, w: &mut SquareWork, tol: SquareTol) -> bool {
    let n = t.n();
    let mut last = f64::INFINITY;
    for _ in 0..tol.max_iter {
        // the one full assembly per iteration; the trial steps below need only residuals
        let norm = t.assemble(true);
        if !norm.is_finite() {
            return false;
        }
        if norm <= tol.done {
            return true;
        }
        // solve J Δ = -r
        w.lu.clear();
        w.lu.extend_from_slice(t.jacobian());
        w.rhs.clear();
        w.rhs.extend(t.residual().iter().map(|&x| -x));
        if !crate::linalg::lu_factor(n, &mut w.lu, &mut w.piv) {
            return false;
        }
        crate::linalg::lu_apply(n, &w.lu, &w.piv, &mut w.rhs);
        // backtrack when a full step overshoots — the block is small, so a residual evaluation
        // costs less than a wasted outer iteration
        t.get(&mut w.q);
        let mut step = 1.0;
        let mut best = f64::INFINITY;
        for _ in 0..8 {
            w.trial.clear();
            w.trial.extend((0..n).map(|i| w.q[i] + step * w.rhs[i]));
            t.put(&w.trial);
            let nn = t.assemble(false);
            if nn.is_finite() && nn < norm {
                best = nn;
                break;
            }
            step *= 0.5;
        }
        if best.is_infinite() {
            // no step down from here: converged as far as it goes
            t.put(&w.q);
            return norm <= tol.ok;
        }
        let dq: f64 = w.rhs.iter().map(|d| d * d * step * step).sum::<f64>().sqrt();
        let qn: f64 = w.q.iter().map(|x| x * x).sum::<f64>().sqrt();
        if dq <= tol.step_min * (1.0 + qn) {
            return best <= tol.ok;
        }
        if best >= last * 0.999999 && best > tol.stall {
            // stalled without converging
            return false;
        }
        last = best;
    }
    last <= tol.stall
}

/// The stopping tolerances a trust-region run is given.
#[derive(Clone, Copy, Debug)]
pub struct Tol {
    /// max |r| below which the run has converged.
    pub ftol: f64,
    /// step norm, relative to ‖z‖, below which no progress is being made.
    pub xtol: f64,
    /// max |Jᵀr| below which the point is stationary.
    pub gtol: f64,
}

/// Powell's DogLeg on any `TrustRegion`.  `z` and `r` are updated in place; `r` must hold the
/// residuals at `z` on entry.
pub fn dogleg<T: TrustRegion + ?Sized>(
    t: &mut T,
    z: &mut [f64],
    r: &mut [f64],
    tol: Tol,
    max_iter: i32,
    max_nfev: i32,
) -> Info {
    let (m, n) = (t.m(), t.n());
    let mut g = vec![0.0; n];
    let mut p = vec![0.0; n];
    let mut p_gn = vec![0.0; n];
    let mut p_sd = vec![0.0; n];
    let mut z_new = vec![0.0; n];
    let mut r_new = vec![0.0; m.max(1)];
    let mut tmp = vec![0.0; m.max(1)];
    let (mut nfev, mut njev) = (1i32, 0i32);
    let mut status = 4;
    let mut it = 0i32;
    let mut delta = f64::INFINITY;
    while it < max_iter {
        if absmax(&r[..m]) < tol.ftol {
            status = 0;
            break;
        }
        t.jacobian_at(z);
        njev += 1;
        let f = 0.5 * dot(&r[..m], &r[..m]);
        t.jt_mul(&r[..m], &mut g);
        if absmax(&g) < tol.gtol {
            status = 2;
            break;
        }
        t.gn_step(&r[..m], &g, &mut p_gn);
        let gn_norm = norm(&p_gn);
        if gn_norm <= delta {
            p.copy_from_slice(&p_gn);
        } else {
            t.j_mul(&g, &mut tmp);
            let jg = dot(&tmp[..m], &tmp[..m]);
            let alpha = if jg > 0.0 { dot(&g, &g) / jg } else { 0.0 };
            for i in 0..n {
                p_sd[i] = -alpha * g[i];
            }
            let sd_norm = norm(&p_sd);
            if sd_norm >= delta {
                let f2 = if sd_norm > 0.0 { delta / sd_norm } else { 0.0 };
                for i in 0..n {
                    p[i] = p_sd[i] * f2;
                }
            } else {
                let (mut aa, mut bb) = (0.0, 0.0);
                for i in 0..n {
                    let d = p_gn[i] - p_sd[i];
                    aa += d * d;
                    bb += 2.0 * p_sd[i] * d;
                }
                let cc = sd_norm * sd_norm - delta * delta;
                let disc = bb * bb - 4.0 * aa * cc;
                let tau =
                    if aa > 0.0 { (-bb + disc.max(0.0).sqrt()) / (2.0 * aa) } else { 0.0 };
                for i in 0..n {
                    p[i] = p_sd[i] + tau * (p_gn[i] - p_sd[i]);
                }
            }
        }
        t.restrict_step(z, &mut p);
        let pnorm = norm(&p);
        if pnorm < tol.xtol * (1.0 + norm(z)) {
            status = 1;
            break;
        }
        for i in 0..n {
            z_new[i] = z[i] + p[i];
        }
        t.residuals_into(&z_new, &mut r_new[..m]);
        nfev += 1;
        let f_new = 0.5 * dot(&r_new[..m], &r_new[..m]);
        t.j_mul(&p, &mut tmp);
        let mut lin = 0.0;
        for i in 0..m {
            let v = r[i] + tmp[i];
            lin += v * v;
        }
        let pred = f - 0.5 * lin;
        let rho = if pred > 0.0 {
            (f - f_new) / pred
        } else if f_new < f {
            1.0
        } else {
            -1.0
        };
        if rho > 0.0 {
            z.copy_from_slice(&z_new);
            r[..m].copy_from_slice(&r_new[..m]);
            if rho > 0.75 {
                if delta.is_finite() {
                    delta = delta.max(3.0 * pnorm);
                }
            } else if rho < 0.25 {
                delta = 0.5 * pnorm;
            }
        } else {
            delta = 0.25 * pnorm;
        }
        if delta < 1e-15 * (1.0 + norm(z)) {
            status = 3;
            it += 1;
            break;
        }
        if nfev >= max_nfev {
            status = 4;
            it += 1;
            break;
        }
        it += 1;
    }
    Info { status, nfev, njev, iterations: it, rank: t.rank() }
}

/// The sketch's compiled `System` as a `TrustRegion`: the Jacobian is sparse or dense by size.
struct SysTr<'a> {
    sys: &'a mut System,
    c: JacCtx,
}

impl TrustRegion for SysTr<'_> {
    fn n(&self) -> usize {
        self.c.n
    }
    fn m(&self) -> usize {
        self.c.m
    }
    fn residuals_into(&mut self, z: &[f64], out: &mut [f64]) {
        self.sys.residuals_into(z, out);
    }
    fn jacobian_at(&mut self, z: &[f64]) {
        self.c.eval(self.sys, z);
    }
    fn jt_mul(&mut self, v: &[f64], out: &mut [f64]) {
        self.c.jt_mul(self.sys, v, out);
    }
    fn j_mul(&mut self, v: &[f64], out: &mut [f64]) {
        self.c.j_mul(self.sys, v, out);
    }
    fn gn_step(&mut self, r: &[f64], g: &[f64], p: &mut [f64]) {
        self.c.gn_step(self.sys, r, g, p);
    }
    fn rank(&self) -> i32 {
        self.c.rank
    }
}

fn lm_core(
    sys: &mut System,
    c: &mut JacCtx,
    z: &mut [f64],
    r: &mut [f64],
    ftol: f64,
    xtol: f64,
    gtol: f64,
    max_iter: i32,
    max_nfev: i32,
) -> Info {
    const TAU0: f64 = 1e-8;
    let (m, n) = (c.m, c.n);
    let mut g = vec![0.0; n];
    let mut p = vec![0.0; n];
    let mut d = vec![0.0; n];
    let mut damp = vec![0.0; n];
    let mut z_new = vec![0.0; n];
    let mut r_new = vec![0.0; m.max(1)];
    let mut a = if c.dense { vec![0.0; n * n] } else { Vec::new() };
    let mut ad = if c.dense { vec![0.0; n * n] } else { Vec::new() };
    let (mut nfev, mut njev) = (1i32, 0i32);
    let mut status = 4;
    let mut it = 0i32;
    let (mut lam, mut nu) = (-1.0f64, 2.0f64);
    'outer: while it < max_iter {
        if absmax(r) < ftol {
            status = 0;
            break;
        }
        c.eval(sys, z);
        njev += 1;
        c.jt_mul(sys, r, &mut g);
        if absmax(&g) < gtol {
            status = 2;
            break;
        }
        if c.dense {
            for i in 0..n {
                for j in 0..n {
                    let mut s = 0.0;
                    for kr in 0..m {
                        s += c.j.data[kr * n + i] * c.j.data[kr * n + j];
                    }
                    a[i * n + j] = s;
                }
            }
            for i in 0..n {
                d[i] = a[i * n + i];
            }
        } else {
            let values: Vec<f64> = sys.csr_values().to_vec();
            let ata = sys.ata_mut();
            ata.fill(&values);
            ata.diag(&mut d);
        }
        let mut dmax = 0.0f64;
        for i in 0..n {
            if d[i] > dmax {
                dmax = d[i];
            }
        }
        let floor = if dmax > 0.0 { 1e-8 * dmax } else { 1e-8 };
        for i in 0..n {
            if d[i] < floor {
                d[i] = floor;
            }
        }
        if lam < 0.0 {
            lam = TAU0 * if dmax > 0.0 { dmax } else { 1.0 };
        }
        let f = 0.5 * dot(r, r);
        loop {
            for i in 0..n {
                damp[i] = lam * d[i];
            }
            let bad;
            if c.dense {
                ad.copy_from_slice(&a);
                for i in 0..n {
                    ad[i * n + i] += damp[i];
                }
                for i in 0..n {
                    p[i] = -g[i];
                }
                bad = !lu_solve(n, &mut ad, &mut p);
            } else {
                for i in 0..n {
                    p[i] = -g[i];
                }
                bad = !sys.ata_mut().solve(&damp, &mut p);
            }
            if bad {
                lam *= nu;
                nu *= 2.0;
                if lam > 1e32 {
                    status = 3;
                    break 'outer;
                }
                continue;
            }
            let pnorm = norm(&p);
            if pnorm < xtol * (1.0 + norm(z)) {
                status = 1;
                break 'outer;
            }
            for i in 0..n {
                z_new[i] = z[i] + p[i];
            }
            sys.residuals_into(&z_new, &mut r_new[..m]);
            nfev += 1;
            let f_new = 0.5 * dot(&r_new[..m], &r_new[..m]);
            let mut pred = 0.0;
            for i in 0..n {
                pred += p[i] * (damp[i] * p[i] - g[i]);
            }
            pred *= 0.5;
            let rho = if pred > 0.0 { (f - f_new) / pred } else { -1.0 };
            if rho > 0.0 {
                z.copy_from_slice(&z_new);
                r[..m].copy_from_slice(&r_new[..m]);
                let t = 1.0 - (2.0 * rho - 1.0).dpowi(3);
                lam *= t.max(1.0 / 3.0);
                nu = 2.0;
                break;
            }
            lam *= nu;
            nu *= 2.0;
            if nfev >= max_nfev || lam > 1e32 {
                status = if nfev >= max_nfev { 4 } else { 3 };
                it += 1;
                break 'outer;
            }
        }
        it += 1;
    }
    Info { status, nfev, njev, iterations: it, rank: -1 }
}

/// Minimise ½‖r(z)‖² from `z` (updated in place).  `dense = None` picks by size; `refine`, a
/// document's solve, has the sparse step refined toward the Gauss–Newton step (`refine`).
pub fn solve_system(
    sys: &mut System,
    method: Method,
    ftol: f64,
    xtol: f64,
    gtol: f64,
    max_iter: i32,
    max_nfev: i32,
    dense: Option<bool>,
    refine: bool,
    z: &mut [f64],
) -> Info {
    if sys.n_free == 0 || sys.n_res == 0 {
        return Info { status: 0, nfev: 1, njev: 0, iterations: 0, rank: -1 };
    }
    let dense = dense.unwrap_or(sys.n_free <= DENSE_MAX);
    let max_nfev = if max_nfev <= 0 { 4 * max_iter } else { max_nfev };
    let mut ctx =
        JacCtx { dense, refine, m: sys.n_res, n: sys.n_free, j: Mat::zeros(0, 0), rank: -1 };
    let mut r = sys.residuals(z);
    let info = if method == Method::Lm {
        lm_core(sys, &mut ctx, z, &mut r, ftol, xtol, gtol, max_iter, max_nfev)
    } else {
        let mut t = SysTr { sys, c: ctx };
        dogleg(&mut t, z, &mut r, Tol { ftol, xtol, gtol }, max_iter, max_nfev)
    };
    // leave the core's x in step with the returned z
    let _ = sys.residuals(z);
    info
}
