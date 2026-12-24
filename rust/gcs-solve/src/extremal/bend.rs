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
use crate::{ode, tape};

/// The state's width: the point, the direction, the force and the moment.
const N: usize = 6;
const NN: usize = N * N;
/// The outer columns: `a`, `b`, the length, the two directions.
pub const OUTER: usize = 7;
/// The unknowns: the force and the moment where the curve starts, and each later piece's state.
const Q: usize = 3 + N * (SEGMENTS - 1);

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

/* -- the boundary-value problem ----------------------------------------------------------- */

#[derive(Clone, Copy, Debug)]
pub struct Node {
    pub s: f64,
    pub z: [f64; N],
    pub kappa: f64,
    /// The sensitivity to the piece's start, row-major.
    pub phi: [f64; NN],
}

/// A solved shape: the unknowns, each piece's nodes, and the unknowns' derivative in the outer
/// columns (`Q × OUTER`, row-major).
#[derive(Clone, Debug)]
pub struct Bent {
    q: Vec<f64>,
    pub pieces: Vec<Vec<Node>>,
    dq: Vec<f64>,
}

const IDENTITY: [f64; NN] = {
    let mut m = [0.0; NN];
    let mut i = 0;
    while i < N {
        m[i * (N + 1)] = 1.0;
        i += 1;
    }
    m
};

fn node(s: f64, y: &[f64], kappa: f64, sens: bool) -> Node {
    let mut phi = IDENTITY;
    if sens {
        phi.copy_from_slice(&y[N..N + NN]);
    }
    Node { s, z: std::array::from_fn(|i| y[i]), kappa, phi }
}

/// What each of the state's numbers is measured against, for a curve `len` long.
fn scales(z: &[f64], len: f64, h: f64) -> [f64; N] {
    let force = z[3].dhypot(z[4]).max(z[5].abs() / len).max(h.abs()).max(1e-300);
    [len, len, 1.0, force, force, force * len]
}

fn integrate(
    lag: &Lagrangian, s0: f64, z0: &[f64; N], kappa: f64, len: f64, scale: f64,
) -> Option<Vec<Node>> {
    let mut flow = Flow::new(lag, kappa);
    let h = flow.at(z0, false)?.h;
    let y = [z0.as_slice(), &IDENTITY].concat();
    let set = ode::Settings::default();
    let path = ode::march(&mut flow, s0, &y, N, len, &scales(z0, scale, h), &set).ok()?;
    Some(path.nodes.iter().map(|n| node(n.u, &n.y, n.branch, true)).collect())
}

/// The state at `s` within a piece: one step from the node before it.
fn within(lag: &Lagrangian, piece: &[Node], s: f64, scale: f64, sens: bool) -> Option<Node> {
    let n = piece[piece.partition_point(|n| n.s <= s).saturating_sub(1)];
    let h = s - n.s;
    if h <= 0.0 {
        return Some(n);
    }
    let mut flow = Flow::new(lag, n.kappa);
    let m = if sens { N } else { 0 };
    let y = [n.z.as_slice(), &n.phi].concat();
    let mut out = vec![0.0; N * (1 + m)];
    let mut w = ode::Work::new(N, m, &ode::Settings::default());
    let hh = flow.at(&n.z, false)?.h;
    ode::step(&mut flow, &mut w, n.s, &y[..N * (1 + m)], h, &scales(&n.z, scale, hh), &mut out)?;
    let kappa = flow.at(&out[..N], false)?.kappa;
    Some(node(s, &out, kappa, sens))
}

fn turns(e: &Ends) -> [f64; 2] {
    e.turns.unwrap_or_default()
}

/// The rows at one set of unknowns, what each is measured against, and their Jacobians.
struct Eval {
    r: Vec<f64>,
    w: Vec<f64>,
    jq: Vec<f64>,
    jo: Vec<f64>,
    pieces: Vec<Vec<Node>>,
}

/// Piece `m`'s starting state; where it sits in the unknowns, and which outer columns it is.
fn start(q: &[f64], e: &Ends, m: usize) -> ([f64; N], [Slot; N]) {
    if m == 0 {
        let at = [Slot::O(0), Slot::O(1), Slot::O(5), Slot::Q(0), Slot::Q(1), Slot::Q(2)];
        return ([e.a[0], e.a[1], turns(e)[0], q[0], q[1], q[2]], at);
    }
    let n = 3 + N * (m - 1);
    (std::array::from_fn(|c| q[n + c]), std::array::from_fn(|c| Slot::Q(n + c)))
}

#[derive(Clone, Copy)]
enum Slot {
    Q(usize),
    O(usize),
}

fn eval(lag: &Lagrangian, e: &Ends, q: &[f64], kappas: &[f64]) -> Option<Eval> {
    let h = e.len / SEGMENTS as f64;
    let scale = e.scale();
    let mut out = Eval { r: Vec::with_capacity(Q), w: Vec::with_capacity(Q), jq: vec![0.0; Q * Q],
                         jo: vec![0.0; Q * OUTER], pieces: Vec::with_capacity(SEGMENTS) };
    for m in 0..SEGMENTS {
        let (z0, at) = start(q, e, m);
        let piece = integrate(lag, h * m as f64, &z0, kappas[m], h, scale)?;
        let end = *piece.last()?;
        let p = Flow::new(lag, end.kappa).at(&end.z, false)?;
        let f = p.flow();
        let last = m + 1 == SEGMENTS;
        let (next, next_at) = if last {
            ([e.b[0], e.b[1], turns(e)[1], 0.0, 0.0, 0.0],
             [Slot::O(2), Slot::O(3), Slot::O(6), Slot::O(0), Slot::O(0), Slot::O(0)])
        } else {
            start(q, e, m + 1)
        };
        let w = scales(&end.z, scale, p.h);
        for c in 0..if last { 3 } else { N } {
            let row = out.r.len();
            out.r.push(end.z[c] - next[c]);
            out.w.push(w[c]);
            let mut put = |s: Slot, v: f64| match s {
                Slot::Q(i) => out.jq[row * Q + i] += v,
                Slot::O(i) => out.jo[row * OUTER + i] += v,
            };
            for (cc, &s) in at.iter().enumerate() {
                put(s, end.phi[c * N + cc]);
            }
            put(next_at[c], -1.0);
            // the piece's length is the curve's
            put(Slot::O(4), f[c] / SEGMENTS as f64);
        }
        out.pieces.push(piece);
    }
    Some(out)
}

const DONE: f64 = 1e-12;
const GOOD: f64 = 1e-9;
/// From the arc, damped as far as it takes; along a walk, whole steps or a shorter walk.
const COLD: (usize, f64) = (40, 1e-6);
const WARM: (usize, f64) = (8, 0.5);

fn norm(e: &Eval) -> f64 {
    e.r.iter().zip(&e.w).map(|(r, w)| (r / w).abs()).fold(0.0, f64::max)
}

fn merit(e: &Eval) -> f64 {
    e.r.iter().zip(&e.w).map(|(r, w)| (r / w) * (r / w)).sum()
}

fn kappas(pieces: &[Vec<Node>]) -> Vec<f64> {
    pieces.iter().map(|p| p[0].kappa).collect()
}

/// Newton from `q` in at most `most` steps, each damped by halving no further than `least`, and
/// the shape it comes to.
fn settle(
    lag: &Lagrangian, ends: &Ends, mut q: Vec<f64>, from: &[f64], (most, least): (usize, f64),
) -> Option<Bent> {
    let mut e = eval(lag, ends, &q, from)?;
    let mut piv = Vec::new();
    for _ in 0..most {
        if norm(&e) <= DONE {
            break;
        }
        let m0 = merit(&e);
        let mut a = e.jq.clone();
        if !crate::linalg::lu_factor(Q, &mut a, &mut piv) {
            return None;
        }
        let mut dq: Vec<f64> = e.r.iter().map(|v| -v).collect();
        crate::linalg::lu_apply(Q, &a, &piv, &mut dq);
        let from = kappas(&e.pieces);
        let mut t = 1.0;
        let mut next = None;
        while t >= least {
            let trial: Vec<f64> = q.iter().zip(&dq).map(|(a, b)| a + t * b).collect();
            let less = |et: &Eval| merit(et) < m0 * (1.0 - 0.5 * t);
            if let Some(et) = eval(lag, ends, &trial, &from).filter(less) {
                next = Some((trial, et));
                break;
            }
            t *= 0.5;
        }
        let Some((trial, et)) = next else { break };
        (q, e) = (trial, et);
    }
    if !(norm(&e) <= GOOD) {
        return None;
    }
    let mut a = e.jq;
    if !crate::linalg::lu_factor(Q, &mut a, &mut piv) {
        return None;
    }
    let mut dq = vec![0.0; Q * OUTER];
    for c in 0..OUTER {
        let mut col: Vec<f64> = (0..Q).map(|r| -e.jo[r * OUTER + c]).collect();
        crate::linalg::lu_apply(Q, &a, &piv, &mut col);
        for (r, v) in col.into_iter().enumerate() {
            dq[r * OUTER + c] = v;
        }
    }
    Some(Bent { q, pieces: e.pieces, dq })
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
    let b = settle(lag, &from, q, &[k; SEGMENTS], COLD)?;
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

/// From one shape to another's ends along the straight path between their columns, each step
/// predicted along the shape's derivative and corrected, halved where a correction fails.
fn walk(lag: &Lagrangian, e0: &Ends, b0: &Bent, e1: &Ends) -> Option<Bent> {
    let (o0, o1) = (e0.outer(), e1.outer());
    let (mut at, mut cur) = (o0.clone(), b0.clone());
    if o0 == o1 {
        return Some(cur);
    }
    let (mut done, mut step) = (0.0f64, 1.0f64);
    while done < 1.0 {
        if step < 1.0 / 256.0 {
            return None;
        }
        let f = if done + step >= 1.0 { 1.0 } else { done + step };
        let o: Vec<f64> = if f == 1.0 { o1.clone() } else {
            o0.iter().zip(&o1).map(|(a, b)| a + f * (b - a)).collect()
        };
        let q: Vec<f64> = (0..Q)
            .map(|r| cur.q[r] + (0..OUTER).map(|c| cur.dq[r * OUTER + c] * (o[c] - at[c])).sum::<f64>())
            .collect();
        match settle(lag, &Ends::bent(&o), q, &kappas(&cur.pieces), WARM) {
            Some(b) => {
                (cur, at, done) = (b, o, f);
                step *= 1.5;
            }
            None => step *= 0.5,
        }
    }
    Some(cur)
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
        let w = scales(&start.z, e.scale(), start.point.h)[5];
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
/// (`N × (1 + OUTER)`, row-major).
pub struct At {
    pub z: [f64; N],
    pub dz: Vec<f64>,
    pub f: [f64; N],
    pub point: Point,
}

pub fn at(lag: &Lagrangian, e: &Ends, b: &Bent, u: f64, deriv: bool) -> Option<At> {
    let s = (u * e.len).clamp(0.0, e.len);
    let h = e.len / SEGMENTS as f64;
    let m = ((s / h).floor() as usize).min(SEGMENTS - 1);
    let n = within(lag, &b.pieces[m], s, e.scale(), deriv)?;
    let point = Flow::new(lag, n.kappa).at(&n.z, deriv)?;
    let f = point.flow();
    const W: usize = 1 + OUTER;
    let mut dz = vec![0.0; if deriv { N * W } else { 0 }];
    if deriv {
        let (_, slots) = start(&b.q, e, m);
        for i in 0..N {
            let row = &mut dz[i * W..(i + 1) * W];
            row[0] = f[i] * e.len;
            // `s = uL` moves with the length, and so does where the piece starts
            row[5] += f[i] * (u - m as f64 / SEGMENTS as f64);
            for (c, &slot) in slots.iter().enumerate() {
                let w = n.phi[i * N + c];
                match slot {
                    Slot::O(o) => row[1 + o] += w,
                    Slot::Q(r) => (0..OUTER).for_each(|o| row[1 + o] += w * b.dq[r * OUTER + o]),
                }
            }
        }
    }
    Some(At { z: n.z, dz, f, point })
}

/* -- the second order --------------------------------------------------------------------- */

/// Points conjugate to the curve's start before its end, its ends held in place and direction:
/// sign changes of `det ∂(x, y, θ)/∂(λ, m)` along it.  `None` where its end is itself conjugate.
pub fn conjugate(lag: &Lagrangian, e: &Ends, b: &Bent) -> Option<usize> {
    let mut start = IDENTITY;
    let (mut last, mut changes, mut end) = (0.0f64, 0usize, 0.0f64);
    for piece in &b.pieces {
        let mut total = start;
        for w in piece.windows(2) {
            for q in 1..=4 {
                let n = if q == 4 { w[1] } else {
                    within(lag, piece, w[0].s + (w[1].s - w[0].s) * q as f64 / 4.0, e.scale(), true)?
                };
                total = std::array::from_fn(|ij| {
                    (0..N).map(|k| n.phi[ij / N * N + k] * start[k * N + ij % N]).sum()
                });
                let d = turned(&total);
                if d.abs() > 1e-10 {
                    if last != 0.0 && d.signum() != last.signum() {
                        changes += 1;
                    }
                    last = d;
                }
                end = d;
            }
        }
        start = total;
    }
    (end.abs() > 1e-10).then_some(changes)
}

/// The determinant of the state's point and direction over the starting costate, each row and
/// then each column measured against its own size, so what is left is how near they are to
/// dependent.
fn turned(m: &[f64; NN]) -> f64 {
    let mut a: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| m[i * N + 3 + j]));
    let norm = |v: [f64; 3]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
    for _ in 0..3 {
        for j in 0..3 {
            let n = norm([a[0][j], a[1][j], a[2][j]]);
            if n == 0.0 {
                return 0.0;
            }
            a.iter_mut().for_each(|r| r[j] /= n);
        }
        for r in &mut a {
            let n = norm(*r);
            if n == 0.0 {
                return 0.0;
            }
            r.iter_mut().for_each(|x| *x /= n);
        }
    }
    crate::space::dot(a[0], crate::space::cross(a[1], a[2]))
}

/// The energy's Hessian in what the drawing leaves the curve to choose — the directions of its
/// ends (`free`) and its length (`free_len`) — by its eigenvalues.  Its gradient is the moments,
/// `m(0)` and `−m(L)`, and `H`, whose derivatives the shape carries.
pub fn choices(lag: &Lagrangian, e: &Ends, b: &Bent, free: [bool; 2], free_len: bool) -> Option<Vec<f64>> {
    let (s, t) = (at(lag, e, b, 0.0, true)?, at(lag, e, b, 1.0, true)?);
    const W: usize = 1 + OUTER;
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

