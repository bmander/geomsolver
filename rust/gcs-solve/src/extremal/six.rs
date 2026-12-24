//! **The shooting of a problem of three coordinates and their three costates** (#136, #138): what a
//! curve that bends in its plane (`bend`, `(x, y, θ)`) and one in space (`space`, `(x, y, z)`)
//! have in common.  The coordinates are given where the curve starts and where it ends; the
//! costates where it starts are what is solved for.  Multiple shooting over `SEGMENTS` equal pieces
//! of the length, with no stop, each integrated with its sensitivities.
//!
//! A `Law` says the rest: the flow, and which of the problem's `OUTER` columns each coordinate is
//! at either end.

#[allow(unused_imports)]
use crate::fmath::Det;
use super::flow::Lagrangian;
use super::shoot::SEGMENTS;
use crate::ode::{self, Rate};

/// The state's width: three coordinates, then their costates.
pub const N: usize = 6;
const NN: usize = N * N;
/// The outer columns: the three coordinates at each end, and the length.
pub const OUTER: usize = 7;
/// The unknowns: the costates where the curve starts, and each later piece's state.
pub const Q: usize = 3 + N * (SEGMENTS - 1);

/// The flow at one state: its rate, `H` there and `∂H/∂z`.
#[derive(Clone, Copy, Debug)]
pub struct Point {
    pub f: [f64; N],
    pub h: f64,
    pub hz: [f64; N],
}

/// A problem: a flow over `N` numbers, its branch what an algebraic condition of it was last
/// solved at.
pub trait Law {
    type Branch: Copy;
    type Flow<'a>: ode::Rate<Branch = Self::Branch>;
    /// The outer column each coordinate is where the curve starts, where it ends, and the length's.
    const FROM: [usize; 3];
    const TO: [usize; 3];
    const LEN: usize;

    fn flow(lag: &Lagrangian, branch: Self::Branch) -> Self::Flow<'_>;
    /// The flow at `z`, its branch moved there.
    fn point(flow: &mut Self::Flow<'_>, z: &[f64]) -> Option<Point>;
    /// What each of the state's numbers is measured against, for a curve `len` long.
    fn scales(z: &[f64], len: f64, h: f64) -> [f64; N];
}

/* -- the boundary-value problem ----------------------------------------------------------- */

#[derive(Clone, Copy, Debug)]
pub struct Node<B> {
    pub s: f64,
    pub z: [f64; N],
    pub branch: B,
    /// The sensitivity to the piece's start, row-major.
    pub phi: [f64; NN],
}

/// A solved shape: the unknowns, each piece's nodes, and the unknowns' derivative in the outer
/// columns (`Q × OUTER`, row-major).
#[derive(Clone, Debug)]
pub struct Shot<B> {
    pub q: Vec<f64>,
    pub pieces: Vec<Vec<Node<B>>>,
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

fn node<B>(s: f64, y: &[f64], branch: B, sens: bool) -> Node<B> {
    let mut phi = IDENTITY;
    if sens {
        phi.copy_from_slice(&y[N..N + NN]);
    }
    Node { s, z: std::array::from_fn(|i| y[i]), branch, phi }
}

fn integrate<L: Law>(
    lag: &Lagrangian, s0: f64, z0: &[f64; N], branch: L::Branch, len: f64, scale: f64,
) -> Option<Vec<Node<L::Branch>>> {
    let mut flow = L::flow(lag, branch);
    let h = L::point(&mut flow, z0)?.h;
    let y = [z0.as_slice(), &IDENTITY].concat();
    let set = ode::Settings::default();
    let path = ode::march(&mut flow, s0, &y, N, len, &L::scales(z0, scale, h), &set).ok()?;
    Some(path.nodes.iter().map(|n| node(n.u, &n.y, n.branch, true)).collect())
}

/// The state at `s` within a piece: one step from the node before it.
fn within<L: Law>(
    lag: &Lagrangian, piece: &[Node<L::Branch>], s: f64, scale: f64, sens: bool,
) -> Option<Node<L::Branch>> {
    let n = piece[piece.partition_point(|n| n.s <= s).saturating_sub(1)];
    let h = s - n.s;
    if h <= 0.0 {
        return Some(n);
    }
    let mut flow = L::flow(lag, n.branch);
    let m = if sens { N } else { 0 };
    let y = [n.z.as_slice(), &n.phi].concat();
    let mut out = vec![0.0; N * (1 + m)];
    let mut w = ode::Work::new(N, m, &ode::Settings::default());
    let hh = L::point(&mut flow, &n.z)?.h;
    ode::step(&mut flow, &mut w, n.s, &y[..N * (1 + m)], h, &L::scales(&n.z, scale, hh), &mut out)?;
    L::point(&mut flow, &out[..N])?;
    Some(node(s, &out, flow.branch(), sens))
}

/// The rows at one set of unknowns, what each is measured against, and their Jacobians.
struct Eval<B> {
    r: Vec<f64>,
    w: Vec<f64>,
    jq: Vec<f64>,
    jo: Vec<f64>,
    pieces: Vec<Vec<Node<B>>>,
}

/// Piece `m`'s starting state; where it sits in the unknowns, and which outer columns it is.
fn start<L: Law>(q: &[f64], o: &[f64; OUTER], m: usize) -> ([f64; N], [Slot; N]) {
    if m == 0 {
        return (std::array::from_fn(|i| if i < 3 { o[L::FROM[i]] } else { q[i - 3] }),
                std::array::from_fn(|i| if i < 3 { Slot::O(L::FROM[i]) } else { Slot::Q(i - 3) }));
    }
    let n = 3 + N * (m - 1);
    (std::array::from_fn(|c| q[n + c]), std::array::from_fn(|c| Slot::Q(n + c)))
}

#[derive(Clone, Copy)]
enum Slot {
    Q(usize),
    O(usize),
}

fn eval<L: Law>(lag: &Lagrangian, o: &[f64; OUTER], q: &[f64], from: &[L::Branch]) -> Option<Eval<L::Branch>> {
    let h = o[L::LEN] / SEGMENTS as f64;
    let scale = o[L::LEN].max(1e-300);
    let mut out = Eval { r: Vec::with_capacity(Q), w: Vec::with_capacity(Q), jq: vec![0.0; Q * Q],
                         jo: vec![0.0; Q * OUTER], pieces: Vec::with_capacity(SEGMENTS) };
    for m in 0..SEGMENTS {
        let (z0, at) = start::<L>(q, o, m);
        let piece = integrate::<L>(lag, h * m as f64, &z0, from[m], h, scale)?;
        let end = *piece.last()?;
        let p = L::point(&mut L::flow(lag, end.branch), &end.z)?;
        let f = p.f;
        let last = m + 1 == SEGMENTS;
        let (next, next_at) = if last {
            (std::array::from_fn(|i| if i < 3 { o[L::TO[i]] } else { 0.0 }),
             std::array::from_fn(|i| Slot::O(if i < 3 { L::TO[i] } else { 0 })))
        } else {
            start::<L>(q, o, m + 1)
        };
        let w = L::scales(&end.z, scale, p.h);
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
            put(Slot::O(L::LEN), f[c] / SEGMENTS as f64);
        }
        out.pieces.push(piece);
    }
    Some(out)
}

const DONE: f64 = 1e-12;
const GOOD: f64 = 1e-9;
/// From the arc, damped as far as it takes; along a walk, whole steps or a shorter walk.
pub const COLD: (usize, f64) = (40, 1e-6);
const WARM: (usize, f64) = (8, 0.5);

fn norm<B>(e: &Eval<B>) -> f64 {
    e.r.iter().zip(&e.w).map(|(r, w)| (r / w).abs()).fold(0.0, f64::max)
}

fn merit<B>(e: &Eval<B>) -> f64 {
    e.r.iter().zip(&e.w).map(|(r, w)| (r / w) * (r / w)).sum()
}

fn branches<B: Copy>(pieces: &[Vec<Node<B>>]) -> Vec<B> {
    pieces.iter().map(|p| p[0].branch).collect()
}

/// Newton from `q` in at most `most` steps, each damped by halving no further than `least`, and
/// the shape it comes to.
pub fn settle<L: Law>(
    lag: &Lagrangian, o: &[f64; OUTER], mut q: Vec<f64>, from: &[L::Branch],
    (most, least): (usize, f64),
) -> Option<Shot<L::Branch>> {
    let mut e = eval::<L>(lag, o, &q, from)?;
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
        let from = branches(&e.pieces);
        let mut t = 1.0;
        let mut next = None;
        while t >= least {
            let trial: Vec<f64> = q.iter().zip(&dq).map(|(a, b)| a + t * b).collect();
            let less = |et: &Eval<L::Branch>| merit(et) < m0 * (1.0 - 0.5 * t);
            if let Some(et) = eval::<L>(lag, o, &trial, &from).filter(less) {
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
    Some(Shot { q, pieces: e.pieces, dq })
}

/// From one shape to another's ends along the straight path between their columns, each step
/// predicted along the shape's derivative and corrected, halved where a correction fails.
pub fn walk<L: Law>(
    lag: &Lagrangian, o0: &[f64; OUTER], b0: &Shot<L::Branch>, o1: &[f64; OUTER],
) -> Option<Shot<L::Branch>> {
    let (mut at, mut cur) = (*o0, b0.clone());
    if o0 == o1 {
        return Some(cur);
    }
    let (mut done, mut step) = (0.0f64, 1.0f64);
    while done < 1.0 {
        if step < 1.0 / 256.0 {
            return None;
        }
        let f = if done + step >= 1.0 { 1.0 } else { done + step };
        let o: [f64; OUTER] =
            if f == 1.0 { *o1 } else { std::array::from_fn(|c| o0[c] + f * (o1[c] - o0[c])) };
        let q: Vec<f64> = (0..Q)
            .map(|r| cur.q[r] + (0..OUTER).map(|c| cur.dq[r * OUTER + c] * (o[c] - at[c])).sum::<f64>())
            .collect();
        match settle::<L>(lag, &o, q, &branches(&cur.pieces), WARM) {
            Some(b) => {
                (cur, at, done) = (b, o, f);
                step *= 1.5;
            }
            None => step *= 0.5,
        }
    }
    Some(cur)
}

/* -- reading a shape ---------------------------------------------------------------------- */

/// How wide a row of a state's derivative is: `u`, then the outer columns.
pub const W: usize = 1 + OUTER;

/// The state at `u` in [0, 1], and — where asked — its derivative over `u` and the outer columns
/// (`N × W`, row-major).
pub struct At<B> {
    pub z: [f64; N],
    pub dz: Vec<f64>,
    pub point: Point,
    pub branch: B,
}

pub fn at<L: Law>(
    lag: &Lagrangian, o: &[f64; OUTER], b: &Shot<L::Branch>, u: f64, deriv: bool,
) -> Option<At<L::Branch>> {
    let len = o[L::LEN];
    let s = (u * len).clamp(0.0, len);
    let h = len / SEGMENTS as f64;
    let m = ((s / h).floor() as usize).min(SEGMENTS - 1);
    let n = within::<L>(lag, &b.pieces[m], s, len, deriv)?;
    let mut flow = L::flow(lag, n.branch);
    let point = L::point(&mut flow, &n.z)?;
    let f = point.f;
    let mut dz = vec![0.0; if deriv { N * W } else { 0 }];
    if deriv {
        let (_, slots) = start::<L>(&b.q, o, m);
        for i in 0..N {
            let row = &mut dz[i * W..(i + 1) * W];
            row[0] = f[i] * len;
            // `s = uL` moves with the length, and so does where the piece starts
            row[1 + L::LEN] += f[i] * (u - m as f64 / SEGMENTS as f64);
            for (c, &slot) in slots.iter().enumerate() {
                let w = n.phi[i * N + c];
                match slot {
                    Slot::O(c) => row[1 + c] += w,
                    Slot::Q(r) => (0..OUTER).for_each(|c| row[1 + c] += w * b.dq[r * OUTER + c]),
                }
            }
        }
    }
    Some(At { z: n.z, dz, point, branch: flow.branch() })
}

/* -- the second order --------------------------------------------------------------------- */

/// Points conjugate to the curve's start before its end, its ends held: sign changes
/// of the determinant of the coordinates over the starting costates along it.  `None` where its end is itself conjugate.
pub fn conjugate<L: Law>(lag: &Lagrangian, len: f64, b: &Shot<L::Branch>) -> Option<usize> {
    let mut start = IDENTITY;
    let (mut last, mut changes, mut end) = (0.0f64, 0usize, 0.0f64);
    for piece in &b.pieces {
        let mut total = start;
        for w in piece.windows(2) {
            for q in 1..=4 {
                let n = if q == 4 { w[1] } else {
                    within::<L>(lag, piece, w[0].s + (w[1].s - w[0].s) * q as f64 / 4.0, len, true)?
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

/// The determinant of the state's coordinates over the starting costate, each row and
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
