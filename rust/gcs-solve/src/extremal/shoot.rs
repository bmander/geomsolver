//! The boundary-value problem a curve's shape is the solution of (#144): integrated from its
//! start, landing on its end, through every stop pressing it.
//!
//! The curve is cut into **arcs** at its stops, and each arc into `SEGMENTS` equal pieces, each
//! integrated from a state of its own (multiple shooting: a piece's error grows only over the
//! piece, and a seed sets every piece's start).  The unknowns are the costate at the start, each
//! piece's starting state, and at each stop its place along the curve and the costate leaving
//! it; the rows join the pieces, put each stop's arc end on the stop with `H` unbroken across it
//! (the place is free), and put the last arc's end on `b`.  So the costate may jump at a stop —
//! a point force — and the direction with it: a corner.  Square, solved by a damped Newton over
//! its dense Jacobian, which the pieces' sensitivities give exactly.
//!
//! A stop is a **peg**, a held point, or a **slide** (#149), a held line the curve touches where
//! it chooses: there the place on the line is one more unknown, and the force along the line
//! none one more row — the jump in the costate (the gradient of the energy in where the corner
//! is) square to the line.

#[allow(unused_imports)]
use crate::fmath::Det;
use super::flow::{self, Flow, Lagrangian};
use crate::ode;

/// Pieces per arc.
pub const SEGMENTS: usize = 4;

/// What a curve's shape is asked for: its ends, its length, and the lines it touches.
#[derive(Clone, Debug, PartialEq)]
pub struct Ends {
    pub a: [f64; 2],
    pub b: [f64; 2],
    pub len: f64,
    /// Each slide's line (#149), by its two points: `[p1.x, p1.y, p2.x, p2.y]` — columns of the
    /// curve's like its ends, so a line the drawing does not hold moves with the solve.
    pub lines: Vec<[f64; 4]>,
    /// The directions it leaves its start in and comes to its end in, radians, of a curve whose
    /// energy reads its curvature (`bend`); it touches no line.
    pub turns: Option<[f64; 2]>,
}

impl Ends {
    /// The outer columns, in the curve's order: `a`, `b`, the length, then each line's points, or
    /// the two directions.
    pub fn outer(&self) -> Vec<f64> {
        let mut o = vec![self.a[0], self.a[1], self.b[0], self.b[1], self.len];
        o.extend(self.lines.iter().flatten());
        o.extend(self.turns.iter().flatten());
        o
    }

    /// The ends of a curve that bends, from its columns: `a`, `b`, the length, the directions.
    pub fn bent(o: &[f64]) -> Ends {
        Ends { turns: Some([o[5], o[6]]), ..Ends::of(o, 0) }
    }

    /// How many outer columns there are.
    pub fn width(&self) -> usize {
        5 + 4 * self.lines.len() + self.turns.map_or(0, |t| t.len())
    }

    /// The ends from the curve's columns, `a`, `b`, the length and `slides` lines' points.
    pub fn of(o: &[f64], slides: usize) -> Ends {
        let lines = (0..slides).map(|k| std::array::from_fn(|c| o[5 + 4 * k + c])).collect();
        Ends { a: [o[0], o[1]], b: [o[2], o[3]], len: o[4], lines, turns: None }
    }

    /// Line `k`: its start, its unit direction, and its length (no direction where it has none).
    pub fn line(&self, k: usize) -> ([f64; 2], [f64; 2], f64) {
        let l = self.lines[k];
        let n = (l[2] - l[0]).dhypot(l[3] - l[1]);
        ([l[0], l[1]], [(l[2] - l[0]) / n, (l[3] - l[1]) / n], n)
    }

    /// How far apart the ends are, and the direction from the first to the last.
    pub fn chord(&self) -> (f64, f64) {
        let (x, y) = (self.b[0] - self.a[0], self.b[1] - self.a[1]);
        (x.dhypot(y), y.datan2(x))
    }

    /// Whether the length is the chord's (`TAUT`), with no line touched on the way.
    pub fn taut(&self) -> bool {
        let (c, _) = self.chord();
        self.lines.is_empty() && c > 0.0 && (self.len - c).abs() <= TAUT * c
    }

    /// `u` of the way along the segment between the ends.
    fn along(&self, u: f64) -> [f64; 2] {
        std::array::from_fn(|i| self.a[i] + u * (self.b[i] - self.a[i]))
    }

    /// A length to measure positions against.
    pub(super) fn scale(&self) -> f64 {
        self.len.abs().max((self.b[0] - self.a[0]).dhypot(self.b[1] - self.a[1])).max(1e-9)
    }
}

/// Where a curve is pressed: at a held point it passes (a peg), or somewhere along a line it
/// touches (a slide, #149) — line `k` of its `Ends`, the corner at `o + σd` on it with `σ` the
/// problem's to find.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Stop {
    Peg([f64; 2]),
    Slide(usize),
}

impl Stop {
    pub fn slides(&self) -> bool {
        matches!(self, Stop::Slide(_))
    }

    /// The corner, `σ` along a slide's line (a peg is where it is).
    pub fn at(&self, ends: &Ends, sigma: f64) -> [f64; 2] {
        match *self {
            Stop::Peg(p) => p,
            Stop::Slide(k) => {
                let (o, d, _) = ends.line(k);
                [o[0] + sigma * d[0], o[1] + sigma * d[1]]
            }
        }
    }

    /// How far apart two stops of one kind are, to pair them across solves: a slide is its line,
    /// whichever way the line has moved; none between kinds.
    fn far(&self, other: &Stop) -> Option<f64> {
        match (self, other) {
            (Stop::Peg(p), Stop::Peg(q)) => Some((p[0] - q[0]).dhypot(p[1] - q[1])),
            (Stop::Slide(i), Stop::Slide(j)) => (i == j).then_some(0.0),
            _ => None,
        }
    }

    /// The stop `f` of the way to `to` (of its kind): a peg along the segment; a slide's line
    /// moves with the ends.
    fn toward(&self, to: &Stop, f: f64) -> Stop {
        match (*self, *to) {
            (Stop::Peg(p), Stop::Peg(q)) => Stop::Peg([p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])]),
            _ => *to,
        }
    }
}

/// One integrated piece: the state at each step's end with its sensitivity to the piece's start
/// (`phi`, 4 × 4, row-major).
#[derive(Clone, Debug)]
pub struct Piece {
    pub nodes: Vec<Node>,
}

#[derive(Clone, Copy, Debug)]
pub struct Node {
    pub s: f64,
    pub z: [f64; 4],
    pub theta: f64,
    pub phi: [f64; 16],
}

pub(super) const IDENTITY: [f64; 16] = [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.];

/// Integrate one piece of length `len` from `z0`, the direction found from `theta`, with the
/// sensitivities to the start where `sens` (`None` where the flow cannot be followed).
pub fn integrate(lag: &Lagrangian, s0: f64, z0: [f64; 4], theta: f64, len: f64, scale_len: f64, sens: bool) -> Option<Piece> {
    let m = if sens { 4 } else { 0 };
    let mut flow = Flow::new(lag, theta);
    let p0 = flow.at(&z0, false)?;
    let lam = z0[2].dhypot(z0[3]).max(p0.h.abs()).max(1e-300);
    let y = [z0.as_slice(), &IDENTITY].concat();
    let scale = [scale_len, scale_len, lam, lam];
    let path = ode::march(&mut flow, s0, &y[..4 + 4 * m], m, len, &scale, &ode::Settings::default()).ok()?;
    let nodes = path.nodes.iter().map(|n| node(n.u, &n.y, n.branch, sens)).collect();
    Some(Piece { nodes })
}

/// A node from the integrator's augmented state, the sensitivities the identity where none were
/// carried.
fn node(s: f64, y: &[f64], theta: f64, sens: bool) -> Node {
    let mut phi = IDENTITY;
    if sens {
        phi.copy_from_slice(&y[4..20]);
    }
    Node { s, z: [y[0], y[1], y[2], y[3]], theta, phi }
}

/// The state at `s` within a piece (its start ≤ `s` ≤ its end): one step from the node before
/// it, with the sensitivity to the piece's start where `sens` (the piece integrated with them).
pub fn within(lag: &Lagrangian, piece: &Piece, s: f64, scale_len: f64, sens: bool) -> Option<Node> {
    let i = piece.nodes.partition_point(|n| n.s <= s).saturating_sub(1);
    let n = piece.nodes[i];
    let h = s - n.s;
    if h <= 0.0 {
        return Some(n);
    }
    let mut flow = Flow::new(lag, n.theta);
    let lam = n.z[2].dhypot(n.z[3]).max(1e-300);
    let m = if sens { 4 } else { 0 };
    let y = [n.z.as_slice(), &n.phi].concat();
    let mut out = vec![0.0; 4 + 4 * m];
    let mut w = ode::Work::new(4, m, &ode::Settings::default());
    let scale = [scale_len, scale_len, lam, lam];
    ode::step(&mut flow, &mut w, n.s, &y[..4 + 4 * m], h, &scale, &mut out)?;
    Some(node(s, &out, flow.theta, sens))
}

/* -- the problem's unknowns --------------------------------------------------------------- */

/// Where the unknowns sit, for its stops (`slides[j]` whether stop `j` is a slide): arc 0's
/// starting costate, then per arc after a stop its place, its place on a slide's line and its
/// starting costate, and per arc each later piece's starting state.  With `held` places (the
/// verdict's re-solves) neither place is an unknown and their rows are not stated.
#[derive(Clone, Debug)]
pub struct Layout {
    pub slides: Vec<bool>,
    pub held: bool,
}

/// What a quantity depends on: an unknown, an outer column (`a`, `b`, the length), or nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Var {
    Q(usize),
    O(usize),
}

impl Layout {
    /// The layout over `stops`.
    pub fn of(stops: &[Stop], held: bool) -> Layout {
        Layout { slides: stops.iter().map(Stop::slides).collect(), held }
    }

    pub fn stops(&self) -> usize {
        self.slides.len()
    }

    /// The places heading arc `j ≥ 1` that are unknowns: along the curve, and along a slide's line.
    fn places_at(&self, j: usize) -> usize {
        if self.held { 0 } else { 1 + usize::from(self.slides[j - 1]) }
    }

    fn arc_start(&self, j: usize) -> usize {
        if j == 0 {
            0
        } else {
            (1..j).map(|i| 2 + self.places_at(i) + 4 * (SEGMENTS - 1)).sum::<usize>() + 2 + 4 * (SEGMENTS - 1)
        }
    }

    /// Arc `j`'s place (j ≥ 1), when it is an unknown.
    fn place(&self, j: usize) -> Option<usize> {
        (j >= 1 && !self.held).then(|| self.arc_start(j))
    }

    /// Arc `j`'s place on its slide's line (j ≥ 1), when it is an unknown.
    fn sigma(&self, j: usize) -> Option<usize> {
        (j >= 1 && !self.held && self.slides[j - 1]).then(|| self.arc_start(j) + 1)
    }

    /// Arc `j`'s starting costate.
    fn lambda(&self, j: usize) -> usize {
        self.arc_start(j) + if j == 0 { 0 } else { self.places_at(j) }
    }

    /// Piece `m ≥ 1` of arc `j`'s starting state.
    fn node(&self, j: usize, m: usize) -> usize {
        self.lambda(j) + 2 + 4 * (m - 1)
    }

    pub fn len(&self) -> usize {
        self.arc_start(self.stops() + 1)
    }
}

/// A solved shape: the problem it answers, its unknowns, where its arcs start, its pieces, and
/// the unknowns' derivative in the outer columns (`dq`, `n × 5`, row-major), the implicit
/// function theorem's, from the Jacobian the solve ended on.
#[derive(Clone, Debug)]
pub struct Shape {
    pub ends: Ends,
    pub stops: Vec<Stop>,
    pub q: Vec<f64>,
    /// Each arc's start along the curve, then the length: `0, s₁ … s_k, L`.
    pub places: Vec<f64>,
    /// Each stop's place on its line, `σ` (0 for a peg).
    pub sigmas: Vec<f64>,
    pub pieces: Vec<Piece>,
    pub dq: Vec<f64>,
    /// The straight segment between its ends, the only curve of its length (`taut`): no
    /// unknowns and no pieces, and nothing is solved.
    pub taut: bool,
    /// The shape of a curve whose energy reads its curvature (`bend`), which has none of these.
    pub bent: Option<super::bend::Bent>,
}

/// Each piece's direction where it starts — where the next solve's start from.
fn thetas(pieces: &[Piece]) -> Vec<f64> {
    pieces.iter().map(|p| p.nodes[0].theta).collect()
}

/// The rows, their Jacobian in the unknowns and in the outer columns, at one set of unknowns.
struct Eval {
    r: Vec<f64>,
    /// What each row is measured against, for convergence.
    w: Vec<f64>,
    jq: Vec<f64>,
    jo: Vec<f64>,
    /// How many outer columns `jo` is wide.
    wo: usize,
    pieces: Vec<Piece>,
    places: Vec<f64>,
    sigmas: Vec<f64>,
}

impl Eval {
    /// Push a row: its value, what it is measured against, and its derivative over what it
    /// depends on (where the Jacobian is asked for).
    fn push(&mut self, n: usize, value: f64, scale: f64, deps: impl IntoIterator<Item = (Var, f64)>) -> usize {
        let row = self.r.len();
        self.r.push(value);
        self.w.push(scale);
        if !self.jq.is_empty() {
            for (v, f) in deps {
                match v {
                    Var::Q(i) => self.jq[row * n + i] += f,
                    Var::O(i) => self.jo[row * self.wo + i] += f,
                }
            }
        }
        row
    }
}

struct Problem<'a> {
    lag: &'a Lagrangian,
    ends: &'a Ends,
    stops: &'a [Stop],
    lay: Layout,
    /// Each stop's places held — along the curve, and along a slide's line — where `lay.held`.
    held: &'a [[f64; 2]],
    /// The force along each slide's line its row asks for (none where empty): only while a
    /// pinned corner is let go (`release`).
    pull: &'a [f64],
}

/// What one of a piece's starting components moves with, and how much: unknowns and outer
/// columns (a slide's corner moves along its line with its place there, and with the line).
type Dep = Vec<(Var, f64)>;

/// How a unit direction `d` turns as the end of a line `l` long moves: `(I − ddᵀ)/l`.
fn turn(d: [f64; 2], l: f64) -> [[f64; 2]; 2] {
    [[(1.0 - d[0] * d[0]) / l, -d[0] * d[1] / l], [-d[0] * d[1] / l, (1.0 - d[1] * d[1]) / l]]
}

impl<'a> Problem<'a> {
    /// The problem with every stop's place free.
    fn free(lag: &'a Lagrangian, ends: &'a Ends, stops: &'a [Stop]) -> Problem<'a> {
        Problem { lag, ends, stops, lay: Layout::of(stops, false), held: &[], pull: &[] }
    }

    fn places(&self, q: &[f64]) -> Vec<f64> {
        let k = self.lay.stops();
        let mut p = Vec::with_capacity(k + 2);
        p.push(0.0);
        for j in 1..=k {
            p.push(match self.lay.place(j) {
                Some(i) => q[i],
                None => self.held[j - 1][0],
            });
        }
        p.push(self.ends.len);
        p
    }

    /// Stop `j`'s (j ≥ 1) place on its line: 0 for a peg.
    fn sigma(&self, q: &[f64], j: usize) -> f64 {
        match (self.lay.sigma(j), self.stops[j - 1].slides()) {
            (Some(i), _) => q[i],
            (None, true) => self.held[j - 1][1],
            (None, false) => 0.0,
        }
    }

    /// The place `j` and what it is (0 and the length are a constant and an outer column).
    fn place_var(&self, j: usize) -> Option<Var> {
        if j == 0 {
            None
        } else if j == self.lay.stops() + 1 {
            Some(Var::O(4))
        } else {
            self.lay.place(j).map(Var::Q)
        }
    }

    /// Stop `j`'s (j ≥ 1) corner, and what each coordinate moves with: a slide's, its place on
    /// the line, and the line's two points — `o + σd`, `d` the unit `(p₂ − p₁)/ℓ`, so `∂/∂p₁ =
    /// I − σM` and `∂/∂p₂ = σM`, `M = (I − ddᵀ)/ℓ`.
    fn corner(&self, q: &[f64], j: usize) -> ([f64; 2], [Dep; 2]) {
        let stop = &self.stops[j - 1];
        let sigma = self.sigma(q, j);
        let p = stop.at(self.ends, sigma);
        let Stop::Slide(k) = *stop else { return (p, [Vec::new(), Vec::new()]) };
        let (_, d, l) = self.ends.line(k);
        let m = turn(d, l);
        let base = 5 + 4 * k;
        let dep = |c: usize| -> Dep {
            let mut v = Vec::with_capacity(5);
            if let Some(i) = self.lay.sigma(j) {
                v.push((Var::Q(i), d[c]));
            }
            for r in 0..2 {
                let one = if r == c { 1.0 } else { 0.0 };
                v.push((Var::O(base + r), one - sigma * m[c][r]));
                v.push((Var::O(base + 2 + r), sigma * m[c][r]));
            }
            v
        };
        (p, [dep(0), dep(1)])
    }

    /// Piece `(j, m)`'s starting state and what each component depends on: arc 0's start point
    /// on `a`, a later arc's on its stop, its costate an unknown; a later piece's all four.
    fn start(&self, q: &[f64], j: usize, m: usize) -> ([f64; 4], [Dep; 4]) {
        if m == 0 {
            let (p, [dx, dy]) = match j {
                0 => (self.ends.a, [vec![(Var::O(0), 1.0)], vec![(Var::O(1), 1.0)]]),
                _ => self.corner(q, j),
            };
            let l = self.lay.lambda(j);
            ([p[0], p[1], q[l], q[l + 1]], [dx, dy, vec![(Var::Q(l), 1.0)], vec![(Var::Q(l + 1), 1.0)]])
        } else {
            let n = self.lay.node(j, m);
            ([q[n], q[n + 1], q[n + 2], q[n + 3]], std::array::from_fn(|c| vec![(Var::Q(n + c), 1.0)]))
        }
    }

    fn eval(&self, q: &[f64], thetas: &[f64], jac: bool) -> Option<Eval> {
        let n = self.lay.len();
        let k = self.lay.stops();
        let places = self.places(q);
        let scale_len = self.ends.scale();
        let wo = self.ends.width();
        let mut e = Eval {
            r: Vec::with_capacity(n),
            w: Vec::with_capacity(n),
            jq: vec![0.0; if jac { n * n } else { 0 }],
            jo: vec![0.0; if jac { n * wo } else { 0 }],
            wo,
            pieces: Vec::with_capacity((k + 1) * SEGMENTS),
            places: Vec::new(),
            sigmas: (1..=k).map(|j| self.sigma(q, j)).collect(),
        };
        let lam_scale = (0..=k)
            .map(|j| q[self.lay.lambda(j)].dhypot(q[self.lay.lambda(j) + 1]))
            .fold(1e-300, f64::max);
        // each `H` row (the arc before a stop's end), and the arc after's start, filled in below
        let mut h_rows = Vec::with_capacity(k);
        let mut h_starts = Vec::with_capacity(k);
        for j in 0..=k {
            let len_arc = places[j + 1] - places[j];
            if !(len_arc > 0.0) {
                return None;
            }
            let h = len_arc / SEGMENTS as f64;
            // ∂h/∂(places): h = (s_{j+1} − s_j)/SEGMENTS
            let dh = [(self.place_var(j), -1.0 / SEGMENTS as f64), (self.place_var(j + 1), 1.0 / SEGMENTS as f64)];
            for m in 0..SEGMENTS {
                let (z0, dz0) = self.start(q, j, m);
                let dz0 = &dz0;
                let th = thetas.get(j * SEGMENTS + m).copied().unwrap_or(0.0);
                let piece = integrate(self.lag, places[j] + h * m as f64, z0, th, h, scale_len, jac)?;
                if m == 0 && j > 0 && !self.lay.held {
                    let p = Flow::new(self.lag, piece.nodes[0].theta).at(&z0, false)?;
                    h_starts.push((p.h, p.h_z(), dz0.clone()));
                }
                let end = *piece.nodes.last().expect("a node");
                let pe = Flow::new(self.lag, end.theta).at(&end.z, false)?;
                // the end's derivative: through the piece's start, and its length (the flow there)
                let fz = pe.flow();
                let dend = |c: usize| {
                    let start = dz0
                        .iter()
                        .enumerate()
                        .flat_map(move |(cc, d)| d.iter().map(move |&(v, w)| (v, w * end.phi[c * 4 + cc])));
                    let length = dh.into_iter().filter_map(move |(pv, f)| pv.map(|v| (v, fz[c] * f)));
                    start.chain(length)
                };
                if m + 1 < SEGMENTS {
                    let (z1, dz1) = self.start(q, j, m + 1);
                    let scales = [scale_len, scale_len, lam_scale, lam_scale];
                    for c in 0..4 {
                        e.push(n, end.z[c] - z1[c], scales[c], dend(c).chain(dz1[c].iter().map(|&(v, w)| (v, -w))));
                    }
                } else if j < k {
                    let (p, dp) = self.corner(q, j + 1);
                    for c in 0..2 {
                        e.push(n, end.z[c] - p[c], scale_len, dend(c).chain(dp[c].iter().map(|&(v, w)| (v, -w))));
                    }
                    // H unbroken across the stop, where its place is free: −H at this end here
                    if !self.lay.held {
                        let hz = pe.h_z();
                        let deps = (0..4).flat_map(|c| dend(c).map(move |(v, f)| (v, -hz[c] * f)));
                        h_rows.push(e.push(n, -pe.h, lam_scale.max(pe.h.abs()), deps));
                    }
                    // and, where its place on a slide's line is free, no force along the line:
                    // the costate's jump square to it — turning with the line, `∂d/∂p₂ = M`
                    if let (Stop::Slide(k), Some(_)) = (self.stops[j], self.lay.sigma(j + 1)) {
                        let (_, d, ll) = self.ends.line(k);
                        let l = self.lay.lambda(j + 1);
                        let dl = [q[l] - end.z[2], q[l + 1] - end.z[3]];
                        let jump = dl[0] * d[0] + dl[1] * d[1] - self.pull.get(j).copied().unwrap_or(0.0);
                        let m = turn(d, ll);
                        let md = [m[0][0] * dl[0] + m[0][1] * dl[1], m[1][0] * dl[0] + m[1][1] * dl[1]];
                        let base = 5 + 4 * k;
                        let before = (0..2).flat_map(|c| dend(2 + c).map(move |(v, f)| (v, -d[c] * f)));
                        let after = (0..2).map(|c| (Var::Q(l + c), d[c]));
                        let line = (0..2).flat_map(|r| [(Var::O(base + r), -md[r]), (Var::O(base + 2 + r), md[r])]);
                        e.push(n, jump, lam_scale, before.chain(after).chain(line));
                    }
                } else {
                    for c in 0..2 {
                        e.push(n, end.z[c] - self.ends.b[c], scale_len, dend(c).chain([(Var::O(2 + c), -1.0)]));
                    }
                }
                e.pieces.push(piece);
            }
        }
        // the H rows' other side: the arc after each stop, where it starts
        for (&row, (h, hz, dz)) in h_rows.iter().zip(h_starts) {
            e.r[row] += h;
            if jac {
                for c in 0..4 {
                    for &(v, w) in &dz[c] {
                        match v {
                            Var::Q(i) => e.jq[row * n + i] += hz[c] * w,
                            Var::O(i) => e.jo[row * wo + i] += hz[c] * w,
                        }
                    }
                }
            }
        }
        debug_assert_eq!(e.r.len(), n);
        e.places = places;
        Some(e)
    }
}

/* -- the solve ---------------------------------------------------------------------------- */

/// Iterations from a seed, and from a prediction a walk's step makes (which, near, converges
/// in a few — a step that needs more is a step too long, halved).
const NEWTON_MAX: usize = 40;
const CORRECT_MAX: usize = 8;
/// Converged: every row within this of what it is measured against.
const DONE: f64 = 1e-12;
/// Accepted, where Newton stalls short of `DONE` (the integration's own noise).
const GOOD: f64 = 1e-9;

/// The largest row, each against its measure: what convergence asks.
fn norm(e: &Eval) -> f64 {
    e.r.iter().zip(&e.w).map(|(r, w)| (r / w).abs()).fold(0.0, f64::max)
}

/// The rows' squares, each against its measure: what a step must lower.
fn merit(e: &Eval) -> f64 {
    e.r.iter().zip(&e.w).map(|(r, w)| (r / w) * (r / w)).sum()
}

/// Newton from `q`, damped by halving, for at most `most` iterations: the unknowns, the rows
/// there, and whether they reached `DONE` (else only `GOOD`).  The full step is tried with its
/// Jacobian, since it is nearly always the one taken.
fn newton(pb: &Problem, mut q: Vec<f64>, from: &[f64], most: usize) -> Option<(Vec<f64>, Eval, bool)> {
    let n = pb.lay.len();
    let mut e = pb.eval(&q, from, true)?;
    let mut piv = Vec::new();
    for _ in 0..most {
        let f = norm(&e);
        if f <= DONE {
            return Some((q, e, true));
        }
        let m0 = merit(&e);
        let mut a = e.jq.clone();
        if !crate::linalg::lu_factor(n, &mut a, &mut piv) {
            return None;
        }
        let mut dq: Vec<f64> = e.r.iter().map(|v| -v).collect();
        crate::linalg::lu_apply(n, &a, &piv, &mut dq);
        let from = thetas(&e.pieces);
        let mut t = 1.0;
        let mut next = None;
        while t > 1e-6 {
            let trial: Vec<f64> = q.iter().zip(&dq).map(|(a, b)| a + t * b).collect();
            if let Some(et) = pb.eval(&trial, &from, t == 1.0) {
                if merit(&et) < m0 * (1.0 - 0.5 * t) {
                    next = Some((trial, et));
                    break;
                }
            }
            t *= 0.5;
        }
        let Some((trial, et)) = next else { return (f <= GOOD).then_some((q, e, false)) };
        q = trial;
        e = if t == 1.0 { et } else { pb.eval(&q, &thetas(&et.pieces), true)? };
    }
    let f = norm(&e);
    (f <= GOOD).then_some((q, e, f <= DONE))
}

/// The solved shape from a converged `Eval`: the unknowns' derivative in the outer columns.
fn shape(pb: &Problem, q: Vec<f64>, e: Eval) -> Option<Shape> {
    let n = pb.lay.len();
    let mut a = e.jq;
    let mut piv = Vec::new();
    if !crate::linalg::lu_factor(n, &mut a, &mut piv) {
        return None;
    }
    let wo = e.wo;
    let mut dq = vec![0.0; n * wo];
    let mut col = vec![0.0; n];
    for c in 0..wo {
        for i in 0..n {
            col[i] = -e.jo[i * wo + c];
        }
        crate::linalg::lu_apply(n, &a, &piv, &mut col);
        for i in 0..n {
            dq[i * wo + c] = col[i];
        }
    }
    Some(Shape {
        ends: pb.ends.clone(),
        stops: pb.stops.to_vec(),
        q,
        places: e.places,
        sigmas: e.sigmas,
        pieces: e.pieces,
        dq,
        taut: false,
        bent: None,
    })
}

/// Newton on `pb` from `q`, and the shape it comes to, with whether it reached `DONE`.
fn settle(pb: &Problem, q: Vec<f64>, thetas: &[f64], most: usize) -> Option<(Shape, bool)> {
    let (q, e, done) = newton(pb, q, thetas, most)?;
    Some((shape(pb, q, e)?, done))
}

/// The shape of a curve from `ends`, through `stops`: warm from `prev` where there is one, else
/// from the seed of a gently sagging curve (`EASY`), its length walked out to this one's
/// (`walk`) — an arc seed for a long curve between close ends is nothing like its answer (a long
/// rope is two strands and a tight bend), and from it Newton may find another stationary curve
/// (one with a loop); walked out, the curve stays on the branch it started on.
pub fn solve(lag: &Lagrangian, ends: &Ends, stops: &[Stop], prev: Option<&Shape>) -> Option<Shape> {
    if stops.is_empty() && ends.taut() {
        return Some(taut(ends));
    }
    if lag.bends() {
        if !stops.is_empty() || ends.turns.is_none() {
            return None;
        }
        let from = prev.and_then(|p| Some((&p.ends, p.bent.as_ref()?)));
        let bent = Some(super::bend::solve(lag, ends, from)?);
        return Some(Shape { bent, taut: false, ..taut(ends) });
    }
    // a taut curve is no start for another: it has no costate to carry
    let prev = prev.filter(|p| !p.taut);
    if let Some((p, stops)) = prev.and_then(|p| Some((p, paired(&p.stops, stops)?))) {
        if p.ends == *ends && p.stops == stops {
            return Some(p.clone());
        }
        if let Some(s) = walk(lag, p, ends, &stops) {
            return Some(s);
        }
    }
    if !stops.is_empty() {
        return pressed(lag, ends, stops);
    }
    let chord = (ends.b[0] - ends.a[0]).dhypot(ends.b[1] - ends.a[1]);
    let short = chord * EASY;
    if ends.len <= short {
        return cold(lag, ends);
    }
    let easy = cold(lag, &Ends { len: short, ..ends.clone() })?;
    walk(lag, &easy, ends, &[])
}

/// How near its chord a curve's length is the chord itself, relative to it: what a solve leaves
/// of the rows that place its ends and hold its length.  Longer by this, a curve strays from the
/// chord by a hundred-thousandth of it, borne by a tension a hundred thousand times what
/// presses it; shorter, there is none.
pub const TAUT: f64 = 1e-9;

/// **A taut curve** (#133): as long as its chord, so the segment between its ends — the only
/// curve of that length, whatever its energy.  It is no extremal of the energy's: what would hold
/// it straight against the energy is an unbounded costate along it, so it has none, and the
/// segment is stated rather than solved for.
fn taut(ends: &Ends) -> Shape {
    Shape {
        ends: ends.clone(),
        stops: Vec::new(),
        q: Vec::new(),
        places: vec![0.0, ends.len],
        sigmas: Vec::new(),
        pieces: Vec::new(),
        dq: Vec::new(),
        taut: true,
        bent: None,
    }
}

/// `stops` in the order `before` had them along the curve, each paired with the nearest of the
/// last solve's of its kind (stops move a little between solves; their order along the curve
/// does not) — none where the two do not pair.
fn paired(before: &[Stop], stops: &[Stop]) -> Option<Vec<Stop>> {
    if before.len() != stops.len() {
        return None;
    }
    let mut left: Vec<Stop> = stops.to_vec();
    before
        .iter()
        .map(|b| {
            let (i, _) = left
                .iter()
                .enumerate()
                .filter_map(|(i, s)| Some((i, b.far(s)?)))
                .min_by(|x, y| x.1.total_cmp(&y.1))?;
            Some(left.remove(i))
        })
        .collect()
}

/// A curve through stops, from nothing: the curve without them, each stop first put where that
/// curve already passes nearest it — a shape the stops press with no force, exactly solved — and
/// then walked to where it is.  Their order along the curve is that curve's.  A slide is first
/// pinned, a peg where the curve's nearest point falls on its line (`foot`), and then let go
/// along the line (`release`): where the line misses the curve, the corner-free shape touching
/// a line moved onto it is a fork of the problem (sliding along the line and along the curve
/// are one motion there), so a slide is never walked in from one.
fn pressed(lag: &Lagrangian, ends: &Ends, stops: &[Stop]) -> Option<Shape> {
    let free = solve(lag, ends, &[], None)?;
    let mut near: Vec<(f64, Stop)> = stops.iter().map(|&p| (nearest(lag, &free, &p), p)).collect();
    near.sort_by(|a, b| a.0.total_cmp(&b.0));
    if near.windows(2).any(|w| w[1].0 <= w[0].0) || near.iter().any(|n| n.0 <= 0.0 || n.0 >= 1.0) {
        return None;
    }
    let len = ends.len;
    let real: Vec<Stop> = near.iter().map(|n| n.1).collect();
    let mut pins = Vec::with_capacity(real.len());
    for &(u, s) in &near {
        pins.push(match s {
            Stop::Peg(_) => s,
            Stop::Slide(k) => {
                let c = position(lag, &free, u)?;
                let (o, d, _) = ends.line(k);
                Stop::Peg(s.at(ends, (c[0] - o[0]) * d[0] + (c[1] - o[1]) * d[1]))
            }
        });
    }
    let lay = Layout::of(&pins, false);
    let mut q = vec![0.0; lay.len()];
    let mut thetas = Vec::with_capacity((stops.len() + 1) * SEGMENTS);
    let mut virtual_pegs = Vec::with_capacity(stops.len());
    let mut places = vec![0.0];
    places.extend(near.iter().map(|n| n.0 * len));
    places.push(len);
    for j in 0..=stops.len() {
        let h = (places[j + 1] - places[j]) / SEGMENTS as f64;
        for m in 0..SEGMENTS {
            let at = at(lag, &free, (places[j] + h * m as f64) / len, false)?;
            thetas.push(at.theta);
            if m == 0 {
                if j > 0 {
                    q[lay.place(j).expect("a place")] = places[j];
                    virtual_pegs.push(Stop::Peg([at.z[0], at.z[1]]));
                }
                let l = lay.lambda(j);
                q[l..l + 2].copy_from_slice(&at.z[2..]);
            } else {
                let n = lay.node(j, m);
                q[n..n + 4].copy_from_slice(&at.z);
            }
        }
    }
    let (start, _) = settle(&Problem::free(lag, ends, &virtual_pegs), q, &thetas, NEWTON_MAX)?;
    let pinned = walk(lag, &start, ends, &pins)?;
    if !real.iter().any(Stop::slides) {
        return Some(pinned);
    }
    release(lag, &pinned, &real)
}

/// A shape pinned at pegs let go along its slides' lines (`stops`, a slide where `pinned` has
/// a peg on its line): first the pinned shape itself, each slide holding the force along its
/// line the peg bore, then that force walked down to none — a corner on a line pushed along it
/// and eased off.
fn release(lag: &Lagrangian, pinned: &Shape, stops: &[Stop]) -> Option<Shape> {
    let (old, lay) = (Layout::of(&pinned.stops, false), Layout::of(stops, false));
    let k = stops.len();
    let mut q = vec![0.0; lay.len()];
    let mut pull = vec![0.0; k];
    q[..2].copy_from_slice(&pinned.q[..2]);
    for j in 0..=k {
        if j > 0 {
            q[lay.place(j)?] = pinned.q[old.place(j)?];
            let (l0, l1) = (old.lambda(j), lay.lambda(j));
            q[l1..l1 + 2].copy_from_slice(&pinned.q[l0..l0 + 2]);
            if let (Stop::Slide(k), Stop::Peg(p)) = (stops[j - 1], pinned.stops[j - 1]) {
                let (o, d, _) = pinned.ends.line(k);
                q[lay.sigma(j)?] = (p[0] - o[0]) * d[0] + (p[1] - o[1]) * d[1];
                let before = *pinned.pieces[j * SEGMENTS - 1].nodes.last()?;
                pull[j - 1] = (q[l1] - before.z[2]) * d[0] + (q[l1 + 1] - before.z[3]) * d[1];
            }
        }
        for m in 1..SEGMENTS {
            let (n0, n1) = (old.node(j, m), lay.node(j, m));
            q[n1..n1 + 4].copy_from_slice(&pinned.q[n0..n0 + 4]);
        }
    }
    let mut from = thetas(&pinned.pieces);
    let (mut done, mut step) = (0.0f64, 1.0f64);
    let mut last: Option<(Shape, bool)> = None;
    while done < 1.0 {
        if step < 1.0 / 256.0 {
            return None;
        }
        let f = (done + step).min(1.0);
        let eased: Vec<f64> = pull.iter().map(|p| (1.0 - f) * p).collect();
        let problem = Problem { pull: &eased, ..Problem::free(lag, &pinned.ends, stops) };
        match settle(&problem, q.clone(), &from, CORRECT_MAX) {
            Some((s, d)) => {
                q = s.q.clone();
                from = thetas(&s.pieces);
                last = Some((s, d));
                done = f;
                step *= 1.5;
            }
            None => step *= 0.5,
        }
    }
    let (s, d) = last?;
    if d {
        return Some(s);
    }
    Some(settle(&Problem::free(lag, &s.ends, stops), s.q.clone(), &from, NEWTON_MAX)?.0)
}

/// Where along `sh` (in `u`) it passes nearest stop `p` — a slide's line where it passes nearest
/// it (the first it would touch, moved square to itself; where it crosses, the crossing): the
/// best of an even sampling, refined by Brent's minimisation between its neighbours.
fn nearest(lag: &Lagrangian, sh: &Shape, p: &Stop) -> f64 {
    const N: usize = 256;
    let d = |u: f64| {
        position(lag, sh, u).map_or(f64::INFINITY, |c| match *p {
            Stop::Peg(p) => (c[0] - p[0]).dhypot(c[1] - p[1]),
            Stop::Slide(k) => {
                let (o, d, _) = sh.ends.line(k);
                ((c[0] - o[0]) * d[1] - (c[1] - o[1]) * d[0]).abs()
            }
        })
    };
    let best = (0..=N).map(|i| (d(i as f64 / N as f64), i)).min_by(|a, b| a.0.total_cmp(&b.0)).map_or(0, |b| b.1);
    let (lo, hi) = (((best as f64 - 1.0) / N as f64).max(0.0), ((best as f64 + 1.0) / N as f64).min(1.0));
    crate::roots::brent(&d, lo, hi, 1e-13, 100, |_, _| false).at
}

/// A length over the chord whose arc seed lies near its answer: a gentle sag.
pub const EASY: f64 = 1.2;

/// A curve with no stops from its seed.
fn cold(lag: &Lagrangian, ends: &Ends) -> Option<Shape> {
    let (q, thetas) = seed(lag, ends)?;
    Some(settle(&Problem::free(lag, ends, &[]), q, &thetas, NEWTON_MAX)?.0)
}

/// From `p` to `ends` along the straight path between their outer columns (the stops alike),
/// each step predicted along the last shape's derivative and corrected, the step halved where a
/// correction fails and grown where it succeeds; the last taken to `DONE` if its correction
/// stopped at `GOOD`.
fn walk(lag: &Lagrangian, p: &Shape, ends: &Ends, stops: &[Stop]) -> Option<Shape> {
    let o0 = p.ends.outer();
    let o1 = ends.outer();
    if o0.len() != o1.len() {
        return None;
    }
    let at = |f: f64| -> (Ends, Vec<Stop>) {
        let o: Vec<f64> = o0.iter().zip(&o1).map(|(a, b)| a + f * (b - a)).collect();
        let st = p.stops.iter().zip(stops).map(|(a, b)| a.toward(b, f)).collect();
        (Ends::of(&o, ends.lines.len()), st)
    };
    let mut cur = p.clone();
    let mut done_last = true;
    let (mut done, mut step) = (0.0f64, 1.0f64);
    while done < 1.0 {
        if step < 1.0 / 256.0 {
            return None;
        }
        let f = (done + step).min(1.0);
        let (e, st) = at(f);
        match correct(lag, &cur, &e, &st) {
            Some((s, d)) => {
                cur = s;
                done_last = d;
                done = f;
                step *= 1.5;
            }
            None => step *= 0.5,
        }
    }
    if done_last {
        return Some(cur);
    }
    let pb = Problem::free(lag, &cur.ends, &cur.stops);
    Some(settle(&pb, cur.q.clone(), &thetas(&cur.pieces), NEWTON_MAX)?.0)
}

/// `cur`'s unknowns predicted to `ends` along its derivative, and corrected there.
fn correct(lag: &Lagrangian, cur: &Shape, ends: &Ends, stops: &[Stop]) -> Option<(Shape, bool)> {
    let (o, oc) = (ends.outer(), cur.ends.outer());
    let w = oc.len();
    if o.len() != w {
        return None;
    }
    let q: Vec<f64> = (0..cur.q.len())
        .map(|r| cur.q[r] + (0..w).map(|c| cur.dq[r * w + c] * (o[c] - oc[c])).sum::<f64>())
        .collect();
    settle(&Problem::free(lag, ends, stops), q, &thetas(&cur.pieces), CORRECT_MAX)
}

/// The shape re-solved with its stops' places held at `held` — along the curve, and along a
/// slide's line — the verdict's question of how the energy changes as they move.
pub fn solve_held(lag: &Lagrangian, from: &Shape, held: &[[f64; 2]]) -> Option<Shape> {
    let pb = Problem { lag, ends: &from.ends, stops: &from.stops, lay: Layout::of(&from.stops, true), held, pull: &[] };
    // the free layout's unknowns less the places
    let free = Layout::of(&from.stops, false);
    let k = from.stops.len();
    let q: Vec<f64> = (0..from.q.len())
        .filter(|&i| !(1..=k).any(|j| free.place(j) == Some(i) || free.sigma(j) == Some(i)))
        .map(|i| from.q[i])
        .collect();
    Some(settle(&pb, q, &thetas(&from.pieces), CORRECT_MAX)?.0)
}

/* -- the seed ----------------------------------------------------------------------------- */

/// A circular arc from `p` to `q` of length `len`, bowed to the side `side` (±1): its start
/// direction and curvature (`sin α / α = c / len`, increasing towards 0, so bracketed).  A
/// length at or under the chord is a straight seed.
pub(super) fn arc(p: [f64; 2], q: [f64; 2], len: f64, side: f64) -> (f64, f64) {
    let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
    let c = dx.dhypot(dy);
    let chord = dy.datan2(dx);
    if len <= c * (1.0 + 1e-9) || c == 0.0 {
        return (chord, 0.0);
    }
    let g = |a: f64| a.dsin() / a - c / len;
    let (lo, hi) = (1e-9, std::f64::consts::PI - 1e-12);
    let alpha = crate::roots::bracketed_root(|a| Some(g(a)), lo, g(lo), hi, g(hi), 1e-14);
    (chord + side * alpha, -side * 2.0 * alpha / len)
}

/// Where an arc of start direction `th0` and curvature `k` from `p` is at `s`, and its direction.
pub(super) fn on_arc(p: [f64; 2], th0: f64, k: f64, s: f64) -> ([f64; 2], f64) {
    let th = th0 + k * s;
    if k.abs() < 1e-14 {
        let (sn, cs) = th0.dsin_cos();
        return ([p[0] + s * cs, p[1] + s * sn], th);
    }
    let (s0, c0) = th0.dsin_cos();
    let (s1, c1) = th.dsin_cos();
    ([p[0] + (s1 - s0) / k, p[1] - (c1 - c0) / k], th)
}

const SEED_SAMPLES: usize = 256;

/// The seed of a curve with no stops (a pressed one starts from it, `pressed`): the circular arc of
/// its length through its ends, bowed to the side of less energy, the costate at its start by
/// least squares on `H_θ = 0` along it (the costate is its start less `∫ f_p`, so the rows are
/// linear in it), each piece's start read off it.
fn seed(lag: &Lagrangian, ends: &Ends) -> Option<(Vec<f64>, Vec<f64>)> {
    if !(ends.len > 0.0) {
        return None;
    }
    let (a, b, len) = (ends.a, ends.b, ends.len);
    let mut flow = Flow::new(lag, 0.0);
    let energy = |flow: &mut Flow, side: f64| {
        let (th0, k) = arc(a, b, len, side);
        (0..SEED_SAMPLES)
            .map(|i| {
                let (p, th) = on_arc(a, th0, k, len * (i as f64 + 0.5) / SEED_SAMPLES as f64);
                flow.partials(th, p[0], p[1], false).f
            })
            .sum::<f64>()
    };
    let side = if energy(&mut flow, 1.0) <= energy(&mut flow, -1.0) { 1.0 } else { -1.0 };
    let (th0, k) = arc(a, b, len, side);
    // ∫ f_p along it (trapezoidal), and the least-squares rows `[sin θ, −cos θ]·λ₀ = …` there
    let ds = len / SEED_SAMPLES as f64;
    let mut integral = [0.0f64; 2];
    let mut last = [0.0f64; 2];
    let mut along = Vec::with_capacity(SEED_SAMPLES + 1);
    let mut rows = crate::linalg::Mat::zeros(SEED_SAMPLES + 1, 2);
    let mut rhs = Vec::with_capacity(SEED_SAMPLES + 1);
    for i in 0..=SEED_SAMPLES {
        let (p, th) = on_arc(a, th0, k, i as f64 * ds);
        let d = flow.partials(th, p[0], p[1], false);
        if i > 0 {
            integral[0] += 0.5 * ds * (last[0] + d.x);
            integral[1] += 0.5 * ds * (last[1] + d.y);
        }
        last = [d.x, d.y];
        let (sn, cs) = th.dsin_cos();
        rows.data[2 * i] = sn;
        rows.data[2 * i + 1] = -cs;
        rhs.push(d.t + integral[0] * sn - integral[1] * cs);
        along.push((p, th, integral));
    }
    let (lam0, _) = crate::linalg::min_norm_solve(&rows, &rhs, 1e-12);
    if !(lam0[0].is_finite() && lam0[1].is_finite()) {
        return None;
    }
    let lay = Layout::of(&[], false);
    let mut q = vec![0.0; lay.len()];
    q[..2].copy_from_slice(&lam0[..2]);
    let mut thetas = Vec::with_capacity(SEGMENTS);
    for m in 0..SEGMENTS {
        let (p, th, integ) = along[m * SEED_SAMPLES / SEGMENTS];
        if m > 0 {
            let nd = lay.node(0, m);
            q[nd..nd + 4].copy_from_slice(&[p[0], p[1], lam0[0] - integ[0], lam0[1] - integ[1]]);
        }
        thetas.push(th);
    }
    Some((q, thetas))
}

/* -- reading a shape ---------------------------------------------------------------------- */

/// The shape at `u` in [0, 1] (`s = uL`): the state there, its direction, and — where asked —
/// its derivative in the outer columns and in `u`, the unknowns' dependence carried through `dq`.
pub struct At {
    pub z: [f64; 4],
    pub theta: f64,
    /// `dz/d[u, a.x, a.y, b.x, b.y, L, lines…]`, 4 × `stride`, row-major (zero where not asked).
    pub dz: Vec<f64>,
    /// One more than the outer columns: `u` and them.
    pub stride: usize,
    /// The flow there.
    pub f: [f64; 4],
    pub point: flow::Point,
}

/// Where `u` is: its arc length `s`, and the arc and piece it falls in.
fn locate(sh: &Shape, u: f64) -> (f64, usize, usize) {
    let len = sh.ends.len;
    let s = (u * len).clamp(0.0, len);
    let j = (1..=sh.stops.len()).rev().find(|&j| s >= sh.places[j]).unwrap_or(0);
    let h = (sh.places[j + 1] - sh.places[j]) / SEGMENTS as f64;
    (s, j, (((s - sh.places[j]) / h).floor() as usize).min(SEGMENTS - 1))
}

pub fn at(lag: &Lagrangian, sh: &Shape, u: f64, deriv: bool) -> Option<At> {
    if sh.taut {
        return Some(at_taut(lag, &sh.ends, u, deriv));
    }
    let len = sh.ends.len;
    let (s, j, m) = locate(sh, u);
    let piece = &sh.pieces[j * SEGMENTS + m];
    let node = within(lag, piece, s, sh.ends.scale(), deriv)?;
    let p = Flow::new(lag, node.theta).at(&node.z, false)?;
    let f = p.flow();
    let wo = sh.ends.width();
    let stride = 1 + wo;
    let mut dz = vec![0.0f64; 4 * stride];
    if deriv {
        let pb = Problem::free(lag, &sh.ends, &sh.stops);
        let (_, dz0) = pb.start(&sh.q, j, m);
        // the piece's start moves with the places it lies between: −f per unit
        let wts = [(pb.place_var(j), 1.0 - m as f64 / SEGMENTS as f64), (pb.place_var(j + 1), m as f64 / SEGMENTS as f64)];
        for i in 0..4 {
            let row = &mut dz[i * stride..(i + 1) * stride];
            row[0] = f[i] * len;
            // and s = uL itself moves with the length
            row[5] += f[i] * u;
            let deps = dz0.iter().enumerate().flat_map(|(c, d)| d.iter().map(move |&(v, w)| (v, w * node.phi[i * 4 + c])));
            let places = wts.iter().filter_map(|&(pv, wt)| pv.map(|v| (v, -f[i] * wt)));
            for (v, x) in deps.chain(places) {
                match v {
                    Var::O(c) => row[1 + c] += x,
                    Var::Q(r) => {
                        for c in 0..wo {
                            row[1 + c] += x * sh.dq[r * wo + c];
                        }
                    }
                }
            }
        }
    }
    Some(At { z: node.z, theta: p.theta, dz, stride, f, point: p })
}

/// A taut curve at `u`: on the segment, moving as its ends do and with no costate — the tension
/// holding it straight, and so `H` and `H_θθ`, unbounded.
fn at_taut(lag: &Lagrangian, ends: &Ends, u: f64, deriv: bool) -> At {
    let (chord, theta) = ends.chord();
    let c = ends.along(u);
    let d = Flow::new(lag, theta).partials(theta, c[0], c[1], false);
    let point = flow::Point { theta, d, htt: f64::INFINITY, h: f64::INFINITY };
    let f = point.flow();
    let stride = 1 + ends.width();
    let mut dz = vec![0.0; 4 * stride];
    if deriv {
        for i in 0..2 {
            let row = &mut dz[i * stride..(i + 1) * stride];
            row[0] = f[i] * chord;
            row[1 + i] = 1.0 - u;
            row[3 + i] = u;
        }
    }
    At { z: [c[0], c[1], 0.0, 0.0], theta, dz, stride, f, point }
}

/// The point at `u` and the direction there, of a curve of either kind.
pub fn heading(lag: &Lagrangian, sh: &Shape, u: f64) -> Option<([f64; 2], f64)> {
    let (z, theta) = match &sh.bent {
        Some(b) if !sh.taut => {
            let z = super::bend::at(lag, &sh.ends, b, u, false)?.z;
            ([z[0], z[1]], z[2])
        }
        _ => {
            let at = at(lag, sh, u, false)?;
            ([at.z[0], at.z[1]], at.theta)
        }
    };
    Some((z, theta))
}

/// Where the shape is at `u`, alone — one step from the node before it, no sensitivities.
pub fn position(lag: &Lagrangian, sh: &Shape, u: f64) -> Option<[f64; 2]> {
    if sh.taut {
        return Some(sh.ends.along(u));
    }
    if sh.bent.is_some() {
        return heading(lag, sh, u).map(|(p, _)| p);
    }
    let (s, j, m) = locate(sh, u);
    let n = within(lag, &sh.pieces[j * SEGMENTS + m], s, sh.ends.scale(), false)?;
    Some([n.z[0], n.z[1]])
}
