//! A compiled expression, and its derivatives.
//!
//! `expr.rs` reads the little language a person writes a number in and evaluates it once.  A
//! *curve* written in that language has to be evaluated in the solver's inner loop, thousands of
//! times, together with its derivatives — so it is compiled here into a flat list of operations
//! over a small variable table, and differentiated forward as it runs.
//!
//! The variables are the curve's parameter and whatever coordinates of the sketch the expression
//! reads: `u`, and `c.center.x`, `c.center.y`, `c.r` for a curve written over a circle.  A
//! contact with the curve needs `∂C/∂u` to know which way along it the point may slide, and
//! `∂C/∂θ` for each of the rest to know how the curve moves when the geometry it is written over
//! does — so the gradient is taken in all of them at once and there is one pass, not two.
//!
//! **Units are `expr.rs`'s and are not restated here.**  Its trigonometry is in degrees, so a
//! derivative of `sin` carries the `π/180` that convention implies and `atan`'s carries its
//! inverse.  `tests/tape.rs` checks every value against `expr::eval` and every derivative against
//! a finite difference of this evaluator, so neither the units nor the calculus can drift from
//! the language they belong to.
//!
//! **A tape carries no dimension** (`units.rs`, spec §3.3).  A literal here is *converted* like
//! any other — a family's body is parsed in the document's units — and what an expression *is*
//! is asked before it is compiled: a computed point's and a traced body's numbers by
//! `expr::dimension`, over what the component declares its formals to be (`program::curves::Dims`).
//!
//! A tape is `Copy`-free but cheap to clone and encodes to a flat `Vec<f64>`, which is how it
//! reaches a kernel: it rides in the constraint's constants, where a block already carries
//! per-constraint numbers, so no kernel signature has to learn about curves.

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::expr::{Ast, Op as EOp};
use std::collections::BTreeMap;

/// How many operations one expression may compile to.  A document is untrusted input and
/// `wasm32-unknown-unknown` aborts rather than unwinding.
pub const MAX_OPS: usize = 4096;

/// How many variables one tape may read: a curve parameter and the coordinates of the geometry
/// it is written over.  Small on purpose, and *not* only as a bound: `get`/`map`/`zip` build a
/// `[f64; MAX_VARS]` per operand and zero all of it, so this width is a per-op cost every tape
/// pays whatever it reads — raising it taxes a four-variable family to make room for a wide one.
/// A family that will not fit wants fewer arguments rather than a bigger number here: the widest
/// shipped one is peaucellier's cell, and it came down from 20 to 12 by being written over the
/// frame it was already passing a point, a pivot and a datum alongside.  A tool that reads more, a
/// spline cutting a profile, is evaluated as its own basis and never as a tape (`generate::WIDE`).
pub const MAX_VARS: usize = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fn1 {
    Sqrt,
    Abs,
    Sin,
    Cos,
    Tan,
    Asin,
    Acos,
    Atan,
    Exp,
    Ln,
    Log,
    Floor,
    Ceil,
    Round,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fn2 {
    Atan2,
    Min,
    Max,
    Hypot,
}

/// One instruction.  Operands are indices of *earlier* slots, so a tape runs front to back with
/// no stack and no branching beyond the opcode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Op {
    Const(f64),
    Var(u32),
    Neg(u32),
    Add(u32, u32),
    Sub(u32, u32),
    Mul(u32, u32),
    Div(u32, u32),
    Pow(u32, u32),
    Call1(Fn1, u32),
    Call2(Fn2, u32, u32),
}

/// How many `f64` one instruction takes in the flat form.
pub const WORD: usize = 4;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tape {
    pub ops: Vec<Op>,
    /// The same instructions as plain numbers, which is how a tape reaches a kernel: it rides in
    /// the constraint's constants, where a block already carries per-constraint `f64`s.
    ///
    /// This — not `ops` — is what `eval` walks, so the evaluator a kernel runs and the evaluator
    /// a test checks are the same code.  A second walker over `ops` would be a second copy of the
    /// calculus, and the two would drift the first time one was edited.
    pub flat: Vec<f64>,
    /// How many variables the gradient is taken in.
    pub n_vars: usize,
}

/// The opcodes of the flat form.  `[code, a, b, c]` per instruction.
mod code {
    pub const CONST: f64 = 0.0;
    pub const VAR: f64 = 1.0;
    pub const NEG: f64 = 2.0;
    pub const ADD: f64 = 3.0;
    pub const SUB: f64 = 4.0;
    pub const MUL: f64 = 5.0;
    pub const DIV: f64 = 6.0;
    pub const POW: f64 = 7.0;
    pub const CALL1: f64 = 8.0;
    pub const CALL2: f64 = 9.0;
}

/// Whether the flat tape reads variable `k` at all.
pub(crate) fn reads_var(flat: &[f64], k: usize) -> bool {
    flat.chunks_exact(WORD).any(|w| w[0] == code::VAR && w[1] as usize == k)
}

/// Whether a flat tape is whole instructions, every one finite, reading no variable at `n` or
/// past it — what an encoding read back is checked for (a traced body's placed number, #378).
pub(crate) fn reads_within(flat: &[f64], n: usize) -> bool {
    flat.len() % WORD == 0 && flat.iter().all(|x| x.is_finite())
        && flat.chunks_exact(WORD)
            .all(|w| w[0] != code::VAR || (w[1] >= 0.0 && (w[1] as usize) < n))
}

/// Scratch a tape runs in: one value and one gradient per slot.  Held by the caller and reused,
/// because a kernel evaluates the same tape for every constraint in its block and allocating per
/// evaluation is the one thing the compile-to-plan seam exists to avoid.
pub struct Scratch {
    v: Vec<f64>,
    g: Vec<f64>,
    /// One `Series` per slot, for `eval_series_flat`.
    t: Vec<Series>,
}

impl Scratch {
    pub fn new() -> Scratch {
        Scratch { v: Vec::new(), g: Vec::new(), t: Vec::new() }
    }

    fn fit(&mut self, n_ops: usize, n_vars: usize) {
        self.v.resize(n_ops, 0.0);
        self.g.resize(n_ops * n_vars, 0.0);
    }
}

impl Default for Scratch {
    fn default() -> Scratch {
        Scratch::new()
    }
}

/// What one evaluation came to.
#[derive(Clone, Copy, Debug, Default)]
pub struct Value {
    pub v: f64,
    /// `d[i]` is `∂v/∂x[i]`, for the variables the tape was compiled over.
    pub d: [f64; MAX_VARS],
}

impl Tape {
    /// Compile an expression over a named variable table.
    ///
    /// A name the table does not hold and `expr` does not know as a constant is an error here
    /// rather than a free variable: a curve is written over geometry that exists, and a name
    /// nothing declares is a misspelling, not an unknown for the solver to answer.
    pub fn compile(ast: &Ast, vars: &[String]) -> Result<Tape, String> {
        if vars.len() > MAX_VARS {
            return Err(format!("a curve may read at most {MAX_VARS} coordinates"));
        }
        Self::compile_wide(ast, vars)
    }

    /// `compile` over a table of any width: a tape read only by `eval_num`, whose numbers carry
    /// their own derivatives, so the `[f64; MAX_VARS]` gradients `eval_flat` builds bound nothing
    /// (a body traced in space, #326, is written over every coordinate of its points and lines).
    pub fn compile_wide(ast: &Ast, vars: &[String]) -> Result<Tape, String> {
        let index: BTreeMap<&str, u32> =
            vars.iter().enumerate().map(|(i, n)| (n.as_str(), i as u32)).collect();
        let mut t = Tape { ops: Vec::new(), flat: Vec::new(), n_vars: vars.len() };
        t.walk(ast, &index)?;
        t.flat = t.encode();
        Ok(t)
    }

    /// The instructions as plain numbers.
    fn encode(&self) -> Vec<f64> {
        let mut f = Vec::with_capacity(self.ops.len() * WORD);
        for op in &self.ops {
            let (c, a, b, d) = match *op {
                Op::Const(v) => (code::CONST, v, 0.0, 0.0),
                Op::Var(i) => (code::VAR, i as f64, 0.0, 0.0),
                Op::Neg(a) => (code::NEG, a as f64, 0.0, 0.0),
                Op::Add(a, b) => (code::ADD, a as f64, b as f64, 0.0),
                Op::Sub(a, b) => (code::SUB, a as f64, b as f64, 0.0),
                Op::Mul(a, b) => (code::MUL, a as f64, b as f64, 0.0),
                Op::Div(a, b) => (code::DIV, a as f64, b as f64, 0.0),
                Op::Pow(a, b) => (code::POW, a as f64, b as f64, 0.0),
                Op::Call1(f, a) => (code::CALL1, a as f64, fn1_code(f), 0.0),
                Op::Call2(f, a, b) => (code::CALL2, a as f64, b as f64, fn2_code(f)),
            };
            f.extend_from_slice(&[c, a, b, d]);
        }
        f
    }

    fn push(&mut self, op: Op) -> Result<u32, String> {
        if self.ops.len() >= MAX_OPS {
            return Err(format!("an expression may not be longer than {MAX_OPS} operations"));
        }
        self.ops.push(op);
        Ok(self.ops.len() as u32 - 1)
    }

    fn walk(&mut self, ast: &Ast, index: &BTreeMap<&str, u32>) -> Result<u32, String> {
        Ok(match ast {
            // the dimension is dropped (the module header)
            Ast::Num(v, _) => self.push(Op::Const(*v))?,
            Ast::Var(name) => match index.get(name.as_str()) {
                Some(&i) => self.push(Op::Var(i))?,
                None => match crate::expr::CONSTANTS.iter().find(|&&(n, _, _)| n == name) {
                    Some(&(_, v, _)) => self.push(Op::Const(v))?,
                    None => return Err(format!("`{name}` is not something this curve can read")),
                },
            },
            Ast::As(_, _, a) | Ast::Of(_, _, a) => self.walk(a, index)?,
            // nothing would say how the curve varies with it (#1898)
            Ast::Within(..) | Ast::Off(_) => {
                return Err("a number with limits is read, and a curve or an integral is worked out \
                            from one number: give it one without `+/-`".to_string())
            }
            Ast::Neg(a) => {
                let x = self.walk(a, index)?;
                self.push(Op::Neg(x))?
            }
            Ast::Bin(op, a, b) => {
                let (x, y) = (self.walk(a, index)?, self.walk(b, index)?);
                self.push(match op {
                    EOp::Add => Op::Add(x, y),
                    EOp::Sub => Op::Sub(x, y),
                    EOp::Mul => Op::Mul(x, y),
                    EOp::Div => Op::Div(x, y),
                    EOp::Pow => Op::Pow(x, y),
                })?
            }
            Ast::Call(name, args) => {
                let a: Vec<u32> =
                    args.iter().map(|x| self.walk(x, index)).collect::<Result<_, _>>()?;
                match (fn1(name), fn2(name), a.len()) {
                    (Some(f), _, 1) => self.push(Op::Call1(f, a[0]))?,
                    (_, Some(f), 2) => self.push(Op::Call2(f, a[0], a[1]))?,
                    // `min`/`max` take any number; fold them pairwise
                    (_, Some(f), n) if n >= 1 && matches!(f, Fn2::Min | Fn2::Max) => {
                        let mut acc = a[0];
                        for &x in &a[1..] {
                            acc = self.push(Op::Call2(f, acc, x))?;
                        }
                        acc
                    }
                    _ => return Err(format!("`{name}` cannot be called with {} here", a.len())),
                }
            }
            Ast::Measure(m, args) => return Err(crate::expr::measure_refusal(&m.text(args))),
            // a choice is made once, here, from the numbers the text was written with: a tape
            // runs no branch, and one over what it runs over would be a jump in the curve
            Ast::If(c, a, b) => {
                if let Some(v) = c.deps().into_iter().next() {
                    if !index.contains_key(v.as_str()) {
                        return Err(format!("`{v}` is not something this curve can read"));
                    }
                    return Err(format!(
                        "an `if` in a curve is decided once, as the curve is compiled, and `{v}` \
                         is a number the curve is evaluated over (its running formal, another \
                         formal, or the geometry it reads): choose where the component is \
                         called, and pass the number in"
                    ));
                }
                let holds = crate::expr::decide(c, &BTreeMap::new()).map_err(|e| e.to_string())?;
                self.walk(if holds { a } else { b }, index)?
            }
        })
    }

    /// Evaluate, with the gradient in every variable.
    pub fn eval(&self, x: &[f64], s: &mut Scratch) -> Value {
        eval_flat(&self.flat, self.n_vars, x, s)
    }
}

/// A value with its first three derivatives in the tape's **first** variable — `u`, the curve's
/// parameter — and the gradient of the first three of those in every variable.
///
/// This is what a contact that reads the curve's *direction* needs: a tangency is stated on
/// `C'(u)` and a curvature on `C''(u)`, each row differentiated in `u` (one order higher) and in
/// every coordinate the curve is written over (the gradient of that order).  `c[k]` is
/// `dᵏv/duᵏ` and `g[k][j]` is `∂c[k]/∂x[j]`, so `g[k][0] == c[k + 1]`.  Truncated Taylor
/// arithmetic, order by order, with the gradient carried through the same recurrences — the
/// one place the second- and third-order calculus is written, checked in `tests/tape.rs`
/// against finite differences of `eval_flat`.
#[derive(Clone, Copy, Debug, Default)]
pub struct Series {
    pub c: [f64; 4],
    pub g: [[f64; MAX_VARS]; 3],
}

/// Pascal's rows, for Leibniz and the quotient recurrence.
const BIN: [[f64; 4]; 4] = [
    [1.0, 0.0, 0.0, 0.0],
    [1.0, 1.0, 0.0, 0.0],
    [1.0, 2.0, 1.0, 0.0],
    [1.0, 3.0, 3.0, 1.0],
];

impl Series {
    fn constant(v: f64) -> Series {
        Series { c: [v, 0.0, 0.0, 0.0], ..Series::default() }
    }

    fn var(j: usize, v: f64, n: usize) -> Series {
        let mut s = Series::constant(v);
        if j == 0 {
            s.c[1] = 1.0;
        }
        if j < n {
            s.g[0][j] = 1.0;
        }
        s
    }

    /// Whether this is a constant of the tape: no gradient in any variable, `u` included —
    /// and then no derivative either, since the recurrences make one from the other.
    fn is_constant(&self, n: usize) -> bool {
        self.g[0][..n].iter().all(|&v| v == 0.0)
    }

    /// `d/du` of this series: what is known drops one order — `c[3]` and `g[2]` of the result
    /// are not known and are left 0, which is why a caller reads at most two orders of it.
    fn shift(&self) -> Series {
        let mut s = Series::constant(self.c[1]);
        s.c[1] = self.c[2];
        s.c[2] = self.c[3];
        s.g[0] = self.g[1];
        s.g[1] = self.g[2];
        s
    }

    fn map(&self, n: usize, f: impl Fn(f64) -> f64) -> Series {
        let mut s = Series::default();
        for k in 0..4 {
            s.c[k] = f(self.c[k]);
        }
        for k in 0..3 {
            s.g[k] = map(&self.g[k], n, &f);
        }
        s
    }

    fn zip(&self, b: &Series, n: usize, f: impl Fn(f64, f64) -> f64) -> Series {
        let mut s = Series::default();
        for k in 0..4 {
            s.c[k] = f(self.c[k], b.c[k]);
        }
        for k in 0..3 {
            s.g[k] = zip(&self.g[k], &b.g[k], n, &f);
        }
        s
    }

    /// Leibniz: `(ab)⁽ᵏ⁾ = Σ C(k, i) a⁽ⁱ⁾ b⁽ᵏ⁻ⁱ⁾`, and its gradient term by term.
    fn mul(&self, b: &Series, n: usize) -> Series {
        let mut s = Series::default();
        for k in 0..4 {
            for i in 0..=k {
                s.c[k] += BIN[k][i] * self.c[i] * b.c[k - i];
            }
        }
        for k in 0..3 {
            for i in 0..=k {
                for j in 0..n {
                    s.g[k][j] += BIN[k][i]
                        * (self.g[i][j] * b.c[k - i] + self.c[i] * b.g[k - i][j]);
                }
            }
        }
        s
    }

    /// `q = a / b`, order by order: `qₖ = (aₖ − Σᵢ₍ₖ C(k, i) qᵢ bₖ₋ᵢ) / b₀`, and its gradient.
    fn div(&self, b: &Series, n: usize) -> Series {
        let inv = 1.0 / b.c[0];
        let mut q = Series::default();
        for k in 0..4 {
            let mut acc = self.c[k];
            for i in 0..k {
                acc -= BIN[k][i] * q.c[i] * b.c[k - i];
            }
            q.c[k] = acc * inv;
        }
        for k in 0..3 {
            for j in 0..n {
                let mut acc = self.g[k][j] - q.c[k] * b.g[0][j];
                for i in 0..k {
                    acc -= BIN[k][i] * (q.g[i][j] * b.c[k - i] + q.c[i] * b.g[k - i][j]);
                }
                q.g[k][j] = acc * inv;
            }
        }
        q
    }

    /// `f(a)` for a one-argument `f` with derivatives `d[0..=3]` at `a₀` — Faà di Bruno to
    /// third order, and the gradient of the first three orders through the same terms.
    fn apply(&self, d: [f64; 4], n: usize) -> Series {
        let [a1, a2, a3] = [self.c[1], self.c[2], self.c[3]];
        let mut s = Series::default();
        s.c[0] = d[0];
        s.c[1] = d[1] * a1;
        s.c[2] = d[2] * a1 * a1 + d[1] * a2;
        s.c[3] = d[3] * a1 * a1 * a1 + 3.0 * d[2] * a1 * a2 + d[1] * a3;
        for j in 0..n {
            let (g0, g1, g2) = (self.g[0][j], self.g[1][j], self.g[2][j]);
            s.g[0][j] = d[1] * g0;
            s.g[1][j] = d[2] * a1 * g0 + d[1] * g1;
            s.g[2][j] =
                d[3] * a1 * a1 * g0 + 2.0 * d[2] * a1 * g1 + d[2] * a2 * g0 + d[1] * g2;
        }
        s
    }
}

/// The first three derivatives of a one-argument function, beside its value — `call1` one and
/// two orders further, with the same degree convention.
fn call1_series(f: Fn1, a: f64) -> [f64; 4] {
    const K: f64 = std::f64::consts::PI / 180.0;
    match f {
        Fn1::Sqrt => {
            let s = a.sqrt();
            if s == 0.0 {
                [0.0, 0.0, 0.0, 0.0]
            } else {
                [s, 0.5 / s, -0.25 / (s * s * s), 0.375 / (s * s * s * s * s)]
            }
        }
        Fn1::Abs => [a.abs(), a.signum(), 0.0, 0.0],
        Fn1::Sin => {
            let (s, c) = (a * K).dsin_cos();
            [s, K * c, -K * K * s, -K * K * K * c]
        }
        Fn1::Cos => {
            let (s, c) = (a * K).dsin_cos();
            [c, -K * s, -K * K * c, K * K * K * s]
        }
        Fn1::Tan => {
            let t = (a * K).dtan();
            let q = 1.0 + t * t;
            [t, K * q, 2.0 * K * K * t * q, 2.0 * K * K * K * q * (1.0 + 3.0 * t * t)]
        }
        Fn1::Asin | Fn1::Acos => {
            let w = 1.0 - a * a;
            let r = w.sqrt();
            let d = [1.0 / r / K, a / (w * r) / K, (1.0 + 2.0 * a * a) / (w * w * r) / K];
            match f {
                Fn1::Asin => [a.dasin().to_degrees(), d[0], d[1], d[2]],
                _ => [a.dacos().to_degrees(), -d[0], -d[1], -d[2]],
            }
        }
        Fn1::Atan => {
            let w = 1.0 + a * a;
            [
                a.datan().to_degrees(),
                1.0 / w / K,
                -2.0 * a / (w * w) / K,
                (6.0 * a * a - 2.0) / (w * w * w) / K,
            ]
        }
        Fn1::Exp => {
            let e = a.dexp();
            [e, e, e, e]
        }
        Fn1::Ln => [a.dln(), 1.0 / a, -1.0 / (a * a), 2.0 / (a * a * a)],
        Fn1::Log => {
            let l = std::f64::consts::LN_10;
            [a.dlog10(), 1.0 / (a * l), -1.0 / (a * a * l), 2.0 / (a * a * a * l)]
        }
        Fn1::Floor => [a.floor(), 0.0, 0.0, 0.0],
        Fn1::Ceil => [a.ceil(), 0.0, 0.0, 0.0],
        Fn1::Round => [a.round(), 0.0, 0.0, 0.0],
    }
}

impl Tape {
    /// Evaluate with derivatives in the first variable to third order, and the gradient of the
    /// first three orders — see `Series`.
    pub fn eval_series(&self, x: &[f64], s: &mut Scratch) -> Series {
        eval_series_flat(&self.flat, self.n_vars, x, s)
    }
}

/// `a^p` and its first three derivatives in `a`, the falling factorials `p (p−1) … (p−k+1)
/// a^(p−k)`.  At a zero base the `p`th derivative of a whole power is its factorial and the ones
/// past it are none (`x²` curves at its foot as anywhere); one that would be unbounded is read as
/// none, as `eval_flat` keeps it.
fn powers(a: f64, p: f64) -> [f64; 4] {
    let mut d = [a.dpowf(p); 4];
    let mut fall = 1.0;
    for k in 1..4 {
        fall *= p - (k - 1) as f64;
        d[k] = if a == 0.0 && p < k as f64 { 0.0 } else { fall * a.dpowf(p - k as f64) };
    }
    d
}

/// `eval_flat`, carried to third order in the first variable — the second walker over the
/// instructions, and deliberately so: each op's rule here is the *Taylor* rule, which contains
/// the first-order one, and `tests/tape.rs` holds the two to each other.
pub fn eval_series_flat(flat: &[f64], n_vars: usize, x: &[f64], s: &mut Scratch) -> Series {
    const K: f64 = std::f64::consts::PI / 180.0;
    let n_ops = flat.len() / WORD;
    let n = n_vars.min(MAX_VARS);
    // every slot is written before a later op reads it, so no clearing: only growth costs
    s.t.resize(n_ops.max(1), Series::default());
    for i in 0..n_ops {
        let w = &flat[i * WORD..i * WORD + WORD];
        let (a, b) = (w[1] as usize, w[2] as usize);
        // an operand is an earlier slot; a malformed one reads the last, as `view` bounds do
        let get = |k: usize| s.t[k.min(i.saturating_sub(1))];
        let out = if w[0] == code::CONST {
            Series::constant(w[1])
        } else if w[0] == code::VAR {
            Series::var(a, x.get(a).copied().unwrap_or(0.0), n)
        } else if w[0] == code::NEG {
            get(a).map(n, |p| -p)
        } else if w[0] == code::ADD {
            get(a).zip(&get(b), n, |p, q| p + q)
        } else if w[0] == code::SUB {
            get(a).zip(&get(b), n, |p, q| p - q)
        } else if w[0] == code::MUL {
            get(a).mul(&get(b), n)
        } else if w[0] == code::DIV {
            get(a).div(&get(b), n)
        } else if w[0] == code::POW {
            let (base, ex) = (get(a), get(b));
            if ex.is_constant(n) {
                // a fixed power: a one-argument function of the base
                base.apply(powers(base.c[0], ex.c[0]), n)
            } else {
                // a varying exponent: exp(b ln a), each a one-argument rule
                let e = base.apply(call1_series(Fn1::Ln, base.c[0]), n).mul(&ex, n);
                e.apply(call1_series(Fn1::Exp, e.c[0]), n)
            }
        } else if w[0] == code::CALL1 {
            let arg = get(a);
            arg.apply(call1_series(fn1_of(w[2]), arg.c[0]), n)
        } else {
            let (p, q) = (get(a), get(b));
            match fn2_of(w[3]) {
                // d atan2(a, b) = (b da − a db) / (a² + b²): the derivative as a series over the
                // shifted series, one order down — which is why `c[3]` needs `shift`'s `c[2]`
                // and nothing past it, and the gradient needs one order less again
                Fn2::Atan2 => {
                    let num = q.mul(&p.shift(), n).zip(&p.mul(&q.shift(), n), n, |x, y| x - y);
                    let den = p.mul(&p, n).zip(&q.mul(&q, n), n, |x, y| x + y);
                    let r = num.div(&den, n);
                    // the value and the first order are `call2`'s own; the rest the series
                    let (val, da, db) = call2(Fn2::Atan2, p.c[0], q.c[0]);
                    let mut o = Series::default();
                    o.c = [val, r.c[0] / K, r.c[1] / K, r.c[2] / K];
                    o.g[0] = zip(&p.g[0], &q.g[0], n, |x, y| da * x + db * y);
                    o.g[1] = map(&r.g[0], n, |x| x / K);
                    o.g[2] = map(&r.g[1], n, |x| x / K);
                    o
                }
                Fn2::Min => if p.c[0] <= q.c[0] { p } else { q },
                Fn2::Max => if p.c[0] >= q.c[0] { p } else { q },
                Fn2::Hypot => {
                    let sq = p.mul(&p, n).zip(&q.mul(&q, n), n, |x, y| x + y);
                    sq.apply(call1_series(Fn1::Sqrt, sq.c[0]), n)
                }
            }
        };
        s.t[i] = out;
    }
    match n_ops {
        0 => Series::default(),
        k => s.t[k - 1],
    }
}

/// Run a tape in its flat form: the first-order evaluator, and the place the first-order calculus
/// is written — `eval_series_flat` is the one other walker, and holds the same rules to third
/// order, the two kept together by `tests/tape.rs`.
///
/// A kernel calls this with the slice of its constants the tape occupies; `Tape::eval` calls it
/// with its own.
pub fn eval_flat(flat: &[f64], n_vars: usize, x: &[f64], s: &mut Scratch) -> Value {
    let n_ops = flat.len() / WORD;
    let n = n_vars.min(MAX_VARS);
    s.fit(n_ops.max(1), n.max(1));
    let (v, g) = (&mut s.v, &mut s.g);
    for i in 0..n_ops {
        let w = &flat[i * WORD..i * WORD + WORD];
        let (a, b) = (w[1] as usize, w[2] as usize);
        let (val, grad): (f64, [f64; MAX_VARS]) = if w[0] == code::CONST {
            (w[1], [0.0; MAX_VARS])
        } else if w[0] == code::VAR {
            let mut d = [0.0; MAX_VARS];
            if a < n {
                d[a] = 1.0;
            }
            (x.get(a).copied().unwrap_or(0.0), d)
        } else if w[0] == code::NEG {
            let (av, ad) = get(v, g, n, a);
            (-av, map(&ad, n, |p| -p))
        } else if w[0] == code::ADD {
            let ((av, ad), (bv, bd)) = (get(v, g, n, a), get(v, g, n, b));
            (av + bv, zip(&ad, &bd, n, |p, q| p + q))
        } else if w[0] == code::SUB {
            let ((av, ad), (bv, bd)) = (get(v, g, n, a), get(v, g, n, b));
            (av - bv, zip(&ad, &bd, n, |p, q| p - q))
        } else if w[0] == code::MUL {
            let ((av, ad), (bv, bd)) = (get(v, g, n, a), get(v, g, n, b));
            (av * bv, zip(&ad, &bd, n, |p, q| p * bv + av * q))
        } else if w[0] == code::DIV {
            let ((av, ad), (bv, bd)) = (get(v, g, n, a), get(v, g, n, b));
            let inv = 1.0 / bv;
            (av * inv, zip(&ad, &bd, n, |p, q| (p * bv - av * q) * inv * inv))
        } else if w[0] == code::POW {
            let ((av, ad), (bv, bd)) = (get(v, g, n, a), get(v, g, n, b));
            let val = av.dpowf(bv);
            // d(a^b) = a^b (b' ln a + b a'/a); the second term is written a^(b-1) b a' so a
            // constant exponent over a zero base is finite rather than a logarithm of one
            let p1 = if av == 0.0 && bv < 1.0 { 0.0 } else { av.dpowf(bv - 1.0) * bv };
            let l = if av > 0.0 { val * av.dln() } else { 0.0 };
            (val, zip(&ad, &bd, n, |p, q| p1 * p + l * q))
        } else if w[0] == code::CALL1 {
            let (av, ad) = get(v, g, n, a);
            let (val, d) = call1(fn1_of(w[2]), av);
            (val, map(&ad, n, |p| d * p))
        } else {
            let ((av, ad), (bv, bd)) = (get(v, g, n, a), get(v, g, n, b));
            let (val, da, db) = call2(fn2_of(w[3]), av, bv);
            (val, zip(&ad, &bd, n, |p, q| da * p + db * q))
        };
        v[i] = val;
        g[i * n..i * n + n].copy_from_slice(&grad[..n]);
    }
    match n_ops {
        0 => Value::default(),
        k => {
            let mut d = [0.0; MAX_VARS];
            d[..n].copy_from_slice(&g[(k - 1) * n..(k - 1) * n + n]);
            Value { v: v[k - 1], d }
        }
    }
}

fn get(v: &[f64], g: &[f64], n: usize, i: usize) -> (f64, [f64; MAX_VARS]) {
    let mut d = [0.0; MAX_VARS];
    d[..n].copy_from_slice(&g[i * n..i * n + n]);
    (v[i], d)
}

fn map(a: &[f64; MAX_VARS], n: usize, f: impl Fn(f64) -> f64) -> [f64; MAX_VARS] {
    let mut o = [0.0; MAX_VARS];
    for i in 0..n {
        o[i] = f(a[i]);
    }
    o
}

fn zip(
    a: &[f64; MAX_VARS],
    b: &[f64; MAX_VARS],
    n: usize,
    f: impl Fn(f64, f64) -> f64,
) -> [f64; MAX_VARS] {
    let mut o = [0.0; MAX_VARS];
    for i in 0..n {
        o[i] = f(a[i], b[i]);
    }
    o
}

/// The value and the derivative of a one-argument function.
///
/// The trigonometry is in degrees because `expr.rs`'s is, so every derivative through it carries
/// the `π/180` that convention costs — and every inverse carries `180/π` back.  Getting this
/// wrong is silent: the curve draws correctly and the solver takes the wrong step.  It is checked
/// against a finite difference of this same evaluator in `tests/tape.rs`.
fn call1(f: Fn1, a: f64) -> (f64, f64) {
    let d = call1_series(f, a);
    (d[0], d[1])
}

fn call2(f: Fn2, a: f64, b: f64) -> (f64, f64, f64) {
    const K: f64 = std::f64::consts::PI / 180.0;
    match f {
        Fn2::Atan2 => {
            let r2 = a * a + b * b;
            if r2 == 0.0 {
                (0.0, 0.0, 0.0)
            } else {
                (a.datan2(b).to_degrees(), b / r2 / K, -a / r2 / K)
            }
        }
        Fn2::Min => {
            if a <= b {
                (a, 1.0, 0.0)
            } else {
                (b, 0.0, 1.0)
            }
        }
        Fn2::Max => {
            if a >= b {
                (a, 1.0, 0.0)
            } else {
                (b, 0.0, 1.0)
            }
        }
        Fn2::Hypot => {
            let h = a.dhypot(b);
            if h == 0.0 {
                (0.0, 0.0, 0.0)
            } else {
                (h, a / h, b / h)
            }
        }
    }
}

const FN1S: [Fn1; 14] = [
    Fn1::Sqrt, Fn1::Abs, Fn1::Sin, Fn1::Cos, Fn1::Tan, Fn1::Asin, Fn1::Acos, Fn1::Atan,
    Fn1::Exp, Fn1::Ln, Fn1::Log, Fn1::Floor, Fn1::Ceil, Fn1::Round,
];
const FN2S: [Fn2; 4] = [Fn2::Atan2, Fn2::Min, Fn2::Max, Fn2::Hypot];

fn fn1_code(f: Fn1) -> f64 {
    FN1S.iter().position(|&x| x == f).unwrap_or(0) as f64
}
fn fn2_code(f: Fn2) -> f64 {
    FN2S.iter().position(|&x| x == f).unwrap_or(0) as f64
}
fn fn1_of(c: f64) -> Fn1 {
    FN1S[(c as usize).min(FN1S.len() - 1)]
}
fn fn2_of(c: f64) -> Fn2 {
    FN2S[(c as usize).min(FN2S.len() - 1)]
}

fn fn1(name: &str) -> Option<Fn1> {
    Some(match name {
        "sqrt" => Fn1::Sqrt,
        "abs" => Fn1::Abs,
        "sin" => Fn1::Sin,
        "cos" => Fn1::Cos,
        "tan" => Fn1::Tan,
        "asin" => Fn1::Asin,
        "acos" => Fn1::Acos,
        "atan" => Fn1::Atan,
        "exp" => Fn1::Exp,
        "ln" => Fn1::Ln,
        "log" => Fn1::Log,
        "floor" => Fn1::Floor,
        "ceil" => Fn1::Ceil,
        "round" => Fn1::Round,
        _ => return None,
    })
}

fn fn2(name: &str) -> Option<Fn2> {
    Some(match name {
        "atan2" => Fn2::Atan2,
        "min" => Fn2::Min,
        "max" => Fn2::Max,
        "hypot" => Fn2::Hypot,
        _ => return None,
    })
}

/* -- a tape over any number ------------------------------------------------------------------- */

/// A number a tape runs over generically (`eval_num`): one that carries a one-argument function
/// through its derivatives at the value — a plain number its value, a `Dual` the chain rule, a
/// Taylor `Jet` Faà di Bruno, so a traced body in space reads its expressions along any
/// direction of its variables (#326).
pub(crate) trait TapeNum: crate::kernels::Num {
    /// `f(self)`, where `d` is `f` and its first three derivatives at `self`'s value.
    fn apply1(self, d: [f64; 4]) -> Self;
}

impl TapeNum for f64 {
    fn apply1(self, d: [f64; 4]) -> f64 {
        d[0]
    }
}

impl<const N: usize> TapeNum for crate::kernels::Dual<N> {
    fn apply1(self, d: [f64; 4]) -> Self {
        crate::kernels::Dual { v: d[0], g: self.g.map(|x| d[1] * x) }
    }
}

impl TapeNum for crate::taylor::Jet {
    /// Exact to the third order, the one `call1_series` carries.
    fn apply1(self, d: [f64; 4]) -> Self {
        crate::taylor::Jet::from_derivatives(&d).compose(self.shift(-self.0[0]))
    }
}

/// `eval_flat`'s value over any `TapeNum` — the third walker over the instructions, and one that
/// writes no calculus of its own: each op's derivatives are its type's arithmetic, a function's
/// `call1_series` (`tests/tape.rs` holds it to the other two: the value over `f64`, the gradient
/// over `Dual`, the series over `Jet`).  `None` for an exponent that varies, whose `exp`/`ln` it
/// does not carry.
pub(crate) fn eval_num<T: TapeNum>(flat: &[f64], x: &[T]) -> Option<T> {
    const K: f64 = std::f64::consts::PI / 180.0;
    let n_ops = flat.len() / WORD;
    let mut v: Vec<T> = Vec::with_capacity(n_ops);
    for i in 0..n_ops {
        let w = &flat[i * WORD..i * WORD + WORD];
        let get = |k: f64| v.get((k as usize).min(i.saturating_sub(1))).copied();
        let out = if w[0] == code::CONST {
            T::cst(w[1])
        } else if w[0] == code::VAR {
            x.get(w[1] as usize).copied().unwrap_or(T::cst(0.0))
        } else if w[0] == code::NEG {
            T::cst(0.0) - get(w[1])?
        } else if w[0] == code::ADD {
            get(w[1])? + get(w[2])?
        } else if w[0] == code::SUB {
            get(w[1])? - get(w[2])?
        } else if w[0] == code::MUL {
            get(w[1])? * get(w[2])?
        } else if w[0] == code::DIV {
            get(w[1])? / get(w[2])?
        } else if w[0] == code::POW {
            let (base, ex) = (get(w[1])?, get(w[2])?);
            // a fixed power, as `eval_series_flat` reads one; the exponent's own derivative is not
            // carried, so one that moves is refused
            let p = ex.val();
            let moves = (ex - T::cst(p)).val() != 0.0;
            if moves {
                return None;
            }
            base.apply1(powers(base.val(), p))
        } else if w[0] == code::CALL1 {
            let a = get(w[1])?;
            a.apply1(call1_series(fn1_of(w[2]), a.val()))
        } else {
            let (a, b) = (get(w[1])?, get(w[2])?);
            match fn2_of(w[3]) {
                Fn2::Atan2 => T::atan2(a, b) * T::cst(1.0 / K),
                Fn2::Min => if a.val() <= b.val() { a } else { b },
                Fn2::Max => if a.val() >= b.val() { a } else { b },
                Fn2::Hypot => (a * a + b * b).sqrt(),
            }
        };
        v.push(out);
    }
    v.last().copied().or(Some(T::cst(0.0)))
}

/// Whether a tape's formula has no corner and no step in it: no `abs`, `min`, `max` or rounding.
pub(crate) fn smooth(flat: &[f64]) -> bool {
    flat.chunks_exact(WORD).all(|w| {
        if w[0] == code::CALL1 {
            matches!(fn1_of(w[2]), Fn1::Sqrt | Fn1::Sin | Fn1::Cos)
        } else {
            let known = [code::CONST, code::VAR, code::NEG, code::ADD, code::SUB, code::MUL, code::DIV,
                         code::POW];
            known.contains(&w[0]) || fn2_of(w[3]) == Fn2::Hypot
        }
    })
}

/// **A tape over intervals** (#391 S5): an enclosure of the value, and of its derivative in
/// variable `along`, for every point of the boxes `x` — the fourth walker, forward-mode duals over
/// `interval::Interval`, so a joint's drive bounds its pose and its speed over a stretch of the
/// roll as `MotionBounds` and `Family::inverse_point_speed_bound_over` need, conservatively.  In
/// the tape's own units (trigonometry in degrees).  It fails closed for what it carries no
/// enclosure of — `tan`, the inverse trigonometry, `exp`, `ln`, `log`, the roundings, `atan2`, a
/// power whose exponent varies or is not a whole number — and wherever a division, a root or a
/// length's derivative reaches zero.
pub(crate) fn eval_interval(flat: &[f64], x: &[crate::interval::Interval], along: usize)
    -> Result<[crate::interval::Interval; 2], crate::interval::Error> {
    use crate::interval::{Error, Interval as I};
    let k = std::f64::consts::PI / 180.0;
    let deg = I::new(k.next_down(), k.next_up())?;
    let n_ops = flat.len() / WORD;
    let mut v: Vec<[I; 2]> = Vec::with_capacity(n_ops);
    for i in 0..n_ops {
        let w = &flat[i * WORD..i * WORD + WORD];
        let get = |k: f64| -> Result<[I; 2], Error> {
            v.get((k as usize).min(i.saturating_sub(1))).copied().ok_or(Error::InvalidBounds)
        };
        let out = if w[0] == code::CONST {
            [I::point(w[1])?, I::ZERO]
        } else if w[0] == code::VAR {
            let j = w[1] as usize;
            [*x.get(j).ok_or(Error::InvalidBounds)?, if j == along { I::ONE } else { I::ZERO }]
        } else if w[0] == code::NEG {
            let [a, da] = get(w[1])?;
            [a.neg(), da.neg()]
        } else if w[0] == code::ADD || w[0] == code::SUB {
            let ([a, da], [b, db]) = (get(w[1])?, get(w[2])?);
            if w[0] == code::ADD { [a.add(b)?, da.add(db)?] } else { [a.sub(b)?, da.sub(db)?] }
        } else if w[0] == code::MUL {
            let ([a, da], [b, db]) = (get(w[1])?, get(w[2])?);
            [a.mul(b)?, da.mul(b)?.add(a.mul(db)?)?]
        } else if w[0] == code::DIV {
            let ([a, da], [b, db]) = (get(w[1])?, get(w[2])?);
            let q = a.div(b)?;
            [q, da.sub(q.mul(db)?)?.div(b)?]
        } else if w[0] == code::POW {
            let ([a, da], [e, de]) = (get(w[1])?, get(w[2])?);
            let [p, hi] = e.bounds();
            if p != hi || de != I::ZERO || p.fract() != 0.0 || p.abs() > 64.0 {
                return Err(Error::OutsideDomain);
            }
            // a whole power: the square once for each pair, so an even one is never negative,
            // and the base once more for an odd one
            let power = |n: i64| -> Result<I, Error> {
                let sq = a.square()?;
                let mut r = if n % 2 == 1 { a } else { I::ONE };
                for _ in 0..n / 2 { r = r.mul(sq)?; }
                Ok(r)
            };
            let n = p as i64;
            let value = if n >= 0 { power(n)? } else { I::ONE.div(power(-n)?)? };
            let slope = match n {
                0 => I::ZERO,
                n if n > 0 => I::point(n as f64)?.mul(power(n - 1)?)?,
                n => I::point(n as f64)?.div(power(1 - n)?)?,
            };
            [value, slope.mul(da)?]
        } else if w[0] == code::CALL1 {
            let [a, da] = get(w[1])?;
            let trig = || a.mul(deg)?.sin_cos_periodic();
            match fn1_of(w[2]) {
                Fn1::Sin => {
                    let (s, c) = trig()?;
                    [s, c.mul(deg)?.mul(da)?]
                }
                Fn1::Cos => {
                    let (s, c) = trig()?;
                    [c, s.neg().mul(deg)?.mul(da)?]
                }
                Fn1::Sqrt => {
                    let r = a.sqrt()?;
                    let d = if da == I::ZERO { I::ZERO }
                        else { da.div(r.mul(I::point(2.0)?)?)? };
                    [r, d]
                }
                Fn1::Abs => {
                    let [lo, hi] = a.bounds();
                    if lo >= 0.0 { [a, da] }
                    else if hi <= 0.0 { [a.neg(), da.neg()] }
                    else {
                        let m = da.bounds()[0].abs().max(da.bounds()[1].abs());
                        [I::new(0.0, lo.abs().max(hi))?, I::new(-m, m)?]
                    }
                }
                _ => return Err(Error::OutsideDomain),
            }
        } else {
            let ([a, da], [b, db]) = (get(w[1])?, get(w[2])?);
            let ([al, ah], [bl, bh]) = (a.bounds(), b.bounds());
            match fn2_of(w[3]) {
                f @ (Fn2::Min | Fn2::Max) => {
                    let min = f == Fn2::Min;
                    let value = if min { I::new(al.min(bl), ah.min(bh))? }
                        else { I::new(al.max(bl), ah.max(bh))? };
                    // one operand wholly past the other is the one taken; otherwise either's slope
                    let first = if min { ah < bl } else { al > bh };
                    let second = if min { bh < al } else { bl > ah };
                    let ([p, q], [r, t]) = (da.bounds(), db.bounds());
                    let either = I::new(p.min(r), q.max(t))?;
                    [value, if first { da } else if second { db } else { either }]
                }
                Fn2::Hypot => {
                    let h = a.square()?.add(b.square()?)?.sqrt()?;
                    let d = if da == I::ZERO && db == I::ZERO { I::ZERO }
                        else { a.mul(da)?.add(b.mul(db)?)?.div(h)? };
                    [h, d]
                }
                Fn2::Atan2 => return Err(Error::OutsideDomain),
            }
        };
        v.push(out);
    }
    Ok(v.last().copied().unwrap_or([I::ZERO, I::ZERO]))
}

/// A tape's value and its first three derivatives along `dir` at `x`, read by `eval_num` over
/// Taylor jets: what a body traced in space reads its expressions as (#326), and what
/// `tests/tape.rs` holds to the other two walkers.
pub fn derivatives_along(flat: &[f64], x: &[f64], dir: &[f64]) -> Option<[f64; 4]> {
    use crate::taylor::Jet;
    let xs: Vec<Jet> = x.iter().zip(dir).map(|(&v, &d)| Jet::from(&[v, d])).collect();
    let j = eval_num::<Jet>(flat, &xs)?;
    Some([j.nth(0), j.nth(1), j.nth(2), j.nth(3)])
}

// Object file schema.
crate::choice!(Fn1 { Sqrt, Abs, Sin, Cos, Tan, Asin, Acos, Atan, Exp, Ln, Log, Floor, Ceil, Round });
crate::choice!(Fn2 { Atan2, Min, Max, Hypot });
crate::choice!(Op { Const(a0), Var(a0), Neg(a0), Add(a0, a1), Sub(a0, a1), Mul(a0, a1), Div(a0, a1), Pow(a0,
    a1), Call1(a0, a1), Call2(a0, a1, a2) });
crate::record!(Tape { ops, flat, n_vars });
