//! **A free curve in space** (#138): a cable between two posts, `∫ f(p, t) ds` over a point of three
//! coordinates and a unit direction.
//!
//! In arc length `p' = t`, `λ' = −f_p`, with `H = f + λ·t` and the direction wherever `H` is least
//! over the unit sphere: `f_t + λ` along `t`, by Newton on the sphere from where it last was.
//! Legendre's condition is that `H`'s second derivative there, `P f_tt P − (t·(f_t + λ)) P` with `P`
//! across `t`, is positive definite.  The curve's outer columns are its ends and its length, and it is
//! shot as a strip is (`six`).
//!
//! It starts from an arc through its ends in the plane its chord and the force on it make, either
//! way round, a gentle one, and is walked from there to the length asked.

#[allow(unused_imports)]
use crate::fmath::Det;
use super::flow::Lagrangian;
use crate::variational::Extremum;
use super::shoot::{arc, EASY, SEGMENTS, TAUT};
use super::six::{self, Law, Shot, COLD, N, W};
use crate::space::{cross, dot, norm, sub};
use crate::{ode, tape};

pub use super::six::OUTER;

type V3 = [f64; 3];

/// The rope's problem in space: its state the point and the force, its outer columns `a`, `b`, `L`.
pub struct Space;

impl Law for Space {
    type Branch = V3;
    type Flow<'a> = Flow<'a>;
    const FROM: [usize; 3] = [0, 1, 2];
    const TO: [usize; 3] = [3, 4, 5];
    const LEN: usize = LEN;

    fn flow(lag: &Lagrangian, t: V3) -> Flow<'_> {
        Flow { lag, sc: tape::Scratch::new(), t }
    }

    fn point(flow: &mut Flow<'_>, z: &[f64]) -> Option<six::Point> {
        let p = flow.at(z, false)?;
        Some(six::Point { f: p.flow(), h: p.h, hz: p.h_z() })
    }

    fn scales(z: &[f64], len: f64, h: f64) -> [f64; N] {
        let force = norm([z[3], z[4], z[5]]).max(h.abs()).max(1e-300);
        [len, len, len, force, force, force]
    }
}

const LEN: usize = 6;

/// The integrand's derivatives over `[t, p]`, to the second order.
#[derive(Clone, Copy, Debug, Default)]
struct Partials {
    f: f64,
    g: [f64; N],
    h: [[f64; N]; N],
}

/// The flow at one state: the direction, two unit vectors across it and the inverse of `H`'s
/// second derivative over them.
#[derive(Clone, Copy, Debug)]
pub struct Point {
    pub t: V3,
    pub h: f64,
    d: Partials,
    across: [V3; 2],
    inv: [[f64; 2]; 2],
}

pub struct Flow<'a> {
    lag: &'a Lagrangian,
    sc: tape::Scratch,
    pub t: V3,
}

const NEWTON: usize = 40;

/// Two unit vectors across unit `t`.
fn across(t: V3) -> [V3; 2] {
    let k = (0..3).min_by(|&a, &b| t[a].abs().total_cmp(&t[b].abs())).expect("three");
    let mut e = [0.0; 3];
    e[k] = 1.0;
    let c = cross(t, e);
    let u = c.map(|x| x / norm(c));
    [u, cross(t, u)]
}

impl Flow<'_> {
    fn partials(&mut self, t: V3, p: V3, full: bool) -> Partials {
        let v = [t[0], t[1], t[2], p[0], p[1], p[2]];
        let mut d = Partials::default();
        for k in 0..if full { N } else { 3 } {
            // the `k`th tape's variables: the `k`th first, the rest in order (`flow::SPACE`)
            let slots: [usize; N] = std::array::from_fn(|i| match i {
                0 => k,
                i if i <= k => i - 1,
                i => i,
            });
            let s = tape::eval_series_flat(&self.lag.tapes[k], N, &slots.map(|i| v[i]), &mut self.sc);
            if k == 0 {
                d.f = s.c[0];
                d.g[0] = s.c[1];
                for i in 1..N {
                    d.g[slots[i]] = s.g[0][i];
                }
            }
            d.h[k][k] = s.c[2];
            for i in 1..N {
                d.h[k][slots[i]] = s.g[1][i];
            }
        }
        d
    }

    /// The direction at `z` from where it last was, where `H` is least over the sphere: the
    /// opposite one is tried before giving up, as in a plane (`flow::Flow::at`).
    pub fn at(&mut self, z: &[f64], full: bool) -> Option<Point> {
        let from = self.t;
        for start in [from, from.map(|x| -x)] {
            if let Some(mut p) = self.root(z, start) {
                self.t = p.t;
                if full {
                    p.d = self.partials(p.t, [z[0], z[1], z[2]], true);
                }
                return Some(p);
            }
        }
        self.t = from;
        None
    }

    fn root(&mut self, z: &[f64], mut t: V3) -> Option<Point> {
        let (p, l) = ([z[0], z[1], z[2]], [z[3], z[4], z[5]]);
        for _ in 0..NEWTON {
            let d = self.partials(t, p, false);
            let g: V3 = std::array::from_fn(|i| d.g[i] + l[i]);
            let e = across(t);
            let pull = dot(g, t);
            let m = |a: usize, b: usize| -> f64 {
                (0..3).map(|i| (0..3).map(|j| e[a][i] * d.h[i][j] * e[b][j]).sum::<f64>()).sum::<f64>()
                    - if a == b { pull } else { 0.0 }
            };
            let (a, b, c) = (m(0, 0), m(0, 1), m(1, 1));
            let det = a * c - b * b;
            let r = [dot(g, e[0]), dot(g, e[1])];
            if !(det.is_finite() && r[0].is_finite() && r[1].is_finite()) || det == 0.0 {
                return None;
            }
            let inv = [[c / det, -b / det], [-b / det, a / det]];
            let s = [inv[0][0] * r[0] + inv[0][1] * r[1], inv[1][0] * r[0] + inv[1][1] * r[1]];
            let size = s[0].dhypot(s[1]);
            if size <= 1e-15 {
                // least, not greatest and not between
                return (det > 0.0 && a > 0.0)
                    .then_some(Point { t, h: d.f + dot(l, t), d, across: e, inv });
            }
            // no more than half a radian at once
            let k = (0.5 / size).min(1.0);
            let n: V3 = std::array::from_fn(|i| t[i] - k * (s[0] * e[0][i] + s[1] * e[1][i]));
            let next = n.map(|x| x / norm(n));
            if size <= 1e-14 && next == t {
                return (det > 0.0 && a > 0.0)
                    .then_some(Point { t, h: d.f + dot(l, t), d, across: e, inv });
            }
            t = next;
        }
        None
    }
}

impl Point {
    /// `z' = (t, −f_p)`.
    pub fn flow(&self) -> [f64; N] {
        let (t, g) = (self.t, self.d.g);
        [t[0], t[1], t[2], -g[3], -g[4], -g[5]]
    }

    /// `∂H/∂z = (f_p, t)`, the direction's own term vanishing.
    pub fn h_z(&self) -> [f64; N] {
        let (t, g) = (self.t, self.d.g);
        [g[3], g[4], g[5], t[0], t[1], t[2]]
    }

    /// `dt/dz = −E M⁻¹ Eᵀ [f_tp | I]`, `E` the two vectors across it.
    pub fn t_z(&self) -> [[f64; N]; 3] {
        let e = self.across;
        let rhs: [[f64; N]; 2] = std::array::from_fn(|a| std::array::from_fn(|c| {
            if c < 3 { (0..3).map(|i| e[a][i] * self.d.h[i][3 + c]).sum() } else { e[a][c - 3] }
        }));
        std::array::from_fn(|i| std::array::from_fn(|c| {
            -(0..2).map(|a| e[a][i] * (self.inv[a][0] * rhs[0][c] + self.inv[a][1] * rhs[1][c]))
                .sum::<f64>()
        }))
    }
}

impl ode::Rate for Flow<'_> {
    type Branch = V3;

    fn width(&self) -> usize {
        N
    }

    fn rate(&mut self, _s: f64, z: &[f64], out: &mut [f64], jac: Option<&mut [f64]>) -> bool {
        let Some(p) = self.at(&z[..N], jac.is_some()) else { return false };
        out[..N].copy_from_slice(&p.flow());
        let Some(a) = jac else { return true };
        let tz = p.t_z();
        for i in 0..3 {
            a[i * N..(i + 1) * N].copy_from_slice(&tz[i]);
            for c in 0..N {
                let through: f64 = (0..3).map(|k| p.d.h[3 + i][k] * tz[k][c]).sum();
                let own = if c < 3 { p.d.h[3 + i][3 + c] } else { 0.0 };
                a[(3 + i) * N + c] = -through - own;
            }
        }
        true
    }

    fn branch(&self) -> V3 {
        self.t
    }

    fn set_branch(&mut self, t: V3) {
        self.t = t;
    }
}

/* -- the shape ---------------------------------------------------------------------------- */

/// A curve's shape between its ends: the segment itself where its length is its chord's.
#[derive(Clone, Debug)]
pub enum Hung {
    Taut,
    Shape(Shot<V3>),
}

type Outer = [f64; OUTER];

fn ends(o: &Outer) -> (V3, V3) {
    ([o[0], o[1], o[2]], [o[3], o[4], o[5]])
}

/// The shape of a curve of columns `o`, walked from `prev` where there is one.
pub fn solve(lag: &Lagrangian, o: &Outer, prev: Option<(&Outer, &Hung)>) -> Option<Hung> {
    let (a, b) = ends(o);
    let chord = norm(sub(b, a));
    if !(o.iter().all(|x| x.is_finite()) && chord > 0.0 && o[LEN] >= chord * (1.0 - TAUT)) {
        return None;
    }
    if o[LEN] <= chord * (1.0 + TAUT) {
        return Some(Hung::Taut);
    }
    if let Some((from, Hung::Shape(s))) = prev {
        if let Some(s) = six::walk::<Space>(lag, from, s, o) {
            return Some(Hung::Shape(s));
        }
    }
    // a long curve from a gentle one, walked out
    let mut gentle = *o;
    gentle[LEN] = o[LEN].min(EASY * chord);
    let s = seeded(lag, &gentle)?;
    Some(Hung::Shape(six::walk::<Space>(lag, &gentle, &s, o)?))
}

/// The shape from an arc of its length through its ends: in the plane of the chord and the force
/// the energy puts on it, bowed the way it pushes, else back, else in the plane across that one.
fn seeded(lag: &Lagrangian, o: &Outer) -> Option<Shot<V3>> {
    let (a, b) = ends(o);
    let chord = norm(sub(b, a));
    let along = sub(b, a).map(|x| x / chord);
    let mid = std::array::from_fn(|i| 0.5 * (a[i] + b[i]));
    let push = Space::flow(lag, along).partials(along, mid, true);
    // across the chord, what the energy falls along: `−f_p` and what its turning with the direction
    // adds, `d/ds f_t = f_tp·t`
    let force: V3 = std::array::from_fn(|i| {
        (0..3).map(|j| push.h[i][3 + j] * along[j]).sum::<f64>() - push.g[3 + i]
    });
    let off = dot(force, along);
    let side: V3 = std::array::from_fn(|i| force[i] - off * along[i]);
    let size = norm(side);
    let free = across(along);
    let first = if size > 1e-9 * norm(push.g[3..].try_into().expect("three")).max(1e-300) {
        side.map(|x| x / size)
    } else {
        free[0]
    };
    let other = cross(along, first);
    [first, first.map(|x| -x), other, other.map(|x| -x)].into_iter()
        .find_map(|n| arced(lag, o, along, n))
}

/// Newton from the arc through the ends bowed toward `n`: its force where it starts, by least
/// squares over what the direction asks along it, `f_t + λ` along `t`.
fn arced(lag: &Lagrangian, o: &Outer, along: V3, n: V3) -> Option<Shot<V3>> {
    const SAMPLES: usize = 64;
    let (a, b) = ends(o);
    let chord = norm(sub(b, a));
    let len = o[LEN];
    let (th0, k) = arc([0.0, 0.0], [chord, 0.0], len, 1.0);
    let ds = len / SAMPLES as f64;
    let lift = |x: f64, y: f64| -> V3 { std::array::from_fn(|i| x * along[i] + y * n[i]) };
    let mut flow = Space::flow(lag, along);
    let (mut fp, mut last) = ([0.0f64; 3], None::<V3>);
    let mut rows = crate::linalg::Mat::zeros(2 * (SAMPLES + 1), 3);
    let mut rhs = Vec::with_capacity(2 * (SAMPLES + 1));
    let mut way = Vec::with_capacity(SAMPLES + 1);
    for i in 0..=SAMPLES {
        let (p, th) = super::shoot::on_arc([0.0, 0.0], th0, k, i as f64 * ds);
        let at = lift(p[0], p[1]);
        let p: V3 = std::array::from_fn(|c| a[c] + at[c]);
        let (s, c) = th.dsin_cos();
        let t = lift(c, s);
        let d = flow.partials(t, p, false);
        // the point's own derivatives come of the first tape
        let now = [d.g[3], d.g[4], d.g[5]];
        if let Some(l) = last {
            fp = std::array::from_fn(|c| fp[c] + 0.5 * ds * (l[c] + now[c]));
        }
        last = Some(now);
        for (q, e) in across(t).into_iter().enumerate() {
            let r = 2 * i + q;
            rows.data[3 * r..3 * r + 3].copy_from_slice(&e);
            rhs.push((0..3).map(|c| e[c] * (fp[c] - d.g[c])).sum::<f64>());
        }
        way.push((p, t, fp));
    }
    let (x, _) = crate::linalg::min_norm_solve(&rows, &rhs, 1e-12);
    let mut q = vec![x[0], x[1], x[2]];
    let mut from = [along; SEGMENTS];
    from[0] = way[0].1;
    for m in 1..SEGMENTS {
        let (p, t, fp) = way[m * SAMPLES / SEGMENTS];
        q.extend([p[0], p[1], p[2], x[0] - fp[0], x[1] - fp[1], x[2] - fp[2]]);
        from[m] = t;
    }
    six::settle::<Space>(lag, o, q, &from, COLD)
}

thread_local! {
    /// The last shapes each problem was solved to, by its constants (`extremal::SEEN`'s, in space).
    static SEEN: std::cell::RefCell<std::collections::BTreeMap<Vec<u64>, Vec<(Outer, Hung)>>> =
        const { std::cell::RefCell::new(std::collections::BTreeMap::new()) };
}

/// The shape a curve's problem `k` (its Lagrangian, as `Lagrangian::write` writes it) comes to at
/// `o`, warm from the nearest remembered — with the Lagrangian.
pub fn shape_for(k: &[f64], o: &Outer) -> Option<(Lagrangian, Hung)> {
    let (lag, _) = Lagrangian::read(k).filter(|(l, _)| l.spatial())?;
    let key: Vec<u64> = k.iter().map(|v| v.to_bits()).collect();
    let far = |p: &Outer| p.iter().zip(o).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    let prev = SEEN.with(|s| s.borrow().get(&key)
        .and_then(|v| v.iter().min_by(|a, b| far(&a.0).total_cmp(&far(&b.0))).cloned()));
    if let Some((_, h)) = prev.as_ref().filter(|(p, _)| p == o) {
        return Some((lag, h.clone()));
    }
    let h = solve(&lag, o, prev.as_ref().map(|(p, h)| (p, h)))?;
    SEEN.with(|s| {
        let mut s = s.borrow_mut();
        if s.len() >= super::SEEN_MAX {
            s.clear();
        }
        let v = s.entry(key).or_default();
        v.insert(0, (*o, h.clone()));
        v.truncate(super::KEEP);
    });
    Some((lag, h))
}

/* -- reading a shape ---------------------------------------------------------------------- */

/// The curve at `u`: `C`, `C'` and `C''` in `u`, `H`, and — where asked — the gradients of the first
/// two and of `H` over `[u, a, b, L]`.
pub struct At {
    pub c: [V3; 3],
    pub h: f64,
    pub g: [[[f64; W]; 3]; 2],
    pub gh: [f64; W],
}

pub fn at(lag: &Lagrangian, o: &Outer, s: &Hung, u: f64, deriv: bool) -> Option<At> {
    let len = o[LEN];
    let mut g = [[[0.0; W]; 3]; 2];
    let Hung::Shape(s) = s else {
        let (a, b) = ends(o);
        let d = sub(b, a);
        for i in 0..3 {
            g[0][i][0] = d[i];
            g[0][i][1 + i] = 1.0 - u;
            g[0][i][4 + i] = u;
            g[1][i][1 + i] = -1.0;
            g[1][i][4 + i] = 1.0;
        }
        return Some(At { c: [std::array::from_fn(|i| a[i] + u * d[i]), d, [0.0; 3]],
                         h: f64::INFINITY, g, gh: [0.0; W] });
    };
    let r = six::at::<Space>(lag, o, s, u, deriv)?;
    let p = Space::flow(lag, r.branch).at(&r.z, true)?;
    let tz = p.t_z();
    let turn: V3 = std::array::from_fn(|i| (0..N).map(|q| tz[i][q] * r.point.f[q]).sum());
    let mut gh = [0.0; W];
    if deriv {
        for c in 0..W {
            let dz = |q: usize| r.dz[q * W + c];
            for i in 0..3 {
                g[0][i][c] = dz(i);
                g[1][i][c] = len * (0..N).map(|q| tz[i][q] * dz(q)).sum::<f64>();
                if c == 1 + LEN {
                    g[1][i][c] += p.t[i];
                }
            }
            gh[c] = (0..N).map(|q| r.point.hz[q] * dz(q)).sum();
        }
    }
    Some(At { c: [[r.z[0], r.z[1], r.z[2]], p.t.map(|x| len * x), turn.map(|x| len * len * x)],
              h: p.h, g, gh })
}

/// Points conjugate to the curve's start before its end (`six::conjugate`).
pub fn conjugate(lag: &Lagrangian, o: &Outer, s: &Shot<V3>) -> Option<usize> {
    six::conjugate::<Space>(lag, o[LEN], s)
}

/// The gradient of `C''` at `u` over `[u, a, b, L]`, a row a column: the integrand's third derivatives
/// are not to be had, so by central differences — along the curve at one shape, over its ends and
/// its length of shapes solved warm from it.
pub fn bending(lag: &Lagrangian, o: &Outer, s: &Hung, u: f64) -> Option<[V3; W]> {
    let mut out = [[0.0; 3]; W];
    if let Hung::Taut = s {
        return Some(out);
    }
    const DU: f64 = 1e-5;
    let (lo, hi) = ((u - DU).max(0.0), (u + DU).min(1.0));
    let second = |o: &Outer, s: &Hung, u: f64| Some(at(lag, o, s, u, false)?.c[2]);
    let slope = |m: V3, p: V3, d: f64| -> V3 { std::array::from_fn(|i| (p[i] - m[i]) / d) };
    out[0] = slope(second(o, s, lo)?, second(o, s, hi)?, hi - lo);
    let h = 1e-6 * o[LEN].max(1.0);
    for c in 0..OUTER {
        let by = |sign: f64| {
            let mut oo = *o;
            oo[c] += sign * h;
            second(&oo, &solve(lag, &oo, Some((o, s)))?, u)
        };
        out[1 + c] = slope(by(-1.0)?, by(1.0)?, 2.0 * h);
    }
    Some(out)
}

/* -- the length and the verdict -------------------------------------------------------------- */

/// The row of a curve whose length nothing holds (`extremal::transversal_res`'s in space): `H` at
/// its end, over `[a, b, L]`.
pub fn transversal_res(n: usize, v: &[f64], k: &[f64], r: &mut [f64]) {
    let nk = k.len() / n.max(1);
    for i in 0..n {
        r[i] = end_of(&k[nk * i..nk * (i + 1)], &v[OUTER * i..OUTER * (i + 1)], false)
            .map_or(f64::NAN, |a| a.h);
    }
}

pub fn transversal_jac(n: usize, v: &[f64], k: &[f64], j: &mut [f64]) {
    let nk = k.len() / n.max(1);
    for i in 0..n {
        let row = &mut j[OUTER * i..OUTER * (i + 1)];
        match end_of(&k[nk * i..nk * (i + 1)], &v[OUTER * i..OUTER * (i + 1)], true) {
            Some(a) => row.copy_from_slice(&a.gh[1..]),
            None => row.fill(f64::NAN),
        }
    }
}

fn end_of(k: &[f64], v: &[f64], deriv: bool) -> Option<At> {
    let o: Outer = v.try_into().ok()?;
    let (lag, s) = shape_for(k, &o)?;
    at(&lag, &o, &s, 1.0, deriv)
}

/// What the stationary shape is, of the Lagrangian as it is minimised (`extremal::verdict`):
/// Legendre's condition holds wherever a shape was found (`Flow::at`), so a minimum is one with no
/// point conjugate to its start and, where its length is free, `H` rising as it lengthens.
pub fn verdict(lag: &Lagrangian, o: &Outer, s: &Hung, free_len: bool) -> Extremum {
    let Hung::Shape(shot) = s else { return Extremum::Degenerate };
    let Some(mut index) = conjugate(lag, o, shot) else { return Extremum::Degenerate };
    if free_len {
        let Some(a) = at(lag, o, s, 1.0, true) else { return Extremum::Degenerate };
        let (rise, scale) = (a.gh[1 + LEN], norm([shot.q[0], shot.q[1], shot.q[2]]) / o[LEN]);
        if !(rise.abs() > 1e-7 * scale) {
            return Extremum::Degenerate;
        }
        index += usize::from(rise < 0.0);
    }
    if index == 0 { Extremum::Minimum } else { Extremum::Saddle }
}
