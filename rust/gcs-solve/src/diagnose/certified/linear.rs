//! **How a measurement varies with the drawing's limits, proved where it is linear** (#1898).
//!
//! What is measured is one row more, `m(x)`, added to a copy of the drawing.  Where every equation
//! between it and the numbers with limits is linear, it is a sum of those equations, each times a
//! number: from the measured columns back, each block of `Order` gives the multipliers that take its
//! columns out of what is left, and leaves what its equations read of the blocks before it.  What no
//! equation is left for is nothing, or a freedom the measurement moves with.  Then
//!
//! ```text
//! m(x) = m(x₀) − Σ λᵢ (rᵢ(x₀) + dᵢ·off) + ρ·(x − x₀)
//! ```
//!
//! at *every* `x` the equations hold at, wherever that is: `rᵢ(x₀)` is what the solve left, `dᵢ` how
//! the dimension's number moves its row, and `ρ` what rounding left of the columns, which is bounded
//! by how far the limits can move them.  So the sizes nearest to failing are ends, read off the sum.
//!
//! **No answer** — never a guess — where an equation that a size within the limits moves is not
//! linear, where sizes are stated round a loop, where a bound reads what they move, and where a
//! freedom does.  All of it is asked of everything joined to the measurement through what the limits
//! move, before it and after: a part that cannot be drawn at some size has no measurement there.

use super::*;
use crate::expr::Limits;

/// How a measurement varies: what one of each number with limits is worth in it, and how far the
/// whole may be from the truth.
#[derive(Clone, Debug, Default)]
pub struct Linear {
    pub of: Vec<(Limits, f64)>,
    pub err: f64,
}

/// Why no sum says how a measurement varies.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Bent {
    /// This constraint is no linear equation; `None` where the drawing states it of itself.
    Curved(Option<u32>),
    /// The sizes are stated round a loop, which this constraint closes.
    Loop(Option<u32>),
    /// This bound reads what the limits move.
    Bounded(u32),
    /// A freedom of the drawing moves it.
    Free,
    /// A size within the limits of this dimension is less than nothing.
    Negative(u32),
    /// Anything else, in words.
    Other(String),
}

/// How far a column may go from where it is drawn, in the drawing's own size: what a row is read as
/// linear over, and how far what rounding leaves of a freedom that is taken out may be moved by it.
const FAR: f64 = 1e3;

/// The most equations solved together.
const TOGETHER: usize = 400;

struct Reader<'a, 'b> {
    sk: &'b Sketch,
    boxes: Boxes<'a>,
    /// `boxes`' equations by the columns each is moved by — a linear one names some it is not — and
    /// the order those settle one another in.
    on: Vec<Vec<usize>>,
    reads: Vec<Vec<usize>>,
    order: Order,
    /// Which constraint each equation is.
    cid: Vec<u32>,
    /// Whether the sizes within the limits, or a freedom, may move a column by the equations before
    /// it.
    moves: Vec<bool>,
    /// The drawing with each column that may move anywhere near it.
    wide: Vec<Iv>,
    size: f64,
}

/// **How `measure`'s one row varies** with the numbers with limits the drawing `sk` reads, `sk`
/// holding it as a claim, which adds no equation.  Nothing varies where `Linear` is empty.
pub fn linear(sk: &Sketch, measure: &Constraint) -> Result<Linear, Bent> {
    let mut sys = System::new(sk);
    let mut r = Reader::new(sk, &mut sys);
    let asked = Instance { kn: measure.kernel_in(sk), k: measure.consts(sk), row: None,
                           par: measure.params(sk).into_iter().map(|p| p as usize).collect() };
    let cols = r.cols(asked.par.iter().copied());
    if !r.joined(cols)? {
        return Ok(Linear::default());
    }
    let left = r.slopes(&asked, 0)?;
    r.back(left)
}

/// Whether what the parameters `par` stand at is what is drawn whatever the sizes within the limits.
pub fn still(sk: &Sketch, par: &[u32]) -> bool {
    let mut sys = System::new(sk);
    let r = Reader::new(sk, &mut sys);
    let (_, rows, bounds) = r.reach(r.cols(par.iter().map(|&p| p as usize)));
    !rows.iter().any(|&at| r.varies(at)) && !bounds.iter().any(|&id| r.reads_limits(id))
}

impl<'a, 'b> Reader<'a, 'b> {
    fn new(sk: &'b Sketch, sys: &'a mut System) -> Reader<'a, 'b> {
        let boxes = Boxes::new(sk, sys);
        let sys = boxes.pose.sys;
        let cid = boxes.made.iter().map(|&(b, i)| sys.blocks[b].cids[i]).collect();
        let reads: Vec<Vec<usize>> = boxes.made.iter().zip(&boxes.reads).map(|(&(b, i), all)| {
            let one = instance(sys, b, i, None);
            if !matches!(one.kn.form, Some(Form::Affine)) {
                return all.clone();
            }
            let np = one.kn.n_par;
            let mut j = vec![0.0; one.kn.n_res * np];
            one.kn.jac_into(&vec![0.0; np], &one.k, &mut j);
            let moved: BTreeSet<usize> = one.par.iter().enumerate()
                .filter(|(k, _)| (0..one.kn.n_res).any(|t| j[t * np + k] != 0.0))
                .flat_map(|(_, &p)| boxes.pose.cols(p)).map(|(c, _)| c).collect();
            moved.into_iter().collect()
        }).collect();
        let mut on: Vec<Vec<usize>> = vec![Vec::new(); sys.n_free];
        for (at, cols) in reads.iter().enumerate() {
            cols.iter().for_each(|&c| on[c].push(at));
        }
        let order = Order::new(&boxes.pose, &boxes.made, &reads);
        let moves = vec![false; sys.n_free];
        let mut r = Reader { sk, cid, on, reads, order, moves, wide: Vec::new(),
                             size: sk.extent().max(1e-9), boxes };
        r.moving();
        r
    }

    fn cols(&self, par: impl Iterator<Item = usize>) -> BTreeSet<usize> {
        par.flat_map(|p| self.boxes.pose.cols(p)).map(|(c, _)| c).collect()
    }

    /// Equation `at`, with all of its rows.
    fn equation(&self, at: usize) -> Instance {
        let (b, i) = self.boxes.made[at];
        instance(self.boxes.pose.sys, b, i, None)
    }

    /// The equations of a block's columns; `None` of a freedom, which has none.
    fn settled_by(&self, cols: &[usize]) -> Option<Vec<(usize, usize)>> {
        cols.iter().map(|&c| self.order.by[c]).collect()
    }

    /// Whether equation `at` reads a number with limits.
    fn varies(&self, at: usize) -> bool { self.reads_limits(self.cid[at]) }

    /// Whether constraint `id` does.
    fn reads_limits(&self, id: u32) -> bool {
        self.sk.varied.range((id, 0)..=(id, u32::MAX)).next().is_some()
    }

    /// Whether equation `at` is written where the drawing stands, of what a number is least by or a
    /// curve's energy is stationary by: true at that pose, and of no other a size may have.
    fn local(&self, at: usize) -> bool {
        self.sk.constraint(self.cid[at])
            .is_some_and(|c| matches!(c.kind, CKind::Least | CKind::Stationary))
    }

    /// Whether column `c` may be anywhere but where it is drawn.
    fn loose(&self, c: usize) -> bool { self.moves[c] || self.order.by[c].is_none() }

    /// `moves`: the columns of a block that reads a number with limits, or a column that is loose, or
    /// that an equation written where the drawing stands settles.
    fn moving(&mut self) {
        let o = &self.order;
        for cols in &o.blocks {
            let on = cols.iter().filter_map(|&c| o.by[c]).any(|(at, _)| {
                self.varies(at) || self.local(at) || self.reads[at].iter().any(|&c| self.loose(c))
            });
            cols.iter().filter(|&&c| o.by[c].is_some()).for_each(|&c| self.moves[c] |= on);
        }
        let pose = &self.boxes.pose;
        let near = FAR * self.size;
        let at: Vec<Iv> = pose.sys.free.iter().enumerate().map(|(c, &p)| {
            let v = pose.x[p as usize];
            if self.loose(c) { between(v - near, v + near) } else { Iv::point(v) }
        }).collect();
        let all: Vec<usize> = (0..at.len()).collect();
        self.wide = pose.stood(&all, &at);
    }

    /// Every column, equation and bound joined to `cols` through columns that move or are free.  A
    /// bound is no equation, and what it holds the drawing to moves with it all the same: a number
    /// asked to be the least there is stands at one.
    fn reach(&self, cols: BTreeSet<usize>) -> (BTreeSet<usize>, BTreeSet<usize>, Vec<u32>) {
        let (mut seen, mut rows) = (cols, BTreeSet::new());
        let mut left: Vec<(u32, BTreeSet<usize>)> = self.sk.constraints.iter()
            .filter(|c| c.bound.is_some())
            .map(|c| (c.id, self.cols(c.params(self.sk).into_iter().map(|p| p as usize)))).collect();
        let mut bounds = Vec::new();
        let mut next: Vec<usize> = seen.iter().copied().filter(|&c| self.loose(c)).collect();
        while let Some(c) = next.pop() {
            for &at in &self.on[c] {
                if rows.insert(at) {
                    next.extend(self.reads[at].iter().copied()
                        .filter(|&c| seen.insert(c) && self.loose(c)));
                }
            }
            left.retain(|(id, cols)| {
                if !cols.contains(&c) { return true; }
                bounds.push(*id);
                next.extend(cols.iter().copied().filter(|&c| seen.insert(c) && self.loose(c)));
                false
            });
        }
        (seen, rows, bounds)
    }

    /// Whether a number with limits reaches what is measured by `cols`; refused where anything it
    /// reaches there is not linear or is held twice.
    fn joined(&self, cols: BTreeSet<usize>) -> Result<bool, Bent> {
        let (cols, rows, bounds) = self.reach(cols);
        if let Some(&id) = bounds.iter().find(|&&id| self.reads_limits(id)) {
            return Err(Bent::Bounded(id));
        }
        if !rows.iter().any(|&at| self.varies(at)) {
            return Ok(false);
        }
        let own: BTreeSet<(usize, usize)> =
            cols.iter().filter_map(|&c| self.order.by[c]).collect();
        let mut round = None;
        for &at in &rows {
            let c = self.sk.constraint(self.cid[at]);
            let said = || c.filter(|c| c.origin == crate::model::Origin::Stated).map(|c| c.id);
            let one = self.equation(at);
            for t in 0..one.kn.n_res {
                // two directions across a line as it is drawn are not across it where it turns
                if self.local(at) || c.is_some_and(Constraint::consts_follow)
                    || self.slopes(&one, t).is_err() {
                    return Err(Bent::Curved(said()));
                }
                if !own.contains(&(at, t)) {
                    round = round.or_else(|| Some(Bent::Loop(said())));
                }
            }
        }
        if let Some(l) = round {
            return Err(l);
        }
        // a bound is no equation: which root it leaves, or whether any, is read on the solution
        if let Some(&id) = bounds.first() {
            return Err(Bent::Bounded(id));
        }
        Ok(true)
    }

    /// Row `t` of `i` by the columns: refused where a slope is not one number wherever the columns
    /// that move are.
    fn slopes(&self, i: &Instance, t: usize) -> Result<BTreeMap<usize, Iv>, Bent> {
        let (_, d) = i.over(&self.wide).ok_or(Bent::Curved(None))?;
        let np = i.kn.n_par;
        let mut out: BTreeMap<usize, Iv> = BTreeMap::new();
        for (&p, &g) in i.par.iter().zip(&d[t * np..(t + 1) * np]) {
            for (c, w) in self.boxes.pose.cols(p) {
                let e = out.entry(c).or_insert(Iv::point(0.0));
                *e = *e + g.times(w);
            }
        }
        // a slope by what does not move is not asked to be one number
        out.retain(|&c, _| self.loose(c) || matches!(i.kn.form, Some(Form::Affine)));
        let far = out.values().fold(0.0f64, |m, g| m.max(most(*g)));
        let one = |g: &Iv| g.bounds().is_some() && g.hi() - g.lo() <= 1e-9 * far;
        if out.values().all(one) { Ok(out) } else { Err(Bent::Curved(None)) }
    }

    /// How row `t` of equation `at` moves with each number with limits its dimensions read.
    fn offs(&self, at: usize, t: usize) -> Result<Vec<(Limits, f64)>, Bent> {
        let id = self.cid[at];
        let Some(c) = self.sk.constraint(id) else { return Ok(Vec::new()) };
        let one = self.equation(at);
        let nought = vec![0.0; one.kn.n_par];
        let row = |k: &[f64]| {
            let (mut r, mut j) = (vec![0.0; one.kn.n_res], vec![0.0; one.kn.n_res * one.kn.n_par]);
            (one.kn.res)(1, &nought, k, &mut r);
            one.kn.jac_into(&nought, k, &mut j);
            (r[t], j)
        };
        let mut out = Vec::new();
        for (&(_, ai), v) in self.sk.varied.range((id, 0)..=(id, u32::MAX)) {
            if let Some(why) = v.why() {
                return Err(Bent::Other(why.to_string()));
            }
            // the row at the number stated, at one more and one less: linear in it, or no answer
            let moved = |by: f64| {
                let mut c = c.clone();
                if let Some(f) = &mut c.free {
                    f.c += by;
                }
                let a = &mut c.args[ai as usize];
                *a = crate::constraints::Arg::Num(a.num() + by);
                c.consts(self.sk)
            };
            let step = self.size;
            let k = [moved(0.0), moved(step), moved(-step)];
            if !matches!(one.kn.form, Some(Form::Affine)) || k[0] != one.k
                || k.iter().any(|k| k.len() != one.k.len()) {
                return Err(Bent::Curved(Some(id)));
            }
            let [(at, j), (up, ju), (down, jd)] = k.map(|k| row(&k));
            let d = (up - down) / (2.0 * step);
            if j != ju || j != jd || (up + down - 2.0 * at).abs() > 1e-12 * step.max(at.abs()) {
                return Err(Bent::Curved(Some(id)));
            }
            // a size less than nothing is no size of a magnitude
            let num = c.args[ai as usize].num();
            let least = v.of().iter().fold(num, |s, (l, m)| s + (m * l.lo).min(m * l.hi));
            if c.free.is_none() && c.kind.magnitude() && least < 0.0 {
                return Err(Bent::Negative(id));
            }
            // a whole number, but for the rounding of the step
            let d = if (d - d.round()).abs() < 1e-9 { d.round() } else { d };
            out.extend(v.of().iter().map(|(l, m)| (l.clone(), m * d)));
        }
        Ok(out)
    }

    /// `left`, what the measurement is by the columns, taken back through the blocks.
    fn back(&mut self, mut left: BTreeMap<usize, Iv>) -> Result<Linear, Bent> {
        let mut of: BTreeMap<String, (Limits, f64)> = BTreeMap::new();
        let mut err = 0.0;
        // what rounding leaves of the columns that move
        let mut spare: Vec<(usize, f64)> = Vec::new();
        let nought = Iv::point(0.0);
        let far = left.values().fold(0.0f64, |m, &g| m.max(most(g)));
        for k in (0..self.order.blocks.len()).rev() {
            let cols = self.order.blocks[k].clone();
            let here: Vec<Iv> = cols.iter().map(|c| left.get(c).copied().unwrap_or(nought)).collect();
            if here.iter().all(|&g| most(g) == 0.0) {
                continue;
            }
            // a freedom may yet be taken out by what is before it: asked at the end
            let Some(rows) = self.settled_by(&cols) else { continue };
            if !self.moves[cols[0]] {
                // where it is drawn, but for how near its own equations are proved to hold it there
                for (&c, &g) in cols.iter().zip(&here) {
                    let p = self.boxes.pose.sys.free[c] as usize;
                    let at = self.boxes.stands(p).map_err(|o| Bent::Other(o.why()))?;
                    err += most(g) * most(at - Iv::point(self.boxes.pose.x[p]));
                    left.remove(&c);
                }
                continue;
            }
            let m = cols.len();
            if m > TOGETHER {
                return Err(Bent::Other(format!("more than {TOGETHER} equations settle one another")));
            }
            let slopes = rows.iter().map(|&(at, t)| self.slopes(&self.equation(at), t))
                .collect::<Result<Vec<_>, _>>()?;
            // `λ J = left`, over the block's own columns
            let own = |r: usize, c: usize| slopes[r].get(&cols[c]).map_or(0.0, |&g| middle(g));
            let near: Vec<f64> = if m == 1 {
                vec![middle(here[0]) / own(0, 0)]
            } else {
                let dense = (0..m * m).map(|q| own(q / m, q % m)).collect();
                let y = inverse(dense, m).ok_or_else(|| Bent::Other(Open::Dependent.why()))?;
                (0..m).map(|r| (0..m).map(|c| middle(here[c]) * y[c * m + r]).sum()).collect()
            };
            if near.iter().any(|v| !v.is_finite()) {
                return Err(Bent::Other(Open::Dependent.why()));
            }
            for ((&(at, t), l), row) in rows.iter().zip(&near).zip(&slopes) {
                if *l == 0.0 { continue }
                for (&c, &g) in row {
                    let e = left.entry(c).or_insert(nought);
                    *e = *e - g.times(*l);
                }
                let (r, _) = self.equation(at).over(&self.boxes.pose.boxes).ok_or(Bent::Curved(None))?;
                err += l.abs() * most(r[t]);
                for (lim, d) in self.offs(at, t)? {
                    of.entry(lim.name.clone()).or_insert((lim, 0.0)).1 -= l * d;
                }
            }
            for &c in &cols {
                let rest = left.remove(&c).map_or(0.0, most);
                if rest > 0.0 { spare.push((c, rest)); }
            }
        }
        for (&c, &g) in &left {
            match most(g) {
                rest if rest > 1e-12 * far => return Err(Bent::Free),
                rest if rest > 0.0 => spare.push((c, rest)),
                _ => {}
            }
        }
        // each number's own rounding, and what the columns' left
        err += of.values().map(|(l, m)| 1e-14 * m.abs() * l.lo.abs().max(l.hi.abs())).sum::<f64>();
        if !spare.is_empty() {
            let far = self.far()?;
            err += spare.iter().map(|&(c, r)| r * far[c]).sum::<f64>();
        }
        if !err.is_finite() {
            return Err(Bent::Other(Open::Loose.why()));
        }
        Ok(Linear { of: of.into_values().filter(|(_, m)| *m != 0.0).collect(), err })
    }

    /// The most the sizes within the limits can move each column, block after block.
    fn far(&self) -> Result<Vec<f64>, Bent> {
        let mut far = vec![0.0f64; self.moves.len()];
        for cols in &self.order.blocks {
            let Some(rows) = self.settled_by(cols) else {
                cols.iter().for_each(|&c| far[c] = FAR * self.size);
                continue;
            };
            if !self.moves[cols[0]] {
                continue;
            }
            let m = cols.len();
            let (mut dense, mut loose) = (vec![0.0; m * m], vec![0.0; m * m]);
            let mut by = vec![0.0; m];
            for (r, &(at, t)) in rows.iter().enumerate() {
                let one = self.equation(at);
                // one that is not linear is joined to nothing measured, and may be anywhere
                let (Ok(row), Ok(offs), Some((now, _))) =
                    (self.slopes(&one, t), self.offs(at, t), one.over(&self.boxes.pose.boxes))
                else {
                    by[r] = f64::INFINITY;
                    continue;
                };
                by[r] = most(now[t]);
                by[r] += offs.iter().map(|(l, d)| d.abs() * l.lo.abs().max(l.hi.abs())).sum::<f64>();
                for (c, g) in row {
                    match cols.iter().position(|&o| o == c) {
                        Some(q) => {
                            dense[r * m + q] = middle(g);
                            loose[r * m + q] = g.hi() - g.lo();
                        }
                        None if far[c] > 0.0 && most(g) > 0.0 => by[r] += most(g) * far[c],
                        None => {}
                    }
                }
            }
            if by.iter().any(|b| b.is_infinite()) {
                cols.iter().for_each(|&c| far[c] = f64::INFINITY);
                continue;
            }
            let y = inverse(dense.clone(), m).ok_or_else(|| Bent::Other(Open::Dependent.why()))?;
            // `|I − Y J|`: what is left of a step after one
            let z = (0..m).map(|i| (0..m).map(|j| {
                let mut s = Iv::point(if i == j { 1.0 } else { 0.0 });
                let mut e = 0.0;
                for l in 0..m {
                    s = s - Iv::point(y[i * m + l]).times(dense[l * m + j]);
                    e += y[i * m + l].abs() * loose[l * m + j];
                }
                most(s) + e
            }).sum::<f64>()).fold(0.0f64, f64::max);
            if !(z < 0.5) {
                return Err(Bent::Other(Open::Loose.why()));
            }
            let step = (0..m).map(|i| (0..m).map(|l| y[i * m + l].abs() * by[l]).sum::<f64>())
                .fold(0.0f64, f64::max);
            // each step after the first is `z` of the last at most, and a long chain keeps its scale
            cols.iter().for_each(|&c| far[c] = step / (1.0 - z) * (1.0 + 1e-12));
        }
        Ok(far)
    }
}
