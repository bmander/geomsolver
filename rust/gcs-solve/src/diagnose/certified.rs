//! **How far a claim that holds can be out, proved** (spec §9.7 [0.274], #61).
//!
//! A claim judged a theorem has been *tested*: it held to the solve's tolerance and added no rank,
//! both read in floating point.  Here the drawing's own equations are enclosed.  Where the test
//! below passes, there is a pose — not a computed one, a pose of real numbers — within a rounding
//! or so of the drawn one at which every equation the claim rests on holds exactly, and nowhere
//! in the box that holds it is the claim out by more than the margin given.
//!
//! **What the claim rests on**: its own columns, and every equation that reaches one of them
//! through others (`Part`).  `m` equations over `n ≥ m` columns are square over `m` of them, the
//! rest — the freedoms the drawing has left — held where they are drawn, so the pose enclosed is
//! one of its poses, the one drawn.
//!
//! **The test** is Krawczyk's.  With `Y` near the inverse of the Jacobian at the middle `m` and
//! `X = m + R` a box, `K = −Y F(m) + (I − Y J(X)) R` holds `x − m` for every solution `x` in `X`;
//! where it lies inside `R`, there is one (Brouwer), and only one.  `F(m)` and `J(X)` are the
//! kernels' own rows over intervals (`enclosure`), rounded outward, and every step from them to
//! `K` is an interval's: `Y`, the middle and `R` are found in floats, and no error in them can
//! pass the test, only fail it.
//!
//! **None is given** — the claim keeps the words it had — where a row has no enclosure (a curve's,
//! a trace's, an analysis's), where the equations depend on one another (more of them than the
//! columns can answer: a pose of all but the surplus says nothing of the surplus), or where the
//! box does not close.  The numbers the drawing states are taken as the doubles the rows hold.

use super::*;
use crate::enclosure::{between, Row, Ranged};
use crate::interval::Iv;
use crate::kernels::Kernel;
use crate::taylor::Form;

/// The most equations a claim may rest on and be enclosed: past it the inverse, cubic in them,
/// costs more than the diagnosis it is part of.
pub const MOST: usize = 400;

/// Boxes tried, each twice the last or more, before the test is given up.
const TRIES: usize = 12;

/// One kernel instance: its rows over the parameters `par` and the constants `k`.
struct Instance {
    kn: Kernel,
    par: Vec<usize>,
    k: Vec<f64>,
}

impl Instance {
    /// Its rows over the box `x`, and their derivatives by each of its parameters
    /// (`n_res × n_par`); `None` where the kernel has no enclosure or a reading left its domain.
    fn over(&self, x: &[Iv]) -> Option<(Vec<Iv>, Vec<Iv>)> {
        let (nr, np) = (self.kn.n_res, self.kn.n_par);
        let at: Vec<Iv> = self.par.iter().map(|&p| x[p]).collect();
        let (mut r, mut j) = (vec![Iv::point(0.0); nr], vec![Iv::point(0.0); nr * np]);
        match self.kn.form? {
            Form::Affine => {
                // what it is where its columns are nought, and its Jacobian, the same everywhere
                let nought = vec![0.0; np];
                let (mut r0, mut g) = (vec![0.0; nr], vec![0.0; nr * np]);
                (self.kn.res)(1, &nought, &self.k, &mut r0);
                self.kn.jac_into(&nought, &self.k, &mut g);
                for t in 0..nr {
                    r[t] = Iv::point(r0[t]);
                    for c in 0..np {
                        let w = g[t * np + c];
                        j[t * np + c] = Iv::point(w);
                        if w != 0.0 {
                            r[t] = r[t] + at[c].times(w);
                        }
                    }
                }
            }
            Form::Rows(_, rows) => {
                let rows = rows?;
                let mut v: Vec<Ranged> = at.iter().map(|&a| Ranged::held(a)).collect();
                let mut out = vec![Ranged::unknown(); nr];
                for c in 0..np {
                    v[c] = Ranged::along(at[c]);
                    rows(&v, &self.k, &mut out);
                    v[c] = Ranged::held(at[c]);
                    for t in 0..nr {
                        r[t] = out[t].v;
                        j[t * np + c] = out[t].d;
                    }
                }
            }
        }
        let known = r.iter().chain(&j).all(|a| a.bounds().is_some());
        known.then_some((r, j))
    }
}

/// The drawing's numbers and what each is of the solver's columns.
struct Pose<'a> {
    sys: &'a System,
    x: Vec<f64>,
}

impl Pose<'_> {
    /// Parameter `p`'s columns with their weights.
    fn cols(&self, p: usize) -> Vec<(usize, f64)> {
        self.sys.columns_of(p)
    }

    /// Every parameter where the columns `cols` stand at `at`: a derived one worked out from its
    /// bases, the rest where drawn.
    fn stood(&self, cols: &[usize], at: &[Iv]) -> Vec<Iv> {
        let mut x: Vec<Iv> = self.x.iter().map(|&v| Iv::point(v)).collect();
        for (&c, &v) in cols.iter().zip(at) {
            x[self.sys.free[c] as usize] = v;
        }
        for d in self.sys.derived() {
            x[d.param as usize] = d.terms.iter()
                .fold(Iv::point(d.plus), |acc, &(b, w)| acc + x[b as usize].times(w));
        }
        x
    }
}

/// What some of the claims rest on: equations joined through the columns they share.
struct Part {
    rows: Vec<Instance>,
    /// The columns solved for, one an equation.
    cols: Vec<usize>,
    /// Where they stand, enclosed, about `mid`.
    mid: Vec<f64>,
    off: Vec<Iv>,
}

/// `rows`' Jacobian over the box `x`, an equation at a time over the columns of `place`, and
/// their values.
#[allow(clippy::type_complexity)]
fn read(pose: &Pose, rows: &[Instance], place: &BTreeMap<usize, usize>, x: &[Iv])
    -> Option<(Vec<Iv>, Vec<BTreeMap<usize, Iv>>)> {
    let (mut f, mut j) = (Vec::new(), Vec::new());
    for i in rows {
        let (r, d) = i.over(x)?;
        for t in 0..i.kn.n_res {
            f.push(r[t]);
            j.push(gradient(pose, i, &d[t * i.kn.n_par..(t + 1) * i.kn.n_par], place));
        }
    }
    Some((f, j))
}

/// One row's derivatives by its parameters as derivatives by the columns of `place`.
fn gradient(pose: &Pose, i: &Instance, d: &[Iv], place: &BTreeMap<usize, usize>)
    -> BTreeMap<usize, Iv> {
    let mut out: BTreeMap<usize, Iv> = BTreeMap::new();
    for (&p, &g) in i.par.iter().zip(d) {
        for (c, w) in pose.cols(p) {
            if let Some(&at) = place.get(&c) {
                let e = out.entry(at).or_insert(Iv::point(0.0));
                *e = *e + g.times(w);
            }
        }
    }
    out
}

fn middle(a: Iv) -> f64 {
    0.5 * (a.lo() + a.hi())
}

/// The most size `a` holds.
fn most(a: Iv) -> f64 {
    a.hi().max(-a.lo())
}

/// The columns a square part of `m` equations is solved over: by elimination, each equation the
/// largest of what is left of it, a column weighed by what a unit of it is worth.  `None` where an
/// equation is left nothing: it depends on those before it.
fn pivots(sys: &System, j: &[BTreeMap<usize, Iv>], cols: &[usize]) -> Option<Vec<usize>> {
    let (m, n) = (j.len(), cols.len());
    let mut a = vec![0.0; m * n];
    for (r, row) in j.iter().enumerate() {
        for (&c, &g) in row {
            a[r * n + c] = middle(g) / sys.col_scale[cols[c]];
        }
        let size = a[r * n..(r + 1) * n].iter().fold(0.0f64, |s, v| s.max(v.abs()));
        if !(size > 0.0) {
            return None;
        }
        a[r * n..(r + 1) * n].iter_mut().for_each(|v| *v /= size);
    }
    let mut out: Vec<usize> = Vec::new();
    for r in 0..m {
        let c = (0..n).max_by(|&p, &q| a[r * n + p].abs().total_cmp(&a[r * n + q].abs()))?;
        let top = a[r * n + c];
        if !(top.abs() > RANK_TOL) {
            return None;
        }
        out.push(c);
        let (done, left) = a.split_at_mut((r + 1) * n);
        let row = &done[r * n..];
        for other in left.chunks_mut(n) {
            let f = other[c] / top;
            if f != 0.0 {
                other.iter_mut().zip(row).for_each(|(o, &v)| *o -= f * v);
                other[c] = 0.0;
            }
        }
    }
    out.sort_unstable();
    Some(out)
}

/// The inverse of the `m × m` matrix `a`, in floats: a guess the test is made with.
fn inverse(mut a: Vec<f64>, m: usize) -> Option<Vec<f64>> {
    let mut y = vec![0.0; m * m];
    (0..m).for_each(|i| y[i * m + i] = 1.0);
    for c in 0..m {
        let p = (c..m).max_by(|&i, &k| a[i * m + c].abs().total_cmp(&a[k * m + c].abs()))?;
        if !(a[p * m + c].abs() > 0.0) {
            return None;
        }
        if p != c {
            for k in 0..m {
                a.swap(p * m + k, c * m + k);
                y.swap(p * m + k, c * m + k);
            }
        }
        let inv = 1.0 / a[c * m + c];
        for k in 0..m {
            a[c * m + k] *= inv;
            y[c * m + k] *= inv;
        }
        let (ra, ry) = (a[c * m..(c + 1) * m].to_vec(), y[c * m..(c + 1) * m].to_vec());
        for i in (0..m).filter(|&i| i != c) {
            let f = a[i * m + c];
            if f != 0.0 {
                for k in 0..m {
                    a[i * m + k] -= f * ra[k];
                    y[i * m + k] -= f * ry[k];
                }
            }
        }
    }
    y.iter().all(|v| v.is_finite()).then_some(y)
}

/// The part's columns enclosed (the module's test), or `None`.
fn enclose(pose: &Pose, rows: Vec<Instance>, all: &[usize]) -> Option<Part> {
    let place = |cols: &[usize]| cols.iter().enumerate().map(|(i, &c)| (c, i)).collect();
    let drawn: Vec<Iv> = pose.x.iter().map(|&v| Iv::point(v)).collect();
    let (_, j) = read(pose, &rows, &place(all), &drawn)?;
    let m = j.len();
    if m > all.len() {
        return None;
    }
    let kept = pivots(pose.sys, &j, all)?;
    let mut dense = vec![0.0; m * m];
    for (r, row) in j.iter().enumerate() {
        for (i, c) in kept.iter().enumerate() {
            dense[r * m + i] = row.get(c).map_or(0.0, |&g| middle(g));
        }
    }
    let y = inverse(dense, m)?;
    let cols: Vec<usize> = kept.iter().map(|&i| all[i]).collect();
    let place = place(&cols);
    let mut mid: Vec<f64> = cols.iter().map(|&c| pose.x[pose.sys.free[c] as usize]).collect();
    let points = |mid: &[f64]| mid.iter().map(|&v| Iv::point(v)).collect::<Vec<_>>();
    // `−Y f`, enclosed
    let back = |f: &[Iv]| -> Vec<Iv> {
        (0..m).map(|i| -(0..m).fold(Iv::point(0.0), |s, l| s + f[l].times(y[i * m + l]))).collect()
    };
    // a step or two of Newton's: the closer the middle, the smaller the box that closes
    for _ in 0..2 {
        let (f, _) = read(pose, &rows, &place, &pose.stood(&cols, &points(&mid)))?;
        let step = back(&f);
        mid.iter_mut().zip(&step).for_each(|(v, &s)| *v += middle(s));
    }
    let (f, _) = read(pose, &rows, &place, &pose.stood(&cols, &points(&mid)))?;
    let step = back(&f);
    // no box is less than a rounding of the drawing: a column at nought is reached through its
    // neighbours, and is no surer than they are
    let mut reach: Vec<f64> = step.iter().zip(&cols)
        .map(|(&s, &c)| {
            2.0 * most(s) + 4.0 * f64::EPSILON * pose.sys.extent.max(1.0) / pose.sys.col_scale[c]
        })
        .collect();
    for _ in 0..TRIES {
        let off: Vec<Iv> = reach.iter().map(|&r| between(-r, r)).collect();
        let at: Vec<Iv> = mid.iter().zip(&off).map(|(&v, &o)| Iv::point(v) + o).collect();
        let (_, j) = read(pose, &rows, &place, &pose.stood(&cols, &at))?;
        let k: Vec<Iv> = (0..m).map(|i| {
            let mut e = vec![Iv::point(0.0); m];
            e[i] = Iv::point(1.0);
            for (l, row) in j.iter().enumerate() {
                let w = y[i * m + l];
                if w != 0.0 {
                    row.iter().for_each(|(&c, &g)| e[c] = e[c] - g.times(w));
                }
            }
            e.iter().zip(&off).fold(step[i], |s, (&e, &o)| s + e * o)
        }).collect();
        if k.iter().any(|a| a.bounds().is_none()) {
            return None;
        }
        if k.iter().zip(&reach).all(|(&a, &r)| a.lo() > -r && a.hi() < r) {
            return Some(Part { rows, cols, mid, off: k });
        }
        reach.iter_mut().zip(&k).for_each(|(r, &a)| *r = (2.0 * *r).max(2.0 * most(a)));
    }
    None
}

impl Part {
    /// The most the norm of `i`'s rows comes to over the box: each row over it, and by the mean
    /// value from its middle, which keeps what its columns share.
    fn margin(&self, pose: &Pose, i: &Instance) -> Option<Iv> {
        let place: BTreeMap<usize, usize> =
            self.cols.iter().enumerate().map(|(i, &c)| (c, i)).collect();
        let mid: Vec<Iv> = self.mid.iter().map(|&v| Iv::point(v)).collect();
        let at: Vec<Iv> = mid.iter().zip(&self.off).map(|(&v, &o)| v + o).collect();
        let one = std::slice::from_ref(i);
        let (whole, j) = read(pose, one, &place, &pose.stood(&self.cols, &at))?;
        let (from, _) = read(pose, one, &place, &pose.stood(&self.cols, &mid))?;
        let sum = whole.iter().zip(&from).zip(&j).fold(Iv::point(0.0), |s, ((&w, &f), j)| {
            let by = j.iter().fold(f, |s, (&c, &g)| s + g * self.off[c]);
            let r = most(w).min(most(by));
            s + Iv::point(r) * Iv::point(r)
        });
        use crate::interval::Num as _;
        Some(Iv::new(0.0, sum.hi()).sqrt())
    }
}

/// Each claim of `ids` whose margin is proved, with it: how far out it can be at the pose
/// enclosed, over its own size to its kernel's power (`Sizes`) — what a tolerance is compared
/// with — rounded up.
pub(super) fn margins(sk: &Sketch, sys: &mut System, ids: &[u32]) -> Vec<(u32, f64)> {
    if ids.is_empty() {
        return Vec::new();
    }
    let z = sys.z0(sk);
    let x = sys.full_x(&z);
    let sys = &*sys;
    let pose = Pose { sys, x };
    let made: Vec<(usize, usize)> = sys.instances();
    // the equations that read each column
    let mut on: Vec<Vec<usize>> = vec![Vec::new(); sys.n_free];
    let mut reads: Vec<Vec<usize>> = Vec::with_capacity(made.len());
    for (at, &(b, i)) in made.iter().enumerate() {
        let cols: BTreeSet<usize> = sys.params_of(b, i).iter()
            .flat_map(|&p| pose.cols(p as usize)).map(|(c, _)| c).collect();
        cols.iter().for_each(|&c| on[c].push(at));
        reads.push(cols.into_iter().collect());
    }
    let (extent, sizes) = (sk.extent(), Sizes::of(sk));
    // a part by the equations it holds: claims of one part share its box
    let mut parts: BTreeMap<Vec<usize>, Option<Part>> = BTreeMap::new();
    let mut out = Vec::new();
    for c in ids.iter().filter_map(|&id| sk.constraint(id)) {
        let par: Vec<usize> = c.params(sk).into_iter().map(|p| p as usize).collect();
        let i = Instance { kn: c.kernel_in(sk), k: c.consts(sk), par };
        if !i.kn.form.is_some_and(|f| !matches!(f, Form::Rows(_, None))) {
            continue;
        }
        let mut cols: BTreeSet<usize> =
            i.par.iter().flat_map(|&p| pose.cols(p)).map(|(c, _)| c).collect();
        let (mut held, mut next): (BTreeSet<usize>, Vec<usize>) =
            (BTreeSet::new(), cols.iter().copied().collect());
        while let Some(c) = next.pop() {
            for &at in &on[c] {
                if held.insert(at) {
                    next.extend(reads[at].iter().filter(|&&c| cols.insert(c)));
                }
            }
        }
        let key: Vec<usize> = held.into_iter().collect();
        let part = parts.entry(key.clone()).or_insert_with(|| {
            let rows: Vec<Instance> = key.iter().map(|&at| {
                let (b, i) = made[at];
                let kn = sys.kernel_of(b);
                Instance {
                    kn,
                    par: sys.params_of(b, i).iter().map(|&p| p as usize).collect(),
                    k: sys.blocks[b].consts[i * kn.n_const..(i + 1) * kn.n_const].to_vec(),
                }
            }).collect();
            if rows.iter().map(|r| r.kn.n_res).sum::<usize>() > MOST {
                return None;
            }
            let cols: Vec<usize> = cols.iter().copied().collect();
            enclose(&pose, rows, &cols)
        });
        let Some(margin) = part.as_ref().and_then(|p| p.margin(&pose, &i)) else { continue };
        let size = sizes.size(&pose.x, i.par.iter().copied(), extent);
        let unit = (0..i.kn.degree).fold(Iv::point(1.0), |u, _| u * Iv::point(size));
        if let Some([_, hi]) = (margin / unit).bounds() {
            out.push((c.id, hi));
        }
    }
    out
}
