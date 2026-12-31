//! **PROTOTYPE (#1898): the least a measure comes to over everything a drawing's tolerances allow.**
//!
//! Not for release: it stands beside `docs/tolerances-design.md`, which says what a first step
//! would build in its place.
//!
//! A number stated `20mm +/- 0.1mm` is held at 20 by every solve (`Declared::off`).  Here what each
//! is off by is a box, and Krawczyk's test (the module above) is made with those numbers intervals:
//! where it closes, *every* choice within the box has one pose near the drawn one, and the box holds
//! them all.  Over it the measure's derivative by each tolerance is enclosed, by one row solved
//! against the Jacobian's transpose whatever the number of tolerances.
//!
//! * A derivative of one sign over the whole box: the measure is monotone in that number, all the
//!   others anywhere, so its least is at that end, and the number is set there.  That is a proof.
//! * One whose enclosure holds nought: the box is halved in it, and each half bounded below
//!   by the mean value.  The least is between the least bound and the least pose found.
//!
//! Where the test does not close over all of the limits at once they are halved until it does
//! (`Reader::prove`), and each two halves are shown to hold one drawing where they meet: at one place
//! of the face between them the pose of either lies where the other has only one.  Each is
//! continuous and has no second near it, so they are one all over that face.  The box proved so is
//! the limits and the number stated together, since a fit's limits (`k6`) may leave its nominal out:
//! that carries the branch drawn to parts the drawing itself is not one of.
//!
//! Nothing here is sampled: a pose found is only ever a witness, and only a bound says `holds`.

use super::*;

/// Pieces the limits are cut into before the test is given up.
const PIECES: usize = 512;

/// Halvings of one piece, likewise.
const DEEP: usize = 14;

/// Boxes looked at before the least is left between two numbers.
const CELLS: usize = 4000;

/// The least of a measure over the limits.
#[derive(Clone, Debug)]
pub struct Worst {
    /// No choice within the limits comes to less: proved.
    pub bound: f64,
    /// What the choice `at` comes to.
    pub found: f64,
    /// What it comes to as drawn, in its own sense.
    pub drawn: f64,
    /// Each tolerance the measure moves with, by name, and what the number is off by there.
    pub at: Vec<(String, f64)>,
    /// How many boxes were read, and in how many of the tolerances the measure was not monotone
    /// over the whole of the limits.
    pub cells: usize,
    /// How many pieces the limits were proved in.
    pub pieces: usize,
    pub turning: usize,
}

/// Why nothing is proved, and the choice of the numbers it stopped at.
#[derive(Clone, Debug)]
pub struct Unproved {
    pub why: String,
    pub at: Vec<(String, f64)>,
}

impl From<String> for Unproved {
    fn from(why: String) -> Unproved { Unproved { why, at: Vec::new() } }
}

impl From<&str> for Unproved {
    fn from(why: &str) -> Unproved { why.to_string().into() }
}

/// A box of what the numbers are off by, and what is proved over it.
#[derive(Clone)]
struct Cell {
    off: Vec<Iv>,
    /// Near the inverse of the Jacobian here.
    y: std::rc::Rc<Vec<f64>>,
    mid: Vec<f64>,
    /// Where the columns stand, for every choice in `off`.
    at: Vec<Iv>,
    /// The measure, and its derivative by each tolerance.
    value: Iv,
    by: Vec<Iv>,
}

struct Reader<'a, 'b> {
    pose: &'b Pose<'a>,
    rows: Vec<Instance>,
    measure: Instance,
    /// What the measure is multiplied by, 1 or -1, so that its least is asked.
    sense: f64,
    cols: Vec<usize>,
    place: BTreeMap<usize, usize>,
    /// Each tolerance's parameter, and its number in order.
    params: Vec<usize>,
    of: BTreeMap<usize, usize>,
}

type Rows = (Vec<Iv>, Vec<BTreeMap<usize, Iv>>, Vec<BTreeMap<usize, Iv>>);

impl Reader<'_, '_> {
    /// Every parameter with the columns at `at` and the tolerances at `off`.
    fn stood(&self, at: &[Iv], off: &[Iv]) -> Vec<Iv> {
        let mut x = self.pose.stood(&self.cols, at);
        self.params.iter().zip(off).for_each(|(&p, &o)| x[p] = o);
        x
    }

    /// Rows over `x`, their derivatives by the columns and by the tolerances.
    fn read(&self, rows: &[Instance], x: &[Iv]) -> Option<Rows> {
        let (mut f, mut j, mut e) = (Vec::new(), Vec::new(), Vec::new());
        for i in rows {
            let (r, d) = i.over(x)?;
            for t in 0..i.kn.n_res {
                let d = &d[t * i.kn.n_par..(t + 1) * i.kn.n_par];
                f.push(r[t]);
                j.push(gradient(self.pose, i, d, &self.place));
                let mut by: BTreeMap<usize, Iv> = BTreeMap::new();
                for (p, &g) in i.par.iter().zip(d) {
                    if let Some(&k) = self.of.get(p) {
                        let at = by.entry(k).or_insert(Iv::point(0.0));
                        *at = *at + g;
                    }
                }
                e.push(by);
            }
        }
        Some((f, j, e))
    }

    /// `off` proved: one pose for every choice in it, starting from `mid`.
    fn cell(&self, off: Vec<Iv>, mut mid: Vec<f64>, y: &std::rc::Rc<Vec<f64>>) -> Result<Cell, Open> {
        let m = self.cols.len();
        let points = |mid: &[f64]| mid.iter().map(|&v| Iv::point(v)).collect::<Vec<_>>();
        let centre: Vec<Iv> = off.iter().map(|&o| Iv::point(middle(o))).collect();
        let back = |f: &[Iv]| -> Vec<Iv> {
            (0..m).map(|i| -(0..m).filter(|l| y[i * m + l] != 0.0)
                .fold(Iv::point(0.0), |s, l| s + f[l].times(y[i * m + l]))).collect()
        };
        for _ in 0..6 {
            let (f, _, _) = self.read(&self.rows, &self.stood(&points(&mid), &centre)).ok_or(Open::Unread)?;
            let step = back(&f);
            mid.iter_mut().zip(&step).for_each(|(v, &s)| *v += middle(s));
        }
        // what the tolerances move each row by, taken from the middle by the mean value: a row
        // reading one twice is not widened twice
        let (f0, _, _) = self.read(&self.rows, &self.stood(&points(&mid), &centre)).ok_or(Open::Unread)?;
        let (_, _, e) = self.read(&self.rows, &self.stood(&points(&mid), &off)).ok_or(Open::Unread)?;
        // `-Y f`, each tolerance's share of every row put together before it is widened
        let mut step = back(&f0);
        for i in 0..m {
            let mut share: BTreeMap<usize, Iv> = BTreeMap::new();
            for (l, row) in e.iter().enumerate().filter(|(l, _)| y[i * m + l] != 0.0) {
                for (&k, &g) in row {
                    let s = share.entry(k).or_insert(Iv::point(0.0));
                    *s = *s + g.times(y[i * m + l]);
                }
            }
            for (k, g) in share {
                step[i] = step[i] - g * (off[k] - centre[k]);
            }
        }
        let sys = self.pose.sys;
        let mut reach: Vec<f64> = step.iter().zip(&self.cols).map(|(&s, &c)| {
            1.1 * most(s) + 4.0 * f64::EPSILON * sys.extent.max(1.0) / sys.col_scale[c]
        }).collect();
        for _ in 0..TRIES {
            let r: Vec<Iv> = reach.iter().map(|&r| between(-r, r)).collect();
            let at: Vec<Iv> = mid.iter().zip(&r).map(|(&v, &o)| Iv::point(v) + o).collect();
            let (_, j, e) = self.read(&self.rows, &self.stood(&at, &off)).ok_or(Open::Loose)?;
            // `I - Y J`, a row at a time
            let z: Vec<Vec<Iv>> = (0..m).map(|i| {
                let mut z = vec![Iv::point(0.0); m];
                z[i] = Iv::point(1.0);
                for (l, row) in j.iter().enumerate().filter(|(l, _)| y[i * m + l] != 0.0) {
                    row.iter().for_each(|(&c, &g)| z[c] = z[c] - g.times(y[i * m + l]));
                }
                z
            }).collect();
            let k: Vec<Iv> = z.iter().zip(&step).map(|(z, &s)| {
                z.iter().zip(&r).fold(s, |s, (&z, &o)| s + z * o)
            }).collect();
            if k.iter().any(|a| a.bounds().is_none()) {
                return Err(Open::Loose);
            }
            if k.iter().zip(&reach).all(|(&a, &r)| a.lo() > -r && a.hi() < r) {
                let at: Vec<Iv> = mid.iter().zip(&k).map(|(&v, &o)| Iv::point(v) + o).collect();
                let one = std::slice::from_ref(&self.measure);
                let (v, vj, ve) = self.read(one, &self.stood(&at, &off)).ok_or(Open::Unread)?;
                // `a (I - Z) = dm/dx`: bounded in the measure `reach` weighs each column by, in
                // which `Z` is less than 1 since the test closed, then taken round twice
                let whole = |v: &BTreeMap<usize, Iv>, c: usize| v.get(&c).copied().unwrap_or(Iv::point(0.0));
                let q = z.iter().zip(&reach)
                    .map(|(z, &ri)| z.iter().zip(&reach).fold(0.0, |s, (&z, &r)| s + most(z) * r) / ri)
                    .fold(0.0f64, f64::max);
                if !(q < 0.999) {
                    return Err(Open::Loose);
                }
                let size = (0..m).fold(0.0, |s, c| s + most(whole(&vj[0], c)) * reach[c])
                    / (1.0 - q) * (1.0 + 1e-9);
                let mut a: Vec<Iv> = reach.iter().map(|&r| between(-size / r, size / r)).collect();
                for _ in 0..2 {
                    a = (0..m).map(|c| (0..m).filter(|&i| most(z[i][c]) != 0.0)
                        .fold(whole(&vj[0], c), |s, i| s + a[i] * z[i][c]).meet(a[c])).collect();
                }
                let w: Vec<Iv> = (0..m).map(|l| (0..m).filter(|&i| y[i * m + l] != 0.0)
                    .fold(Iv::point(0.0), |s, i| s + a[i].times(y[i * m + l]))).collect();
                let mut by: Vec<Iv> = (0..off.len()).map(|k| whole(&ve[0], k)).collect();
                for (l, row) in e.iter().enumerate() {
                    row.iter().for_each(|(&k, &g)| by[k] = by[k] - w[l] * g);
                }
                by.iter_mut().for_each(|g| *g = g.times(self.sense));
                return Ok(Cell { off, y: y.clone(), mid, at, value: v[0].times(self.sense), by });
            }
            reach.iter_mut().zip(&k).for_each(|(r, &a)| *r = (1.01 * *r).max(1.1 * most(a)));
        }
        Err(Open::Loose)
    }

    /// `cell` for a box within `piece`: on the branch `piece` proved, or not had.
    fn within(&self, off: Vec<Iv>, piece: &Cell, from: &[f64]) -> Result<Cell, Open> {
        let c = self.cell(off, from.to_vec(), &piece.y)?;
        if c.at.iter().zip(&piece.at).all(|(a, b)| inside(*a, *b)) { Ok(c) } else { Err(Open::Loose) }
    }

    /// The Jacobian's inverse at `mid` and the choice `e`, in floats, `mid` brought to the pose.
    fn settle(&self, e: &[f64], mid: &mut [f64]) -> Option<std::rc::Rc<Vec<f64>>> {
        let m = mid.len();
        let e: Vec<Iv> = e.iter().map(|&v| Iv::point(v)).collect();
        let mut y = None;
        for k in 0..12 {
            let at: Vec<Iv> = mid.iter().map(|&v| Iv::point(v)).collect();
            let (f, j, _) = self.read(&self.rows, &self.stood(&at, &e))?;
            let mut dense = vec![0.0; m * m];
            for (r, row) in j.iter().enumerate() {
                row.iter().for_each(|(&c, &g)| dense[r * m + c] = middle(g));
            }
            let inv = inverse(dense, m)?;
            let step: Vec<f64> = (0..m).map(|i| (0..m).map(|l| inv[i * m + l] * middle(f[l])).sum()).collect();
            mid.iter_mut().zip(&step).for_each(|(v, s)| *v -= s);
            let still = step.iter().zip(&self.cols).all(|(s, &c)| {
                s.abs() * self.pose.sys.col_scale[c] <= 1e-10 * self.pose.sys.extent.max(1e-9)
            });
            y = Some(std::rc::Rc::new(inv));
            if still && k > 0 { return y }
        }
        y.filter(|_| false)
    }

    /// **One drawing for every choice in `off`, proved**, piece by piece into `out`: where no
    /// piece about some choice could be, that choice.
    fn prove(&self, off: Vec<Iv>, mid: Vec<f64>, y: &std::rc::Rc<Vec<f64>>, deep: usize,
             out: &mut Vec<Cell>)
        -> Result<(), Vec<f64>>
    {
        if let Ok(c) = self.cell(off.clone(), mid.clone(), y) {
            out.push(c);
            return Ok(());
        }
        let centre: Vec<f64> = off.iter().map(|&o| middle(o)).collect();
        if out.len() >= PIECES || deep == DEEP {
            return Err(centre);
        }
        let (mut mid, m) = (mid, self.cols.len());
        let y = self.settle(&centre, &mut mid).ok_or_else(|| centre.clone())?;
        if let Ok(c) = self.cell(off.clone(), mid.clone(), &y) {
            out.push(c);
            return Ok(());
        }
        // halved in the number that moves the drawing most
        let at: Vec<Iv> = mid.iter().map(|&v| Iv::point(v)).collect();
        let e: Vec<Iv> = centre.iter().map(|&v| Iv::point(v)).collect();
        let (_, _, by) = self.read(&self.rows, &self.stood(&at, &e)).ok_or_else(|| centre.clone())?;
        let mut moves = vec![0.0f64; off.len()];
        for i in 0..m {
            let mut share = vec![0.0; off.len()];
            for (l, row) in by.iter().enumerate() {
                row.iter().for_each(|(&k, &g)| share[k] += y[i * m + l] * middle(g));
            }
            let scale = self.pose.sys.col_scale[self.cols[i]];
            for (k, s) in share.iter().enumerate() {
                moves[k] = moves[k].max(s.abs() * scale * (off[k].hi() - off[k].lo()));
            }
        }
        let k = (0..off.len()).max_by(|&a, &b| moves[a].total_cmp(&moves[b])).ok_or_else(|| centre.clone())?;
        if moves[k] <= 1e-6 * self.pose.sys.extent {
            return Err(centre);
        }
        let from = out.len();
        let half = |a: f64, b: f64| { let mut o = off.clone(); o[k] = between(a, b); o };
        self.prove(half(off[k].lo(), centre[k]), mid.clone(), &y, deep + 1, out)?;
        let then = out.len();
        self.prove(half(centre[k], off[k].hi()), mid.clone(), &y, deep + 1, out)?;
        // the two are one drawing where they meet
        let holds = |c: &&Cell| c.off.iter().zip(&centre).all(|(o, &v)| o.lo() <= v && v <= o.hi());
        let a = out[from..then].iter().find(holds).ok_or_else(|| centre.clone())?;
        let b = out[then..].iter().find(holds).ok_or_else(|| centre.clone())?;
        let p = self.within(e, a, &a.mid).map_err(|_| centre.clone())?;
        if !p.at.iter().zip(&b.at).all(|(p, b)| inside(*p, *b)) {
            return Err(centre);
        }
        Ok(())
    }
}

/// Whether `a` lies within `b`, but for a rounding.
fn inside(a: Iv, b: Iv) -> bool {
    let hair = 1e-12 * (1.0 + most(b));
    a.lo() >= b.lo() - hair && a.hi() <= b.hi() + hair
}

/// **The least `measure`'s one row comes to** over every choice the drawing's tolerances allow
/// (its greatest, negated, where not `least`), which is `floor` or more
/// whatever it reads; `enough` is how near the bound and the pose found
/// are to be.  `Err` says why nothing is proved.
pub fn worst(sk: &Sketch, measure: &Constraint, least: bool, floor: f64, enough: f64)
    -> Result<Worst, Unproved>
{
    let named: Vec<(String, usize, [f64; 2])> = sk.declared.iter()
        .filter_map(|(n, d)| Some((n.clone(), *sk.free_vars.get(n)? as usize, d.off?))).collect();
    let mut sys = System::new(sk);
    let boxes = Boxes::new(sk, &mut sys);
    let pose = &boxes.pose;
    let asked = Instance { kn: measure.kernel_in(sk), k: measure.consts(sk), row: None,
                           par: measure.params(sk).into_iter().map(|p| p as usize).collect() };
    // the equations it rests on
    let mut cols: BTreeSet<usize> =
        asked.par.iter().flat_map(|&p| pose.cols(p)).map(|(c, _)| c).collect();
    let (mut held, mut next): (BTreeSet<usize>, Vec<usize>) =
        (BTreeSet::new(), cols.iter().copied().collect());
    while let Some(c) = next.pop() {
        for &at in &boxes.on[c] {
            if held.insert(at) {
                next.extend(boxes.reads[at].iter().filter(|&&c| cols.insert(c)));
            }
        }
    }
    let rows: Vec<Instance> = held.iter().map(|&at| {
        let (b, i) = boxes.made[at];
        instance(pose.sys, b, i, None)
    }).collect();
    let cols: Vec<usize> = cols.into_iter().collect();
    let place: BTreeMap<usize, usize> = cols.iter().enumerate().map(|(i, &c)| (c, i)).collect();
    let (_, j) = read(pose, &rows, &place, &pose.stood(&[], &[])).ok_or_else(|| Open::Unread.why())?;
    let m = j.len();
    if m > MOST {
        return Err(Open::Many.why().into());
    }
    if m < cols.len() {
        return Err("what it measures is not held: a freedom of the drawing moves it".into());
    }
    if m > cols.len() {
        return Err(Open::Dependent.why().into());
    }
    let mut dense = vec![0.0; m * m];
    for (r, row) in j.iter().enumerate() {
        row.iter().for_each(|(&c, &g)| dense[r * m + c] = middle(g));
    }
    let y = std::rc::Rc::new(inverse(dense, m).ok_or_else(|| Open::Dependent.why())?);
    // only the tolerances its equations read
    let read_by: BTreeSet<usize> = rows.iter().chain([&asked]).flat_map(|i| i.par.iter().copied()).collect();
    let named: Vec<_> = named.into_iter().filter(|(_, p, _)| read_by.contains(p)).collect();
    let mid: Vec<f64> = cols.iter().map(|&c| pose.x[pose.sys.free[c] as usize]).collect();
    let params: Vec<usize> = named.iter().map(|n| n.1).collect();
    let r = Reader { pose, rows, measure: asked, sense: if least { 1.0 } else { -1.0 }, cols, place,
                     of: params.iter().enumerate().map(|(k, &p)| (p, k)).collect(), params };
    let x: Vec<f64> = r.measure.par.iter().map(|&p| pose.x[p]).collect();
    let mut drawn = [0.0];
    (r.measure.kn.res)(1, &x, &r.measure.k, &mut drawn);
    let drawn = drawn[0];
    let mut pieces = Vec::new();
    let whole = named.iter().map(|n| between(n.2[0].min(0.0), n.2[1].max(0.0))).collect();
    let named_at = |at: &[f64]| named.iter().zip(at).map(|(n, &v)| (n.0.clone(), v)).collect::<Vec<_>>();
    r.prove(whole, mid, &y, 0, &mut pieces).map_err(|at| Unproved {
        why: "no one drawing is proved near this part, within the limits".into(), at: named_at(&at) })?;
    let wide = |o: Iv| o.hi() > o.lo();
    let mut sign = vec![(f64::INFINITY, f64::NEG_INFINITY); named.len()];
    for c in &pieces {
        sign.iter_mut().zip(&c.by).for_each(|(s, g)| *s = (s.0.min(g.lo()), s.1.max(g.hi())));
    }
    let turning = sign.iter().filter(|s| s.0 < 0.0 && s.1 > 0.0).count();

    // the least pose found
    let mut best: Option<(f64, Vec<f64>)> = None;
    let try_at = |e: &[f64], piece: &Cell, from: &[f64], best: &mut Option<(f64, Vec<f64>)>| -> Option<Iv> {
        let v = r.within(e.iter().map(|&v| Iv::point(v)).collect(), piece, from).ok()?.value;
        if best.as_ref().is_none_or(|b| v.hi() < b.0) {
            *best = Some((v.hi(), e.to_vec()));
        }
        Some(v)
    };
    // each piece's part of the limits themselves
    let mut open: Vec<(f64, Vec<Iv>, Vec<f64>, usize)> = Vec::new();
    for (i, c) in pieces.iter().enumerate() {
        let off: Vec<Iv> = c.off.iter().zip(&named)
            .map(|(o, n)| (o.lo().max(n.2[0]), o.hi().min(n.2[1])))
            .map(|(lo, hi)| if lo <= hi { between(lo, hi) } else { Iv::new(f64::NAN, f64::NAN) }).collect();
        if off.iter().all(|o| o.bounds().is_some()) {
            open.push((c.value.lo().max(floor), off, c.mid.clone(), i));
        }
    }
    // the least any box put aside may hold
    let (mut settled, mut cells) = (f64::INFINITY, 0);
    while let Some(k) = (0..open.len()).min_by(|&a, &b| open[a].0.total_cmp(&open[b].0)) {
        let found = best.as_ref().map_or(f64::INFINITY, |b| b.0);
        if open[k].0 >= found - enough || cells >= CELLS {
            break;
        }
        let (_, mut off, mut from, i) = open.swap_remove(k);
        let piece = &pieces[i];
        // each number the measure is monotone in set at its end, until none is left to set
        let cell = loop {
            cells += 1;
            let c = r.within(off.clone(), piece, &from)
                .map_err(|_| Unproved::from("a part of the limits did not close again"))?;
            from = c.mid.clone();
            let mut set = false;
            for (o, g) in off.iter_mut().zip(&c.by).filter(|(o, _)| wide(**o)) {
                let end = if g.lo() >= 0.0 { o.lo() } else if g.hi() <= 0.0 { o.hi() } else { continue };
                *o = Iv::point(end);
                set = true;
            }
            if !set { break c }
        };
        let centre: Vec<f64> = off.iter().map(|&o| middle(o)).collect();
        let here = try_at(&centre, piece, &from, &mut best);
        if !off.iter().any(|&o| wide(o)) {
            settled = settled.min(here.unwrap_or(cell.value).lo());
            continue;
        }
        // toward the end each number left leans to, and between
        if cells < 32 {
            let lean: Vec<f64> = off.iter().zip(&cell.by)
                .map(|(o, g)| if middle(*g) > 0.0 { o.lo() } else { o.hi() }).collect();
            let on = |t: f64| centre.iter().zip(&lean).map(|(a, b)| a + t * (b - a)).collect::<Vec<_>>();
            let (mut lo, mut hi) = (0.0, 1.0);
            try_at(&lean, piece, &from, &mut best);
            for _ in 0..40 {
                let (s, t) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                let a = try_at(&on(s), piece, &from, &mut best);
                let b = try_at(&on(t), piece, &from, &mut best);
                let (Some(a), Some(b)) = (a, b) else { break };
                if a.hi() < b.hi() { hi = t } else { lo = s }
            }
        }
        // no less than its own enclosure, nor than the mean value from its middle
        let mean = here.map_or(f64::NEG_INFINITY, |h| {
            off.iter().zip(&centre).zip(&cell.by)
                .fold(h, |s, ((&o, &c), &g)| s + g * (o - Iv::point(c))).lo()
        });
        let bound = cell.value.lo().max(mean).max(floor);
        let split = (0..off.len()).filter(|&k| wide(off[k]))
            .max_by(|&a, &b| {
                let turn = |k: usize| (cell.by[k].hi() - cell.by[k].lo()) * (off[k].hi() - off[k].lo());
                turn(a).total_cmp(&turn(b))
            }).expect("one is wide");
        for half in [between(off[split].lo(), centre[split]), between(centre[split], off[split].hi())] {
            let mut off = off.clone();
            off[split] = half;
            open.push((bound, off, from.clone(), i));
        }
    }
    let bound = open.iter().fold(settled, |s, o| s.min(o.0));
    let (found, at) = best.ok_or("no choice within the limits was drawn")?;
    let at = named_at(&at).into_iter().zip(&sign).filter(|(_, s)| s.0 < 0.0 || s.1 > 0.0)
        .map(|(a, _)| a).collect();
    Ok(Worst { bound, found, drawn, at, cells, pieces: pieces.len(), turning })
}
