//! How many chords a spline is drawn in: halved until a chord's middle and quarter points are
//! within the tolerance, as `curve::tessellate` drew one, beside what a bound on a cubic piece's
//! sag asks for, the bound being one that holds at every point of a chord and not at three; and
//! `curve::tessellate` as it is now, which marches by that bound, each of its chords asked of
//! the proved function.
//!
//! A span of a polynomial cubic B-spline is a cubic Bézier piece `B` with points `P0 … P3` and
//! second differences `D0 = P0 − 2P1 + P2`, `D1 = P1 − 2P2 + P3`.  Over the stretch from `a` to
//! `a + h` of its parameter, with `E(s) = (1 − s) D0 + s D1`,
//!
//! ```text
//! B(a + hu) − ((1 − u) B(a) + u B(a + h)) = −h² u(1 − u) ((2 − u) E(a) + (1 + u) E(a + h))
//! ```
//!
//! so a chord strays from its curve by `h²/4 · max(|2E(a) + E(a + h)|, |E(a) + 2E(a + h)|)` at
//! most (`net`), and by `3h²/4 · max(|D0|, |D1|)` at most wherever it is on the piece (`whole`).

use gcs_core::curve::{self, DEGREE};
use gcs_core::model::Sketch;
use std::time::{Duration, Instant};

type V = [f64; 2];

fn add(a: V, b: V) -> V { [a[0] + b[0], a[1] + b[1]] }
fn sub(a: V, b: V) -> V { [a[0] - b[0], a[1] - b[1]] }
fn mul(a: V, s: f64) -> V { [a[0] * s, a[1] * s] }
fn norm(a: V) -> f64 { a[0].hypot(a[1]) }

/// One span as a Bézier piece.
struct Piece { span: usize, from: f64, to: f64, p: [V; 4], d: [V; 2] }

impl Piece {
    fn point(&self, t: f64) -> V {
        let s = 1.0 - t;
        let w = [s * s * s, 3.0 * s * s * t, 3.0 * s * t * t, t * t * t];
        (0..4).fold([0.0, 0.0], |q, i| add(q, mul(self.p[i], w[i])))
    }
    /// The second difference at `s`: a sixth of the second derivative there.
    fn e(&self, s: f64) -> V { add(mul(self.d[0], 1.0 - s), mul(self.d[1], s)) }
    /// How far the chord from `a` to `z` is from the curve at the fraction `u` of it, by the
    /// identity.
    fn strays(&self, a: f64, z: f64, u: f64) -> f64 {
        let h = z - a;
        h * h * u * (1.0 - u) * norm(add(mul(self.e(a), 2.0 - u), mul(self.e(z), 1.0 + u)))
    }
    /// The same measured: the curve's point less the chord's.
    fn measured(&self, a: f64, z: f64, u: f64) -> f64 {
        let (pa, pz) = (self.point(a), self.point(z));
        norm(sub(self.point(a + (z - a) * u), add(mul(pa, 1.0 - u), mul(pz, u))))
    }
    /// The most a chord strays, read at 256 places.
    fn most(&self, a: f64, z: f64) -> f64 {
        (1..256).map(|k| self.strays(a, z, k as f64 / 256.0)).fold(0.0, f64::max)
    }
    /// The bound from the net of the difference.
    fn net(&self, a: f64, z: f64) -> f64 {
        let (h, ea, ez) = (z - a, self.e(a), self.e(z));
        0.25 * h * h * norm(add(mul(ea, 2.0), ez)).max(norm(add(ea, mul(ez, 2.0))))
    }
    /// The four points of the stretch from `a` to `z` as a piece of its own: the cubic's blossom
    /// at `a` and `z`, in space.
    fn stretch(&self, a: f64, z: f64) -> [[f64; 3]; 4] {
        let at = |t: [f64; 3]| {
            let mut q = self.p;
            for (k, t) in t.into_iter().enumerate() {
                for i in 0..3 - k { q[i] = add(mul(q[i], 1.0 - t), mul(q[i + 1], t)) }
            }
            [q[0][0], q[0][1], 0.0]
        };
        [at([a, a, a]), at([a, a, z]), at([a, z, z]), at([z, z, z])]
    }
    /// Whether the proved function says the stretch stands.
    fn proved(&self, a: f64, z: f64, tol: f64) -> bool {
        let [p0, p1, p2, p3] = self.stretch(a, z);
        gcs_core::proved::flat(p0, p1, p2, p3, tol) == Some(true)
    }
    /// The bound over the whole piece, for a chord `h` long in the parameter.
    fn whole(&self, h: f64) -> f64 { 0.75 * h * h * norm(self.d[0]).max(norm(self.d[1])) }
}

/// The spans of spline `i` as Bézier pieces, from each span's ends and its rates there.
fn pieces(sk: &Sketch, i: usize) -> Vec<Piece> {
    let s = &sk.splines[i];
    (DEGREE..s.ctrl.len()).filter(|&k| s.knots[k] < s.knots[k + 1]).map(|span| {
        let (from, to) = (s.knots[span], s.knots[span + 1]);
        let (fa, fz) = (curve::eval_on(sk, i, span, from), curve::eval_on(sk, i, span, to));
        let third = (to - from) / 3.0;
        let (p0, p3) = ([fa.p.0, fa.p.1], [fz.p.0, fz.p.1]);
        let p = [p0, add(p0, mul([fa.d1.0, fa.d1.1], third)), sub(p3, mul([fz.d1.0, fz.d1.1], third)), p3];
        let d = [add(sub(p[0], mul(p[1], 2.0)), p[2]), add(sub(p[1], mul(p[2], 2.0)), p[3])];
        Piece { span, from, to, p, d }
    }).collect()
}

/// Bisection, as `curve::refine` does it: `flat` says whether the chord from `a` to `z` stands.
fn bisected(a: f64, z: f64, depth: u32, flat: &dyn Fn(f64, f64) -> bool, out: &mut Vec<(f64, f64)>) {
    if depth == 0 || flat(a, z) { out.push((a, z)); return }
    let m = 0.5 * (a + z);
    bisected(a, m, depth - 1, flat, out);
    bisected(m, z, depth - 1, flat, out);
}

/// From the left, each chord as long as `flat` lets it be.
fn marched(flat: &dyn Fn(f64, f64) -> bool) -> Vec<(f64, f64)> {
    let (mut a, mut out) = (0.0, Vec::new());
    while a < 1.0 {
        if flat(a, 1.0) { out.push((a, 1.0)); break }
        let (mut lo, mut hi) = (a, 1.0);
        for _ in 0..40 { let m = 0.5 * (lo + hi); if flat(a, m) { lo = m } else { hi = m } }
        if lo <= a { lo = a + 1.0 / 1024.0 }
        out.push((a, lo));
        a = lo;
    }
    out
}

#[derive(Default, Clone)]
struct Counts {
    /// `curve::tessellate`'s chords; of them, those the proved function says stand, those
    /// straying past the tolerance somewhere, and the most any strays as a part of it.
    drawn: usize,
    stood: usize,
    drawn_over: usize,
    drawn_worst: f64,
    /// Halved until three samples pass, as `curve::tessellate` drew a span before.
    once: usize,
    /// Bisected by the net's bound.
    halved: usize,
    /// Each span in the fewest equal chords the bound over the whole span lets it be in.
    equal: usize,
    /// Each span in the fewest equal chords whose own nets' bounds hold.
    even: usize,
    /// Marched by the net's bound.
    marched: usize,
    /// Marched by the most a chord strays: the fewest chords from the left.
    fewest: usize,
    /// Marched by the solver's three samples; of those chords, the ones straying past the
    /// tolerance somewhere, and the most by which.
    sampled: usize,
    sampled_over: usize,
    sampled_worst: f64,
    /// Marched by the proved function; and of the chords marched by the net's bound, those it
    /// says stand.
    certified: usize,
    upheld: usize,
    /// Of the chords halved by samples, those straying past the tolerance somewhere, and the
    /// most by which.
    over: usize,
    worst: f64,
    /// What drawing, halving by samples, marching by the bound, marching by the proved function
    /// and asking the proved function once of each drawn chord took.
    took: [Duration; 5],
}

impl Counts {
    fn add(&mut self, c: &Counts) {
        self.drawn += c.drawn; self.halved += c.halved; self.equal += c.equal; self.even += c.even;
        self.stood += c.stood; self.drawn_over += c.drawn_over; self.once += c.once;
        self.drawn_worst = self.drawn_worst.max(c.drawn_worst);
        self.marched += c.marched; self.fewest += c.fewest; self.over += c.over;
        self.worst = self.worst.max(c.worst);
        self.sampled += c.sampled; self.sampled_over += c.sampled_over;
        self.sampled_worst = self.sampled_worst.max(c.sampled_worst);
        self.certified += c.certified; self.upheld += c.upheld;
        for k in 0..5 { self.took[k] += c.took[k] }
    }
}

fn count(sk: &Sketch, i: usize, unit: f64, c: &mut Counts) {
    let tol = curve::flatness(unit);
    let start = Instant::now();
    let line = curve::chords(sk, i, unit);
    c.took[0] += start.elapsed();
    c.drawn += line.len() - 1;
    for q in pieces(sk, i) {
        // the solver's chords on this span, in the span's own parameter
        let own: Vec<(f64, f64)> = line.windows(2).filter(|w| w[0].0 >= q.from && w[1].0 <= q.to)
            .map(|w| ((w[0].0 - q.from) / (q.to - q.from), (w[1].0 - q.from) / (q.to - q.from))).collect();
        for &(a, z) in &own {
            let most = q.most(a, z);
            if most > tol { c.drawn_over += 1 }
            c.drawn_worst = c.drawn_worst.max(most / tol);
        }
        let start = Instant::now();
        c.stood += own.iter().filter(|&&(a, z)| q.proved(a, z, tol)).count();
        c.took[4] += start.elapsed();
        // the rule the solver had, on its own evaluator
        let on = |t: f64| { let f = curve::eval_on(sk, i, q.span, q.from + (q.to - q.from) * t); [f.p.0, f.p.1] };
        let sampled = |a: f64, z: f64| [0.5, 0.25, 0.75].iter().all(|&u| {
            let (pa, pz) = (on(a), on(z));
            norm(sub(on(a + (z - a) * u), add(mul(pa, 1.0 - u), mul(pz, u)))) <= tol
        });
        let mut chords = Vec::new();
        let start = Instant::now();
        bisected(0.0, 1.0, 10, &sampled, &mut chords);
        c.took[1] += start.elapsed();
        c.once += chords.len();
        for &(a, z) in &chords {
            let most = q.most(a, z);
            if most > tol { c.over += 1 }
            c.worst = c.worst.max(most / tol);
        }
        let net = |a: f64, z: f64| q.net(a, z) <= tol;
        let mut halves = Vec::new();
        bisected(0.0, 1.0, 10, &net, &mut halves);
        c.halved += halves.len();
        c.equal += (1..=1024).find(|&n| q.whole(1.0 / n as f64) <= tol).unwrap_or(1024);
        c.even += (1..=1024).find(|&n| (0..n).all(|k| net(k as f64 / n as f64, (k + 1) as f64 / n as f64))).unwrap_or(1024);
        let start = Instant::now();
        let by_net = marched(&net);
        c.took[2] += start.elapsed();
        c.marched += by_net.len();
        c.upheld += by_net.iter().filter(|&&(a, z)| q.proved(a, z, tol)).count();
        let start = Instant::now();
        c.certified += marched(&|a, z| q.proved(a, z, tol)).len();
        c.took[3] += start.elapsed();
        c.fewest += marched(&|a, z| q.most(a, z) <= tol).len();
        let by_samples = marched(&sampled);
        c.sampled += by_samples.len();
        for &(a, z) in &by_samples {
            let most = q.most(a, z);
            if most > tol { c.sampled_over += 1 }
            c.sampled_worst = c.sampled_worst.max(most / tol);
        }
    }
}

/// The identity and the two bounds, on pieces and stretches drawn at random: what the counts
/// stand on, checked before anything is counted.
fn identity_holds() {
    let mut x = 0x9e3779b97f4a7c15u64;
    let mut next = || { x ^= x << 13; x ^= x >> 7; x ^= x << 17; (x >> 11) as f64 / (1u64 << 53) as f64 };
    for _ in 0..200_000 {
        let p: [V; 4] = std::array::from_fn(|_| [next() * 2.0 - 1.0, next() * 2.0 - 1.0]);
        let d = [add(sub(p[0], mul(p[1], 2.0)), p[2]), add(sub(p[1], mul(p[2], 2.0)), p[3])];
        let q = Piece { span: 0, from: 0.0, to: 1.0, p, d };
        let (a, u) = (next(), next());
        let z = a + (1.0 - a) * next();
        let (by, measured) = (q.strays(a, z, u), q.measured(a, z, u));
        assert!((by - measured).abs() <= 1e-13, "the identity: {by} and {measured}");
        assert!(by <= q.net(a, z) * (1.0 + 1e-12), "the net's bound");
        assert!(q.net(a, z) <= q.whole(z - a) * (1.0 + 1e-12), "the whole piece's bound");
    }
}

fn documents(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) {
    let mut entries: Vec<_> = std::fs::read_dir(dir).expect("a directory").map(|e| e.unwrap().path()).collect();
    entries.sort();
    for p in entries {
        if p.is_dir() { documents(&p, out) } else if p.extension().is_some_and(|x| x == "sv") { out.push(p) }
    }
}

fn main() {
    identity_holds();
    let root = std::env::args().nth(1).expect("the examples' directory");
    let mut files = Vec::new();
    documents(std::path::Path::new(&root), &mut files);
    // a curve drawn this many pixels across, at the solver's 0.3 of a pixel
    let across = [100.0, 300.0, 1000.0, 3000.0, 10_000.0, 100_000.0];
    let mut totals = vec![Counts::default(); across.len()];
    let (mut curves, mut spans, mut rational, mut read, mut unread) = (0, 0, 0, 0, 0);
    std::panic::set_hook(Box::new(|_| {}));
    for f in &files {
        let src = std::fs::read_to_string(f).unwrap();
        let name = f.strip_prefix(&root).unwrap().display().to_string();
        let sketch = std::panic::catch_unwind(|| {
            let (p, errs, linked) = gcs_core::library::parse_linked(&src);
            if !errs.is_empty() || !linked.is_empty() { return None }
            let e = gcs_core::program::elaborate(&p);
            if !e.ok() { return None }
            let mut sk = e.sketch;
            if !sk.splines.is_empty() { gcs_core::solve::solve(&mut sk, Default::default()); }
            Some(sk)
        });
        let Ok(Some(sk)) = sketch else { unread += 1; continue };
        read += 1;
        for i in 0..sk.splines.len() {
            if sk.splines[i].weights.is_some() { rational += 1; continue }
            let q = pieces(&sk, i);
            let pts: Vec<V> = q.iter().flat_map(|q| q.p).collect();
            let size = (0..2).map(|k| {
                let (lo, hi) = pts.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p[k]), hi.max(p[k])));
                hi - lo
            }).fold(0.0, f64::hypot);
            if !(size > 0.0) || !size.is_finite() { println!("{name} spline {i}: no size"); continue }
            curves += 1;
            spans += q.len();
            let mut line = format!("{name} spline {i}: {} spans", q.len());
            for (k, &px) in across.iter().enumerate() {
                let mut c = Counts::default();
                count(&sk, i, size / px, &mut c);
                if px == 1000.0 || px == 100_000.0 {
                    line += &format!(" | {px} px: drawn {} once {} halved {} equal {} even {} marched {} sampled {} fewest {}",
                        c.drawn, c.once, c.halved, c.equal, c.even, c.marched, c.sampled, c.fewest);
                }
                totals[k].add(&c);
            }
            println!("{line}");
        }
    }
    println!("{curves} curves of {spans} spans, in {read} documents read; {rational} rational curves left out; {unread} documents not read");
    for (px, t) in across.iter().zip(&totals) {
        println!("{px} px across: drawn {}, of which the proved function upholds {}, past the tolerance {}, the worst {:.4} of it | once, halved by samples {} past the tolerance {} the worst {:.4} of it | halved {} equal {} even {} marched {} | fewest {} | marched by samples {} past the tolerance {} the worst {:.4} of it | marched by the proved function {}, which upholds {} of the {} marched by the bound",
            t.drawn, t.stood, t.drawn_over, t.drawn_worst, t.once, t.over, t.worst, t.halved, t.equal, t.even, t.marched, t.fewest,
            t.sampled, t.sampled_over, t.sampled_worst, t.certified, t.upheld, t.marched);
    }
    if std::env::args().any(|a| a == "--times") {
        for (px, t) in across.iter().zip(&totals) {
            println!("{px} px across: drawing took {:?}, halving by samples {:?}, marching by the bound {:?}, marching by the proved function {:?}, asking it once of each drawn chord {:?}",
                t.took[0], t.took[1], t.took[2], t.took[3], t.took[4]);
        }
    }
}
