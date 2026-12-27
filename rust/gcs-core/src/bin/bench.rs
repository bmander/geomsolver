//! Benchmark: solve times, plan replay and drag frame rates — the native build.
//!
//!     cargo run --release -p gcs-core --bin bench
//!
//! Solve times are for a *compiled* `System` (what dragging pays per frame) and for
//! compile + solve (one-shot).  `npm run bench` measures the same things through wasm; this is
//! the native half, and the two are meant to be read side by side.
//!
//! Wall-clock medians over repetitions, and nothing else: the core has no dependencies and a
//! benchmark harness would be the first.  Kill background CPU hogs before trusting the numbers —
//! `uptime` first.

use std::alloc::{GlobalAlloc, Layout, System as Heap};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::time::Instant;

use gcs_core::decompose::{PlanDrag, PlanSolver};
use gcs_core::examples::{self, truss, truss_floating, zigzag};
use gcs_core::model::Sketch;
use gcs_core::newton::Method;
use gcs_core::solve::{Drag, SolveOpts};
use gcs_core::system::System;

#[path = "bench/documents.rs"]
mod documents;

const METHODS: [Method; 2] = [Method::DogLeg, Method::Lm];

/// The heap's bytes held and the most held since `PEAK` was last reset: what the analysis bench
/// says beside its times (the system allocator, counted; nothing else changes).
static HELD: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);

struct Counted;

unsafe impl GlobalAlloc for Counted {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = Heap.alloc(l);
        if !p.is_null() {
            PEAK.fetch_max(HELD.fetch_add(l.size(), Relaxed) + l.size(), Relaxed);
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        Heap.dealloc(p, l);
        HELD.fetch_sub(l.size(), Relaxed);
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        let q = Heap.realloc(p, l, n);
        if !q.is_null() {
            if n > l.size() {
                PEAK.fetch_max(HELD.fetch_add(n - l.size(), Relaxed) + n - l.size(), Relaxed);
            } else {
                HELD.fetch_sub(l.size() - n, Relaxed);
            }
        }
        q
    }
}

#[global_allocator]
static COUNTED: Counted = Counted;

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        0.5 * (v[n / 2 - 1] + v[n / 2])
    }
}

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// (median compiled-solve ms, all ok, mean iterations)
fn bench_solve(make: &dyn Fn() -> Sketch, method: Method, reps: u32) -> (f64, bool, f64) {
    let (mut ts, mut ok, mut its) = (Vec::new(), true, 0.0);
    for i in 0..reps {
        let mut sk = make();
        examples::jitter(&mut sk, 1.0, i + 1);
        let mut s = System::new(&sk);
        let t0 = Instant::now();
        let r = s.solve(&mut sk, SolveOpts { method, ..SolveOpts::default() });
        ts.push(ms(t0));
        ok &= r.success;
        its += r.iterations as f64;
    }
    (median(ts), ok, its / reps as f64)
}

/// (median compile ms, free columns, residual rows) — the dimensions come off the last system
/// it built, so nothing compiles a `System` twice to print two integers.
fn bench_compile(sk: &Sketch, reps: u32) -> (f64, usize, usize) {
    let mut ts = Vec::new();
    let (mut free, mut res) = (0, 0);
    for _ in 0..reps {
        let t0 = Instant::now();
        let s = System::new(sk);
        ts.push(ms(t0));
        (free, res) = (s.n_free, s.n_res);
    }
    (median(ts), free, res)
}

fn bench_drag(mut sk: Sketch, frames: u32) -> (f64, bool) {
    let p = sk.points.len() / 2;
    let (x, y) = sk.point_xy(p);
    let mut d = Drag::new(&mut sk, p, x, y, Method::DogLeg, 1.0, Vec::new(), 0.05);
    let mut ts = Vec::new();
    let mut ok = false;
    // The cursor has to keep moving.  Held at one target the drag reaches it on the first frame
    // and the rest time a solve with nothing to do — which is what printed 30,000 fps.
    for i in 0..frames {
        let a = 0.3 * i as f64;
        let t0 = Instant::now();
        let r = d.move_to(&mut sk, x + 1.0 + a.cos(), y + 0.5 + a.sin());
        ts.push(ms(t0));
        ok = r.success;
    }
    d.end(&mut sk);
    (median(ts), ok)
}

/// (drag start ms, median frame ms) of the app's drag on `point` — on the sketch's cached plan
/// when given one, as the app drags, else with a plan of its own.
fn bench_plan_drag(sk: &mut Sketch, point: usize, frames: u32, own: bool) -> (f64, f64) {
    let (x, y) = sk.point_xy(point);
    // The cached plan is the app's: decomposed and solved by the edit before the gesture, so
    // neither cost lands in `start`.  Its absence is exactly what the `own` column measures.
    let mut plan = (!own).then(|| {
        let mut p = PlanSolver::new(sk, true);
        p.solve(sk, 1e-9, true, Method::DogLeg);
        p
    });
    let t0 = Instant::now();
    let mut d = match plan.as_mut() {
        Some(p) => PlanDrag::on(sk, p, point, x, y, None, 0.05),
        None => PlanDrag::new(sk, point, x, y, None, 0.05),
    };
    let start = ms(t0);
    let cached = plan.as_ref().map(|p| &p.plan);
    let mut ts = Vec::new();
    for i in 0..frames {
        let a = 0.3 * i as f64;
        let t0 = Instant::now();
        d.move_to(sk, cached, x + 2.0 * a.cos(), y + 2.0 * a.sin());
        ts.push(ms(t0));
    }
    d.end();
    (start, median(ts))
}

type Case = (&'static str, Box<dyn Fn() -> Sketch>);

fn cases() -> Vec<Case> {
    let mut v: Vec<Case> = Vec::new();
    for name in examples::EXAMPLES {
        v.push((name, Box::new(move || examples::example(name).expect("example"))));
    }
    v.push(("truss_50", Box::new(|| truss(50, 20.0, 15.0, true))));
    v.push(("truss_100", Box::new(|| truss(100, 20.0, 15.0, true))));
    v
}

/// The regular triangulation (`delaunay`): insertion time per point, in spatial order, over
/// point sets a mesher meets. Median of three runs; exact predicate fallbacks counted.
fn bench_delaunay(only: Option<&str>) {
    use gcs_core::delaunay::{Regular,spatial_order,predicates::exact_calls};
    use gcs_core::rng::Rng;
    println!("\n== regular triangulation: µs a point, spatial order ==");
    let mut rng = Rng::new(1);
    // `DELAUNAY_N` sizes the random cases (100 000 by default).
    let size: usize = std::env::var("DELAUNAY_N").ok().and_then(|v| v.parse().ok()).unwrap_or(100_000);
    let uniform: Vec<([f64;3],f64)> = (0..size).map(|_| ([rng.uniform(-1.,1.),rng.uniform(-1.,1.),rng.uniform(-1.,1.)],0.)).collect();
    let weighted: Vec<([f64;3],f64)> = uniform.iter().map(|&(p,_)| (p,rng.uniform(0.,1e-4))).collect();
    let shell: Vec<([f64;3],f64)> = (0..size).map(|_| {
        let (t,z,r) = (rng.uniform(0.,std::f64::consts::TAU),rng.uniform(-1.,1.),rng.uniform(0.999,1.));
        let s = (1.-z*z).sqrt();
        ([r*s*t.cos(),r*s*t.sin(),r*z],0.)
    }).collect();
    let mut lattice = Vec::new();
    for i in 0..40 { for j in 0..40 { for k in 0..40 { lattice.push(([i as f64/20.-1.,j as f64/20.-1.,k as f64/20.-1.],0.)); } } }
    {
        // Exactly degenerate input goes to the exact path: coplanar and cospherical lattice points.
        use gcs_core::delaunay::predicates::{orient_exact,power_exact,Weighted};
        let w = |p: [f64;3]| Weighted {p,w:0.};
        let (a,b,c,d) = ([0.1,0.2,0.3],[1.1,0.2,0.3],[0.1,1.2,0.3],[0.1,0.2,1.3]);
        let n = 20_000;
        let t0 = Instant::now();
        let mut s = 0i64;
        for k in 0..n { let f = (k % 7) as f64; s += orient_exact([f,0.,0.],[f+1.,0.,0.],[f,1.,0.],[f+3.,7.,0.]) as i64; }
        let orient_ns = t0.elapsed().as_secs_f64()*1e9/n as f64;
        let t0 = Instant::now();
        for k in 0..n { let f = (k % 7) as f64;
            s += power_exact(w([5.+f,0.,0.]),w([f,5.,0.]),w([f,0.,5.]),w([f-3.,-4.,0.]),w([f+3.,0.,4.])) as i64; }
        let power_ns = t0.elapsed().as_secs_f64()*1e9/n as f64;
        let _ = (a,b,c,d);
        println!("exact orient {orient_ns:8.0} ns, exact power {power_ns:8.0} ns (checksum {s})");
    }
    for (name,points) in [("uniform",&uniform),("weighted",&weighted),("shell",&shell),("lattice 40³",&lattice)] {
        if only.is_some_and(|o| !name.starts_with(o)) { continue; }
        let coordinates: Vec<[f64;3]> = points.iter().map(|p| p.0).collect();
        let order = spatial_order(&coordinates);
        let mut times = Vec::new();
        let mut tets = 0;
        let calls = exact_calls();
        for _ in 0..3 {
            let t0 = Instant::now();
            let mut r = Regular::new([0.;3],1.8);
            for &i in &order { r.insert(points[i].0,points[i].1).unwrap(); }
            times.push(t0.elapsed().as_secs_f64()*1e6/points.len() as f64);
            tets = r.tets().count();
        }
        println!("{name:<14}{:>8} points {:>9} tetrahedra {:8.2} µs  exact calls {}",points.len(),tets,median(times),
            (exact_calls()-calls)/3);
    }
}

/// A point on a meshing (#283, #302): its kernel's residual and Jacobian at `contact.sv`'s
/// drawing, µs an evaluation — the Jacobian the cost of differentiating both flanks.
fn bench_meshing() {
    use gcs_core::constraints::CKind;
    println!("\n== a point on a meshing (spiral_bevel/contact.sv): µs an evaluation ==");
    let (prog, errs, _) = gcs_core::library::parse_linked(documents::CONTACT);
    assert!(errs.is_empty(), "{errs:?}");
    let sk = gcs_core::program::elaborate(&prog).sketch;
    let c = sk.constraints.iter().find(|c| c.kind == CKind::PointOnMeshing).expect("a contact");
    let (k, v, kc) = (c.kernel_in(&sk), c.local_values(&sk), c.consts(&sk));
    let (mut r, mut j) = (vec![0.0; k.n_res], vec![0.0; k.n_res * v.len()]);
    let time = |f: &mut dyn FnMut()| {
        let reps = 200;
        let ts: Vec<f64> = (0..15).map(|_| {
            let t0 = Instant::now();
            for _ in 0..reps {
                f();
            }
            ms(t0) * 1e3 / reps as f64
        }).collect();
        median(ts)
    };
    let tr = time(&mut || (k.res)(1, &v, &kc, &mut r));
    let tj = time(&mut || (k.jac)(1, &v, &kc, &mut j));
    let w = v.len();
    println!("contact         {w:>4} columns | residual {tr:8.2} µs | Jacobian {tj:8.2} µs");
}

/// **A scrub step of the V-twin** (#412): the stand at a crank angle against the objects asked
/// for where it leaves them — moved, since each moving part is rigid in its frame — and against
/// the same objects evaluated afresh there, which is what each step cost before.
fn bench_scrub() {
    println!("\n== a scrub step of the V-twin (#412): ms a step, median of 12 ==");
    let mut sk = examples::case("vtwin").expect("the V-twin");
    gcs_core::solve::solve(&mut sk, Default::default());
    let objects = gcs_core::overview::objects(&sk);
    let ask = |sk: &Sketch| for &i in &objects {
        let policy = gcs_core::solid::ApproximationPolicy::Mesh;
        std::hint::black_box(sk.evaluated_solid(i, policy).expect("evaluates").mesh());
    };
    ask(&sk);
    gcs_core::follow::followed(&sk, "t");
    let (mut stand, mut moved, mut built) = (Vec::new(), Vec::new(), Vec::new());
    for k in 1..=12 {
        let t0 = Instant::now();
        gcs_core::follow::stand(&mut sk, "t", 30.0 * k as f64 - 7.0).expect("stood");
        stand.push(ms(t0));
        let t0 = Instant::now();
        ask(&sk);
        moved.push(ms(t0));
        let fresh = sk.clone();
        fresh.caches.clear();
        let t0 = Instant::now();
        ask(&fresh);
        built.push(ms(t0));
    }
    println!("stand {:8.2} ms | {} objects moved {:8.2} ms | built afresh {:8.2} ms",
             median(stand), objects.len(), median(moved), median(built));
}

/// **A body rounded all over** (`rounds/bores.sv`: nine faces, a region for each pair and triple
/// of them, #415): its elaboration, its first evaluation — every region lowered and held
/// to its field, the body built and meshed — and the solid asked for again, as a page asks it for
/// each thing it draws of it.
fn bench_rounded() {
    println!("\n== a body rounded all over (rounds/bores.sv): ms ==");
    let (prog, errs, _) = gcs_core::library::parse_linked(documents::BORES);
    assert!(errs.is_empty(), "{errs:?}");
    let t0 = Instant::now();
    let mut sk = gcs_core::program::elaborate(&prog).sketch;
    let elaborated = ms(t0);
    gcs_core::solve::solve(&mut sk, Default::default());
    let slab = sk.solids.iter().position(|s| s.name == "slab").expect("the slab");
    let policy = gcs_core::solid::ApproximationPolicy::Mesh;
    let t0 = Instant::now();
    std::hint::black_box(sk.evaluated_solid(slab, policy).expect("evaluates"));
    let first = ms(t0);
    let again: Vec<f64> = (0..5).map(|_| {
        let t0 = Instant::now();
        std::hint::black_box(sk.evaluated_solid(slab, policy).expect("evaluates"));
        ms(t0)
    }).collect();
    println!("{} solids: elaborate {elaborated:8.1} ms | first evaluation {first:8.1} ms | asked again {:6.2} ms",
             sk.solids.len(), median(again));
}

/// **A casting built a rung at a time** (`rounds/casting.sv`, #996): the part as drawn, with its
/// cored hole cut round the pipe, and with each of its six rounds more — each rung elaborated,
/// solved and its part evaluated afresh, with the Booleans that took (`Counts::combined`, a count
/// to read beside the time).  A round adds its own Booleans and not the body's again.
fn bench_casting() {
    println!("\n== a casting built a rung at a time (rounds/casting.sv): ms and Booleans ==");
    for (name, src) in documents::casting() {
        let (prog, errs, _) = gcs_core::library::parse_linked(&src);
        assert!(errs.is_empty(), "{errs:?}");
        let counted = gcs_core::brep::Context::new();
        let t0 = Instant::now();
        let solid = counted.run(|| {
            let mut sk = gcs_core::program::elaborate(&prog).sketch;
            gcs_core::solve::solve(&mut sk, Default::default());
            let part = sk.solids.iter().position(|s| s.name == "part").expect("the part");
            sk.evaluated_solid(part, gcs_core::solid::ApproximationPolicy::Report)
        });
        let t = ms(t0);
        let booleans = counted.counts().combined();
        let said = match &solid {
            Ok(s) if s.unbuilt().is_some() => "not built exactly",
            Ok(_) => "built",
            Err(_) => "refused",
        };
        println!("{name:<12} {t:9.1} ms | {booleans:4} Booleans | {said}");
    }
}

/// **A solid read in three dimensions, a level at a time** (`engine/conrod.sv`'s `fired`, #510):
/// the engine's connecting rod filled (77,648 TET10 at its own size), solved by CG over its
/// corners, and read progressively (`report::Levels`) — each level's time from the start, and the
/// heap's peak above what was held before it.  `npm run bench` reads the same through wasm.
fn bench_analysis() {
    println!("\n== a solid read a level at a time (engine/conrod.sv, `fired`): s and MB ==");
    let (prog, errs, _) = gcs_core::library::parse_linked(documents::CONROD);
    assert!(errs.is_empty(), "{errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    let mut sk = e.sketch.clone();
    gcs_core::solve::solve(&mut sk, Default::default());
    let base = HELD.load(Relaxed);
    PEAK.store(base, Relaxed);
    let t0 = Instant::now();
    let mut levels = gcs_core::report::Levels::new();
    while let Some(l) = levels.next(&sk, &e.scenarios, &e.measures, Some(0)) {
        let said = l.get("scenarios").unwrap().arr()[0].get("answers").unwrap().arr()[0]
            .get("text").unwrap().dump(None);
        println!("level {}: {:6.1} s | heap peak {:6.0} MB | {said}",
                 l.get("level").unwrap().as_f64(), t0.elapsed().as_secs_f64(),
                 (PEAK.load(Relaxed) - base) as f64 / 1e6);
    }
}

/// **A shaper's run of bites** (#589): #585's plus-shaped tool stood at a run of rolls over a whole
/// turn of a wheel's blank, each copy cut from it, one statement a bite — a step half as fine is
/// twice the bites, and its build is to cost about twice as much, not four times.
fn bench_bites() {
    println!("\n== a shaper's run of bites (#589): the wheel's exact build, ms ==");
    for step in [6, 4, 2] {
        let (prog, errs, _) = gcs_core::library::parse_linked(&documents::bites(step));
        assert!(errs.is_empty(), "{errs:?}");
        let mut sk = gcs_core::program::elaborate(&prog).sketch;
        gcs_core::solve::solve(&mut sk, Default::default());
        let wheel = sk.solids.iter().position(|s| s.name == "wheel").expect("the wheel");
        let t0 = Instant::now();
        let built = sk.exact_solid(wheel).expect("builds");
        println!("{:3} bites ({step}°): {:8.1} ms | {} faces", 540 / step, ms(t0), built.brep.faces().len());
    }
}

/// The sketch of a document of the bench's own.
fn drawn(src: &str) -> gcs_core::program::Elaborated {
    let (prog, errs, _) = gcs_core::library::parse_linked(src);
    assert!(errs.is_empty(), "{errs:?}\n{src}");
    let e = gcs_core::program::elaborate(&prog);
    assert!(e.errors().next().is_none(), "{:?}\n{src}", e.diags);
    e
}

/// **A traced curve against a copy of the linkage per contact** (#61): one problem said both ways
/// (`documents::coupler`), its size, the solve, and a point of the curve carried once round it in
/// so many frames, with the frames that end off the curve it began on — the linkage's other
/// assembly, or no pose at all.
fn bench_traced() {
    println!("\n== a coupler curve held to n points: one trace | a copy a contact ==");
    for n in [1usize, 2, 4, 6] {
        print!("{n:2} points");
        for traced in [true, false] {
            let src = documents::coupler(n, traced);
            let start = drawn(&src).sketch;
            let (compile, free, rows) = bench_compile(&start, 20);
            let (mut ts, mut ok, mut its) = (Vec::new(), true, 0.0);
            for _ in 0..20 {
                let mut sk = start.clone();
                let mut s = System::new(&sk);
                let t0 = Instant::now();
                let r = s.solve(&mut sk, SolveOpts::default());
                ts.push(ms(t0));
                ok &= r.success;
                its = r.iterations as f64;
            }
            print!(" | {free:3} unknowns {rows:3} rows, compile {compile:6.3} ms, solve {:7.3} ms \
                    ({its:2} steps{})", median(ts), if ok { "" } else { ", BAD" });
        }
        println!();
    }
    println!("\n== a point carried once round the curve: one trace | a copy ==");
    let curve: Vec<(f64, f64)> =
        (0..=36000).map(|i| documents::pose(i as f64 / 100.0)[2]).collect();
    for (frames, stated) in [(360usize, true), (72, true), (24, true), (6, true), (3, true),
                             (24, false), (6, false), (3, false)] {
        print!("{frames:3} frames, {:<14}", if stated { "ccw stated" } else { "ccw not stated" });
        for traced in [true, false] {
            let e = drawn(&documents::ridden(traced, stated));
            let p = e.map.ent_named("p0").expect("the point").i();
            let mut sk = e.sketch;
            gcs_core::solve::solve(&mut sk, SolveOpts::default());
            let (x, y) = sk.point_xy(p);
            let mut plan = PlanSolver::new(&sk, true);
            plan.solve(&mut sk, 1e-9, true, Method::DogLeg);
            let mut d = PlanDrag::on(&mut sk, &mut plan, p, x, y, None, 0.05);
            let (mut ts, mut off, mut short) = (Vec::new(), 0, 0);
            for i in 1..=frames {
                let (x, y) = documents::pose(360.0 * i as f64 / frames as f64)[2];
                let t0 = Instant::now();
                d.move_to(&mut sk, Some(&plan.plan), x, y);
                ts.push(ms(t0));
                let (px, py) = sk.point_xy(p);
                let to = curve.iter().map(|c| (c.0 - px).hypot(c.1 - py)).fold(f64::MAX, f64::min);
                off += usize::from(to > 0.01);
                short += usize::from(to <= 0.01 && (px - x).hypot(py - y) > 0.01);
            }
            d.end();
            print!(" | frame {:7.3} ms, {off:2} off the curve, {short:2} short", median(ts));
        }
        println!();
    }
}

/// **What a drag's frame costs against what it moves** (#61): figures of `n` points among others,
/// the points the gesture moved counted, on the document's own plan as the app drags.
fn bench_moved() {
    println!("\n== a drag's frame against the region it moves (zigzag) ==");
    for (n, copies) in [(32usize, 1usize), (32, 10), (32, 100), (128, 1), (128, 10), (512, 1),
                        (512, 10), (2048, 1)] {
        let mut sk = zigzag(n, copies);
        let from = sk.clone();
        let (_, frame) = bench_plan_drag(&mut sk, n / 2, 40, false);
        println!("{n:4} points a figure x {copies:3} = {:5} points: {:4} moved, \
                  frame {frame:7.3} ms",
                 sk.points.len(), moved(&from, &sk));
    }
    println!("\n== the same, the loose end of a chain of 128 links pulled straight on \
              (x 1 | x 10) ==");
    for pull in [1.0, 5.0, 20.0, 40.0, 80.0, 120.0, 200.0] {
        print!("pulled {pull:5} mm");
        for copies in [1usize, 10] {
            let e = drawn(&documents::chains(128, copies));
            let p = e.map.ent_named("p0_128").expect("the loose end").i();
            let mut sk = e.sketch;
            let mut plan = PlanSolver::new(&sk, true);
            plan.solve(&mut sk, 1e-9, true, Method::DogLeg);
            let from = sk.clone();
            let (x, y) = sk.point_xy(p);
            let mut d = PlanDrag::on(&mut sk, &mut plan, p, x, y, None, 0.05);
            let ts: Vec<f64> = (1..=40).map(|i| {
                let t0 = Instant::now();
                d.move_to(&mut sk, Some(&plan.plan), x + pull * i as f64 / 40.0, y);
                ms(t0)
            }).collect();
            d.end();
let worst = ts.iter().copied().fold(0.0, f64::max);
            print!(" | {:4} of {:4} points moved, frame {:7.3} ms, worst {worst:7.1}, last {:6.3}",
                   moved(&from, &sk), sk.points.len(), median(ts.clone()), ts[39]);
        }
        println!();
    }
}

/// How many points stand elsewhere in `b` than in `a`.
fn moved(a: &Sketch, b: &Sketch) -> usize {
    (0..a.points.len()).filter(|&i| {
        let ((x, y), (u, v)) = (a.point_xy(i), b.point_xy(i));
        (x - u).hypot(y - v) > 1e-9
    }).count()
}

fn main() {
    // `bench delaunay [case]`: the triangulation alone, or one of its cases (for timing a single
    // case's CPU from outside, as `/usr/bin/time` does when the machine is busy).
    if std::env::args().nth(1).as_deref() == Some("meshing") { bench_meshing(); return; }
    if std::env::args().nth(1).as_deref() == Some("scrub") { bench_scrub(); return; }
    if std::env::args().nth(1).as_deref() == Some("rounded") { bench_rounded(); return; }
    if std::env::args().nth(1).as_deref() == Some("casting") { bench_casting(); return; }
    if std::env::args().nth(1).as_deref() == Some("compared") { bench_traced(); bench_moved(); return; }
    if std::env::args().nth(1).as_deref() == Some("analysis") { bench_analysis(); return; }
    if std::env::args().nth(1).as_deref() == Some("bites") { bench_bites(); return; }
    if std::env::args().nth(1).as_deref() == Some("delaunay") { bench_delaunay(std::env::args().nth(2).as_deref()); return; }
    let cases = cases();

    println!("== solve (jittered warm start): compiled-solve ms / iterations ==");
    print!("{:<16}{:>5}{:>5} |", "sketch", "free", "res");
    for m in METHODS {
        print!(" {:^24} |", m.as_str());
    }
    println!(" compile");
    for (name, make) in &cases {
        let sk = make();
        let reps = if sk.params.len() > 100 { 5 } else { 20 };
        let mut cells = Vec::new();
        for m in METHODS {
            let (t, ok, it) = bench_solve(make.as_ref(), m, reps);
            cells.push(format!("{t:8.2} ms {:3} it={it:4.1}", if ok { "" } else { "BAD" }));
        }
        let (tc, free, res) = bench_compile(&sk, reps);
        print!("{name:<16}{free:>5}{res:>5} |");
        for c in cells {
            print!(" {c} |");
        }
        println!(" {tc:5.2} ms");
    }

    println!("\n== decomposition plan: compile once, replay per solve ==");
    for (name, make) in &cases {
        let mut sk = make();
        let t0 = Instant::now();
        let mut ps = PlanSolver::new(&sk, false);
        let tc = ms(t0);
        let mut te = Vec::new();
        for i in 0..5 {
            examples::jitter(&mut sk, 1.0, i + 1);
            let t0 = Instant::now();
            gcs_core::decompose::execute(&mut ps.plan, &mut sk, None);
            te.push(ms(t0));
        }
        let r = ps.solve(&mut sk, 1e-9, false, Method::DogLeg);
        println!(
            "{name:<16} compile {tc:7.1} ms | replay {:7.2} ms | {} | {}",
            median(te),
            ps.plan.summary(),
            if r.success { "exact" } else { "needs fallback" }
        );
    }

    println!("\n== drag frame (pull + polish), dogleg ==");
    for bays in [30usize, 50, 100, 200] {
        let sk = truss(bays, 20.0, 15.0, true);
        let ents = sk.points.len() + sk.lines.len();
        let (t, ok) = bench_drag(sk, 20);
        let (t2, ok2) = bench_drag(truss_floating(bays), 20);
        println!(
            "truss({bays:3}) {ents:5} entities: fully constrained {t:6.1} ms ({:4.0} fps) | \
             floating rigid {t2:6.1} ms ({:4.0} fps) {}",
            1e3 / t,
            1e3 / t2,
            if ok && ok2 { "ok" } else { "BAD" }
        );
    }

    println!("\n== drag of one figure among many (PlanDrag start + frame): the cost of the \
              region ==");
    println!("   own plan: the drag decomposes the figure | cached plan: as the app drags");
    for (n, copies) in [(32usize, 1usize), (32, 3), (32, 30), (128, 1), (2048, 1)] {
        let mut sk = zigzag(n, copies);
        let npts = sk.points.len();
        let (start, frame) = bench_plan_drag(&mut sk, n / 2, 20, true);
        let mut sk = zigzag(n, copies); // from the same geometry as the row above
        let (start2, frame2) = bench_plan_drag(&mut sk, n / 2, 20, false);
        println!(
            "zigzag {n:4} x {copies:2} ({npts:5} points): own plan start {start:7.2} ms \
             frame {frame:6.3} ms | cached plan start {start2:6.2} ms frame {frame2:6.3} ms"
        );
    }
    bench_traced();
    bench_moved();
    bench_meshing();
    bench_scrub();
    bench_rounded();
    bench_casting();
    bench_bites();
    bench_delaunay(None);
    bench_analysis();
}
