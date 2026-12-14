//! Build the two BRepBench tools once, then time each Boolean on those same solids.
//! Compare automatic selection with projection on the same spline grids.
//! Pass the number of pairs (default 2). Reverse order on alternate pairs.
//! Only combined() is timed. Check the solids and compare volumes separately.
//! Add --timings for the kernel's phase and slow-pair diagnostics on stderr.
//! Leave it off for speed comparisons, since logging also takes time.
#[path = "support/bench.rs"]
mod bench;
use cad_kernel::{
    boolean::{combined, Op},
    props::volume,
    Context, Say,
};
use std::time::Instant;

fn main() {
    let mut timings = false;
    let mut pairs = None;
    for arg in std::env::args().skip(1) {
        if arg == "--timings" {
            timings = true;
        } else {
            assert!(pairs.is_none(), "expected [pairs] [--timings]");
            pairs = Some(arg.parse::<usize>().expect("expected [pairs] [--timings]"));
        }
    }
    let pairs = pairs.unwrap_or(2);
    assert!(pairs > 0);
    let (tube, roll) = (0.22, [-100f64.to_radians(), 100f64.to_radians()]);
    let tol = tube / 50_000.;
    let build = |observer| {
        let (tool, path) = bench::tumbling([3., 0., 2.], 2., tube, 0.7, 45., 20., 0.7071, observer);
        cad_kernel::sweeps::ring(&tool, &path, roll, tube / 250., tol).unwrap()
    };
    let start = Instant::now();
    let (a, b) = (build(1.), build(-1.));
    println!("members {:.3}s", start.elapsed().as_secs_f64());
    let mut totals = [[0.; 3]; 2];
    for round in 0..pairs {
        for (k, op) in [Op::Common, Op::Cut, Op::Union].into_iter().enumerate() {
            let mut volumes = [0.; 2];
            for enable in [round % 2 == 1, round % 2 == 0] {
                let (mode, ctx) = if enable {
                    ("automatic", Context::new())
                } else {
                    ("projection", Context::new().certifying_intersections(false))
                };
                let ctx = if timings {
                    eprintln!("pair {} of {pairs}, {mode} {op:?}", round + 1);
                    ctx.saying(Say::Time)
                } else {
                    ctx
                };
                let start = Instant::now();
                let result = ctx.run(|| combined(&a, &b, op, tol));
                let secs = start.elapsed().as_secs_f64();
                let counts = ctx.counts().continuation();
                let s = result.unwrap_or_else(|e| panic!("{mode} {op:?} {counts:?} {e:?}"));
                s.check(tol).unwrap();
                let v = volume(&s);
                println!(
                    "{mode} {op:?} {secs:.4}s faces {} volume {v:.12} attempts/accepted/handoffs {counts:?}",
                    s.faces().len()
                );
                let work = ctx.counts().continuation_work();
                println!("long trials/long steps/fallback projections {work:?}");
                assert_eq!(counts[2] > 0, enable);
                assert_eq!(work[1] > 0, enable);
                totals[enable as usize][k] += secs;
                volumes[enable as usize] = v;
            }
            assert!((volumes[0] - volumes[1]).abs() < 1e-6);
        }
    }
    for (name, times) in ["projection", "automatic"].into_iter().zip(totals) {
        let [common, cut, union] = times.map(|s| s / pairs as f64);
        println!(
            "{name} means over {pairs} pairs: common {common:.4}s cut {cut:.4}s union {union:.4}s"
        );
    }
}
