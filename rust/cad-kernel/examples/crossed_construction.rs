//! Measure fresh crossed tumbling torus construction, excluding Booleans,
//! solid checks, volume integration and geometry fingerprints.
#[path = "support/bench.rs"]
mod bench;

use cad_kernel::{geom::Surface, props::volume, sweeps::ring, topo::Brep, Context};
use std::hash::{Hash, Hasher};
use std::time::Instant;

// Compare the same compiler's builds. Hash the fitted nets directly so
// that changes between the edge samples are visible on those sheets.
fn fingerprint(s: &Brep) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    for v in s.vertices() {
        v.p.map(f64::to_bits).hash(&mut h);
    }
    for e in s.edges() {
        e.v.hash(&mut h);
        e.t.map(f64::to_bits).hash(&mut h);
        for i in 0..=32 {
            let t = e.t[0] + (e.t[1] - e.t[0]) * i as f64 / 32.;
            e.point(t, s.vertices()).map(f64::to_bits).hash(&mut h);
        }
    }
    for f in s.faces() {
        f.reversed.hash(&mut h);
        for lp in &f.loops {
            lp.len().hash(&mut h);
            for c in lp {
                (c.edge, c.reversed).hash(&mut h);
            }
        }
        if let Surface::BSpline(_, n) = &f.surface {
            (n.du, n.dv, n.poles.len(), n.poles[0].len()).hash(&mut h);
            for x in n
                .uknots
                .iter()
                .chain(&n.vknots)
                .chain(n.poles.iter().flatten().flatten())
            {
                x.to_bits().hash(&mut h);
            }
        }
    }
    h.finish()
}

fn main() {
    let (tube, roll) = (0.22, [-100f64.to_radians(), 100f64.to_radians()]);
    let tol = tube / 50_000.;
    let baseline = std::env::args().any(|arg| arg == "--baseline");
    let ctx = Context::new();
    let ctx = if baseline {
        ctx.aligning_sweep_rows(false)
    } else {
        ctx
    };
    println!("member,seconds,faces,edges,vertices,volume,fingerprint");
    for (name, observer, want) in [
        ("forward", 1., 16.6109997932),
        (
            "reverse",
            -1.,
            if baseline {
                13.7898471992
            } else {
                13.7898473096
            },
        ),
    ] {
        let (tool, path) = bench::tumbling([3., 0., 2.], 2., tube, 0.7, 45., 20., 0.7071, observer);
        let start = Instant::now();
        let s = ctx
            .run(|| ring(&tool, &path, roll, tube / 250., tol))
            .unwrap();
        let elapsed = start.elapsed().as_secs_f64();
        s.check(tol).unwrap();
        let v = volume(&s);
        assert!((v - want).abs() < 1e-9);
        println!(
            "{name},{elapsed:.6},{},{},{},{v:.12},{:016x}",
            s.faces().len(),
            s.edges().len(),
            s.vertices().len(),
            fingerprint(&s)
        );
    }
}
