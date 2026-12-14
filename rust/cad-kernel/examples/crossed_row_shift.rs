//! Direct quintic nets on the two large reverse windows. The optional
//! interval audit is offline and excluded from the construction timings.
#[path = "support/bench.rs"]
mod bench;
#[path = "support/sheet_bound.rs"]
mod sheet_bound;
use cad_kernel::{
    swept::{
        rings::Ring,
        tube::{faces::sheet_net, Tube},
    },
    util::space::distance,
};
use std::{f64::consts::TAU, time::Instant};
fn main() {
    let (tool, path) = bench::tumbling([3., 0., 2.], 2., 0.22, 0.7, 45., 20., 0.7071, -1.);
    let tol = 0.22 / 50000.;
    let roll = [-100f64.to_radians(), 100f64.to_radians()];
    let baseline = std::env::args().any(|x| x == "--baseline");
    if baseline || std::env::args().any(|x| x == "--solid") {
        let ctx = cad_kernel::Context::new();
        let ctx = if baseline {
            ctx.aligning_sweep_rows(false)
        } else {
            ctx
        };
        let start = Instant::now();
        let s = ctx
            .run(|| cad_kernel::sweeps::ring(&tool, &path, roll, 0.22 / 250., tol))
            .unwrap();
        let elapsed = start.elapsed();
        s.check(tol).unwrap();
        println!(
            "baseline={baseline} solid {elapsed:?}, {} faces, volume {:.12}",
            s.faces().len(),
            cad_kernel::props::volume(&s)
        );
        return;
    }
    // For direct window comparisons we need the map and its inverse.
    let ring = Ring::read(&tool).unwrap();
    let mut tube = Tube::pinched(&ring, &path, roll, tol, 0.25 * ring.thickness).unwrap();
    let start = Instant::now();
    tube.align_rows().unwrap();
    eprintln!("band search {:?}", start.elapsed());
    let [shift] = tube.stretches.as_slice() else {
        panic!("expected a single shift")
    };
    let ([theta, t], [width, duration], slope) = shift.row_shift().unwrap();
    let centre = [theta + TAU, t];
    for (side, window) in [
        (1., [4.865201483931013, 10.31616571226748]),
        (-1., [5.5074895497538705, 10.570919415856686]),
    ] {
        let [lo, hi] = window;
        let [a, z] = roll;
        let bar = 0.1 * tol;
        for align in [false, true] {
            if !align && std::env::args().any(|x| x == "--quick") {
                continue;
            }
            let stretch = if align { vec![shift] } else { vec![] };
            let start = Instant::now();
            let net = sheet_net(&tube, side, (lo, hi), bar, &stretch).unwrap();
            let elapsed = start.elapsed();
            let (nu, nv) = (net.poles.len(), net.poles[0].len());
            let mut worst = 0f64;
            for u in net.uknots.windows(2).filter(|k| k[1] > k[0]) {
                for v in net.vknots.windows(2).filter(|k| k[1] > k[0]) {
                    let (u, v) = (0.43 * u[0] + 0.57 * u[1], 0.61 * v[0] + 0.39 * v[1]);
                    let p = [lo + (hi - lo) * u, a + (z - a) * v];
                    let [th, t] = if align { shift.stretch(p) } else { p };
                    if tube.pinch.as_ref().unwrap().side([th, t]) < 0. {
                        continue;
                    }
                    let gap = distance(net.point(u, v), tube.point(side, th, t).unwrap().x);
                    assert!(
                        gap.is_finite() && (!align || gap < tol),
                        "gap {gap} at {p:?}"
                    );
                    worst = worst.max(gap);
                }
            }
            println!(
                "side {side} aligned {align} {nu}x{nv}={} fit {elapsed:?} sampled {worst:e}",
                nu * nv
            );
            if align && std::env::args().any(|x| x == "--certify" || x == "--full") {
                let patch = sheet_bound::Patch {
                    tube: &tube,
                    side,
                    net: &net,
                    window,
                    centre: [theta, t],
                    slope,
                    width,
                    duration,
                };
                let rect = [
                    [-1., 1.].map(|x| {
                        (centre[0] + x * 4. * shift.w / shift.ex[0].abs() - lo) / (hi - lo)
                    }),
                    [-1., 1.].map(|y| (centre[1] + y * shift.w.sqrt() - a) / (z - a)),
                ];
                let start = Instant::now();
                let result = patch
                    .certify(rect, bar)
                    .expect("position budget not established");
                println!("box {rect:?} {result:?} ({:?})", start.elapsed());
                // Both analytical sheets make the squared polynomial
                // residual zero. Its sign check must reject the other one.
                if std::env::args().any(|x| x == "--full") {
                    let start = Instant::now();
                    let global = patch
                        .certify([[0., 1.]; 2], tol)
                        .expect("whole-window position budget not established");
                    println!("whole window {global:?} ({:?})", start.elapsed());
                }
                let other = sheet_bound::Patch {
                    side: -side,
                    ..patch
                };
                assert!(other.certify(rect, bar).is_none());
            }
        }
    }
}
