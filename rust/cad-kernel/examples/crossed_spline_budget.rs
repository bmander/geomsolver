//! A uniform position-error budget relative to existing spline sheets.
//! The sparse representation is an experiment and does not alter the solid.
#[path = "support/bench.rs"]
mod bench;
#[path = "support/compact.rs"]
mod compact;
#[path = "support/knot_witness.rs"]
mod knot_witness;
use cad_kernel::{geom::Surface, swept::closed::ring};
fn main() {
    let (tube, roll) = (0.22, [-100f64.to_radians(), 100f64.to_radians()]);
    let tol = tube / 50_000.;
    let tensor = std::env::args().any(|x| x == "--tensor");
    let lower = std::env::args().any(|x| x == "--lower");
    if tensor {
        println!("member,face,budget,u,v,tensor_max");
    } else if lower {
        println!("member,face,budget,u_min,v_min,tensor_min");
        eprintln!("member,face,budget,axis,lo,hi,slice,coordinate,functional_lower");
    } else {
        println!("member,face,nu,nv,poles,budget,vectors,ratio");
    }
    for (name, observer) in [("forward", 1.), ("reverse", -1.)] {
        let (tool, path) = bench::tumbling([3., 0., 2.], 2., tube, 0.7, 45., 20., 0.7071, observer);
        // The lower-bound witnesses use the original parameterization.
        let solid = cad_kernel::Context::new()
            .aligning_sweep_rows(false)
            .run(|| ring(&tool, &path, roll, tube / 250., tol))
            .unwrap();
        let mut seen = std::collections::HashSet::new();
        for (i, f) in solid.faces().iter().enumerate() {
            let Surface::BSpline(_, net) = &f.surface else {
                continue;
            };
            if !seen.insert(std::sync::Arc::as_ptr(net)) {
                continue;
            }
            let (u, v) = (net.poles.len(), net.poles[0].len());
            if u * v < 4096 {
                continue;
            }
            if tensor {
                for budget in [0.1 * tol, tol] {
                    let candidate = compact::tensor(net, budget);
                    let (a, b) = (candidate.poles.len(), candidate.poles[0].len());
                    println!("{name},{i},{budget:e},{a},{b},{}", a * b);
                }
                continue;
            }
            if lower {
                for budget in [0.1 * tol, tol] {
                    let [a, b] = [0, 1].map(|axis| {
                        knot_witness::required(net, axis, budget, |l, h, t, c, gap| {
                            eprintln!("{name},{i},{budget:e},{axis},{l},{h},{t},{c},{gap}");
                        })
                    });
                    println!("{name},{i},{budget:e},{a},{b},{}", a * b);
                }
                continue;
            }
            let p = compact::Pyramid::new(net);
            for budget in [
                0.01 * tol,
                0.1 * tol,
                tol,
                0.01 * tube / 250.,
                0.1 * tube / 250.,
                tube / 250.,
            ] {
                let q = p.encode(budget);
                assert!(p.verify(&q, budget));
                let count = q.count();
                println!(
                    "{name},{i},{u},{v},{},{budget:e},{count},{:.2}",
                    u * v,
                    (u * v) as f64 / count as f64
                );
            }
        }
    }
}
