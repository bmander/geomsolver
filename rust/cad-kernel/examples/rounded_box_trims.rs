//! Inspect the analytic panels and two-pose cuts of the 150 degree
//! tumble. The optional file arguments export the diagonal motion
//! and the globally trimmed tumble, respectively.
//!
//! cargo run --release --example rounded_box_trims -- regular.step tumble.step
use cad_kernel::{
    build,
    geom::tolerance,
    rounds,
    space::{norm, sub},
    step,
    sweeps::{self, RoundedEnvelope, Visibility},
    trajectory::{Screw, Trajectory},
};

fn main() {
    let cube = build::block([2.4, -0.6, 1.4], [3.6, 0.6, 2.6]).unwrap();
    let edges = (0..cube.edges().len()).collect::<Vec<_>>();
    let tool = rounds::rounded(&cube, &edges, 0.18, tolerance(cube.size())).unwrap();
    let turn = |origin, axis, ratio| {
        Box::new(Trajectory::Twist(Screw {
            origin,
            axis,
            ratio,
            advance: 0.,
        }))
    };
    let path = |y, z, rate, off| Trajectory::Relative {
        source: turn([2., off, 0.], [0., 0., 1.], rate),
        observer: turn([0., y, z], [1., 0., 0.], 1.),
    };
    let a = 75_f64.to_radians();
    let e = RoundedEnvelope::new(&tool, &path(0.5, 0.5, 0.25, 0.), [-a, a], 1e-8).unwrap();
    let panels = e.panels().unwrap();
    eprintln!("{} source panels before global trimming", panels.len());
    println!("time_deg,source,parameter,other_deg,other_source,x,y,z,separation");
    for i in -15..=15 {
        let degrees = 5. * i as f64;
        let profiles = e.trim_sections(degrees.to_radians(), 2048).unwrap();
        let mut uncertain = 0.;
        for p in profiles {
            for trim in p.intervals {
                if trim.visibility == Visibility::Unresolved {
                    uncertain += trim.range[1] - trim.range[0]
                }
            }
            for cut in p.crossings {
                let [q, r] = cut.contacts;
                let [x, y, z] = q.point;
                println!(
                    "{degrees},{},{},{},{},{x},{y},{z},{}",
                    q.face,
                    cut.parameter,
                    r.time.to_degrees(),
                    r.face,
                    norm(sub(q.point, r.point))
                );
            }
        }
        eprintln!("{degrees} degrees, sum of unresolved parameter widths {uncertain:.3e}");
    }
    if let Some(file) = std::env::args().nth(1) {
        let motion = path(20., -20., 0.8, -20.);
        let eps = tolerance(tool.size());
        let b = sweeps::sweep(&tool, &motion, [-0.02, 0.02], eps)
            .unwrap()
            .built()
            .unwrap();
        b.check(eps).unwrap();
        eprintln!("{} native faces", b.faces().len());
        let data = step::write(&b, "Regular rounded sweep", eps, step::Fit::Exact).unwrap();
        std::fs::write(file, data).unwrap();
    }
    if let Some(file) = std::env::args().nth(2) {
        let eps = tolerance(tool.size());
        let start = std::time::Instant::now();
        let b = sweeps::sweep(&tool, &path(0.5, 0.5, 0.25, 0.), [-a, a], eps)
            .unwrap()
            .built()
            .unwrap();
        let elapsed = start.elapsed();
        b.check(eps).unwrap();
        eprintln!(
            "150° tumble built in {elapsed:?} with {} faces, {} edges and {} vertices",
            b.faces().len(),
            b.edges().len(),
            b.vertices().len()
        );
        let (data, miss, _) = step::write_stating(&b, "150 degree tumble", eps, step::Fit::Exact).unwrap();
        eprintln!("STEP uncertainty {miss:e}");
        std::fs::write(file, data).unwrap();
    }
}
