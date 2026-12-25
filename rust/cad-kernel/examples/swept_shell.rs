//! The boundary of the tumbling Benchy from the boat, `boat.json`, that the
//! bench's `build_benchy` example writes. Its trims are traced here first,
//! unless `traces.csv` is beside it: a network saved by `analytical_benchy`,
//! the bench's prototype of this sweep (brep-bench 6aa39812).
//! cargo run --release --example swept_shell -- NETWORK_DIR OUT_DIR
#[path = "swept_shell/input.rs"]
mod input;
use cad_kernel::{step, swept, topo::Brep, trajectory::Trajectory};
use std::{f64::consts::*, time::Instant};

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let (Some(dir), Some(to)) = (args.next(), args.next()) else {
        return Err("expected NETWORK_DIR OUT_DIR".into());
    };
    let text = std::fs::read_to_string(format!("{dir}/boat.json")).map_err(|e| e.to_string())?;
    let boat = swept::dump::read(&text)?;
    let path = Trajectory::bezier_tumble(
        [0., 0., 15.],
        [[0., 0., 15.], [80., 0., 15.], [120., 80., 75.], [200., 80., 75.]],
        [TAU, PI, FRAC_PI_2],
    )?;
    let _ = cad_kernel::Context::from_vars(|k| std::env::var_os(k)).set_default();
    let traced = std::path::Path::new(&dir).join("traces.csv").exists().then(|| input::read(&dir));
    let start = Instant::now();
    let body = match traced {
        Some((arcs, net)) => swept::shell::build(&boat, &path, arcs, &net)?,
        None => swept::shell::sweep(&boat, &path, 5e-7)?,
    };
    eprintln!("{} faces {} edges in {:.1?}", body.faces().len(), body.edges().len(), start.elapsed());
    report(&body);
    std::fs::create_dir_all(&to).map_err(|e| e.to_string())?;
    std::fs::write(format!("{to}/shell.json"), swept::dump::write(&body)?).map_err(|e| e.to_string())?;
    let start = Instant::now();
    let (text, held, lumps) = step::write_stating(&body, "Tumbling benchy", 1e-3, step::Fit::Exact)?;
    eprintln!("STEP {:.1} MB states {held:.1e}, {} lumps, in {:.1?}", text.len() as f64 / 1e6, lumps.len(), start.elapsed());
    std::fs::write(format!("{to}/shell.step"), text).map_err(|e| e.to_string())
}

/// What a check finds, and the widest gaps between edges and faces.
fn report(body: &Brep) {
    eprintln!("check {:?}", body.check(1e-3));
    let mut edges: Vec<usize> = (0..body.edges().len()).collect();
    edges.sort_by(|&a, &b| body.edges()[b].tol().total_cmp(&body.edges()[a].tol()));
    for &i in &edges[..edges.len().min(4)] {
        let e = &body.edges()[i];
        eprintln!("edge {i} stands off by {:.1e}", e.tol());
        for f in body.faces() {
            for c in f.loops.iter().flatten().filter(|c| c.edge.index() == i) {
                let at = |k: usize| e.t[0] + (e.t[1] - e.t[0]) * k as f64 / 400.;
                let gap = |k: usize| {
                    let p = e.point(at(k), body.vertices());
                    let [u, v] = c.pcurve.at(at(k), e, &f.surface, body.vertices());
                    let q = f.surface.point([u, v]);
                    (0..3).map(|i| (p[i] - q[i]).powi(2)).sum::<f64>().sqrt()
                };
                let k = (0..=400).max_by(|&a, &b| gap(a).total_cmp(&gap(b))).unwrap();
                eprintln!("  {} by {:.1e} at {:.5?}, {k} of 400", f.name, gap(k), e.point(at(k), body.vertices()));
            }
        }
    }
}
