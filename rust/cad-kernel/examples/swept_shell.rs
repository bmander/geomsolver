//! The boundary of the tumbling Benchy from a boat and trims that the
//! bench's `analytical_benchy` example saved. Without `traces.csv` beside
//! the boat its trims are traced here first.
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
    let mut gaps: Vec<f64> = body.edges().iter().map(|e| e.tol()).collect();
    gaps.sort_by(|a, b| b.total_cmp(a));
    eprintln!("edge gaps {}", gaps.iter().take(4).map(|g| format!("{g:.1e}")).collect::<Vec<_>>().join(" "));
}
