//! brep-bench swept/tapered-thread-turned-once-in-mesh.
//! cargo run --release -p cad-kernel --example tapered_thread_turned_once_in_mesh -- worm.step
//! Optional arguments after the STEP path are roll in radians and section spacing in mm.
#[path = "support/worm.rs"]
mod worm;
use cad_kernel::{geom,props,step,step_read,swept::strips,topo::Brep};
use std::f64::consts::TAU;
use std::time::Instant;

pub fn build() -> Result<Brep,String> {
    sweep(TAU,0.6)
}

fn sweep(roll: f64,spacing: f64) -> Result<Brep,String> {
    let case = worm::Worm::default();
    let tool = case.tool().map_err(|e| e.to_string())?;
    let tol = geom::tolerance(tool.size());
    strips::fitted_thread(&tool,&case.motion(),[0.,roll],spacing,tol).map_err(|e| format!("{e:?}"))
}

fn main() -> Result<(),String> {
    let mut args = std::env::args().skip(1);
    let file = args.next();
    let number = |s: String| s.parse::<f64>().map_err(|e| e.to_string());
    let turn = args.next().map(number).transpose()?.unwrap_or(TAU);
    let spacing = args.next().map(number).transpose()?.unwrap_or(0.6);
    cad_kernel::util::context::Context::from_vars(|k| std::env::var_os(k)).run(|| {
        let now = Instant::now();
        let body = sweep(turn,spacing)?;
        let elapsed = now.elapsed();
        let tol = geom::tolerance(body.size());
        body.check(tol).map_err(|e| e.to_string())?;
        println!("{} faces, built in {elapsed:?}, volume {:.6} mm³",body.faces().len(),props::volume(&body));
        if let Some(file) = file {
            let step = step::write(&body,"Tapered thread in mesh",tol,step::Fit::Exact).map_err(|e| e.to_string())?;
            let solids = step_read::read(&step).map_err(|e| e.to_string())?;
            let [solid] = &solids[..] else { return Err("expected one STEP solid".into()) };
            solid.brep.check(tol).map_err(|e| e.to_string())?;
            println!("STEP round trip in {:?} including build, volume {:.6} mm³",now.elapsed(),props::volume(&solid.brep));
            std::fs::write(file,step).map_err(|e| e.to_string())?;
        }
        Ok(())
    })
}
