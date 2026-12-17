//! Replace the boat with a cube centred at its pivot. The motion is
//! brep-bench's swept/tumbling-benchy, including rotation order and speed.
//! cargo run --release --example benchy_cube -- 12 cube.step
use cad_kernel::{block,exchange::{write,Fit},space::{add,sub},sweeps,tolerance,volume,Trajectory};
use std::{f64::consts::{FRAC_PI_2,PI,TAU},time::Instant};

fn main() -> Result<(),String> {
    let mut args = std::env::args().skip(1);
    let side = args.next().unwrap_or_else(|| "12".into()).parse::<f64>().map_err(|e| e.to_string())?;
    if !side.is_finite() || side <= 0. { return Err("expected a positive cube side".into()) }
    let pivot = [0.,0.,15.];
    let path = Trajectory::bezier_tumble(pivot,
        [pivot,[80.,0.,15.],[120.,80.,75.],[200.,80.,75.]],[TAU,PI,FRAC_PI_2])
        .map_err(|e| format!("{e:?}"))?;
    let h = [side/2.;3];
    let cube = block(sub(pivot,h),add(pivot,h)).map_err(|e| format!("{e:?}"))?;
    let tol = tolerance(cube.size());
    let start = Instant::now();
    let solid = sweeps::sweep(&cube,&path,[0.,1.],tol).map_err(|e| format!("{e:?}"))?
        .built().map_err(|e| format!("{e:?}"))?;
    let elapsed = start.elapsed();
    solid.check(tol).map_err(|e| format!("{e:?}"))?;
    println!("side {side} mm, {} faces, {} edges, {} vertices, {} shells, volume {:.9} mm³, built in {elapsed:?}",
        solid.faces().len(),solid.edges().len(),solid.vertices().len(),solid.shells().len(),volume(&solid));
    if let Some(file) = args.next() {
        let data = write(&solid,"Cube on a cubic tumble",tol,Fit::Exact).map_err(|e| format!("{e:?}"))?;
        std::fs::write(file,data).map_err(|e| e.to_string())?;
    }
    Ok(())
}
