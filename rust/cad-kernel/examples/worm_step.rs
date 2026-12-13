//! Export the one-turn tapered thread and verify the serialized model.
//! Run with `cargo run --profile test --example worm_step -- worm.step 0.01`.
#[path = "support/worm.rs"]
mod worm;

use cad_kernel::{
    exchange::{read, write, Fit},
    sweeps::BandSweep,
    volume,
};
use std::f64::consts::TAU;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let path = args.next().unwrap_or_else(|| "worm.step".into());
    let target = args.next().map(|s| s.parse::<f64>()).transpose()?.unwrap_or(0.01);
    let w = worm::Worm::default();
    let sweep = BandSweep::new(&w.tool()?, &w.motion(), [0., TAU])?;
    let start = std::time::Instant::now();
    let b = sweep.brep(target)?;
    let elapsed = start.elapsed();
    // The spline approximation has already been made. Use a separate
    // model-space check tolerance for the exact STEP transfer.
    let text = write(&b, "One-turn tapered thread", 1e-6, Fit::Exact)?;
    let solids = read(&text)?;
    let [solid] = solids.as_slice() else { return Err("expected one solid".into()) };
    let loaded = &solid.brep;
    loaded.check(1e-6)?;
    let v = volume(loaded);
    if loaded.shells().len() != 1
        || loaded.faces().len() != b.faces().len()
        || !v.is_finite()
        || (v - volume(&b)).abs() > 1e-6
    {
        return Err("the STEP round trip changed the solid".into());
    }
    std::fs::write(&path, text)?;
    println!("Compiled in {elapsed:?}. Read back {} faces, {v:.6} mm³. Wrote {path}", loaded.faces().len());
    Ok(())
}
