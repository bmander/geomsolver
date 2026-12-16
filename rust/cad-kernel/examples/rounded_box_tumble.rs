//! Sweep a cube rounded on all twelve edges and write the resulting B-rep to STEP.
//!
//! cargo run --release --example rounded_box_tumble -- out.step 0.18 -75 75 0.25 0 0.006
//!
//! Arguments after the file are optional in order. Radius and fit tolerance
//! are in model units, roll ends and observer tilt in degrees.
use cad_kernel::{
    build,
    geom::tolerance,
    rounds, step, sweeps,
    trajectory::{Screw, Trajectory},
};

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let file = args.next().unwrap_or_else(|| "rounded.step".to_owned());
    let mut values = [0.18_f64, -75., 75., 0.25, 0., 0.006];
    for value in &mut values {
        if let Some(arg) = args.next() {
            *value = arg.parse().map_err(|_| format!("Expected a number, got {arg}"))?;
        }
    }
    let [radius, lo, hi, rate, tilt, tol] = values;
    if args.next().is_some()
        || !values.iter().all(|v| v.is_finite())
        || !(0. < radius && radius < 0.6 && lo != hi && tol > 0.)
    {
        return Err("Expected a file followed by radius (0 to 0.6 exclusive), distinct roll ends, rate, tilt and positive tolerance".into());
    }
    let cube = build::block([2.4, -0.6, 1.4], [3.6, 0.6, 2.6]).map_err(|e| format!("{e:?}"))?;
    let edges = (0..cube.edges().len()).collect::<Vec<_>>();
    let tool = rounds::rounded(&cube, &edges, radius, tolerance(cube.size())).map_err(|e| format!("{e:?}"))?;
    let turn = |origin, axis, ratio| Box::new(Trajectory::Twist(Screw { origin, axis, ratio, advance: 0. }));
    let (s, c) = tilt.to_radians().sin_cos();
    let motion = Trajectory::Relative {
        source: turn([2., 0., 0.], [0., 0., 1.], rate),
        observer: turn([0., 0.5, 0.5], [c, 0., s], 1.),
    };
    let start = std::time::Instant::now();
    let graph = sweeps::sweep(&tool, &motion, [lo, hi].map(f64::to_radians), tol).map_err(|e| format!("{e:?}"))?;
    let body = graph.built().map_err(|e| format!("{e:?}"))?;
    println!("{} faces built in {:?}", body.faces().len(), start.elapsed());
    let data = step::write(&body, "rounded tumble", tolerance(body.size()), step::Fit::Exact)
        .map_err(|e| format!("{e:?}"))?;
    std::fs::write(file, data).map_err(|e| e.to_string())
}
