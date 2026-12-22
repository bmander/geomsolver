//! **A refused Boolean made again**, of the operands a build wrote (`swept::dump::refusals`, under
//! `SOLVENT_SWEEP_DUMP=<dir>`): why it was refused, what each operand is, and how it ends now.
//!
//!     cargo run --profile test -p cad-kernel --example boolean_replay -- <dir>/boolean-000
//!
//! With a point, `… boolean-000 x,y,z [reach]`, each operand's faces with an edge within `reach`
//! (0.05) of it, and those edges: where two operands all but meet, what meets there.
//! `SOLVENT_BREP_DEBUG=1` narrates the arrangement.
use cad_kernel::geom::Surface;
use cad_kernel::props::volume;
use cad_kernel::swept::dump::load_boolean;
use cad_kernel::util::space::distance;

fn said(s: &Surface) -> String {
    match s {
        Surface::Plane(f) => format!("plane through {:?} normal {:?}",f.o,f.z),
        Surface::Cylinder(f,r) => format!("cylinder {r} about {:?} along {:?}",f.o,f.z),
        s => s.kind().to_string(),
    }
}

fn main() {
    let _ = cad_kernel::Context::from_vars(|k| std::env::var_os(k)).set_default();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(dir) = args.first() else { eprintln!("boolean_replay <dir> [x,y,z [reach]]"); std::process::exit(2) };
    let r = load_boolean(std::path::Path::new(dir)).unwrap_or_else(|e| { eprintln!("{e}"); std::process::exit(1) });
    println!("{:?} to {:.3e}, refused: {}",r.op,r.tol,r.why);
    for (b,name) in r.operands.iter().zip(["a","b"]) {
        println!("{name}: {} faces, {} edges, {} meetings given, volume {}",b.faces().len(),b.edges().len(),b.given().len(),volume(b));
    }
    if let Some(at) = args.get(1) {
        let x: Vec<f64> = at.split(',').map(|v| v.trim().parse().expect("a point is x,y,z")).collect();
        let (x,reach) = ([x[0],x[1],x[2]],args.get(2).map_or(0.05,|v| v.parse().expect("a reach is a length")));
        for (b,name) in r.operands.iter().zip(["a","b"]) {
            for (fi,f) in b.faces().iter().enumerate() {
                let near: Vec<usize> = f.loops.iter().flatten().map(|c| c.edge.index()).filter(|&e| {
                    let e = &b.edges()[e];
                    (0..=200).any(|i| distance(e.point(e.t[0]+(e.t[1]-e.t[0])*i as f64/200.,b.vertices()),x) <= reach)
                }).collect();
                if near.is_empty() { continue }
                println!("{name} face {fi} `{}`: {}, {:.2e} off the point",f.name.joined(),said(&f.surface),distance(f.surface.point(f.surface.inverse(x)),x));
                for e in near {
                    let ed = &b.edges()[e];
                    println!("    edge {e} ({}) from {:?} to {:?}, to {:.1e}",ed.curve.kind(),ed.point(ed.t[0],b.vertices()),ed.point(ed.t[1],b.vertices()),ed.tol());
                }
            }
        }
    }
    let clock = std::time::Instant::now();
    match r.replay() {
        Ok(b) => println!("now: {} faces, volume {}, in {:.2} s",b.faces().len(),volume(&b),clock.elapsed().as_secs_f64()),
        Err(e) => println!("now refused: {e}, in {:.2} s",clock.elapsed().as_secs_f64()),
    }
}
