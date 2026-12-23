//! The smallest program over the solver: a Solvent document read from standard input, solved, and
//! its points printed.
//!
//!     cargo run --manifest-path rust/Cargo.toml -p gcs-core --no-default-features \
//!         --example solve_only < rust/examples/square.sv
//!
//! It draws and evaluates no solid, so it takes the core without its `solids` feature, as a
//! program that only solves constraints would:
//!
//!     gcs-core = { git = "https://github.com/bmander/geomsolver", default-features = false }
//!
//! `scripts/solver-size.sh` measures what it links.
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::model::EntRef;
use gcs_core::solve::{solve, SolveOpts};
use std::io::Read;

fn main() {
    let mut text = String::new();
    std::io::stdin().read_to_string(&mut text).expect("a document on standard input");
    let (program, errors, linked) = gcs_core::library::parse_linked(&text);
    assert!(errors.is_empty() && linked.is_empty(), "{errors:?} {linked:?}");
    let mut e = gcs_core::program::elaborate(&program);
    assert!(e.ok(), "{:?}", e.diags);
    let r = solve(&mut e.sketch, SolveOpts::default());
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    println!("solved: {}, {} degrees of freedom left", r.success, d.dof);
    // what a front end says of the solids once the drawing solves: here, that none is checked
    for said in gcs_core::program::solid_diagnostics(&e.sketch, &e.map, &program) {
        println!("{}", said.message);
    }
    for i in 0..e.sketch.points.len() {
        // a name the document gave: the library's own points are left out
        let name = e.map.name_of(EntRef::point(i));
        if let Some(name) = name.filter(|n| !gcs_core::modules::is_std(n)) {
            let (x, y) = e.sketch.point_xy(i);
            println!("{name} ({x:.6}, {y:.6})");
        }
    }
}
