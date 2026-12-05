//! **A boundary read from a file is a solid's, or refused** (`brep::step_read::sound`; #993
//! stage 1): what closes edge by edge and still bounds no solid is told from what does.
//!
//! The kernel's own solids — primitives through their poles and round their seams, prisms with
//! holes, revolutions, Booleans along traced meetings, a spline block, a hollowed solid and
//! rounded ones — are each sound; each way of being no solid is made by mutating a sound one,
//! `Brep::check` still passing where the point is that it does not see it, and is refused with its
//! `Why` and its witness.
use gcs_core::brep::step_read::context::Context;
use gcs_core::brep::step_read::sound::sound;

/// The context a file in millimetres stating 1e-7 mm reads in.
fn context() -> Context { Context {entity:1,length:1.,angle:1.,uncertainty:Some(1e-7)} }

/// **Every corpus solid the kernel builds exactly, held sound**: each static object of every
/// example whose exact B-rep is built (`Sketch::exact_solid`), checked and read by `sound`; those
/// refused, and the slowest read, said. A body of several lumps (a ball set, a row of caps) is no
/// manifold solid, which a file writes one lump to: those are refused as a second solid, and
/// counted apart. On 2026-11-21, 22 of 406 were refused, every one a body of several lumps. A
/// report, ignored (minutes):
/// `cargo test sound_census -- --ignored --nocapture`.
#[test]
#[ignore = "a tool, minutes: every corpus solid's exact B-rep held sound"]
fn sound_census() {
    let (mut read,mut lumps,mut refused,mut slowest) = (0,0,Vec::new(),(std::time::Duration::ZERO,String::new()));
    for (name,e) in fixtures::examples() {
        let Some(e) = e else { continue };
        if !e.ok() { continue }
        let mut solved = e.sketch.clone();
        gcs_core::solve::solve(&mut solved,gcs_core::solve::SolveOpts::default());
        for i in gcs_core::overview::objects(&solved) {
            if solved.is_swept(i) { continue }
            let Ok(x) = solved.exact_solid(i) else { continue };
            if x.brep.check(1e-7).is_err() { continue }
            read += 1;
            let started = std::time::Instant::now();
            let said = sound(&x.brep,&context());
            let took = started.elapsed();
            let label = format!("{name} `{}` ({} faces)",solved.solid_name(i),x.brep.faces().len());
            if took > slowest.0 { slowest = (took,label.clone()); }
            match said {
                Err(u) if u.msg.contains("a second solid") => lumps += 1,
                Err(u) => { eprintln!("REFUSED {label}: {u:?}"); refused.push(label); }
                Ok(()) => {}
            }
        }
    }
    eprintln!("{} of {read} refused, besides {lumps} bodies of several lumps; slowest {:?}: {}",refused.len(),slowest.0,slowest.1);
    assert!(refused.is_empty());
}
