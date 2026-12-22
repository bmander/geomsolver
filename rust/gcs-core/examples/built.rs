//! **One solid of a document, built exactly and measured**: `cargo run --profile test -p gcs-core
//! --example built -- <document.sv> <name> …`: a solid's volume (mm³) and faces, or why it is
//! refused, and where a point named by its path stands.
//! Under `SOLVENT_SWEEP_DUMP=<dir>` each Boolean refused is written, for the kernel's
//! `boolean_replay`.
use gcs_core::model::EntKind;
use gcs_core::brep::{props::volume, swept::dump::refusals, Context};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [path, names @ ..] = &args[..] else {
        eprintln!("built <document.sv> <solid> …");
        std::process::exit(2);
    };
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let clock = std::time::Instant::now();
    let (mut p, errors) = gcs_core::syntax::parse(&text);
    let dir = std::path::Path::new(path).parent().unwrap_or(std::path::Path::new(""));
    // a module beside the document, or an ancestor of it, else the library's
    let beside = |name: &str| gcs_core::modules::search_paths(name, path).into_iter()
        .find_map(|p| std::fs::read_to_string(dir.join(p)).ok()).or_else(|| gcs_core::library::resolve(name));
    let linked = gcs_core::modules::link(&mut p, &mut |name: &str| beside(name));
    for e in errors.iter().map(|e| format!("{e:?}")).chain(linked.iter().map(|d| d.message.clone())) {
        eprintln!("{e}");
    }
    let mut e = gcs_core::program::elaborate(&p);
    for d in &e.diags {
        eprintln!("{}", d.message);
    }
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    println!("solved: {} in {:.1} s", r.success, clock.elapsed().as_secs_f64());
    let sk = &e.sketch;
    let context = refusals(Context::from_vars(|k| std::env::var_os(k)));
    for name in names {
        let clock = std::time::Instant::now();
        if let Some(p) = e.map.entity_path(sk, name).filter(|p| p.kind == EntKind::Point) {
            println!("{name}: {:?}", sk.world_point(p.i()));
            continue;
        }
        let Some(i) = sk.solids.iter().position(|s| &s.name == name) else {
            println!("{name}: no such solid of {:?}", sk.solids.iter().map(|s| &s.name).collect::<Vec<_>>());
            continue;
        };
        match context.run(|| sk.exact_solid(i)) {
            Ok(s) => println!("{name}: volume {:.6}, {} faces, in {:.1} s",
                              volume(&s.brep) / s.mm.powi(3), s.brep.faces().len(),
                              clock.elapsed().as_secs_f64()),
            Err(e) => println!("{name} refused: {e}, in {:.1} s", clock.elapsed().as_secs_f64()),
        }
    }
}
