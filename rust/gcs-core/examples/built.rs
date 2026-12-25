//! **One solid of a document, built exactly and measured**: `cargo run --profile test -p gcs-core
//! --example built -- <document.sv> <name> …`: a solid's volume (mm³) and faces, or why it is
//! refused, and where a point named by its path stands.  After `--measures`, each solid's area,
//! centroid and inertia too.
//! Under `SOLVENT_SWEEP_DUMP=<dir>` each Boolean refused is written, for the kernel's
//! `boolean_replay`.  Under `SOLVENT_BUILT=<dir>` what is built is kept there and read back by the
//! next run (`solid::Incremental`), so a run after an edit builds what the edit changed: a folder
//! for one state of the sources, emptied by whoever changes what they build.
use gcs_core::model::EntKind;
use gcs_core::brep::{props::{area, moments, volume}, swept::dump::refusals, Context};

/// A folder of what was built, a file an item.
#[derive(Debug)]
struct Folder(std::path::PathBuf);

impl gcs_core::solid::Store for Folder {
    fn exact_parts(&self) -> bool { true }
    fn load(&self, kind: &str, id: u64) -> Option<Vec<u8>> { std::fs::read(self.0.join(format!("{kind}-{id:016x}"))).ok() }
    fn save(&self, kind: &str, id: u64, bytes: Vec<u8>) {
        std::fs::write(self.0.join(format!("{kind}-{id:016x}")), bytes).unwrap_or_else(|e| eprintln!("{}: {e}", self.0.display()));
    }
}

/// The solid's area, centroid and inertia about it, of unit density, in the document's units.
fn measured(s: &gcs_core::solid::Exact) {
    let (b, mm) = (&s.brep, s.mm);
    let (lo, hi) = b.bounds();
    let c = std::array::from_fn(|k| (lo[k] + hi[k]) / 2.);
    let m = moments(b, c, 1., [true; 10]);
    let at: [f64; 3] = std::array::from_fn(|k| m[k + 1] / m[0]);
    // (about the box's middle, moved to the centroid)
    let second = |i: usize, j: usize| {
        let k = [[4, 7, 8], [7, 5, 9], [8, 9, 6]][i][j];
        (m[k] - m[0] * at[i] * at[j]) / mm.powi(5)
    };
    let trace = second(0, 0) + second(1, 1) + second(2, 2);
    println!("  area {:.6}", b.faces().iter().map(|f| area(b, f)).sum::<f64>() / mm.powi(2));
    println!("  centroid {:?}", std::array::from_fn::<f64, 3, _>(|k| s.origin[k] + (c[k] + at[k]) / mm));
    for i in 0..3 {
        println!("  inertia {:?}", std::array::from_fn::<f64, 3, _>(|j| if i == j { trace } else { 0. } - second(i, j)));
    }
}

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let whole = args.first().is_some_and(|a| a == "--measures");
    if whole { args.remove(0); }
    let [path, names @ ..] = &args[..] else {
        eprintln!("built <document.sv> <solid> …");
        std::process::exit(2);
    };
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let clock = std::time::Instant::now();
    let (mut p, errors) = gcs_core::syntax::parse(&text);
    // a module beside the document, or an ancestor of it, else the library's
    let real = std::fs::canonicalize(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    let (dir, source) = (real.parent().unwrap(), real.to_string_lossy());
    let beside = |name: &str| gcs_core::modules::search_paths(name, &source).into_iter()
        .find_map(|p| std::fs::read_to_string(dir.join(p)).ok()).or_else(|| gcs_core::library::resolve(name));
    let linked = gcs_core::modules::link(&mut p, &mut |name: &str| beside(name));
    for e in errors.iter().map(|e| format!("{e:?}")).chain(linked.iter().map(|d| d.message.clone())) {
        eprintln!("{e}");
    }
    let kept = std::env::var_os("SOLVENT_BUILT").map(|dir| {
        std::fs::create_dir_all(&dir).unwrap_or_else(|e| panic!("{}: {e}", dir.display()));
        let mut kept = gcs_core::solid::Incremental::default();
        kept.store = Some(std::rc::Rc::new(Folder(dir.into())));
        std::rc::Rc::new(kept)
    });
    // (a solid whose faces are named is built as the document elaborates)
    let context = refusals(Context::from_vars(|k| std::env::var_os(k)));
    let mut e = context.run(|| gcs_core::program::elaborate_with(&p, kept));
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
            Ok(s) => {
                println!("{name}: volume {:.6}, {} faces, in {:.1} s", volume(&s.brep) / s.mm.powi(3),
                         s.brep.faces().len(), clock.elapsed().as_secs_f64());
                if whole {
                    measured(&s);
                }
            }
            Err(e) => println!("{name} refused: {e}, in {:.1} s", clock.elapsed().as_secs_f64()),
        }
    }
}
