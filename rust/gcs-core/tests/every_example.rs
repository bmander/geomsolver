//! **Every example elaborates**: each `.sv` under `rust/examples/` parsed, linked as `solventc`
//! links it (a module beside the document, then beside each of its ancestors up to the examples'
//! root, then the library: `modules::search_paths`) and elaborated with no error — and each
//! library module (`rust/lib/`) on its own.  `common::corpus` and `fixtures::examples` skip a
//! document that does not elaborate and the tools reading them are ignored, so without this gate
//! an example could stop elaborating unseen; one referenced by no other test (`parametric_torus`,
//! `swept_tumble`) is held here alone.
//!
//! A document that does not elaborate today is listed in `KNOWN`, with what it says, so the gate
//! passes and catches any other: one that starts failing fails here, and one on the list that
//! elaborates again fails here too until it is taken off.
use std::path::{Path, PathBuf};

use gcs_core::{io, library, modules, par, program, report, solid, syntax, vocab};

/// What does not elaborate today, by path (under `rust/examples/`, or `lib/` for the library),
/// each with a diagnostic it gives.  Empty: the dimension tables read through a `use` (the
/// engine's, the V-twin's, `hardware`) elaborate on their own too now that a document naming no
/// unit is in millimetres ([0.93]).
const KNOWN: &[(&str, &str)] = &[];

/// Every `.sv` under `dir`, in order.
pub(crate) fn sources(dir: &Path, out: &mut Vec<PathBuf>) {
    let mut entries: Vec<PathBuf> =
        std::fs::read_dir(dir).unwrap().flatten().map(|e| e.path()).collect();
    entries.sort();
    for p in entries {
        if p.is_dir() {
            sources(&p, out);
        } else if p.extension().is_some_and(|e| e == "sv") {
            out.push(p);
        }
    }
}

/// Every error `text` gives, parsed, linked through `resolve` and elaborated: the syntax's, the
/// linker's and the elaborator's, each as `CODE: message`.
/// And each name it would tell a reader that is a key (`keys_said`).
fn errors<F: Into<modules::Found>>(text: &str, resolve: &mut dyn FnMut(&str) -> Option<F>)
    -> (Vec<String>, Vec<String>) {
    let (mut prog, errs) = syntax::parse(text);
    if !errs.is_empty() {
        return (errs.iter().map(|e| format!("E100: {}", e.message)).collect(), Vec::new());
    }
    let linked = modules::link(&mut prog, resolve);
    let e = program::elaborate(&prog);
    let errs = linked.iter().chain(e.errors())
        .filter(|d| d.severity() == program::Severity::Error)
        .map(|d| format!("{}: {}", d.code.as_str(), d.message))
        .collect();
    (errs, keys_said(&e))
}

/// **Every name a reader is told of the document that carries a `#`**: of a number the report
/// lists, a solid, a face as a refusal names it, a constraint as the diagnosis words it, and every
/// diagnostic's words.  A key
/// holds a statement's number, which no source writes and an edit above it moves.
fn keys_said(e: &program::Elaborated) -> Vec<String> {
    let sk = &e.sketch;
    // (no solid is asked for: what a solid is measured by goes by the name checked here)
    let numbers = report::positions_where(sk, &e.map, &|_| false).into_iter().map(|(n, _)| n);
    let rows = sk.constraints.iter()
        .map(|c| io::describe_with(c, e.map.word_of(c.id), &|r| e.map.said(r)));
    let solids = (0..sk.solids.len()).flat_map(|i| {
        let name = sk.solid_name(i);
        let faces: Vec<String> = solid::faces::face_paths(sk, i).iter()
            .map(|f| vocab::face_said(&format!("{name}.{}", f.text()))).collect();
        std::iter::once(name).chain(faces)
    });
    let words = e.diags.iter().map(|d| d.message.clone());
    let mut out: Vec<String> = numbers.chain(rows).chain(solids).chain(words)
        .filter(|n| n.contains('#')).collect();
    out.sort();
    out.dedup();
    out
}

/// Each document under `rust/examples/` and each library module that does not elaborate, by its
/// path, with its errors: read on every core (`par::map`), a few documents taking seconds each.
/// Beside each its `keys_said`.
fn failing() -> (Vec<(String, Vec<String>)>, Vec<(String, Vec<String>)>) {
    let rust = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let root = rust.join("examples");
    let mut files = Vec::new();
    sources(&root, &mut files);
    assert!(files.len() > 100, "only {} examples under {}", files.len(), root.display());
    let mut libs = Vec::new();
    sources(&rust.join("lib"), &mut libs);
    assert!(!libs.is_empty(), "no library module under {}", rust.join("lib").display());
    // (its name, its path, whether it is a library module)
    let jobs: Vec<(String, PathBuf, bool)> = files.into_iter()
        .map(|p| (p.strip_prefix(&root).unwrap().to_string_lossy().replace('\\', "/"), p, false))
        .chain(libs.into_iter()
            .map(|p| (format!("lib/{}", p.file_name().unwrap().to_string_lossy()), p, true)))
        .collect();
    let read = par::map(&jobs, |(name, path, in_lib)| {
        let text = std::fs::read_to_string(path).unwrap();
        let dir = path.parent().unwrap().to_path_buf();
        let mut beside = |m: &str| fixtures::module_beside(&dir, name, m);
        let errs = if *in_lib {
            errors(&text, &mut library::resolve)
        } else {
            errors(&text, &mut beside)
        };
        (name.clone(), errs)
    });
    let (mut failing, mut keyed) = (Vec::new(), Vec::new());
    for (name, (errs, keys)) in read {
        if !errs.is_empty() {
            failing.push((name.clone(), errs));
        }
        if !keys.is_empty() {
            keyed.push((name, keys));
        }
    }
    (failing, keyed)
}

#[test]
fn every_example_and_library_module_elaborates() {
    let (failing, keyed) = failing();
    let fresh: Vec<_> =
        failing.iter().filter(|(n, _)| !KNOWN.iter().any(|(k, _)| k == n)).collect();
    let mended: Vec<_> =
        KNOWN.iter().filter(|(k, _)| !failing.iter().any(|(n, _)| n == k)).collect();
    let otherwise: Vec<_> = failing.iter()
        .filter(|(n, errs)| KNOWN.iter()
            .any(|(k, says)| k == n && !errs.iter().any(|e| e.contains(says))))
        .collect();
    assert!(fresh.is_empty(), "examples that no longer elaborate: {fresh:#?}");
    assert!(mended.is_empty(), "examples that elaborate again, to take off `KNOWN`: {mended:#?}");
    assert!(otherwise.is_empty(), "examples in `KNOWN` failing otherwise: {otherwise:#?}");
    assert!(keyed.is_empty(), "names published by a key, which no reader can write: {keyed:#?}");
}
