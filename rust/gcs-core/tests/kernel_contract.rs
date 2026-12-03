//! **The kernel's contract names the solver's gates too** (#1077): a rule of
//! `rust/cad-kernel/contract/*.md` whose case is a Solvent document, or needs the model to reach
//! the kernel, names its gate "in the solver's suite", and `docs/contract/brep.md` — the solver's
//! use of the kernel — names its gates plainly. The kernel's suite holds the names that are its
//! own (`contract::`, in `cad-kernel/tests`); held here: every name given as this suite's is a
//! test of it.
use std::path::Path;

/// The gate lines of one file: each rule's heading with the paragraph under it.
fn gates(text: &str) -> Vec<(&str,String)> {
    let lines: Vec<&str> = text.lines().collect();
    let mut out = Vec::new();
    for (i,l) in lines.iter().enumerate() {
        let Some(heading) = l.strip_prefix("## ") else { continue };
        let gate: Vec<&str> = lines[i+1..].iter().skip_while(|l| l.trim().is_empty())
            .take_while(|l| !l.trim().is_empty()).copied().collect();
        if gate.first().is_some_and(|g| g.starts_with("**Gate:**")) { out.push((heading,gate.join(" "))) }
    }
    out
}

/// The names in backticks.
fn ticks(s: &str) -> Vec<&str> { s.split('`').skip(1).step_by(2).collect() }

/// Whether `module::…::test` is a test of this suite: a `fn test(` in the module's file, which is
/// the longest of the name's modules that is a file (the rest are written in it).
fn is_a_test(tests: &Path,name: &str) -> bool {
    let Some((module,test)) = name.rsplit_once("::") else { return false };
    let parts: Vec<&str> = module.split("::").collect();
    (1..=parts.len()).rev().any(|n| {
        let at = parts[..n].join("/");
        [format!("{at}.rs"),format!("{at}/mod.rs")].iter()
            .any(|f| std::fs::read_to_string(tests.join(f)).is_ok_and(|src| src.contains(&format!("fn {test}("))))
    })
}

/// Every gate the kernel's contract gives as the solver's suite's, and every gate of the solver's
/// own `brep.md`, is a test here.
#[test]
fn every_gate_named_as_the_solvers_is_a_test() {
    let here = Path::new(env!("CARGO_MANIFEST_DIR"));
    let tests = here.join("tests");
    let (mut count,mut wrong) = (0,Vec::new());
    let mut held = |file: &str,heading: &str,names: Vec<&str>| for g in names {
        count += 1;
        if !is_a_test(&tests,g) { wrong.push(format!("{file}: \"{heading}\" names `{g}`, no test of the solver's suite")) }
    };
    let contract = here.join("../cad-kernel/contract");
    let mut files: Vec<_> = std::fs::read_dir(&contract).unwrap().map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|x| x == "md")).collect();
    files.sort();
    for p in files {
        let (file,text) = (p.file_name().unwrap().to_string_lossy().into_owned(),std::fs::read_to_string(&p).unwrap());
        for (heading,gate) in gates(&text) {
            if let Some((_,there)) = gate.split_once("in the solver's suite") { held(&file,heading,ticks(there)) }
        }
    }
    let text = std::fs::read_to_string(here.join("../../docs/contract/brep.md")).unwrap();
    for (heading,gate) in gates(&text) {
        held("brep.md",heading,ticks(gate.split_once("in the kernel's suite").map_or(&gate[..],|(ours,_)| ours)));
    }
    assert!(count > 50,"{count} gates read");
    assert!(wrong.is_empty(),"{}",wrong.join("\n"));
}
