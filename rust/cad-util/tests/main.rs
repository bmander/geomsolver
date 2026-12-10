//! The crate's whole suite as one test binary, as the kernel's is (`cad-kernel/tests/main.rs` says
//! why).  A file is the module of the same name; a file added here must be listed here too, or it
//! is not run: `every_file_is_a_module` fails the suite when one is forgotten.
//!
//! Nothing here names the kernel or the solver, nor could: this crate depends on neither.

mod fmath;
mod interval;
mod json_escapes;
mod linalg;
mod par;
mod space;

#[test]
fn every_file_is_a_module() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests");
    let listed = include_str!("main.rs");
    let mut missing = Vec::new();
    for entry in std::fs::read_dir(&dir).unwrap() {
        let name = entry.unwrap().file_name().into_string().unwrap();
        let Some(stem) = name.strip_suffix(".rs") else { continue };
        if stem != "main" && !listed.contains(&format!("\nmod {stem};\n")) {
            missing.push(name);
        }
    }
    assert!(missing.is_empty(), "tests/main.rs does not declare {missing:?}");
}

/// **No read of the environment in the crate** (the kernel's rule, contract/kernel.md): what a
/// caller sets is one context passed in (`context::Context::from_vars`, given the variables).  Read
/// line by line with the line's comment left out, which is enough for a crate that writes no
/// `env::var` in a string.
#[test]
fn no_read_of_the_environment_in_the_crate() {
    fn walk(dir: &std::path::Path,out: &mut Vec<std::path::PathBuf>) {
        for e in std::fs::read_dir(dir).unwrap() {
            let p = e.unwrap().path();
            if p.is_dir() { walk(&p,out) } else if p.extension().is_some_and(|x| x == "rs") { out.push(p) }
        }
    }
    let mut files = Vec::new();
    walk(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src"),&mut files);
    let mut reads = Vec::new();
    for f in &files {
        for (n,line) in std::fs::read_to_string(f).unwrap().lines().enumerate() {
            let code = line.split("//").next().unwrap();
            if code.contains("env::var") { reads.push(format!("{}:{}",f.display(),n+1)) }
        }
    }
    assert!(!files.is_empty() && reads.is_empty(),"the environment read at {reads:?}");
}
