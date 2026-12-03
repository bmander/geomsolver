//! **The contract names its gates** (#1077): the kernel's contract is `contract/*.md`, a file a
//! layer, every rule a `## ` heading that states it with a `**Gate:**` line under it naming the
//! tests that hold it — `module::test`, in this suite unless the line says "in the solver's suite"
//! (geomsolver's `rust/gcs-core/tests`, which holds its own half by `kernel_contract::`). A rule
//! none holds yet says `none yet`, and one held by something that is no test says `no test` and
//! what holds it; both are read here as said, not as held.
use std::path::Path;

/// The rules of one file of the contract: each heading with its gate, the paragraph under it.
fn rules(text: &str) -> Vec<(&str,String)> {
    let lines: Vec<&str> = text.lines().collect();
    let mut out = Vec::new();
    for (i,l) in lines.iter().enumerate() {
        let Some(heading) = l.strip_prefix("## ") else { continue };
        let gate: Vec<&str> = lines[i+1..].iter().skip_while(|l| l.trim().is_empty())
            .take_while(|l| !l.trim().is_empty()).copied().collect();
        out.push((heading,gate.join(" ")));
    }
    out
}

/// The names in backticks.
fn ticks(s: &str) -> Vec<&str> { s.split('`').skip(1).step_by(2).collect() }

/// The names a gate gives, this suite's and the solver's.
fn named(gate: &str) -> (Vec<&str>,Vec<&str>) {
    let (here,there) = gate.split_once("in the solver's suite").unwrap_or((gate,""));
    (ticks(here),ticks(there))
}

/// Whether `module::…::test` is a test of the suite under `tests`: a `fn test(` in the module's
/// file, which is the longest of the name's modules that is a file (the rest are written in it).
fn is_a_test(tests: &Path,name: &str) -> bool {
    let Some((module,test)) = name.rsplit_once("::") else { return false };
    let parts: Vec<&str> = module.split("::").collect();
    (1..=parts.len()).rev().any(|n| {
        let at = parts[..n].join("/");
        [format!("{at}.rs"),format!("{at}/mod.rs")].iter()
            .any(|f| std::fs::read_to_string(tests.join(f)).is_ok_and(|src| src.contains(&format!("fn {test}("))))
    })
}

/// The contract's topic files: every `contract/*.md` but its index and its history.
fn topics() -> Vec<(String,String)> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("contract");
    let mut out: Vec<(String,String)> = std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|x| x == "md"))
        .map(|p| (p.file_name().unwrap().to_string_lossy().into_owned(),std::fs::read_to_string(&p).unwrap()))
        .filter(|(name,_)| name != "README.md" && name != "history.md").collect();
    out.sort();
    out
}

/// Every rule is under a heading with its gate line next, and every gate it names in this suite is
/// a test of it.
#[test]
fn every_rule_names_its_gate_and_every_gate_named_here_is_a_test() {
    let tests = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests");
    let (mut count,mut wrong) = (0,Vec::new());
    for (file,text) in topics() {
        for (heading,gate) in rules(&text) {
            count += 1;
            if !gate.starts_with("**Gate:**") { wrong.push(format!("{file}: \"{heading}\" has no gate line")); continue }
            let (here,there) = named(&gate);
            if here.is_empty() && there.is_empty() && !gate.contains("none yet") && !gate.contains("no test") {
                wrong.push(format!("{file}: \"{heading}\" names no gate and does not say `none yet` or `no test`"));
            }
            for g in here {
                if !is_a_test(&tests,g) { wrong.push(format!("{file}: \"{heading}\" names `{g}`, no test of this suite")) }
            }
        }
    }
    assert!(count > 100,"{count} rules read");
    assert!(wrong.is_empty(),"{}",wrong.join("\n"));
}
