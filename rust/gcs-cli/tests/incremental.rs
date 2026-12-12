//! #1126: separate client processes, exact outputs and work counts (no clock assertions).
#![cfg(unix)]

use std::fs;
use std::path::PathBuf;
use std::process::{Command, Output};

struct Model(PathBuf);

impl Model {
    fn new(tag: &str, src: &str) -> Model {
        let dir = std::env::temp_dir().join(format!("solventc-{tag}-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let model = Model(dir);
        model.write("model.sv", src);
        model
    }

    fn write(&self, name: &str, src: &str) { fs::write(self.0.join(name), src).unwrap(); }

    fn command(&self) -> Command {
        let mut c = Command::new(env!("CARGO_BIN_EXE_solventc"));
        c.current_dir(&self.0).env_remove("SOLVENT_PLAN")
            .args(["model.sv", "--progress", "--step-assembly", "out.step"]);
        c
    }

    fn run(&self, args: &[&str]) -> Output {
        self.command().args(args).output().unwrap()
    }

    fn build(&self, args: &[&str], reused: usize, rebuilt: usize) -> (Vec<u8>, String, Vec<u8>) {
        let out = self.run(args);
        let log = String::from_utf8(out.stderr).unwrap();
        assert!(out.status.success(), "{log}\n{}", String::from_utf8_lossy(&out.stdout));
        assert!(log.contains(&format!("assembly solids: {reused} reused, {rebuilt} rebuilt")), "{log}");
        assert_eq!(log.matches("built the solid by the Rust kernel").count(), rebuilt, "{log}");
        (fs::read(self.0.join("out.step")).unwrap(), log, out.stdout)
    }

    fn compare(&self, args: &[&str], reused: usize, rebuilt: usize) -> (Vec<u8>, String) {
        let (step, log, report) = self.build(args, reused, rebuilt);
        fs::remove_file(self.0.join("out.step")).unwrap();
        let (clean, _, expected) = self.build(&[args, &["--clean"]].concat(), 0, reused + rebuilt);
        assert!(step == clean, "assembly differs from clean build");
        assert_eq!(report, expected);
        (step, log)
    }
}

impl Drop for Model {
    fn drop(&mut self) { let _ = fs::remove_dir_all(&self.0); }
}

const PADS: &str = "\
unit mm
use std
use std.solids
use std.rounds (round)
component Pad(x: Length, r: Length) {
  in std.top {
    a := point
    b := point
    c := point
    d := point
    fix((x, 0mm)) a
    fix((x + 20mm, 0mm)) b
    fix((x + 20mm, 20mm)) c
    fix((x, 20mm)) d
    outline := line(a,b) -> line(b,c) -> line(c,d) -> line(d,a) -> close
  }
  body := solid(std.solids.Prism(outline, from: 0mm, to: 8mm))
  round(r: r) body
}
radius_a := 1mm
first := Pad(x: -40mm, r: radius_a)
repeat 12 as i {
  other := Pad(x: i * 30mm, r: 2mm)
}
";

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, the 13 rounded pads of #1126")]
fn one_radius_rebuilds_only_its_pad() {
    let m = Model::new("rounded-pads", PADS);
    let (before, _, _) = m.build(&[], 0, 13);
    fs::remove_file(m.0.join("out.step")).unwrap();
    let (repeat, log, _) = m.build(&[], 13, 0);
    assert!(log.contains("elaboration reused"), "{log}");
    assert!(before == repeat);
    m.write("model.sv", &PADS.replace("radius_a := 1mm", "radius_a := 1.5mm"));
    let (edited, log) = m.compare(&[], 12, 1);
    assert!(log.contains("rebuilding solid first.body"), "{log}");
    assert!(log.contains("480 round regions"), "{log}");
    assert!(edited != before);
    m.write("model.sv", &PADS.replace("to: 8mm", "to: 9mm"));
    m.compare(&[], 0, 13);
}

#[test]
fn an_import_and_a_rebound_value_are_inputs_and_a_bad_edit_is_reported() {
    // Vary the extrusion here so the import and error cases run in the fast tier.
    let (blank, _) = PADS.split_once("  round(r: r)").unwrap();
    let pad = format!("{blank}}}\n").replace("to: 8mm", "to: r");
    let m = Model::new("imports", "unit mm\nuse pads (Pad)\nr := 1mm\n\
        first := Pad(x: -40mm, r: r)\nother := Pad(x: 30mm, r: 2mm)\n");
    m.write("pads.sv", &pad);
    let (before, _, _) = m.build(&[], 0, 2);
    let (repeat, log, _) = m.build(&[], 2, 0);
    assert!(before == repeat && log.contains("elaboration reused"), "{log}");
    let (edited, log) = m.compare(&["--set", "r=1.5mm", "--json"], 1, 1);
    assert!(edited != before && log.contains("reused solid other.body"), "{log}");
    m.write("pads.sv", &pad.replace("to: r", "to: r + 2mm"));
    let (shared, _) = m.compare(&["--set", "r=1.5mm"], 0, 2);
    assert!(shared != edited);
    m.write("pads.sv", &pad.replace("to: r", "to: missing"));
    let bad = m.run(&["--json"]);
    let clean = m.run(&["--json", "--clean"]);
    assert_eq!(bad.status.code(), Some(1));
    assert_eq!(bad.status, clean.status);
    assert_eq!(bad.stdout, clean.stdout);
    assert!(fs::read(m.0.join("out.step")).unwrap() == shared);
}

/// The second use moves and changes name without changing what the first one builds.
#[test]
fn a_placement_and_its_name_are_written_anew() {
    let (pad, _) = PADS.split_once("  round(r: r)").unwrap();
    let src = format!("{pad}}}
in (f := frame) {{ one := Pad(x: 0mm, r: 1mm) }}
fix(origin == (10, 20, 30)) f
in (g := frame) {{ two := Pad(x: 0mm, r: 1mm) }}
fix(origin == (-40, 5, 12)) g
");
    let m = Model::new("placement", &src);
    let (before, _, _) = m.build(&[], 0, 1);
    // A different kernel plan has its own session. A runtime directory that cannot
    // contain a socket (a regular file here) falls back to compiling in the caller.
    for (key, value) in [("SOLVENT_PLAN", "plain"), ("XDG_RUNTIME_DIR", "model.sv")] {
        let out = m.command().env(key, value).output().unwrap();
        let log = String::from_utf8(out.stderr).unwrap();
        assert!(out.status.success() && log.contains("assembly solids: 0 reused, 1 rebuilt"), "{log}");
    }
    m.write("model.sv", &src.replace("-40, 5, 12", "-30, 5, 12").replace("two", "moved"));
    let (after, _) = m.compare(&[], 1, 0);
    assert!(before != after);
    let text = String::from_utf8(after).unwrap();
    assert!(text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE('moved.body','moved.body'"));
}

#[test]
fn portable_objects_and_exact_parts_survive_the_compiler_process() {
    let (blank, _) = PADS.split_once("  round(r: r)").unwrap();
    let pad = format!("{blank}}}\n").replace("to: 8mm", "to: r");
    let m = Model::new("objects", "unit mm\nuse pads (Pad)\nr := 1mm\n\
        first := Pad(x: -40mm, r: r)\nother := Pad(x: 30mm, r: 2mm)\n");
    m.write("pads.sv", &pad);
    let dir = ["--cache-dir", "cache"];
    let (before, _, _) = m.build(&["--cache-dir", "cache", "--compile", "model.svo"], 0, 2);
    let (warm, log) = m.compare(&dir, 2, 0);
    assert!(before == warm && log.contains("reused settled solution"), "{log}");
    let object = ["--compiled", "model.svo"];
    let (explicit, log) = m.compare(&object, 0, 2);
    assert!(before == explicit && log.contains("loaded compiled model"), "{log}");
    let (edited, log) = m.compare(&["--cache-dir", "cache", "--set", "r=3mm", "--json"], 1, 1);
    assert!(edited != before && !log.contains("loaded compiled model"), "{log}");
    let mut bytes = fs::read(m.0.join("model.svo")).unwrap();
    *bytes.last_mut().unwrap() ^= 1;
    fs::write(m.0.join("broken.svo"), bytes).unwrap();
    let (fallback, log) = m.compare(&["--compiled", "broken.svo"], 0, 2);
    assert!(before == fallback && !log.contains("loaded compiled model"), "{log}");
    m.write("pads.sv", &pad.replace("to: r", "to: r + 2mm"));
    let (changed, log) = m.compare(&object, 0, 2);
    assert!(changed != before && !log.contains("loaded compiled model"), "{log}");
}
