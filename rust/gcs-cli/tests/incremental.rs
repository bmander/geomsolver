//! #1126: separate batch invocations, exact outputs and work counts (no clock assertions).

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
        c.current_dir(&self.0).env_remove("SOLVENT_PLAN").env_remove("SOLVENT_TRIM_EVERY")
            .env("XDG_CACHE_HOME", &self.0).env("LOCALAPPDATA", &self.0)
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
    assert!(log.contains("reused solid other[11].body"), "{log}");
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
    // A nonstandard kernel plan bypasses the ordinary artifacts altogether.
    let out = m.command().env("SOLVENT_PLAN", "plain").output().unwrap();
    let log = String::from_utf8(out.stderr).unwrap();
    assert!(out.status.success() && log.contains("assembly solids: 0 reused, 1 rebuilt"), "{log}");
    // An empty artifact directory forces a cold build, even in the same directory.
    m.build(&["--cache-dir", "empty"], 0, 1);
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
    assert!(!log.contains("reused settled solution"), "{log}");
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

#[test]
fn compile_link_solve_and_export_without_the_original_files() {
    let (blank, _) = PADS.split_once("  round(r: r)").unwrap();
    let pad = format!("{blank}}}\n").replace("to: 8mm", "to: r");
    let model = "unit mm\nuse pads (Pad)\nr := 1mm\nfirst := Pad(x: -40mm, r: r)\nother := Pad(x: 30mm, r: 2mm)\n";
    let m = Model::new("batch", model);
    let preview = "preview {\nother := Pad(x: 30mm, r: 2mm)\n}\n";
    m.write("pads.sv", &(pad + preview));
    let (clean, _, _) = m.build(&["--clean"], 0, 2);
    let run = |args: &[&str]| {
        let out = Command::new(env!("CARGO_BIN_EXE_solventc")).current_dir(&m.0)
            .env_remove("SOLVENT_PLAN").env_remove("SOLVENT_TRIM_EVERY")
            .args(args).arg("--progress").output().unwrap();
        let log = String::from_utf8(out.stderr).unwrap();
        assert!(out.status.success(), "{args:?}: {log}\n{}", String::from_utf8_lossy(&out.stdout));
        log
    };
    run(&["compile", "pads.sv", "-o", "pads.svo"]);
    fs::remove_file(m.0.join("pads.sv")).unwrap();
    let module = "pads=pads.svo";
    let log = run(&["compile", "model.sv", "--module", module, "-o", "model.svo"]);
    assert!(log.contains("linked compiled module pads"), "{log}");
    assert!(!log.contains("solved model.sv"), "{log}");
    fs::remove_file(m.0.join("model.sv")).unwrap();
    let log = run(&["solve", "model.svo", "--module", module, "-o", "model.svs"]);
    assert!(log.contains("loaded compiled model"), "{log}");
    for (name, tag) in [("model.svo", b"SVO"), ("model.svs", b"SVS")] {
        assert!(fs::read(m.0.join(name)).unwrap().starts_with(tag));
    }
    fs::remove_file(m.0.join("model.svo")).unwrap();
    let log = run(&["build", "model.svs", "--module", module, "--cache-dir", "fresh",
                    "--step-assembly", "out.step"]);
    assert!(log.contains("reused settled solution"), "{log}");
    assert!(log.contains("assembly solids: 2 reused, 0 rebuilt"), "{log}");
    assert!(fs::read(m.0.join("out.step")).unwrap() == clean);

    let log = run(&["build", "model.svs", "--module", module, "--set", "r=3mm",
                    "--cache-dir", "rebound", "--step-assembly", "out.step"]);
    assert!(!log.contains("reused settled solution"), "{log}");
    assert!(log.contains("assembly solids: 1 reused, 1 rebuilt"), "{log}");
    let rebound = fs::read(m.0.join("out.step")).unwrap();

    // A solved library can contribute exact geometry from its preview, but
    // a different parameter binding in the parent must still build anew.
    run(&["solve", "pads.svo", "-o", "pads.svs"]);
    m.write("model.sv", model);
    let log = run(&["build", "model.sv", "--module", "pads=pads.svs", "--set", "r=3mm",
                    "--cache-dir", "different", "--step-assembly", "out.step"]);
    assert!(log.contains("linked compiled module pads"), "{log}");
    assert!(log.contains("assembly solids: 1 reused, 1 rebuilt"), "{log}");
    let edited = fs::read(m.0.join("out.step")).unwrap();
    run(&["build", "model.sv", "--module", module, "--set", "r=3mm",
          "--clean", "--step-assembly", "out.step"]);
    assert!(edited == rebound && edited != clean);
    assert!(fs::read(m.0.join("out.step")).unwrap() == edited);
}

#[test]
fn an_invalid_object_input_fails_and_an_unsolved_model_writes_no_solution() {
    let m = Model::new("unsolved", include_str!("../../examples/impossible_triangle.sv"));
    let run = |args: &[&str]| Command::new(env!("CARGO_BIN_EXE_solventc")).current_dir(&m.0)
        .args(args).output().unwrap();
    assert!(run(&["compile", "model.sv", "-o", "model.svo"]).status.success());
    assert!(!run(&["solve", "model.svo", "-o", "model.svs"]).status.success());
    assert!(!m.0.join("model.svs").exists());
    m.write("model.svo", "damaged");
    assert!(!run(&["solve", "model.svo", "-o", "model.svs"]).status.success());
    assert!(!m.0.join("model.svs").exists());
}

/// #1980: a part seated away from the origin, one edge of it rounded.
const SEATED: &str = "\
unit mm
use std
use std.solids
use std.rounds (round)
use std.place (seats)
component Part() {
  in std.top {
    plan := step(u: 40mm) (a := line) -> step(v: 30mm) (b := line) -> step(u: 0mm) (c := line) ->
      step(v: 0mm) (d := line) -> close
  }
  body := solid(std.solids.Prism(face(plan), from: 0mm, to: 20mm))
  body.a round(r: 4mm) body.b
}
at := fix((8mm, 726mm, -24mm)) point
part := Part()
part seats(turn: 0deg, up: std.y, east: std.x) at
";

/// #1980: a limb whose knuckle's own round is rounded against the arm.
const LIMB: &str = "\
unit mm
use std
use std.solids
use std.solids (union)
use std.rounds (round)
use std.place (seats)
component Limb() {
  in std.front {
    sec := step(u: 69.5mm, v: 5mm) (under := line) -> step(u: 70mm, v: 20mm) (lower := line) ->
      step(u: 69.5mm, v: 38mm) (upper := line) -> step(u: 20mm) (over := line) -> step(v: 5mm) (inside := line) -> close
  }
  in std.top { plan := step(u: 19mm, v: -146mm) (side0 := line) -> step(u: 49mm) (tip := line) -> step(u: 48.34mm, v: -40mm) (side1 := line) -> step(u: 3mm) (root := line) -> close }
  in std.side { run := step(u: -80.7784mm, v: 5.5mm) (in0 := line) -> step(u: -140.1111mm, v: -34.6931mm) (in1 := line) -> step(u: -151.8889mm, v: -17.3069mm) (end := line) -> step(u: -87.2216mm, v: 26.5mm) (out1 := line) -> step(u: -30mm) (out0 := line) -> step(v: 5.5mm) (back := line) -> close }
  ring := solid(std.solids.Revolution(face(sec), about: std.z))
  up := solid(std.solids.Prism(face(plan), from: -60mm, to: 40mm))
  across := solid(std.solids.Prism(face(run), from: -100mm, to: 100mm))
  inner := across.in0 round(r: 25mm) across.in1
  arm := solid({ q | q in up; q in across })
  raw := solid(ring)
  arm union raw
  body := solid(raw)
  body.raw.arm.across.in0 round(r: 4mm) body.raw.arm.up
  body.raw.arm.across.inner round(r: 4mm) body.raw.arm.up
}
at := fix((8mm, 726mm, -24mm)) point
limb := Limb()
limb seats(turn: 0deg, up: std.y, east: std.x) at
";

/// What each of three runs over one cache comes to is what a clean one does, and what one of the
/// editable model read back does: the STEP file but for its name's line, the report and the exit.
/// Whether a file was written.
fn exported_again(tag: &str, src: &str) -> bool {
    let m = Model::new(tag, src);
    let export = |args: &[&str]| {
        let out = m.run(args);
        let step = fs::read_to_string(m.0.join("out.step")).ok().map(|s| {
            fs::remove_file(m.0.join("out.step")).unwrap();
            s.lines().filter(|l| !l.contains("FILE_NAME")).map(String::from).collect::<Vec<_>>()
        });
        assert_eq!(out.status.success(), step.is_some(), "{tag} {args:?}");
        // what is refused is said on stderr, among the progress of the run
        let log = String::from_utf8(out.stderr).unwrap();
        let refused = log.lines().filter(|l| l.contains("not built yet")).map(String::from).collect::<Vec<_>>();
        ((out.status.code(), step, String::from_utf8(out.stdout).unwrap(), refused), log)
    };
    let (first, _) = export(&[]);
    for run in ["second", "third"] {
        let (again, log) = export(&[]);
        assert!(log.contains("reused settled solution"), "{tag}: {log}");
        assert!(again == first, "{tag}: the {run} run came to something else: {log}");
    }
    let (clean, _) = export(&["--clean", "--compile", "model.svo"]);
    assert!(clean == first, "{tag}: a clean run came to something else");
    // the editable model alone: its drawing solved, every body built again
    let (read, log) = export(&["--compiled", "model.svo"]);
    assert!(log.contains("loaded compiled model"), "{tag}: {log}");
    assert!(read == first, "{tag}: the model read back came to something else: {log}");
    first.1.is_some()
}

/// **A model read back exports the file its first run did** (#1980): the elaboration's solids,
/// which no object file carries, were built a rounding away from where the drawing solves.
#[test]
fn a_seated_rounded_part_is_one_file_on_every_run() { assert!(exported_again("seated", SEATED)); }

/// This one's first run built a round of pieces read at two poses a rounding apart, and its second,
/// of pieces read at one, refused it: two rounds tangent along their join, unioned where they are
/// glued now.  It is built, and is one file on every run.
#[test]
fn a_round_along_a_round_is_one_answer_on_every_run() { assert!(exported_again("limb", LIMB)); }
