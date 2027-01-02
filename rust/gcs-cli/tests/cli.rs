//! `solventc` end to end: what a document's exit code says, and what the report reads like.
//!
//! The binary is the point of the tests — a `Diag` carrying a code and a span has existed since
//! the app's banner, and this is the first consumer of it that a CI job can run.

use std::path::PathBuf;
use std::process::{Command, Output};

fn examples() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../examples")
}

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_solventc")).args(args).output().expect("solventc runs")
}

fn doc(name: &str) -> String {
    examples().join(name).to_string_lossy().into_owned()
}

#[test]
fn version_is_said_and_succeeds() {
    let output = run(&["--version"]);
    assert_eq!(output.status.code(),Some(0));
    assert!(String::from_utf8_lossy(&output.stdout).starts_with("solventc "));
}

/// A command line that cannot be read says what is wrong first, then the synopsis and where the
/// options are — not every option, which would push the one line that matters off the screen —
/// and exits 64, apart from what a document is.
#[test]
fn a_wrong_command_line_says_why_and_points_at_help() {
    for (args,why) in [(&[][..],"no document given"),(&["--bogus","x.sv"][..],"unknown option `--bogus`"),
        (&["--glb","x.glb","x.sv"][..],"unknown option `--glb`"),(&["x.sv","--where"][..],"--where needs a name")] {
        let output = run(args);
        assert_eq!(output.status.code(),Some(64),"{args:?}");
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(stderr.starts_with(&format!("solventc: {why}\n")),"{args:?}: {stderr}");
        assert!(stderr.contains("usage: solventc [OPTIONS] FILE...") && stderr.contains("solventc --help"),"{stderr}");
        assert!(!stderr.contains("--measure-samples"),"the whole of the help is not repeated: {stderr}");
        assert!(output.stdout.is_empty());
    }
}

/// `--help` is the whole of it: every option the parser reads, examples, the exit codes and where
/// the language is written down.
#[test]
fn help_lists_every_option_examples_and_the_primer() {
    let output = run(&["--help"]);
    assert_eq!(output.status.code(),Some(0));
    let help = String::from_utf8_lossy(&output.stdout);
    let source = include_str!("../src/main.rs");
    let parser = &source[source.find("fn main()").unwrap()..];
    let mut read = 0;
    for option in parser.split('"').skip(1).step_by(2)
        .filter(|s| s.starts_with('-') && s.len() > 1 && !s.contains(char::is_whitespace)) {
        assert!(help.contains(&format!(" {option} ")) || help.contains(&format!(" {option},")),
            "{option} is read but not in --help");
        read += 1;
    }
    assert!(read > 20,"the parser's options were found ({read})");
    assert!(help.contains("Examples:") && help.contains("solvent-primer.md") && help.contains("64 the command line"));
    assert!(help.lines().all(|l| l.chars().count() <= 100),"--help fits 100 columns");
}

#[test]
fn unknown_stl_backend_is_refused() {
    let output = run(&["--stl-backend","unknown"]);
    assert_eq!(output.status.code(),Some(64));
    assert!(String::from_utf8_lossy(&output.stderr).contains("occt, mesh or refine"));
}

#[test]
fn a_continuous_boundary_exports_through_the_field_mesh() {
    let dir = std::env::temp_dir().join(format!("solventc-sweep-mesh-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let output = dir.join("swept.stl");
    // the ball slid along the spindle, not turned about it: a turned ball is its tube, built
    // exactly (#238, `solid::canal`), and a slid one is still the field's
    let source = dir.join("slid.sv");
    let turned = include_str!("../../examples/solid_generating_sweep.sv");
    let (turn,slide) = ("generating turns(1) spindle","generating slides(6mm) spindle");
    assert!(turned.contains(turn),"the sweep's turn moved");
    let slid = turned.replace("use std.motion (turns)","use std.motion (slides)").replace(turn,slide);
    std::fs::write(&source,slid).unwrap();
    let result = run(&[source.to_str().unwrap(),"--stl",output.to_str().unwrap(),
        "--solid","removal.body","--stl-backend","mesh","--no-diagnose"]);
    assert_eq!(result.status.code(),Some(0),"{}",String::from_utf8_lossy(&result.stderr));
    let bytes = std::fs::read(&output).unwrap();
    gcs_core::mesh::stl_shells(&bytes).unwrap();
    std::fs::remove_dir_all(dir).unwrap();
}

/// A cone turned 400° about a line beside it, square to its axis: past where it began.
const SWUNG_CONE: &str = "unit mm
use std
use std.solids
in std.top {
  o := point
  fix((0mm, 0mm)) o
  a := point
  b := point
  c := point
  fix((12mm, 0mm)) a
  fix((2mm, 30mm)) b
  fix((0mm, 30mm)) c
  ax := line(o, c)
  la := line(o, a)
  lb := line(a, b)
  lc := line(b, c)
  tr := face(la, lb, lc, ax)
}
tool := solid(std.solids.Revolution(tr, ax))
param turned: Angle over (0deg, 400deg)
in std.front {
  sc := point hint((60mm, 0mm))
  fix((60mm, 0mm)) sc
  scc := point hint((60mm, 5mm))
  fix((60mm, 5mm)) scc
  axle := line(sc, scc)
}
swung := solid({ p | some turned: p in tool at(under: axle) turned })
";

/// A body no exact construction builds (#904 A15): the default `--stl` refuses it, writing
/// nothing, and says beside the refusal, in the core's words, that `--stl-backend mesh` writes it
/// from its material field; that writes it, and says against the file that it is not built.
#[test]
fn a_body_refused_exactly_names_what_writes_its_field() {
    let dir = std::env::temp_dir().join(format!("solventc-field-read-{}",std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let output = dir.join("swung.stl");
    // (a cone turned past where it began, which the kernel does not sweep yet: once it does, any
    // other sweep it refuses stands here)
    let source = dir.join("swung.sv");
    std::fs::write(&source,SWUNG_CONE).unwrap();
    let source = source.to_str().unwrap();
    let refused = run(&[source,"--stl",output.to_str().unwrap(),"--no-diagnose"]);
    let stderr = String::from_utf8_lossy(&refused.stderr);
    assert_eq!(refused.status.code(),Some(1),"{stderr}");
    assert!(stderr.contains("error[E080]: `swung`: "),"{stderr}");
    assert!(stderr.contains("solventc: `swung` is read by its material field, and `--stl-backend mesh` writes that \
        reading instead"),"{stderr}");
    assert!(!output.exists());
    let wrote = run(&[source,"--stl",output.to_str().unwrap(),"--stl-backend","mesh",
        "--no-diagnose"]);
    let stderr = String::from_utf8_lossy(&wrote.stderr);
    assert_eq!(wrote.status.code(),Some(0),"{stderr}");
    assert!(stderr.contains("`swung` is drawn from its material field, not built"),"{stderr}");
    gcs_core::mesh::stl_shells(&std::fs::read(&output).unwrap()).unwrap();
    std::fs::remove_dir_all(dir).unwrap();
}

/// `--stl-backend refine` writes a body with swept cuts in any build (#904 A15): the swept
/// torus's part, its features read off its blank by the core's own kernel, its mesh refined in
/// the field and held to it.
#[test]
fn a_refined_mesh_is_written_without_occt() {
    let dir = std::env::temp_dir().join(format!("solventc-refine-{}",std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let output = dir.join("part.stl");
    let result = Command::new(env!("CARGO_BIN_EXE_solventc"))
        .args([doc("swept_torus.sv").as_str(),"--stl",output.to_str().unwrap(),"--stl-backend","refine","--no-diagnose"])
        .env_remove("SOLVENT_FEATURES").env_remove("SOLVENT_KERNEL")
        .output().expect("solventc runs");
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(0),"{stderr}");
    // its bottom rim and the cut's contour round its side, the top taken by the sweep
    assert!(stderr.contains("refine: 2 feature curves"),"{stderr}");
    assert!(stderr.contains(", 0 disagree"),"{stderr}");
    gcs_core::mesh::stl_shells(&std::fs::read(&output).unwrap()).unwrap();
    std::fs::remove_dir_all(dir).unwrap();
}

/// `--stl-backend refine` meshes a plate with an arc for an edge: an edge of it was read as ending
/// short of its corner, beside the others' ends there, and its feature curves could not be protected.
#[test]
fn a_plate_with_an_arc_for_an_edge_is_refined() {
    let dir = std::env::temp_dir().join(format!("solventc-refine-arc-{}",std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let (document,output) = (dir.join("plate.sv"),dir.join("plate.stl"));
    std::fs::write(&document,"unit mm\nuse std\nuse std.solids\nin std.front {\n  o := point\n  fix((0mm, 0mm)) o\n  \
        e := point\n  fix((60.6mm, 38.9mm)) e\n  far := point\n  fix((80mm, -30mm)) far\n  low := point\n  \
        fix((0mm, -30mm)) low\n  c := point hint((0, 66))\n  k := arc(c, o, e)\n  radius(66mm) k\n  base1 := line(e, far)\n  \
        base2 := line(far, low)\n  base3 := line(low, o)\n  sec := face(k, base1, base2, base3)\n}\n\
        wall := solid(std.solids.Prism(sec, from: 0mm, to: 5mm))\n").unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_solventc"))
        .args([document.to_str().unwrap(),"--clean","--stl",output.to_str().unwrap(),"--stl-backend","refine","--no-diagnose"])
        .env_remove("SOLVENT_FEATURES").env_remove("SOLVENT_KERNEL")
        .output().expect("solventc runs");
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(0),"{stderr}");
    assert!(stderr.contains("refine: 12 feature curves") && stderr.contains(", 0 disagree"),"{stderr}");
    gcs_core::mesh::stl_shells(&std::fs::read(&output).unwrap()).unwrap();
    std::fs::remove_dir_all(dir).unwrap();
}

/// A body whose sweep is outside the generating class is refused before any construction,
/// with the row it fails and a point, and an earlier output is left as it was: the gear pair
/// 30 mm off the bevel on a symmetric rack, whose pinion touches the blank twice.
#[test]
fn a_sweep_outside_the_generating_class_is_refused_with_its_row() {
    let dir = std::env::temp_dir().join(format!("solventc-class-refusal-{}",std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let document = fixtures::gear::copy_design(&dir,30.,0.,35.);
    let output = dir.join("pinion.stl");
    std::fs::write(&output,"old STL").unwrap();
    let result = run(&[document.to_str().unwrap(),"--stl",output.to_str().unwrap(),
        "--solid","pair.pinion.body","--no-diagnose"]);
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(1),"{stderr}");
    assert!(stderr.contains("outside the generating-sweep class (E2"),"{stderr}");
    assert_eq!(std::fs::read_to_string(output).unwrap(),"old STL");
    std::fs::remove_dir_all(dir).unwrap();
}

/// A developable panel's band (#645) exports as STL whatever the kernel — its faceting, exact to
/// its rulings — and its STEP is refused once, in the core's words, with no file written.
#[test]
fn a_developable_band_writes_its_stl_and_refuses_its_step() {
    let dir = std::env::temp_dir().join(format!("solventc-band-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let (stl, step) = (dir.join("transition.stl"), dir.join("transition.step"));
    let source = doc("developable/offset_transition.sv");
    let wrote = run(&[&source, "--solid", "transition", "--stl", stl.to_str().unwrap(),
                      "--no-diagnose"]);
    assert_eq!(wrote.status.code(), Some(0), "{}", String::from_utf8_lossy(&wrote.stderr));
    let bytes = std::fs::read(&stl).unwrap();
    assert!(bytes.len() > 84 && bytes.len() == 84 + 50 * u32::from_le_bytes(
        bytes[80..84].try_into().unwrap()) as usize, "a binary STL");
    let refused = run(&[&source, "--solid", "transition", "--step", step.to_str().unwrap(),
                        "--no-diagnose"]);
    let stderr = String::from_utf8_lossy(&refused.stderr);
    assert_eq!(refused.status.code(), Some(1), "{stderr}");
    assert_eq!(stderr.matches("not yet written to STEP").count(), 1, "{stderr}");
    assert!(!step.exists());
    std::fs::remove_dir_all(dir).unwrap();
}

/// A refined mesh the field-agreement probe refuses is never written: the swept torus meshed
/// so coarsely its facets leave the field, and the earlier output is left as it was — in any
/// build, the blank's features read by the core's own kernel (#904 A15).
#[test]
fn a_refined_mesh_the_field_refuses_leaves_the_old_output() {
    let dir = std::env::temp_dir().join(format!("solventc-refine-refusal-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let output = dir.join("part.stl");
    std::fs::write(&output,"old STL").unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_solventc"))
        .args([doc("swept_torus.sv").as_str(),"--stl",output.to_str().unwrap(),"--stl-backend","refine","--no-diagnose"])
        .env("SOLVENT_REFINE_FACET","3").env("SOLVENT_REFINE_DISTANCE","1")
        .env_remove("SOLVENT_FEATURES").env_remove("SOLVENT_KEEP_REJECTED")
        .output().expect("solventc runs");
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(1),"{stderr}");
    assert!(stderr.contains("disagrees with the material field"),"{stderr}");
    assert_eq!(std::fs::read_to_string(&output).unwrap(),"old STL");
    assert_eq!(std::fs::read_dir(&dir).unwrap().count(),1,"nothing staged is left beside it");
    std::fs::remove_dir_all(dir).unwrap();
}

/// OCCT builds no swept cut (#699 F): asked for one by name, in either format, the export is refused
/// before anything is read of the sweep, saying which kernel builds it, and leaves the file there as it was.
#[test]
fn a_swept_cut_asked_of_occt_is_refused_by_name() {
    let dir = std::env::temp_dir().join(format!("solventc-swept-occt-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    for (flag,file,arguments) in [("--step","part.step",["--kernel","occt"]),("--stl","part.stl",["--stl-backend","occt"])] {
        let out = dir.join(file);
        std::fs::write(&out,"old").unwrap();
        let result = run(&[&doc("swept_torus.sv"),flag,out.to_str().unwrap(),arguments[0],arguments[1],"--no-diagnose"]);
        let stderr = String::from_utf8_lossy(&result.stderr);
        assert_eq!(result.status.code(),Some(1),"{stderr}");
        assert!(stderr.contains("has swept cuts, which only the core's kernel builds: export it with `--kernel rust`"),"{stderr}");
        assert!(!stderr.contains("is in the generating-sweep class"),"{stderr}");
        assert_eq!(std::fs::read_to_string(&out).unwrap(),"old");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// The swept torus held to 0.1 µm (docs/native-hypoid-plan.md): the first sheet
/// (24x24, 0.11 µm from its withheld contacts at best against a 0.05 µm bar) misses, is refined
/// where it misses and fitted again until it holds, and the meter reads both files within the
/// tolerance.
#[cfg(feature="occt")]
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about 16 s: the swept torus exported at 0.1 µm and measured")]
fn a_swept_export_is_refined_into_its_tolerance() {
    let dir = std::env::temp_dir().join(format!("solventc-tolerance-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (stl,step) = (dir.join("part.stl"),dir.join("part.step"));
    let (stl,step) = (stl.to_str().unwrap(),step.to_str().unwrap());
    // (the slow tier verifies its files in full: the kernel reads them back as well)
    let result = run(&[&doc("swept_torus.sv"),"--stl",stl,"--step",step,"--tolerance","0.1um","--verify-step","full","--no-diagnose"]);
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(0),"{stderr}");
    let fits: Vec<&str> = stderr.lines().filter(|l| l.contains("withheld contacts at the blank (bar 0.05 µm)")).collect();
    assert!(fits.len() >= 4,"{stderr}");
    assert!(stderr.contains("each the solid's, and read back by the kernel as"),"{stderr}");
    // Both parametrizations miss at first; the last fitted holds.
    assert!(fits[..2].iter().all(|l| !l.contains("; 0 miss by distance, 0 by normal")),"{stderr}");
    assert!(fits.last().unwrap().contains("; 0 miss by distance, 0 by normal"),"{stderr}");
    assert!(stderr.contains("refining the sheet where it misses") && stderr.contains("fit holds"),"{stderr}");
    assert!(stderr.contains("probed 0.0020 mm off each side") && stderr.contains("0 disagree"),"{stderr}");
    for file in [step,stl] {
        let measured = run(&[&doc("swept_torus.sv"),"--measure",file,"--tolerance","0.1um","--no-diagnose"]);
        let stdout = String::from_utf8_lossy(&measured.stdout);
        assert_eq!(measured.status.code(),Some(0),"{stdout}{}",String::from_utf8_lossy(&measured.stderr));
        assert!(stdout.contains("tolerance 0.100 µm: every exact face within it"),"{stdout}");
    }
    // With none stated the file is held to 10 µm (#699), which the same sheet passes as it is.
    let gross = run(&[&doc("swept_torus.sv"),"--step",step,"--no-diagnose"]);
    let stderr = String::from_utf8_lossy(&gross.stderr);
    assert_eq!(gross.status.code(),Some(0),"{stderr}");
    let fitted: f64 = stderr.split("fitted sheet within ").nth(1).and_then(|r| r.split(' ').next()?.parse().ok()).expect(&stderr);
    assert!(!stderr.contains("refining") && fitted < 1e-4,"{stderr}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// The twist drill (`twist_drill/drill.sv`, issue #64): its flutes ground under a screw, its point,
/// its shank, written by the core's kernel within 10 µm and measured against its exact faces —
/// and, in a build with OCCT, read back by it as a valid solid of the same volume.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about two minutes: the twist drill exported and measured")]
fn the_twist_drill_exports_and_measures_within_its_tolerance() {
    let dir = std::env::temp_dir().join(format!("solventc-drill-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (stl,step) = (dir.join("drill.stl"),dir.join("drill.step"));
    let (stl,step) = (stl.to_str().unwrap(),step.to_str().unwrap());
    let drill = examples().join("twist_drill/drill.sv");
    let drill = drill.to_str().unwrap();
    let result = run(&[drill,"--stl",stl,"--step",step,"--tolerance","0.01mm","--verify-step","full","--no-diagnose"]);
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(0),"{stderr}");
    assert!(stderr.contains("`drill` built from its swept material by this kernel") && stderr.contains("0 disagree"),"{stderr}");
    #[cfg(feature="occt")]
    assert!(stderr.contains("each the solid's, and read back by the kernel as a valid solid of 14 faces"),"{stderr}");
    let files: &[&str] = if cfg!(feature = "occt") { &[stl,step] } else { &[stl] };
    for file in files {
        let measured = run(&[drill,"--measure",file,"--tolerance","0.01mm","--no-diagnose"]);
        let stdout = String::from_utf8_lossy(&measured.stdout);
        assert_eq!(measured.status.code(),Some(0),"{stdout}{}",String::from_utf8_lossy(&measured.stderr));
        assert!(stdout.contains("tolerance 10.000 µm: every exact face within it"),"{stdout}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// The Wankel engine (`wankel/wankel.sv`, issue #65): its rotor admitted to the planar generating
/// class and built as its blank within the bore's inner envelope, its housing a disc less the bore,
/// both written by the core's kernel within 10 µm, the rotor's mesh held to its material field, and
/// each measured against its exact faces (the rotor's by the envelope through its slab).
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about half a minute: the Wankel's rotor and housing exported and measured")]
fn the_wankel_rotor_and_housing_export_and_measure_within_their_tolerance() {
    let dir = std::env::temp_dir().join(format!("solventc-wankel-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let engine = examples().join("wankel/wankel.sv");
    let engine = engine.to_str().unwrap();
    for part in ["rotor","housing"] {
        let (stl,step) = (dir.join(format!("{part}.stl")),dir.join(format!("{part}.step")));
        let (stl,step) = (stl.to_str().unwrap(),step.to_str().unwrap());
        let result = run(&[engine,"--solid",part,"--stl",stl,"--step",step,"--tolerance","0.01mm","--no-diagnose"]);
        let stderr = String::from_utf8_lossy(&result.stderr);
        assert_eq!(result.status.code(),Some(0),"{stderr}");
        if part == "rotor" {
            assert!(stderr.contains("`swept` is in the planar generating class") && stderr.contains("0 disagree"),"{stderr}");
        }
        let measured = run(&[engine,"--solid",part,"--measure",stl,"--tolerance","0.01mm","--no-diagnose"]);
        let stdout = String::from_utf8_lossy(&measured.stdout);
        assert_eq!(measured.status.code(),Some(0),"{stdout}{}",String::from_utf8_lossy(&measured.stderr));
        assert!(stdout.contains("tolerance 10.000 µm: every exact face within it"),"{stdout}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// The rounds series (`rounds/`, #194): each round and chamfer the lowering table builds is written
/// by the Rust kernel as STEP and STL within 10 µm and measured so against its exact faces —
/// `boss.sv`'s ring, `pocket.sv`'s filled corners, the block's mitred rims, the round written by
/// hand, `blank.sv`'s rounds on an offset cone built in its meridian (#207), `slot.sv`'s rounds round
/// tangent chains, `pad.sv`'s, `rail.sv`'s beside its rod, `knob.sv`'s rings and the balls rolled
/// along traced runs of `tee.sv`, `bore.sv` and both of `runout.sv`'s solids, and `twin.sv`'s seams
/// between two cylinders, `post.sv`'s runs cut off by a cylinder and `dshaft.sv` rounded all over,
/// its corners each a ball's cell with a patch of a cylinder (#218); `groove.sv`'s runs mitred
/// against rings on one cylinder, `bores.sv`'s corners over a plane and two cylinders,
/// `frustum.sv`'s rolled generators glued to its corners, `crotch.sv`'s flat along a traced
/// saddle, `bullnose.sv`'s root rolled across a tangent seam onto a ring's stretch and `spill.sv`'s
/// chamfer spilled onto the plate's rim round, a ring glued to the flat beyond the seam, and
/// `ledge.sv`'s along a straight edge, a prism of a line and a conic (#422), and `hub.sv`'s sides
/// alone filled into its post, picked by the faces along the post's axis (#763), and `bracket.sv`'s
/// runs a slot cuts apart, each ending on the slot's sides (#881).
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about a minute: the rounds exported and measured")]
fn the_rounds_export_and_measure_within_their_tolerance() {
    let dir = std::env::temp_dir().join(format!("solventc-rounds-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let files = ["block","by_hand","pocket","boss","blank","slot","pad","rail","knob","tee","bore","twin","post","dshaft","hub"].map(|f| (f,None));
    let more = [("runout",Some("lug")),("runout",Some("vent")),("groove",Some("part")),("bores",Some("slab")),
        ("frustum",Some("half")),("crotch",Some("tee")),("bullnose",Some("part")),("spill",Some("boss")),
        ("ledge",Some("part")),("bracket",Some("bracket.body"))];
    for (file,solid) in files.into_iter().chain(more) {
        let name = solid.unwrap_or(file);
        let source = doc(&format!("rounds/{file}.sv"));
        let (stl,step) = (dir.join(format!("{name}.stl")),dir.join(format!("{name}.step")));
        let (stl,step) = (stl.to_str().unwrap(),step.to_str().unwrap());
        let which: Vec<&str> = solid.iter().flat_map(|s| ["--solid",*s]).collect();
        // one run writes both and measures what it wrote
        let measured = run(&[&[source.as_str(),"--stl",stl,"--step",step,"--measure",stl,"--tolerance","0.01mm","--no-diagnose"],
            &which[..]].concat());
        let stdout = String::from_utf8_lossy(&measured.stdout);
        assert_eq!(measured.status.code(),Some(0),"{name}: {stdout}{}",String::from_utf8_lossy(&measured.stderr));
        assert!(stdout.contains("tolerance 10.000 µm: every exact face within it"),"{name}: {stdout}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// The shells series (`shells/`): each body `std.rounds`' `shell` builds exactly by the kernel's
/// offsets — a prism's, arcs and a whole circle among it, a cut in it, a body with bosses, a turned
/// one, what lies past a wall's edge — is written by the Rust kernel as STEP and STL within 10 µm and
/// measured so against its exact faces.
#[test]
fn the_shells_export_and_measure_within_their_tolerance() {
    let dir = std::env::temp_dir().join(format!("solventc-shells-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let bodies = [("tray","tray"),("float","float"),("drawer","drawer"),("enclosure","case"),("cup","cup"),
        ("can","can"),("step","step"),("polygons","box"),("polygons","wedge"),("hopper","hopper"),
        ("hopper","flared"),("pocketed","tray"),("pocketed","plate"),("plinth","plinth"),("chimney","plinth"),
        ("bosses","plate"),("openings","plinth"),("openings","step"),("openings","tray")];
    for (file,name) in bodies {
        let source = doc(&format!("shells/{file}.sv"));
        let (stl,step) = (dir.join(format!("{file}-{name}.stl")),dir.join(format!("{file}-{name}.step")));
        let (stl,step) = (stl.to_str().unwrap(),step.to_str().unwrap());
        let measured = run(&[source.as_str(),"--solid",name,"--stl",stl,"--step",step,"--measure",stl,
            "--tolerance","0.01mm","--no-diagnose"]);
        let stdout = String::from_utf8_lossy(&measured.stdout);
        assert_eq!(measured.status.code(),Some(0),"{file} {name}: {stdout}{}",String::from_utf8_lossy(&measured.stderr));
        assert!(stdout.contains("tolerance 10.000 µm: every exact face within it"),"{file} {name}: {stdout}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn a_tolerance_is_a_positive_length_for_a_native_export() {
    let output = run(&[&doc("swept_torus.sv"),"--tolerance","3furlongs","--step","x.step"]);
    assert_eq!(output.status.code(),Some(64));
    assert!(String::from_utf8_lossy(&output.stderr).contains("`furlongs` is not a length unit"));
    let output = run(&[&doc("swept_torus.sv"),"--tolerance","0mm","--step","x.step"]);
    assert_eq!(output.status.code(),Some(64));
    assert!(String::from_utf8_lossy(&output.stderr).contains("a tolerance is a positive length"));
    // It holds an export or a measurement to it, and means nothing to a document only checked.
    let output = run(&[&doc("swept_torus.sv"),"--tolerance","--no-diagnose"]);
    assert_eq!(output.status.code(),Some(64));
    assert!(String::from_utf8_lossy(&output.stderr).contains("--tolerance holds a native export"));
}

/// One member of the configured hypoid pair exported natively for fabrication, STEP and STL at
/// 10 µm, the field gate passed, and both files measured within 10 µm on every exact face.
#[cfg(feature="occt")]
fn fabricated(member: &str) {
    let dir = std::env::temp_dir().join(format!("solventc-native-{member}-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (stl,step) = (dir.join(format!("{member}.stl")),dir.join(format!("{member}.step")));
    let (stl,step) = (stl.to_str().unwrap(),step.to_str().unwrap());
    let body = format!("pair.{member}.body");
    let result = run(&[&doc("spiral_bevel/hypoid.sv"),"--solid",&body,"--stl",stl,"--step",step,"--tolerance","0.01mm",
        "--verify-step","full","--no-diagnose"]);
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(0),"{stderr}");
    assert!(stderr.contains("each the solid's, and read back by the kernel as"),"{stderr}");
    assert!(stderr.contains("probed 0.0200 mm off each side") && stderr.contains("0 disagree"),"{stderr}");
    gcs_core::mesh::stl_shells(&std::fs::read(stl).unwrap()).unwrap();
    for file in [step,stl] {
        let measured = run(&[&doc("spiral_bevel/hypoid.sv"),"--solid",&body,"--measure",file,"--tolerance","0.01mm","--no-diagnose"]);
        let stdout = String::from_utf8_lossy(&measured.stdout);
        assert_eq!(measured.status.code(),Some(0),"{stdout}{}",String::from_utf8_lossy(&measured.stderr));
        assert!(stdout.contains("tolerance 10.000 µm: every exact face within it"),"{stdout}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// The configured hypoid gear exports natively, STEP and STL, through the swept construction
/// and its field-agreement gate, held to 10 µm. It was refused at the fit until the sheet's rows
/// stopped before a margin column's leap into a far corner's fan (docs/native-hypoid-plan.md).
#[cfg(feature="occt")]
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about six minutes: the configured gear exported at 10 µm and measured")]
fn the_configured_gear_exports_natively() { fabricated("gear"); }

/// The configured hypoid pinion at 10 µm: its fillets were 11.6 and 16.9 µm off at the gross bars
/// (docs/native-hypoid-plan.md) and are refined into the tolerance.
#[cfg(feature="occt")]
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, about five minutes: the configured pinion exported at 10 µm and measured")]
fn the_configured_pinion_exports_natively_within_its_tolerance() { fabricated("pinion"); }

#[cfg(not(feature="occt"))]
#[test]
fn explicit_native_stl_never_falls_back_when_occt_is_unavailable() {
    let dir = std::env::temp_dir().join(format!("solventc-no-occt-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let model = dir.join("model.sv");
    let output = dir.join("model.stl");
    std::fs::write(&model,"\
unit mm
use std
use std.solids (cut, common)
in std.front {
o := point
fix((0, 0)) o
c := circle(center: o)
radius(2) c
}
body := solid(std.solids.Prism(face(c), from: -3, to: 0))
").unwrap();
    std::fs::write(&output,"old STL").unwrap();
    let result = run(&[model.to_str().unwrap(),"--stl",output.to_str().unwrap(),
        "--stl-backend","occt","--no-diagnose"]);
    assert_eq!(result.status.code(),Some(1));
    assert!(String::from_utf8_lossy(&result.stderr).contains("requires native OCCT support"));
    assert_eq!(std::fs::read_to_string(output).unwrap(),"old STL");
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn component_previews_resolve_project_imports_for_models_and_drawings() {
    let dir = std::env::temp_dir().join(format!("solventc-preview-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("parts")).unwrap();
    std::fs::write(dir.join("parts/dims.sv"), "width := 20mm\n").unwrap();
    let part = dir.join("parts/bar.sv");
    std::fs::write(&part, "use parts.dims\ncomponent Bar(w: Length) {\n\
        a := point\nfix(x == 0, y == 0, z == 0) a\nb := point\nfix(x == w, y == 0, z == 0) b\n\
        border := line(a, b)\n}\npreview {\nunit mm\ndemo := Bar(w: parts.dims.width)\n}\n").unwrap();
    let args = [part.to_str().unwrap(), "--json", "--where", "demo.b.x"];
    let result = run(&args);
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stdout));
    assert!(String::from_utf8_lossy(&result.stdout).contains("\"demo.b.x\": 20"));

    let sheet = dir.join("bar.svd");
    let output = dir.join("bar.svg");
    std::fs::write(&sheet, "model m from \"parts/bar.sv\"\n\
        sheet part { sketch v(m) at (30,40) measure distance(m.demo.a,m.demo.b) in v }").unwrap();
    let result = run(&[sheet.to_str().unwrap(), "--output", output.to_str().unwrap()]);
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));
    assert!(std::fs::read_to_string(output).unwrap().contains(">20</text>"));

    // A nearer project definition wins over the ancestor's copy.
    std::fs::create_dir_all(dir.join("parts/parts")).unwrap();
    std::fs::write(dir.join("parts/parts/dims.sv"), "width := 30mm\n").unwrap();
    let result = run(&args);
    assert!(result.status.success());
    assert!(String::from_utf8_lossy(&result.stdout).contains("\"demo.b.x\": 30"));
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn drawings_load_relative_files_select_sheets_and_refuse_broken_references() {
    let dir = std::env::temp_dir().join(format!("solventc-drawing-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("sheets")).unwrap();
    std::fs::write(dir.join("part.sv"), "\
unit mm
use std
in std.front {
a := point
fix((0, 0)) a
b := point
fix((20, 0)) b
bar := line(a,b)
}
").unwrap();
    std::fs::write(dir.join("ink.svd"), "style m.bar { color: #123456 }").unwrap();
    let path = dir.join("sheets/part.svd");
    let source = "model m from \"../part.sv\" use \"../ink.svd\"\n\
        sheet a { sketch v(m) at (30,40) measure distance(m.bar.p1,m.b) in v }\n\
        sheet b { size (100mm,80mm) sketch v(m) at (30,40) }";
    std::fs::write(&path, source).unwrap();
    let output = dir.join("part.svg");
    let args = [path.to_str().unwrap(), "--sheet", "a", "--output", output.to_str().unwrap()];
    let r = run(&args);
    assert!(r.status.success(), "{}", String::from_utf8_lossy(&r.stderr));
    let svg = std::fs::read_to_string(&output).unwrap();
    assert!(svg.contains("#123456") && svg.contains(">20</text>"));
    assert_eq!(run(&[path.to_str().unwrap()]).status.code(), Some(1));
    std::fs::write(&path, source.replace("m.b)", "m.missing)")).unwrap();
    let r = run(&args);
    assert_eq!(r.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&r.stderr).contains("not a point"));
    assert_eq!(std::fs::read_to_string(&output).unwrap(), svg, "failed compile preserves export");
    std::fs::remove_dir_all(dir).unwrap();
}

/// A view running off its sheet is warned of at the view, in the core's words, and the sheet is
/// written as it was and the run succeeds (#1373).
#[test]
fn a_view_off_its_sheet_is_a_warning_and_no_failure() {
    let dir = std::env::temp_dir().join(format!("solventc-off-sheet-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("part.sv"), "unit mm\nuse std\nin std.front {\na := point\n\
        fix((0, 0)) a\nb := point\nfix((20, 0)) b\nbar := line(a,b)\n}\n").unwrap();
    let (sheet, svg) = (dir.join("part.svd"), dir.join("part.svg"));
    std::fs::write(&sheet, "model m from \"part.sv\"\nsheet s {\n  size (100mm, 80mm)\n  \
        sketch v(m) at (90mm, 40mm)\n}\n").unwrap();
    let r = run(&[sheet.to_str().unwrap(), "--output", svg.to_str().unwrap()]);
    let (said, out) = (String::from_utf8_lossy(&r.stderr), String::from_utf8_lossy(&r.stdout));
    assert!(r.status.success() && out.contains("drawing compiled"), "{said}{out}");
    assert!(said.contains("part.svd:4:3: warning[D002]: sketch `v` runs off sheet `s`, reaching \
        10 mm past its right edge: "), "{said}");
    assert!(std::fs::read_to_string(&svg).unwrap().contains("<line "));
    let r = run(&[sheet.to_str().unwrap(), "--json"]);
    let out = String::from_utf8_lossy(&r.stdout);
    assert!(r.status.success() && out.contains("\"D002\"") && out.contains("\"warning\""), "{out}");
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn issue_50_reductions_report_or_diagnose_instead_of_exporting_invalid_solids() {
    let fixtures = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../gcs-core/tests/fixtures/solid_issue50");
    let temp = std::env::temp_dir().join(format!("solventc-issue50-{}", std::process::id()));
    std::fs::create_dir_all(&temp).unwrap();
    for entry in std::fs::read_dir(fixtures).unwrap() {
        let path = entry.unwrap().path();
        let filename = path.file_name().unwrap().to_str().unwrap();
        let item: usize = filename[..2].parse().unwrap();
        let output = temp.join(format!("{item}.stl"));
        let out = run(&[path.to_str().unwrap(), "--json", "--where", "result", "--solid", "result", "--stl-backend", "mesh", "--stl", output.to_str().unwrap()]);
        let json = gcs_core::json::parse(&String::from_utf8_lossy(&out.stdout)).unwrap();
        let doc = &json.get("documents").unwrap().arr()[0];
        let invalid = [2, 8, 9, 10, 12].contains(&item);
        assert_eq!(out.status.code(), Some(if invalid { 1 } else { 0 }), "item {item}: {}", String::from_utf8_lossy(&out.stderr));
        if invalid {
            assert!(!doc.get("diagnostics").unwrap().arr().is_empty(), "item {item}");
            assert!(!output.exists(), "item {item}: no misleading export");
        } else {
            assert!(output.metadata().unwrap().len() > 84, "item {item}: a nonempty STL");
        }
        if item == 2 {
            assert!(String::from_utf8_lossy(&out.stdout).contains("float32 STL"));
            let out = run(&[path.to_str().unwrap(), "--json", "--where", "result"]);
            assert_eq!(out.status.code(), Some(0), "the f64 report succeeds without an STL export");
            assert!(String::from_utf8_lossy(&out.stdout).contains("result.volume"));
        }
    }
    std::fs::remove_dir_all(temp).unwrap();
}

/// **The library, checked from a terminal.**  Every document reports; the three deliberately
/// unsatisfiable ones are the only nonzero exits, and `--allow-unsolved` makes those zero too.
/// The under-constrained cases exit 0: they solve, they just have freedoms left.
#[test]
fn the_whole_library_reports() {
    let mut all: Vec<String> = [examples(), examples().join("vtwin"), examples().join("vtwin/components")].into_iter()
        .flat_map(|dir| std::fs::read_dir(dir).expect("the example documents"))
        .filter_map(|e| e.ok())
        .map(|e| e.path().to_string_lossy().into_owned())
        .filter(|p| p.ends_with(".sv"))
        .filter(|p| !p.contains("/vtwin/components/")
            || std::fs::read_to_string(p).unwrap().contains("\npreview {"))
        // the cases whose solve takes minutes are the slow tier's: the sized conrod alone was 200
        // of this test's 250 seconds
        .filter(|p| {
            let key = std::path::Path::new(p).file_stem().unwrap().to_str().unwrap();
            !gcs_core::examples::left_to_slow_tier(key)
        })
        .collect();
    all.sort();
    // the library dealt to one `solventc` per core, so the longest part and not the sum sets the
    // time.  A run exits with its worst document's code, so the library's is the worst of the
    // parts', and its solved lines are theirs summed
    let parts = gcs_core::par::threads().min(all.len());
    let outs = gcs_core::par::indices(parts, |k| {
        run(&all.iter().skip(k).step_by(parts).map(String::as_str).collect::<Vec<_>>())
    });
    let worst = outs.iter().map(|o| o.status.code().expect("every part exits")).max();
    assert_eq!(worst, Some(2), "the unsatisfiable ones are a failure");
    let solved: usize = outs.iter()
        .map(|o| {
            String::from_utf8_lossy(&o.stdout).lines().filter(|l| l.contains(": solved")).count()
        })
        .sum();
    assert_eq!(solved, all.len() - 3);

    // told not to be, they are not — asked over the three that fail rather than the whole
    // library again, which is the same assertion for a second parse, solve and diagnosis of
    // every document (1.2 s of `make test` in the profile the tests build)
    let bad: Vec<String> =
        ["impossible_triangle.sv", "truss_conflict.sv", "rect_fillets_conflict.sv"]
            .iter()
            .map(|f| doc(f))
            .collect();
    let mut ok: Vec<&str> = bad.iter().map(String::as_str).collect();
    ok.push("--allow-unsolved");
    assert_eq!(run(&ok).status.code(), Some(0), "and told not to be, they are not");

    for under in ["rect_fillets_under.sv", "truss_floating.sv"] {
        assert_eq!(run(&[&doc(under)]).status.code(), Some(0), "{under}: solved, with freedoms");
    }
    for b in &bad {
        assert_eq!(run(&[b]).status.code(), Some(2), "{b}");
    }
}

/// **A solid read at a pose the solve did not settle on does not hide the solve** (#571).  Two
/// statements about `p1` conflict, and where the solve stops the rectangle straddles the axis it is
/// turned about.  The run says it did not solve, with its diagnosis, and exits 2; what the solid
/// says of that pose is a note under the core's `NOT_BUILT`, not an error of the document — and
/// under `--json`, `diagnosis` is filled and `diagnostics` does not hold it.
#[test]
fn a_solid_at_an_unsolved_pose_does_not_hide_the_diagnosis() {
    let dir = std::env::temp_dir().join(format!("solventc-unbuilt-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a place to write");
    let path = dir.join("hidden.sv");
    std::fs::write(&path, "unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.solids (cut, common)\nin std.front {\n  p0 := point\n\
        \x20 p1 := point hint((12, 0))\n  p2 := point hint((12, 5))\n  p3 := point hint((2, 5))\n\
        \x20 fix((2, 0)) p0\n\
        \x20 sec := horizontal (e0 := line(p0, p1)) -> vertical (e1 := line(p1, p2)) ->\n\
        \x20        horizontal (e2 := line(p2, p3)) -> vertical (e3 := line(p3, p0)) -> close\n\
        \x20 p0 distance(10) p1\n  p1 distance(5) p2\n  std.origin distance(-6mm, along: u) p1\n}\n\
        ring := solid(std.solids.Revolution(sec, about: std.z))\n").expect("write");
    let path = path.to_string_lossy().into_owned();
    let out = run(&[&path]);
    let (text, err) = (String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
    assert_eq!(out.status.code(), Some(2), "did not solve, whatever the solid does: {text}{err}");
    assert!(text.contains("hidden.sv: did not solve"), "{text}");
    // either of the two that conflict is said
    assert!(text.contains("  conflict: std.origin distance(-6mm, along: u) p1")
            || text.contains("  conflict: p0 distance(10) p1"), "{text}");
    let not_built = text.find(gcs_core::program::NOT_BUILT).expect("the solid said as unbuilt");
    assert!(text.find("conflict:").unwrap() < not_built, "under the diagnosis: {text}");
    assert!(text.contains("hidden.sv:17:1: note[E080]: `ring`:"), "{text}");
    assert_eq!(text.matches("the revolution axis crosses the profile").count(), 1, "once: {text}");
    assert!(!err.contains("error["), "no error of the document: {err}");
    // told an unsolved drawing is no failure, its solids are none either
    assert_eq!(run(&[&path, "--allow-unsolved"]).status.code(), Some(0));

    let out = run(&["--json", &path]);
    assert_eq!(out.status.code(), Some(2));
    let v = gcs_core::json::parse(&String::from_utf8_lossy(&out.stdout)).expect("valid JSON");
    let d = &v.get("documents").expect("documents").arr()[0];
    let conflicts = d.get("diagnosis").and_then(|g| g.get("conflicts")).expect("the diagnosis");
    assert_eq!(conflicts.arr().len(), 3, "the conflict, as the text says it");
    assert!(d.get("diagnostics").unwrap().arr().is_empty(), "no error of the document");
    let unbuilt = d.get("notBuilt").expect("what was not built");
    assert_eq!(unbuilt.get("why").unwrap().as_str(), gcs_core::program::NOT_BUILT);
    let notes = unbuilt.get("diagnostics").unwrap().arr();
    assert_eq!(notes.len(), 1);
    assert_eq!(notes[0].get("code").unwrap().as_str(), "E080");
    assert_eq!(notes[0].get("severity").unwrap().as_str(), "note");
    std::fs::remove_dir_all(dir).unwrap();
}

/// A document that does not elaborate exits 1, and says where — `file:line:col`, with the column
/// counting **characters**.  Offsets cross from the core in UTF-8 bytes, and a document with a
/// non-ASCII character before the offending token is the ordinary case (`gear.sv` has an em dash
/// in its second line), not a corner one.
#[test]
fn a_broken_document_says_where() {
    let dir = std::env::temp_dir().join("solventc-test");
    std::fs::create_dir_all(&dir).expect("a place to write");
    let path = dir.join("uni.sv");
    std::fs::write(&path, "use std\nin std.front {\né := point hint((0, 0))   // — an em dash\nl := line(é, zzz)\n}\n")
        .expect("write");
    let out = run(&[&path.to_string_lossy()]);
    let err = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(1));
    assert!(err.contains("uni.sv:4:14: error[E101]:"), "{err}");
    // `é` is two bytes: a byte column would say 15
    assert!(!err.contains(":4:15:"), "the column counts characters, not bytes: {err}");
    // and one finding is said once
    assert_eq!(err.matches("no such entity").count(), 1, "{err}");
}

/// `--json` parses, and carries the same numbers the text report does.
#[test]
fn the_json_report_carries_the_same_numbers() {
    let out = run(&["--json", &doc("rect_fillets.sv")]);
    assert_eq!(out.status.code(), Some(0));
    let v = gcs_core::json::parse(&String::from_utf8_lossy(&out.stdout)).expect("valid JSON");
    let docs = v.get("documents").expect("documents").arr().to_vec();
    assert_eq!(docs.len(), 1);
    let d = &docs[0];
    assert!(d.get("name").expect("name").as_str().ends_with("rect_fillets.sv"));
    assert!(d.get("solve").and_then(|s| s.get("success")).expect("success").as_bool());
    let dg = d.get("diagnosis").expect("diagnosis");
    assert_eq!(dg.get("dof").expect("dof").as_i64(), 0);
    // the text report says the same, in the core's own words
    let text = String::from_utf8_lossy(&run(&[&doc("rect_fillets.sv")]).stdout).into_owned();
    assert!(text.contains("DOF 0"), "{text}");
}

/// `--no-diagnose` solves and stops there.
#[test]
fn no_diagnose_solves_only() {
    let text = String::from_utf8_lossy(&run(&["--no-diagnose", &doc("rect_fillets.sv")]).stdout)
        .into_owned();
    assert!(text.contains(": solved"));
    assert!(!text.contains("DOF"), "{text}");
}

/// `--no-check` judges no claim about solids and says how many it left, in the text and in the
/// JSON, so a run that judged none is never read as one where each held; the claim over a sweep
/// that would be 37 poses is none.
#[test]
fn no_check_leaves_the_claims_about_solids_unjudged_and_says_so() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../gcs-core/tests/fixtures/solid_issue51/sampling_disclosure.sv");
    let path = path.to_str().unwrap();
    let out = run(&[path, "--no-check"]);
    assert_eq!(out.status.code(), Some(0));
    let text = String::from_utf8(out.stdout).unwrap();
    // and that nothing was built to judge it, nor for anything else: a quick look is not read as
    // "this builds" (#762)
    assert!(text.contains(CLAIM_LEFT), "{text}");
    assert!(text.contains("note: no solid was built"), "{text}");
    assert!(!text.contains("sampling 37 poses") && !text.contains("claim every"), "{text}");
    let out = run(&[path, "--no-check", "--json"]);
    assert_eq!(out.status.code(), Some(0));
    let json = gcs_core::json::parse(&String::from_utf8(out.stdout).unwrap()).unwrap();
    let doc = &json.get("documents").unwrap().arr()[0];
    assert_eq!(doc.get("solidClaimsUnjudged").map(|n| n.as_i64()), Some(1));
    assert!(doc.get("diagnosis").unwrap().get("solidClaims").unwrap().arr().is_empty());
    // judged, it is said with its verdict, and nothing is said unjudged
    let text = String::from_utf8(run(&[path]).stdout).unwrap();
    assert!(text.contains("sampling 37 poses") && !text.contains("not judged"), "{text}");
}

/// What a report says of one claim about solids it left, and of one curve stated on a face.
const CLAIM_LEFT: &str = "  1 claim about solids not judged: no solid was built to judge it, so \
    whether it holds is not said\n";
const CURVE_LEFT: &str = "  1 curve stated on a face not judged: if it leaves the face, only an \
    output that would carry it says so\n";

/// **`--no-diagnose` leaves the claims about solids and the curves stated on a face too, and says
/// so as `--no-check` does** (#1852): each kind once whichever flags are given, in the text and
/// counted in the JSON, the exits as they were; true beside `--build` and `--flat`, which build
/// solids of their own; and nothing where there is nothing to judge.
#[test]
fn no_diagnose_says_what_it_leaves_unjudged() {
    let dir = std::env::temp_dir().join(format!("solventc-unjudged-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let drawn = "unit mm\nuse std\nuse std.solids\nin std.top {\n  o := point\n  fix((0, 0)) o\n  \
        rim := circle(o)\n  radius(20mm) rim\n  p := point\n  q := point\n  fix((-5, 0)) p\n  \
        fix((30, 0)) q\n  score := line(p, q)\n}\n\
        disc := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))\n";
    // two discs that overlap, claimed clear; and a line that runs off the disc it is stated on
    let refuted = "lid := solid(std.solids.Prism(face(rim), from: 1mm, to: 4mm))\n\
        claim disc clear(1mm) lid\n";
    let off = "score in disc.far\n";
    let source = dir.join("part.sv");
    let path = source.to_str().unwrap();
    let flat = dir.join("flat");
    let flat = ["--no-diagnose", "--flat", flat.to_str().unwrap()];
    // what is stated, how it is run, the exit, and how many claims and curves are said left
    let cases: [(String, &[&str], i32, [usize; 2]); 13] = [
        (format!("{drawn}{refuted}"), &[], 0, [0, 0]),
        (format!("{drawn}{refuted}"), &["--no-diagnose"], 0, [1, 0]),
        (format!("{drawn}{refuted}"), &["--no-check"], 0, [1, 0]),
        (format!("{drawn}{refuted}"), &["--no-check", "--no-diagnose"], 0, [1, 0]),
        (format!("{drawn}{refuted}"), &["--no-diagnose", "--build"], 0, [1, 0]),
        (format!("{drawn}{off}"), &[], 1, [0, 0]),
        (format!("{drawn}{off}"), &["--no-diagnose"], 0, [0, 1]),
        (format!("{drawn}{off}"), &["--no-diagnose", "--build"], 0, [0, 1]),
        // the output that would carry the line judges it, and is refused
        (format!("{drawn}{off}"), &flat, 1, [0, 1]),
        // claimed, not stated, it is a claim, which no output reads
        (format!("{drawn}claim score in disc.far\n"), &["--no-diagnose"], 0, [1, 0]),
        (format!("{drawn}{refuted}{off}"), &["--no-diagnose"], 0, [1, 1]),
        (drawn.to_string(), &["--no-diagnose"], 0, [0, 0]),
        (drawn.to_string(), &["--no-check", "--no-diagnose"], 0, [0, 0]),
    ];
    for (text, args, exit, [claims, curves]) in cases {
        std::fs::write(&source, &text).unwrap();
        let out = run(&[&[path], args].concat());
        let said = String::from_utf8_lossy(&out.stdout);
        let err = String::from_utf8_lossy(&out.stderr);
        assert_eq!(out.status.code(), Some(exit), "{args:?}: {said}{err}");
        assert_eq!([CLAIM_LEFT, CURVE_LEFT].map(|l| said.matches(l).count()), [claims, curves],
                   "{args:?}: {said}{err}");
        assert_eq!(said.matches("not judged").count(), claims + curves, "{args:?}: {said}");
        if args.contains(&"--flat") {
            assert!(err.contains("`score` is stated to lie on `disc.far`"), "{err}");
        }
        let out = run(&[&[path, "--json"], args].concat());
        assert_eq!(out.status.code(), Some(exit), "{args:?} --json");
        let json = gcs_core::json::parse(&String::from_utf8(out.stdout).unwrap()).unwrap();
        let left = json.get("documents").unwrap().arr()[0].get("solidClaimsUnjudged")
            .map(|n| n.as_i64() as usize);
        assert_eq!(left, Some(claims + curves).filter(|&n| n > 0), "{args:?}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// What a report says of one claim over a set of faces it left, and of one over the geometry.
const FACES_LEFT: &str = "  1 claim over a set of faces not judged: no solid was built to judge \
    it, so whether it holds is not said\n";
const DRAWN_LEFT: &str = "  1 claim over the geometry not judged: no diagnosis was made, so \
    whether it holds is not said\n";

/// **No flag drops a claim over a set of faces without a word** (#1867): judged under `--no-check`
/// where its faces are read already, which elaborating the document does, and left and counted
/// where a solid would be built for it, as of a compiled document no one has read the faces of; one
/// over no face builds nothing either way.  In the text and in the JSON, whatever else is built,
/// and nothing said of a document with none.
#[test]
fn a_claim_over_faces_is_judged_or_said_left_under_every_flag() {
    let dir = std::env::temp_dir().join(format!("solventc-faces-left-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // solved off its seed: the faces are the solved drawing's, not the seeded one's
    let drawn = "unit mm\nuse std\nuse std.place (horizontal)\nuse std.solids\nin std.top {\n  o := point\n  \
        fix((0mm, 0mm)) o\n  p := point hint((3mm, 0mm))\n  l := line(o, p)\n  horizontal l\n  \
        length(5mm) l\n  rim := circle(center: o) hint(r: 3mm)\n  p in rim\n}\n\
        part := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))\n";
    let refuted = "claim every b in part.faces: radius(b) >= 9mm\n";
    let holds = "claim every b in part.faces: area(b) > 1mm^2\n";
    let meets = "claim every b in part.faces: b meets part.rim or b == part.rim\n";
    let nought = "none := { a | a in part.faces; radius(a) > 50mm }\n\
        claim every b in none.faces: area(b) > 1mm^2\n";
    let source = dir.join("part.sv");
    let object = dir.join("part.svo");
    let (path, object) = (source.to_str().unwrap(), object.to_str().unwrap());
    let flags: [&[&str]; 7] = [&[], &["--no-check"], &["--no-diagnose"],
        &["--no-check", "--no-diagnose"], &["--build"], &["--no-check", "--build"],
        &["--no-check", "--no-diagnose", "--build"]];
    // what is claimed, its verdict where it is judged, and whether judging it reads a solid
    for (claim, verdict, reads) in [
        (refuted, Some((false, "refuted by `part.rim` (and 2 faces more), of 3 faces: \
                                radius(b) = 5 mm")), true),
        (holds, Some((true, "holds of 3 faces")), true),
        (meets, Some((true, "holds of 3 faces")), true),
        (nought, Some((true, "holds: there is no face to ask it of")), false),
        ("", None, false),
    ] {
        std::fs::write(&source, format!("{drawn}{claim}")).unwrap();
        let out = run(&["compile", path, "-o", object]);
        assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
        for args in flags {
            for compiled in [false, true] {
                let from: &[&str] = if compiled { &["--compiled", object] } else { &["--clean"] };
                let what = format!("{claim}{args:?}, compiled: {compiled}");
                let all = [&[path], args, from].concat();
                let left = compiled && reads && args.contains(&"--no-check");
                let out = run(&all);
                let said = String::from_utf8_lossy(&out.stdout);
                assert_eq!(out.status.code(), Some(0), "{what}: {said}");
                assert_eq!(said.matches(FACES_LEFT).count(), usize::from(left), "{what}: {said}");
                assert_eq!(said.matches("not judged").count(), usize::from(left), "{what}: {said}");
                let judged = verdict.filter(|_| !left);
                assert_eq!(said.matches("claim every").count(), usize::from(judged.is_some()),
                           "{what}: {said}");
                if let Some((_, text)) = judged { assert!(said.contains(text), "{what}: {said}"); }
                let out = run(&[&all[..], &["--json"]].concat());
                assert_eq!(out.status.code(), Some(0), "{what} --json");
                let json = gcs_core::json::parse(&String::from_utf8(out.stdout).unwrap()).unwrap();
                let doc = &json.get("documents").unwrap().arr()[0];
                assert_eq!(doc.get("faceClaimsUnjudged").map(|n| n.as_i64()), left.then_some(1),
                           "{what}");
                let holds = |c: &gcs_core::json::Json| c.arr()[0].get("holds").unwrap().as_bool();
                assert_eq!(doc.get("faceClaims").map(holds),
                           judged.map(|j| j.0), "{what}");
                assert!(doc.get("solidClaimsUnjudged").is_none(), "{what}");
            }
        }
    }
    // one the pose reached no answer of, where the drawing does not solve
    std::fs::write(&source, format!("{drawn}{holds}in std.top {{\n  length(6mm) l\n}}\n")).unwrap();
    let out = run(&[path, "--no-check", "--allow-unsolved"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert_eq!(said.matches(FACES_LEFT).count(), 1, "{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **`--no-diagnose` leaves the claims over the geometry, which the diagnosis judges, and says so**
/// (#1867), each statement once however many rows it is; and `--json` has every claim the text
/// does: those over measurements, the integrals and the scenarios need no diagnosis.
#[test]
fn no_diagnose_drops_no_other_claim_in_silence() {
    let dir = std::env::temp_dir().join(format!("solventc-drawn-left-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let drawn = "unit mm\nuse std\nuse std.sets\nuse std.place (vertical, coords)\nin std.top {\n  p := point\n  \
        q := point\n  fix((0mm, 0mm)) p\n  fix((9mm, 0mm)) q\n  l := line(p, q)\n}\n";
    let block = "claim {\n  m := point hint((4mm, 0mm)) in std.top\n  m in l\n  \
        p distance(4mm) m\n}\n";
    let source = dir.join("drawn.sv");
    let path = source.to_str().unwrap();
    let document = |out: &std::process::Output| {
        let json = gcs_core::json::parse(&String::from_utf8(out.stdout.clone()).unwrap()).unwrap();
        json.get("documents").unwrap().arr()[0].clone()
    };
    let many = DRAWN_LEFT.replace("1 claim ", "2 claims ").replace("it holds is", "they hold is");
    for (claims, one, two) in [
        ("claim vertical l\n".to_string(), 1, 0),
        ("claim every r in std.sets.Segment(l.p1, l.p2): r distance(<= 2mm) p\n".to_string(), 1, 0),
        // a word of two rows, and a block of two, are a claim each
        ("claim q coords(du: 9mm, dv: 0mm) std.top\n".to_string(), 1, 0),
        (block.to_string(), 1, 0),
        (format!("claim vertical l\n{block}"), 0, 1),
        (String::new(), 0, 0),
    ] {
        std::fs::write(&source, format!("{drawn}{claims}")).unwrap();
        for args in [&[][..], &["--no-check"], &["--no-diagnose"],
                     &["--no-check", "--no-diagnose"]] {
            let left = args.contains(&"--no-diagnose");
            let out = run(&[&[path], args].concat());
            let said = String::from_utf8_lossy(&out.stdout);
            assert_eq!(out.status.code(), Some(0), "{claims}{args:?}: {said}");
            assert_eq!([DRAWN_LEFT, &many].map(|l| said.matches(l).count()),
                       if left { [one, two] } else { [0, 0] }, "{claims}{args:?}: {said}");
            let out = run(&[&[path, "--json"], args].concat());
            assert_eq!(document(&out).get("geometryClaimsUnjudged").map(|n| n.as_i64()),
                       Some((one + 2 * two) as i64).filter(|&n| left && n > 0), "{claims}{args:?}");
        }
    }
    // judged with no diagnosis in the text, and in the JSON as with one
    std::fs::write(&source, format!("{drawn}claim length(l) <= 3mm\n")).unwrap();
    for (path, key) in [(path.to_string(), "measuredClaims"), (doc("box_barge.sv"), "measures"),
                        (doc("portal_frame.sv"), "scenarios")] {
        let full = document(&run(&[&path, "--json"]));
        assert!(!full.get(key).expect(key).arr().is_empty(), "{path}");
        let quick = document(&run(&[&path, "--json", "--no-diagnose"]));
        let read = |d: &gcs_core::json::Json| d.get(key).map(|v| v.dump(None));
        assert_eq!(read(&quick), read(&full), "{path}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A curve stated to lie on a face it runs off breaks the drawing** (#1394): said, exit 1, and no
/// file, judged or not; claimed, it is a finding and the run succeeds.  One stated on the stock a
/// part is made of is said against the file that leaves it out.
#[test]
fn a_mark_off_its_face_fails_the_run_and_one_on_the_stock_is_said() {
    let dir = std::env::temp_dir().join("solventc-marks");
    std::fs::create_dir_all(&dir).expect("a place to write");
    let written = |name: &str, end: &str, more: &str| {
        let path = dir.join(name);
        std::fs::write(&path, format!("unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\nin std.top {{\n  \
            o := point\n  fix((0, 0)) o\n  rim := circle(o)\n  radius(20mm) rim\n  \
            disc := solid(std.solids.Prism(face(rim), from: 0mm, to: 3mm))\n  \
            p := point\n  q := point\n  fix((-5, 0)) p\n  fix(({end}, 0)) q\n  \
            score := line(p, q)\n}}\n{more}\n")).unwrap();
        path.to_string_lossy().into_owned()
    };
    let text = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
    let step = dir.join("off.step");
    let _ = std::fs::remove_file(&step);
    let file = step.to_string_lossy().into_owned();
    let off = written("off.sv", "30", "score in disc.far");
    let out = run(&[&off]);
    assert_eq!(out.status.code(), Some(1));
    assert!(text(&out.stdout).contains("score in disc.far — broken: it leaves the face at (20, 0, 0), \
        over its edge with disc.rim, and comes 10 mm off it"), "{}", text(&out.stdout));
    let out = run(&[&off, "--no-check", "--step", &file]);
    assert_eq!(out.status.code(), Some(1));
    assert!(text(&out.stderr).contains("`score` is stated to lie on `disc.far`"), "{}", text(&out.stderr));
    assert!(!step.exists());
    let claimed = run(&[&written("claimed.sv", "30", "claim score in disc.far")]);
    assert_eq!(claimed.status.code(), Some(0));
    assert!(text(&claimed.stdout).contains("claim score in disc.far — refuted: "));
    let stock = written("stock.sv", "5", "score in disc.far\npart := solid(disc)\nin std.top {\n  \
        c := circle(o)\n  radius(2mm) c\n  bore := solid(std.solids.Through(face(c)))\n  bore cut part\n}");
    let out = run(&[&stock, "--solid", "part", "--step", &file]);
    assert_eq!(out.status.code(), Some(0), "{}{}", text(&out.stdout), text(&out.stderr));
    assert!(text(&out.stderr).contains("`score` is not written: it lies on `disc.far`"), "{}", text(&out.stderr));
}

/// `--output` writes an SVG, and the writer is the **core's** — an "export SVG" button in the
/// web app must not be a second implementation.
#[test]
fn output_writes_an_svg() {
    let dir = std::env::temp_dir().join("solventc-test");
    std::fs::create_dir_all(&dir).expect("a place to write");
    let out = dir.join("rect.svg");
    let r = run(&["--output", &out.to_string_lossy(), &doc("rect_fillets.sv")]);
    assert_eq!(r.status.code(), Some(0));
    let svg = std::fs::read_to_string(&out).expect("an SVG");
    assert!(svg.starts_with("<svg xmlns=\"http://www.w3.org/2000/svg\""), "{}", &svg[..80]);
    assert!(svg.ends_with("</svg>\n"));
    assert!(!svg.contains("NaN") && !svg.contains("inf"), "every number is a number");
    // the four fillets, as arcs; the four sides, as lines; the dimensions, as text — each drawn
    // with the `param` it was written over, not the number the flattener settled it to
    assert_eq!(svg.matches("<path d=\"M").count(), 4);
    assert_eq!(svg.matches("<line ").count(), 4);
    assert!(svg.contains(">w</text>") && svg.contains(">h</text>") && svg.contains(">R r</text>"),
            "the dimensions are drawn as written");

    // one file, so one document
    let two = run(&["--output", &out.to_string_lossy(), &doc("rect_fillets.sv"), &doc("truss.sv")]);
    assert_eq!(two.status.code(), Some(64));
}

#[test]
fn issue51_sweep_reports_distinguish_sampling_from_failed_poses() {
    let fixtures =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../gcs-core/tests/fixtures/solid_issue51");
    for (case, failed, verdict) in
        [("sampling_disclosure", 0, "sampled-success"), ("sweep_impossible", 37, "undecided")]
    {
        let path = fixtures.join(format!("{case}.sv"));
        let text = run(&[path.to_str().unwrap()]);
        assert!(text.status.success());
        let text = String::from_utf8(text.stdout).unwrap();
        assert!(text.contains("sampling 37 poses"), "{text}");
        assert!(text.contains(&format!("({failed} failed)")), "{text}");
        if failed > 0 {
            assert!(text.contains("no solved valid poses"));
            assert_eq!(text.matches("unresolved at").count(), failed);
            assert_eq!(text.matches("solve failed:").count(), failed);
        }
        let out = run(&[path.to_str().unwrap(), "--json"]);
        assert!(out.status.success());
        let doc = gcs_core::json::parse(&String::from_utf8(out.stdout).unwrap()).unwrap();
        let claim = &doc.get("documents").unwrap().arr()[0]
            .get("diagnosis")
            .unwrap()
            .get("solidClaims")
            .unwrap()
            .arr()[0];
        assert_eq!(claim.get("verdict").unwrap().as_str(), verdict);
        assert_eq!(claim.get("samples").unwrap().as_i64(), 37);
        assert_eq!(claim.get("failedSamples").unwrap().arr().len(), failed);
        if failed > 0 {
            assert_eq!(claim.get("measured"), Some(&gcs_core::json::Json::Null));
            assert_eq!(claim.get("tolerance"), Some(&gcs_core::json::Json::Null));
            assert_eq!(claim.get("counterexample"), Some(&gcs_core::json::Json::Null));
            assert!(claim.get("worst").is_none());
            let poses = claim.get("poses").unwrap().arr();
            assert_eq!(poses.len(), failed);
            assert!(poses.iter().all(|p| p.get("status").unwrap().as_str() == "failed"
                && p.get("reason").unwrap().as_str().starts_with("solve failed:")));
        }
    }
}

#[test]
fn issue51_invalid_claims_and_colliding_cap_names_are_diagnosed() {
    let fixtures =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../gcs-core/tests/fixtures/solid_issue51");
    for case in [
        "arguments_inside(1mm)",
        "arguments_clear(1mm,2mm)",
        "sweep_dimensional_error",
        "cap_collision",
    ] {
        let path = fixtures.join(format!("{case}.sv"));
        let out = run(&[path.to_str().unwrap(), "--json"]);
        assert_eq!(out.status.code(), Some(1), "{case}");
        let doc = gcs_core::json::parse(&String::from_utf8(out.stdout).unwrap()).unwrap();
        assert!(!doc.get("documents").unwrap().arr()[0]
            .get("diagnostics")
            .unwrap()
            .arr()
            .is_empty());
    }
}

/// The core's own kernel exports a static solid in any build (`--kernel rust`): a bored block's
/// STEP, parsed back against it, and its STL, closed and within the bar.
#[test]
fn the_rust_kernel_exports_a_static_solid() {
    let dir = std::env::temp_dir().join(format!("solventc-rust-kernel-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let model = dir.join("model.sv");
    let (stl,step) = (dir.join("model.stl"),dir.join("model.step"));
    std::fs::write(&model,BORED).unwrap();
    let result = run(&[model.to_str().unwrap(),"--solid","body","--kernel","rust","--stl",stl.to_str().unwrap(),
        "--step",step.to_str().unwrap(),"--no-diagnose"]);
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(0),"{stderr}");
    assert!(stderr.contains("built the solid by the Rust kernel") && stderr.contains("each the solid's"),"{stderr}");
    gcs_core::mesh::stl_shells(&std::fs::read(&stl).unwrap()).unwrap();
    assert!(std::fs::read_to_string(&step).unwrap().starts_with("ISO-10303-21;"));
    let _ = std::fs::remove_dir_all(&dir);
}

/// **`--where` a body a file gives says its faces, each by what it is** (#993 stage 3), under the
/// text report and in `--json`; a measure asked for by its own name says none.
#[test]
fn a_given_bodys_faces_are_reported() {
    let model = doc("given/bought_block.sv");
    let said = |args: &[&str]| String::from_utf8(run(&[&[model.as_str()][..],args].concat()).stdout).unwrap();
    let text = said(&["--where","drilled_block"]);
    assert!(text.contains("  drilled_block: 7 faces the file gives\n    cylinder, radius 6, axis (0, 0, 1) through \
        (20, 15, 0), hollow; area 753.982 about (20, 15, 10); at ("),"{text}");
    assert!(!text.contains("#given"),"{text}");
    assert!(!said(&["--where","drilled_block.volume"]).contains("the file gives"));
    let json = said(&["--json","--where","drilled_block"]);
    assert!(json.contains("\"givenFaces\"") && json.contains("\"hollow\"") && !json.contains("#given"),"{json}");
}

/// **The objects as one STEP assembly** (`--step-assembly`): two instances of one plate and a
/// plate of another size are two parts under three uses, each in a sub-assembly named for its
/// instance, the file parsed back against that structure; `--solid` narrows it to the objects
/// under a name; and OCCT, which writes one solid, is refused it.
#[test]
fn the_objects_are_written_as_one_step_assembly() {
    let dir = std::env::temp_dir().join(format!("solventc-assembly-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let model = dir.join("plates.sv");
    std::fs::write(&model,PLATES).unwrap();
    let file = |name: &str| dir.join(name).to_string_lossy().into_owned();
    let (all,one) = (file("plates.step"),file("two.step"));
    let result = run(&[model.to_str().unwrap(),"--no-diagnose","--progress","--step-assembly",&all,
        "--tolerance","0.01mm"]);
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(0),"{stderr}");
    assert!(stderr.contains("the assembly: 2 parts, 3 sub-assemblies, 3 objects placed"),"{stderr}");
    assert!(stderr.contains("6 products and 6 uses, each the assembly's"),"{stderr}");
    let text = std::fs::read_to_string(&all).unwrap();
    assert_eq!(text.matches("MANIFOLD_SOLID_BREP(").count(),2,"one plate built and written once for two instances");
    assert_eq!(text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count(),6);
    for name in ["plates","one","two","three","one.body","three.body"] {
        assert!(text.contains(&format!("PRODUCT('{name}','{name}'")),"no product `{name}`");
    }
    assert!(text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE('two.body','two.body'"));
    let result = run(&[model.to_str().unwrap(),"--no-diagnose","--step-assembly",&one,"--solid","two"]);
    assert_eq!(result.status.code(),Some(0),"{}",String::from_utf8_lossy(&result.stderr));
    let text = std::fs::read_to_string(&one).unwrap();
    assert!(text.contains("PRODUCT('plates.two','plates.two'") && text.contains("PRODUCT('two.body','two.body'"));
    assert_eq!(text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count(),2);
    let refused = run(&[model.to_str().unwrap(),"--no-diagnose","--step-assembly",&file("occt.step"),
        "--kernel","occt"]);
    assert_eq!(refused.status.code(),Some(1));
    assert!(String::from_utf8_lossy(&refused.stderr).contains("--step-assembly is written by the core's kernel"));
    assert!(!dir.join("occt.step").exists());
    std::fs::remove_dir_all(&dir).unwrap();
}

/// **`--flat DIR`** (#1393): each flat part a DXF file in a directory made for it, said with its
/// count and in `--json`; a part that is not flat is named with the reason and fails the run, the
/// flat ones written still; `--solid` narrows it; OCCT, two documents and a directory that is a
/// file are refused.
#[test]
fn flat_parts_are_written_and_the_rest_refused() {
    let dir = std::env::temp_dir().join(format!("solventc-flat-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let model = dir.join("plates.sv");
    std::fs::write(&model,PLATES).unwrap();
    let model = model.to_str().unwrap();
    let path = |name: &str| dir.join(name).to_string_lossy().into_owned();
    let listed = |name: &str| {
        let mut f: Vec<String> = std::fs::read_dir(dir.join(name)).unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
        f.sort();
        f
    };
    let err = |o: &Output| String::from_utf8_lossy(&o.stderr).into_owned();
    // two directories down, neither there, and a second output of the same run narrowed
    let (all,one) = (path("cut/all"),path("cut/one"));
    let r = run(&[model,"--no-diagnose","--flat",&all,"--flat",&one,"--solid","two"]);
    assert_eq!(r.status.code(),Some(0),"{}",err(&r));
    let said = String::from_utf8_lossy(&r.stdout).into_owned();
    assert!(said.contains("2 files, 3 objects (length × width × thickness, mm)"),"{said}");
    assert!(said.contains("2 × body: 29 × 19 × 5 — one.body.dxf — one.body, two.body"),"{said}");
    assert_eq!(listed("cut/all"),["one.body.dxf","three.body.dxf"]);
    assert_eq!(listed("cut/one"),["body.dxf"]);
    let text = std::fs::read_to_string(dir.join("cut/one/body.dxf")).unwrap();
    assert!(text.contains("$INSUNITS\n70\n4\n") && text.contains("\nLWPOLYLINE\n"));
    assert_eq!(text,std::fs::read_to_string(dir.join("cut/all/one.body.dxf")).unwrap());
    // a drafted part beside them
    let drafted = dir.join("drafted.sv");
    std::fs::write(&drafted,PLATES.replace("  }\n}\nin (f","    lid := \
        solid(std.solids.Drafted(face(ab, bc, ce, ea), from: 0mm, to: h, draft: 5deg))\n  }\n}\nin (f")).unwrap();
    let r = run(&[drafted.to_str().unwrap(),"--no-diagnose","--json","--flat",&path("some")]);
    assert_eq!(r.status.code(),Some(1),"{}",err(&r));
    assert!(err(&r).contains("no flat part") && err(&r).contains("leans 5° from square"),"{}",err(&r));
    assert_eq!(listed("some"),["one.body.dxf","three.body.dxf"]);
    let json = String::from_utf8_lossy(&r.stdout).into_owned();
    assert!(json.contains("\"flat\"") && json.contains("\"file\"") && json.contains("\"refused\""),"{json}");
    // refused outright, nothing made
    let r = run(&[model,"--no-diagnose","--flat",&path("none"),"--solid","nobody"]);
    assert_eq!(r.status.code(),Some(1));
    assert!(err(&r).contains("no object called `nobody`"),"{}",err(&r));
    assert_eq!(run(&[model,"--no-diagnose","--flat",&path("none"),"--kernel","occt"]).status.code(),Some(1));
    assert_eq!(run(&[model,model,"--flat",&path("none")]).status.code(),Some(64));
    assert!(!dir.join("none").exists());
    let r = run(&[model,"--no-diagnose","--flat",model]);
    assert_eq!(r.status.code(),Some(1),"a file where the directory would be");
    assert_eq!(std::fs::read_to_string(model).unwrap(),PLATES);
    std::fs::remove_dir_all(&dir).unwrap();
}

/// **A part's colour, the drawing's** (#677): the plates of `examples/plates/` written as one
/// STEP assembly take the colours `plates.svd` beside the model gives them — the part `one` and
/// `two` place orange, the third blue — read back from the file part by part; written from a
/// copy of the model with no drawing beside it, each part takes its palette colour, the two
/// parts two colours; and a drawing named by `--drawing` that does not read fails the run, said
/// where it stops.
#[test]
fn a_step_assembly_is_written_in_the_drawings_colours() {
    let dir = std::env::temp_dir().join(format!("solventc-colours-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let model = examples().join("plates/plates.sv");
    let file = |name: &str| dir.join(name).to_string_lossy().into_owned();
    let colours = |path: &str| -> std::collections::BTreeMap<String,[f64;3]> {
        gcs_core::brep::step_check::colours(&std::fs::read_to_string(path).unwrap()).unwrap().into_iter().collect()
    };
    let near = |a: [f64;3], hex: [u8;3]| a.iter().zip(hex).all(|(x,h)| (x-h as f64/255.).abs() < 1e-12);
    let result = run(&[model.to_str().unwrap(),"--no-diagnose","--step-assembly",&file("drawn.step")]);
    assert_eq!(result.status.code(),Some(0),"{}",String::from_utf8_lossy(&result.stderr));
    let drawn = colours(&file("drawn.step"));
    assert_eq!(drawn.len(),2,"two parts, each coloured: {drawn:?}");
    assert!(near(drawn["one.body"],[0xe8,0xa3,0x3d]),"{drawn:?}");
    assert!(near(drawn["three.body"],[0x4f,0x7c,0xac]),"{drawn:?}");
    // the model alone: the palette's colours, two parts two colours
    let alone = dir.join("plates.sv");
    std::fs::copy(&model,&alone).unwrap();
    let result = run(&[alone.to_str().unwrap(),"--no-diagnose","--step-assembly",&file("palette.step")]);
    assert_eq!(result.status.code(),Some(0),"{}",String::from_utf8_lossy(&result.stderr));
    let palette = colours(&file("palette.step"));
    assert_eq!(palette.len(),2);
    assert_ne!(palette["one.body"],palette["three.body"]);
    assert!(gcs_core::colours::PALETTE.iter().any(|&c| near(palette["one.body"],c)));
    // one part alone (#668): the colour the drawing states, and none where it states none
    let result = run(&[model.to_str().unwrap(),"--no-diagnose","--solid","three.body","--step",&file("one.step")]);
    assert_eq!(result.status.code(),Some(0),"{}",String::from_utf8_lossy(&result.stderr));
    let one = colours(&file("one.step"));
    assert!(one.len() == 1 && one.values().all(|&c| near(c,[0x4f,0x7c,0xac])),"{one:?}");
    let result = run(&[alone.to_str().unwrap(),"--no-diagnose","--solid","three.body","--step",&file("plain.step")]);
    assert_eq!(result.status.code(),Some(0),"{}",String::from_utf8_lossy(&result.stderr));
    assert!(colours(&file("plain.step")).is_empty(),"no palette's colour where one part is written");
    // a drawing that does not read
    let bad = dir.join("bad.svd");
    std::fs::write(&bad,"model m from \"plates.sv\"\nstyle m.one { fill: orange }\n").unwrap();
    let result = run(&[alone.to_str().unwrap(),"--no-diagnose","--drawing",bad.to_str().unwrap(),
        "--step-assembly",&file("bad.step")]);
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(1),"{stderr}");
    assert!(stderr.contains("bad.svd:2:") && stderr.contains("fill must be #RGB or #RRGGBB"),"{stderr}");
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A plate drawn about its frame's origin, two of one size in turned frames and one of another.
const PLATES: &str = "\
unit mm
use std
use std.solids (cut, common)
use std.place (offset)
component Plate(w: Length, d: Length, h: Length) {
  in std.front {
    a := point hint((1, 1))
    b := point hint((w, 1))
    c := point hint((w, d))
    e := point hint((1, d))
    a offset(dx: 1mm, dy: 1mm) std.origin
    b offset(dx: w, dy: 1mm) std.origin
    c offset(dx: w, dy: d) std.origin
    e offset(dx: 1mm, dy: d) std.origin
    ab := line(a, b)
    bc := line(b, c)
    ce := line(c, e)
    ea := line(e, a)
    body := solid(std.solids.Prism(face(ab, bc, ce, ea), from: 0mm, to: h))
  }
}
in (f := frame) { one := Plate(w: 30mm, d: 20mm, h: 5mm) }
fix(dir == (0, 1, 0)) f.u
fix(dir == (0, 0, 1)) f.v
fix(origin == (10, 20, 30)) f
in (g := frame) { two := Plate(w: 30mm, d: 20mm, h: 5mm) }
fix(dir == (0, 0, 1)) g.u
fix(dir == (1, 0, 0)) g.v
fix(origin == (-40, 5, 12)) g
in (h := frame) { three := Plate(w: 40mm, d: 20mm, h: 5mm) }
fix(origin == (0, 0, -50)) h
";

/// A block with a bore through it, `body`, built of `block`: two solids to write.
const BORED: &str = "\
unit mm
use std
use std.solids (cut, common)
in std.front {
o := point
b := point
a := point
d := point
fix((0, 0)) o
fix((10, 0)) b
fix((10, 6)) a
fix((0, 6)) d
m := point
fix((5, 3)) m
c := circle(center: m) hint(r: 1)
radius(1) c
}
block := solid(std.solids.Prism(face(o, b, a, d, -> close), from: -3, to: 0))
bore := solid(std.solids.Prism(face(c), from: -5, to: 5))
body := solid(block)
bore cut body
";

/// **Several outputs, one build** (#592): two pictures, each with its own eye and size, and two
/// exports, each with its own solid — `body`'s STL and STEP beside each other — come out of one
/// run, and the body is built once for all of them: the pictures read the export's build, and
/// are what each draws alone, byte for byte.
#[test]
fn several_outputs_of_one_run_build_each_solid_once() {
    let dir = std::env::temp_dir().join(format!("solventc-outputs-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let model = dir.join("bored.sv");
    std::fs::write(&model,BORED).unwrap();
    let file = |name: &str| dir.join(name).to_string_lossy().into_owned();
    let (top,home,body_stl,body_step,block_stl) =
        (file("top.png"),file("home.png"),file("body.stl"),file("body.step"),file("block.stl"));
    let result = run(&[model.to_str().unwrap(),"--no-diagnose","--progress","--size","200",
        "--png",&top,"--view","top","--png",&home,"--size","120",
        "--stl",&body_stl,"--step",&body_step,"--solid","body","--stl",&block_stl,"--solid","block"]);
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert_eq!(result.status.code(),Some(0),"{stderr}");
    let builds = stderr.lines().filter(|l| l.contains("built the solid by the Rust kernel")
        || l.contains("] built body in")).count();
    assert_eq!(builds,2,"the body and the block built once each for every output:\n{stderr}");
    assert!(!stderr.contains("] built body in"),"the pictures read the export's build:\n{stderr}");
    let alone = |name: &str,extra: &[&str]| {
        let png = file(name);
        let out = run(&[&[model.to_str().unwrap(),"--no-diagnose","--png",&png][..],extra].concat());
        assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
        std::fs::read(png).unwrap()
    };
    assert_eq!(std::fs::read(&top).unwrap(),alone("top_alone.png",&["--view","top","--size","200"]));
    assert_eq!(std::fs::read(&home).unwrap(),alone("home_alone.png",&["--size","120"]));
    let (top,home) = (read_png(&std::fs::read(&top).unwrap()),read_png(&std::fs::read(&home).unwrap()));
    assert_eq!(top.0.max(top.1),200,"the run's size where a picture is told none");
    assert_eq!(home.0.max(home.1),120,"a picture's own size");
    assert_ne!((top.0,top.1),(home.0,home.1),"each picture from its own eye");
    let (body,block) = (std::fs::read(&body_stl).unwrap(),std::fs::read(&block_stl).unwrap());
    gcs_core::mesh::stl_shells(&body).unwrap();
    gcs_core::mesh::stl_shells(&block).unwrap();
    assert_ne!(body,block,"each export its own solid");
    assert!(std::fs::read_to_string(&body_step).unwrap().starts_with("ISO-10303-21;"));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// **A repeated flag is never silently dropped** (#592): an option that takes one value a run,
/// a qualifier given twice to one output, two outputs to one file and a qualifier with nothing to
/// qualify are each refused as a command line, before anything is read or written.
#[test]
fn a_repeated_option_or_output_is_refused() {
    for (args,why) in [
        (&["x.sv","--width","400","--width","800"][..],"`--width` given twice; it takes one value a run"),
        (&["x.sv","-o","a.svg","--output","b.svg"][..],"`--output` given twice; it takes one value a run"),
        (&["x.sv","--png","a.png","--png","a.png"][..],"two outputs write `a.png`"),
        (&["x.sv","--stl","a.stl","--solid","p","--stl","a.stl","--solid","q"][..],"two outputs write `a.stl`"),
        (&["x.sv","--png","a.png","--view","top","--view","left"][..],"`--view` given twice for `a.png`"),
        (&["x.sv","--stl","a.stl","--solid","p","--solid","q"][..],"`--solid` given twice for `a.stl`"),
        (&["x.sv","--solid","p","--solid","q","--stl","a.stl"][..],"`--solid` given twice before every output"),
        (&["x.sv","--stl","a.stl","--view","top"][..],"`--view` qualifies a --png, and none is given"),
        (&["x.sv","--png","a.png","--section","top","--section","-top"][..],"`--section` given twice for `a.png`"),
        (&["x.sv","--stl","a.stl","--section","top"][..],"`--section` qualifies a --png, and none is given"),
        (&["x.sv","--solid","p"][..],"`--solid` says which solid an output writes, and none is given"),
    ] {
        let output = run(args);
        assert_eq!(output.status.code(),Some(64),"{args:?}");
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(stderr.starts_with(&format!("solventc: {why}\n")),"{args:?}: {stderr}");
    }
}

/// Two blocks three apart and a claim about their clearance, written to a file of its own.
fn clearance_document(tag: &str) -> (PathBuf,String) {
    let dir = std::env::temp_dir().join(format!("solventc-progress-{tag}-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let block = |t: &str,x: f64| format!(
        "in std.front {{\na{t} := point\nb{t} := point hint(({}, 0))\nc{t} := point hint(({}, 10))\n\
         d{t} := point hint(({x}, 10))\n(p{t} := line(a{t}, b{t})) -> (q{t} := line(b{t}, c{t})) -> \
         (r{t} := line(c{t}, d{t})) -> (s{t} := line(d{t}, a{t})) -> close\nhorizontal p{t}\nvertical q{t}\n\
         horizontal r{t}\nvertical s{t}\na{t} distance(10) b{t}\na{t} distance(10) d{t}\nfix(({x}, 0)) a{t}\n}}\n\
         f{t} := face(p{t}, q{t}, r{t}, s{t})\ns{t}_ := solid(std.solids.Prism(f{t}, from: -5mm, to: 0mm))\n",x+10.,x+10.);
    let text = format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.solids (cut, common)\n{}{}claim sA_ clear(2mm) sB_\n",block("A",0.),block("B",13.));
    let path = dir.join("blocks.sv");
    std::fs::write(&path,&text).unwrap();
    (path,text)
}

/// `--progress` says each stage on stderr as it is done, and `--timings` lists the solids and
/// claims after the report, each with the statement it came from (#320); unasked, a run whose
/// stderr is no terminal says nothing of the kind.
#[test]
fn a_run_says_its_stages_and_their_times() {
    let (path,text) = clearance_document("said");
    let file = path.to_str().unwrap();
    let result = run(&[file,"--progress","--timings"]);
    let (stdout,stderr) = (String::from_utf8_lossy(&result.stdout),String::from_utf8_lossy(&result.stderr));
    assert_eq!(result.status.code(),Some(0),"{stderr}");
    for stage in [format!("elaborated {file} in"),"solved for".into(),"built sA_ in".into(),
                  "judged claim sA_ clear(2mm) sB_ in".into(),format!("diagnosed {file} in")] {
        assert!(stderr.lines().any(|l| l.starts_with("solventc: [") && l.contains(&stage)),
            "`{stage}` said:\n{stderr}");
    }
    assert!(stdout.contains(&format!("{file}: solids, claims and parts, slowest first")),"{stdout}");
    // and every stage before them, in the order run (#851)
    assert!(stdout.contains(&format!("{file}: stages, in the order run")),"{stdout}");
    for stage in [format!("  elaborated {file}"),"  solved for ".into(),format!("  diagnosed {file}")] {
        assert!(stdout.lines().any(|l| l.starts_with("  ") && l.contains(&stage)),
            "`{stage}` timed:\n{stdout}");
    }
    let claim = text.lines().position(|l| l.starts_with("claim")).unwrap()+1;
    assert!(stdout.lines().any(|l| l.contains("judged claim sA_ clear(2mm) sB_") && l.ends_with(&format!("{file}:{claim}:1"))),
        "the claim's line points at its statement:\n{stdout}");
    let quiet = run(&[file]);
    assert!(!String::from_utf8_lossy(&quiet.stderr).contains("solventc: ["),"unasked, a pipe hears nothing");
    std::fs::remove_dir_all(path.parent().unwrap()).unwrap();
}

/// **`--json` builds what the text report builds** (#904 A12): unasked, its table is the drawing's
/// numbers and no solid's measures, so under `--no-check` neither report builds a solid — the JSON
/// once built every one, past ten minutes on a gearbox the text read in six seconds.  A `--where`
/// reaching a solid builds it in both, and both say its volume.
#[test]
fn the_json_report_builds_no_solid_the_text_report_does_not() {
    let (path,_) = clearance_document("json");
    let file = path.to_str().unwrap();
    let built = |args: &[&str]| {
        let out = run(&[&[file,"--no-check","--progress"],args].concat());
        assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
        let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
        let built: Vec<String> = ["sA_","sB_"].into_iter()
            .filter(|s| stderr.lines().any(|l| l.contains(&format!("built {s} in")))).map(String::from)
            .collect();
        (built,String::from_utf8_lossy(&out.stdout).into_owned())
    };
    let (text,_) = built(&[]);
    assert!(text.is_empty(),"the text report builds {text:?}");
    let (json,out) = built(&["--json"]);
    assert_eq!(json,text,"the JSON report builds what the text report does");
    let positions = |out: &str| gcs_core::json::parse(out).unwrap().get("documents").unwrap()
        .arr()[0].get("positions").unwrap().clone();
    let table = positions(&out);
    assert!(table.get("aA.x").is_some(),"the drawing's numbers are the whole table: {out}");
    assert!(table.get("sA_.volume").is_none(),"{out}");
    // asked, in either, and the other solid still not
    let (json,out) = built(&["--json","--where","sA_"]);
    assert_eq!(json,["sA_"],"{out}");
    let volume = positions(&out).get("sA_.volume").map(|v| v.as_f64());
    assert!(volume.is_some_and(|v| (v-500.).abs() < 1e-6),"{out}");
    let (text,out) = built(&["--where","sA_"]);
    assert_eq!(text,["sA_"],"{out}");
    assert!(out.contains("  sA_.volume = 500\n"),"{out}");
    std::fs::remove_dir_all(path.parent().unwrap()).unwrap();
}

/// `--lint` says the drift lint's warnings in the core's words, and only when asked: advisory, so
/// a document that solves still exits 0.
#[test]
fn the_drift_lint_is_said_when_asked_and_fails_nothing() {
    let dir = std::env::temp_dir().join(format!("solventc-lint-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("level.sv");
    std::fs::write(&source,"\
use std
component Level(a: point, b: point, run: Length) {
  a distance(run) b
}
in std.front {
  a := point
  b := point hint((10, 3))
  fix((0, 0)) a
  Level(a, b)
}
").unwrap();
    let path = source.to_str().unwrap();
    let plain = run(&[path,"--no-diagnose","--allow-unsolved"]);
    assert_eq!(plain.status.code(),Some(0),"{}",String::from_utf8_lossy(&plain.stderr));
    assert!(!String::from_utf8_lossy(&plain.stderr).contains("[W2"));
    let linted = run(&[path,"--no-diagnose","--allow-unsolved","--lint"]);
    assert_eq!(linted.status.code(),Some(0),"{}",String::from_utf8_lossy(&linted.stderr));
    let said = String::from_utf8_lossy(&linted.stderr);
    assert!(said.contains(":2:11: warning[W203]: `Level` declares nothing"),"{said}");
    assert!(said.contains(":9:3: warning[W202]: `Level(…)` stands as a statement"),"{said}");
    let json = run(&[path,"--no-diagnose","--allow-unsolved","--lint","--json"]);
    assert!(String::from_utf8_lossy(&json.stdout).contains("\"code\": \"W202\""));
    std::fs::remove_dir_all(dir).unwrap();
}

/// `--lint` reads the files a document imports and the components its own file never draws
/// (#1985): drift in an import is said with its file and line, and a component that cannot be
/// drawn fails the run of its own file as it does the assembly's.
#[test]
fn the_lint_reaches_imported_files_and_undrawn_components() {
    let dir = std::env::temp_dir().join(format!("solventc-lint-units-{}",std::process::id()));
    std::fs::create_dir_all(dir.join("kit")).unwrap();
    let (whole,unit) = (dir.join("whole.sv"),dir.join("kit/unit.sv"));
    std::fs::write(&whole,"unit mm\nuse std\nuse kit.unit (Unit)\nunit_ := Unit()\n").unwrap();
    let text = "\
unit mm
use std
component Pin() {
  tip := fix((1mm, 2mm, 0mm)) point
}
component Arm() {
  pin := Pin()
}
component Unit() {
  arm := Arm()
  p := point hint((1mm, 1mm, 0mm))
  p coincident arm.pin.tip
}
";
    std::fs::write(&unit,text).unwrap();
    let (whole,path) = (whole.to_str().unwrap(),unit.to_str().unwrap());
    let said = |args: &[&str]| {
        let out = run(args);
        (out.status.code(),String::from_utf8_lossy(&out.stderr).into_owned())
    };
    let (code,err) = said(&[whole,"--lint"]);
    assert_eq!(code,Some(0),"{err}");
    assert!(err.contains(":3:1: warning[W204]: kit.unit:12:16: `arm.pin.tip`"),"{err}");
    assert!(!said(&[whole]).1.contains("W204"));
    // and a compiled one, whose elaboration is read back
    let object = dir.join("whole.svo");
    assert_eq!(said(&["compile",whole,"-o",object.to_str().unwrap()]).0,Some(0));
    let (code,err) = said(&[object.to_str().unwrap(),"--lint"]);
    assert_eq!(code,Some(0),"{err}");
    assert!(err.contains("kit.unit:12:16: `arm.pin.tip`") && !err.contains("N082"),"{err}");

    std::fs::write(&unit,text.replace("arm.pin.tip","arm.pin.top")).unwrap();
    assert_eq!(said(&[path]).0,Some(0));
    let (code,err) = said(&[path,"--lint"]);
    assert_eq!(code,Some(1),"{err}");
    assert!(err.contains(":12:5: error[E040]: "),"{err}");
    let json = run(&[path,"--lint","--json"]);
    assert_eq!(json.status.code(),Some(1));
    assert!(String::from_utf8_lossy(&json.stdout).contains("\"code\": \"E040\""));
    std::fs::remove_dir_all(dir).unwrap();
}

/// A scenario's diagnosis words (#510 P7) are the core's, said under the document's result: what
/// its supports leave free, and where a `safety` it states has no answer.  Words, not errors: the
/// document still exits 0.
#[test]
fn a_scenarios_words_are_said() {
    let dir = std::env::temp_dir().join(format!("solventc-scenario-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("ell.sv");
    std::fs::write(&source,"\
unit mm
use std
use std.solids (cut, common)
in std.front {
  b0 := point
  b1 := point
  b2 := point
  b3 := point
  b4 := point
  b5 := point
  fix((0, 0)) b0
  fix((60, 0)) b1
  fix((60, 20)) b2
  fix((20, 20)) b3
  fix((20, 40)) b4
  fix((0, 40)) b5
  (south := line(b0, b1)) -> (east := line(b1, b2)) -> (ledge := line(b2, b3)) -> \
(riser := line(b3, b4)) -> (top := line(b4, b5)) -> (west := line(b5, b0)) -> close
  outline := face(south, east, ledge, riser, top, west)
}
plate := solid(std.solids.Prism(outline, from: -4mm, to: 0))
scenario lift {
  pinned b0
  claim safety(plate) >= 2
}
").unwrap();
    let path = source.to_str().unwrap();
    let out = run(&[path]);
    assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
    let said = String::from_utf8_lossy(&out.stdout);
    let free = "  scenario `lift` leaves `plate` free to turn about x through (0, 0, 0), turn \
about y through (0, 0, 0) and turn about z through (0, 0, 0)\n";
    assert!(said.contains(free),"{said}");
    let unbounded = "  scenario `lift`: `safety(plate)` has no answer: stress is unbounded at the \
edge of `ledge` and `riser`";
    assert!(said.contains(unbounded),"{said}");
    let json = String::from_utf8_lossy(&run(&[path,"--json"]).stdout).into_owned();
    assert!(json.contains("\"scenarios\"") && json.contains("leaves `plate` free"),"{json}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A requirement out of reach is said with why** (#510 P7): the library's drilled plate loaded
/// ten times over sinks least with no hole, far more than its `sag`, and the drawing does not
/// solve; the summary says a requirement is out of reach, the row is said with the core's words
/// for why in place of a `conflict:` line, and `--json` gives them as `outOfReach`.
#[test]
fn a_requirement_out_of_reach_is_said() {
    let dir = std::env::temp_dir().join(format!("solventc-reach-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("heavy.sv");
    let plate = std::fs::read_to_string(examples().join("drilled_plate.sv")).unwrap();
    assert!(plate.contains("P := 2kN"));
    std::fs::write(&source,plate.replace("P := 2kN","P := 20kN")).unwrap();
    let path = source.to_str().unwrap();
    let out = run(&[path,"--allow-unsolved"]);
    assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(said.contains("did not solve"),"{said}");
    assert!(said.contains("CONFLICT — a requirement out of reach of what drives it"),"{said}");
    assert!(said.contains("  deflection(0.6, at: end_low, scenario: 0) down: out of reach of the \
dimensions that drive it: 4.79"),"{said}");
    assert!(!said.contains("  conflict: "),"{said}");
    let json = String::from_utf8_lossy(&run(&[path,"--json","--allow-unsolved"]).stdout).into_owned();
    assert!(json.contains("\"outOfReach\"") && json.contains("the least they reach here"),"{json}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A frame's answers are said** (#510 S0): under each scenario, every requirement on a frame
/// with its value in the document's units, the error estimated beside it (#510 S3: nothing, at a
/// joint a cubic is exact for) and whether it keeps what it states — a refuted claim is a
/// report, so the document still exits 0 — and `--json` gives them as the scenario's
/// `answers`.
#[test]
fn a_frames_answers_are_said() {
    let dir = std::env::temp_dir().join(format!("solventc-frame-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("arm.sv");
    std::fs::write(&source,"\
unit mm
use std
steel := material(E: 200GPa, nu: 0.3, rho: 7850kg / 1m^3, yield: 250MPa)
b := 25mm
h := 50mm
in std.front {
  foot := point
  end := point
  fix((0mm, 0mm)) foot
  fix((1000mm, 0mm)) end
  span := line(foot, end)
}
down := axis
fix(dir == (0, 0, -1), origin == (0, 0, 0)) down
arm := beam(span, A: b * h, Iy: h * b^3 / 12, Iz: b * h^3 / 12, J: 0.229 * h * b^3) of steel
scenario tip_load {
  fixed foot
  load end 1kN along: down
  claim deflection(end, along: down) <= 7mm
  claim deflection(end, along: down) <= 6mm
  deflection(end, along: down) <= 5mm
}
").unwrap();
    let path = source.to_str().unwrap();
    let out = run(&[path]);
    assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
    let said = String::from_utf8_lossy(&out.stdout);
    for line in [
        "  material steel: E 200GPa, nu 0.3, rho 7850kg/m^3, yield 250MPa, of arm\n",
        "  scenario `tip_load`: deflection(end, along: down) is 6.4mm ± 0mm: claimed <= 7mm, \
kept\n",
        "  scenario `tip_load`: deflection(end, along: down) is 6.4mm ± 0mm: claimed <= 6mm, \
refuted\n",
        "  scenario `tip_load`: deflection(end, along: down) is 6.4mm ± 0mm: stated <= 5mm, which \
does not hold; nothing drives it yet\n",
    ] {
        assert!(said.contains(line),"{line}\n{said}");
    }
    let json = String::from_utf8_lossy(&run(&[path,"--json"]).stdout).into_owned();
    assert!(json.contains("\"answers\"") && json.contains("\"grade\": \"claim\"")
            && json.contains("\"holds\": false"),"{json}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A refused document says what its numbers fail of its claims**: a component's own `claim t > 0mm`
/// is said, refuted, beside the refusal of the solid that thickness gives; one that holds is not.
#[test]
fn a_refused_document_says_its_refuted_claims() {
    let dir = std::env::temp_dir().join(format!("solventc-refused-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("plate.sv");
    std::fs::write(&source,"\
unit mm
use std
use std.solids
use std.shapes
component Plate(t: Length, w: Length) {
  claim t > 0mm
  claim w > 0mm
  in std.top {
    o := point
    fix((0, 0)) o
    plan := std.shapes.CenteredRectangle(o, w: w, h: w)
  }
  body := solid(std.solids.Prism(face(plan.loop), from: 0mm, to: t))
}
plate := Plate(t: 0mm, w: 20mm)
").unwrap();
    let out = run(&[source.to_str().unwrap()]);
    assert_eq!(out.status.code(),Some(1));
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(String::from_utf8_lossy(&out.stderr).contains("error[E"));
    assert!(said.contains("claim t > 0mm — refuted: plate.t = 0 mm\n"),"{said}");
    assert!(!said.contains("claim w > 0mm"),"{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A document's values are read** (#596): `--where` on a value says it in its unit, a claim
/// over values is judged before the solve and said with what it reads — a refuted one a report,
/// so the document still exits 0 — and `--json` gives both, as `values` and `valueClaims`.
#[test]
fn a_documents_values_are_read_and_claimed() {
    let dir = std::env::temp_dir().join(format!("solventc-values-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("values.sv");
    std::fs::write(&source,"\
unit mm
use std
teeth := 48
ratio := teeth / 12 * 4
torque := 0.006Nm * ratio * 0.9
claim torque >= 2Nm
claim ratio == 16
in std.front {
  a := point
  fix((0, 0)) a
}
").unwrap();
    let path = source.to_str().unwrap();
    let out = run(&[path, "--where", "ratio", "--where", "torque"]);
    assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
    let said = String::from_utf8_lossy(&out.stdout);
    for line in [
        "  ratio = 16\n",
        "  torque = 0.0864 N·m\n",
        "  claim torque >= 2Nm — refuted: torque = 0.0864 N·m\n",
        "  claim ratio == 16 — theorem: ratio = 16\n",
    ] {
        assert!(said.contains(line),"{line}\n{said}");
    }
    assert!(!said.contains("names nothing there"),"{said}");
    let json = run(&[path,"--json","--where","torque"]).stdout;
    let json = String::from_utf8_lossy(&json).into_owned();
    assert!(json.contains("\"values\"") && json.contains("\"unit\": \"N·m\"")
            && !json.contains("\"teeth\"") && json.contains("\"valueClaims\"")
            && json.contains("\"holds\": false"),"{json}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A top-level value given for one run** (#656): `--set` reads another value where the document
/// binds one, the file left as it was and the report under its own name, saying first what was
/// given over what — and `--json` carries it as `set`.  A name that is no top-level value, a
/// value that is no expression, or a second document is the command line's fault, exit 64.
#[test]
fn a_value_is_set_for_a_run() {
    let dir = std::env::temp_dir().join(format!("solventc-set-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("switches.sv");
    let text = "\
unit mm
use std
checks := 0      // 1: judge every clearance
travel := 2mm
claim checks == 0
component Box(r: Length) {
  inner := r * 2
}
in std.front {
  a := point
  fix((0, 0)) a
}
";
    std::fs::write(&source,text).unwrap();
    let path = source.to_str().unwrap();
    let out = run(&["--set","checks=1","--set","travel=3cm",path,"--where","travel"]);
    assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
    let said = String::from_utf8_lossy(&out.stdout);
    let first = [format!("{path}: solved"),"  set checks := 1 (the document writes 0)".into(),
                 "  set travel := 3cm (the document writes 2mm)".into()];
    assert!(said.lines().take(3).eq(first.iter().map(String::as_str)),"{said}");
    assert!(said.contains("  claim checks == 0 — refuted: checks = 1\n")
            && said.contains("  travel = 30 mm\n"),"{said}");
    assert_eq!(std::fs::read_to_string(&source).unwrap(),text,"the file is left as it was");
    let json = String::from_utf8_lossy(&run(&["--json","--set","checks=1",path]).stdout).into_owned();
    assert!(json.contains("\"set\"") && json.contains("\"written\": \"0\""),"{json}");
    // a value the run reads is a value the document may refuse, said where the binding is
    let out = run(&["--set","checks=nothing",path]);
    assert_eq!(out.status.code(),Some(1));
    let said = String::from_utf8_lossy(&out.stderr);
    assert!(said.contains(&format!("{path}:3:11: error[")),"{said}");
    let other = dir.join("other.sv");
    std::fs::write(&other,text).unwrap();
    for (args,why) in [
        (vec!["--set","nope=1",path],"the document binds no value `nope` at its top level"),
        (vec!["--set","checks",path],"--set needs NAME=VALUE"),
        (vec!["--set","checks=1",path,other.to_str().unwrap()],"--set gives a value of one document"),
    ] {
        let out = run(&args);
        assert_eq!(out.status.code(),Some(64),"{args:?}");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(stderr.starts_with("solventc: ") && stderr.contains(why),"{args:?}: {stderr}");
        assert!(out.stdout.is_empty(),"{args:?}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// **An empty Boolean of a swept body reads its volume, 0** (#618): the #585 wheel, cut by its star
/// over a whole period, shares nothing with the star, so the common of the two is built with no
/// material — `overlap.volume = 0`, as a static one's empty common reads — while a name the source
/// does not have still names nothing.
#[test]
fn a_swept_bodys_empty_common_reads_volume_zero() {
    let dir = std::env::temp_dir().join(format!("solventc-overlap-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("overlap.sv");
    std::fs::write(&source,"\
unit mm
use std
use std.solids (cut, common)
use std.place (vertical, coords)
use std.motion (turns)
in std.front {
  construction stem := vertical line(std.origin, hint((0, 10)))
  length(10mm) stem
  wc := point hint((-50, 0))
  std.origin distance(-50mm, along: u) wc
  construction spindle := vertical line(wc, hint((-50, 10)))
  length(10mm) spindle
}
in std.top {
  repeat 4 as k {
    a := point hint((30 * cos(90deg * k) - 4 * sin(90deg * k), 30 * sin(90deg * k) + 4 * cos(90deg * k)))
    b := point hint((30 * cos(90deg * k) + 4 * sin(90deg * k), 30 * sin(90deg * k) - 4 * cos(90deg * k)))
    c := point hint((4 * cos(90deg * k + 45deg) * sqrt(2), 4 * sin(90deg * k + 45deg) * sqrt(2)))
    a coords(du: 30mm * cos(90deg * k) - 4mm * sin(90deg * k), dv: 30mm * sin(90deg * k) + 4mm * cos(90deg * k)) std.top
    b coords(du: 30mm * cos(90deg * k) + 4mm * sin(90deg * k), dv: 30mm * sin(90deg * k) - 4mm * cos(90deg * k)) std.top
    c coords(du: 4mm * sqrt(2) * cos(90deg * k - 45deg), dv: 4mm * sqrt(2) * sin(90deg * k - 45deg)) std.top
  }
  plus := face(c[0], b[0], a[0], c[1], b[1], a[1], c[2], b[2], a[2], c[3], b[3], a[3], -> close)
  wo := point
  wo coincident wc
  rim := circle(center: wo) hint(r: 40)
  radius(40mm) rim
}
star := solid(std.solids.Prism(plus, from: -10mm, to: 0mm))
tool_turn := frame
tool_turn turns(1) stem
wheel_turn := frame
wheel_turn turns(-4 / 6) spindle
blank := solid(std.solids.Prism(face(rim), from: -8mm, to: -2mm))
space := solid({ p | some t in (0deg, 540deg): p in star at(under: tool_turn, seen_from: wheel_turn) t })
wheel := solid(blank)
space cut wheel
overlap := solid(wheel)
star common overlap
").unwrap();
    let path = source.to_str().unwrap();
    let out = run(&[path,"--where","overlap.volume","--where","overlapp.volume"]);
    assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(said.contains("  overlap.volume = 0\n"),"{said}");
    assert!(said.contains("  where overlapp.volume: the source names nothing there\n"),"{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A driving deflection is said driven** (#510 S1): the library's sized cantilever solves to
/// the depth its tip sinks 4mm at, and `solventc` says the requirement is driven and held, and
/// the unknown it sized.
#[test]
fn a_driven_deflection_is_said() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../examples/sized_cantilever.sv");
    let out = run(&[path, "--where", "h"]);
    assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
    let said = String::from_utf8_lossy(&out.stdout);
    for line in [
        "  scenario `tip_load`: deflection(end, along: down) is 4mm ± 0mm: driven == 4mm, held\n",
        "DOF 0\n",
        "  h = 58.4804\n",
    ] {
        assert!(said.contains(line),"{line}\n{said}");
    }
}

/// A PNG `solventc --png` wrote, read back: its width, its height and its pixels, three bytes
/// each.  Only what the writer makes is read (8-bit truecolour, filter 0, fixed-code deflate
/// blocks), and the stream's own check is held to.
fn read_png(bytes: &[u8]) -> (usize, usize, Vec<u8>) {
    assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n", "a PNG's signature");
    let (mut at, mut size, mut idat) = (8, (0, 0), Vec::new());
    while at < bytes.len() {
        let n = u32::from_be_bytes(bytes[at..at + 4].try_into().unwrap()) as usize;
        let (kind, data) = (&bytes[at + 4..at + 8], &bytes[at + 8..at + 8 + n]);
        match kind {
            b"IHDR" => {
                let word = |k: usize| u32::from_be_bytes(data[k..k + 4].try_into().unwrap()) as usize;
                size = (word(0), word(4));
                assert_eq!(&data[8..], &[8, 2, 0, 0, 0], "8-bit truecolour, not interlaced");
            }
            b"IDAT" => idat.extend_from_slice(data),
            _ => {}
        }
        at += 12 + n;
    }
    let raw = inflate(&idat[2..idat.len() - 4]);
    let (mut a, mut b) = (1u32, 0u32);
    for &x in &raw {
        a = (a + x as u32) % 65521;
        b = (b + a) % 65521;
    }
    assert_eq!(((b << 16) | a).to_be_bytes(), idat[idat.len() - 4..], "the zlib stream's Adler-32");
    let (w, h) = size;
    assert_eq!(raw.len(), h * (3 * w + 1), "a scanline a row, each led by its filter");
    let mut rgb = Vec::with_capacity(3 * w * h);
    for row in raw.chunks_exact(3 * w + 1) {
        assert_eq!(row[0], 0, "filter 0");
        rgb.extend_from_slice(&row[1..]);
    }
    (w, h, rgb)
}

/// Deflate's fixed-code blocks (RFC 1951), which are all `--png` writes.
fn inflate(data: &[u8]) -> Vec<u8> {
    let mut bit = 0usize;
    let mut take = |n: usize| -> usize {
        let mut v = 0;
        for k in 0..n {
            v |= ((data[bit / 8] >> (bit % 8)) as usize & 1) << k;
            bit += 1;
        }
        v
    };
    const LENGTH: [(usize, usize); 29] = [(3, 0), (4, 0), (5, 0), (6, 0), (7, 0), (8, 0), (9, 0),
        (10, 0), (11, 1), (13, 1), (15, 1), (17, 1), (19, 2), (23, 2), (27, 2), (31, 2), (35, 3),
        (43, 3), (51, 3), (59, 3), (67, 4), (83, 4), (99, 4), (115, 4), (131, 5), (163, 5),
        (195, 5), (227, 5), (258, 0)];
    let mut out = Vec::new();
    loop {
        let last = take(1) == 1;
        match take(2) {
            1 => loop {
                // a code is read its most significant bit first
                let mut code = 0;
                let mut symbol = None;
                for len in 1..=9 {
                    code = code << 1 | take(1);
                    symbol = match (len, code) {
                        (7, 0..=23) => Some(256 + code),
                        (8, 0x30..=0xbf) => Some(code - 0x30),
                        (8, 0xc0..=0xc7) => Some(280 + code - 0xc0),
                        (9, 0x190..=0x1ff) => Some(144 + code - 0x190),
                        _ => None,
                    };
                    if symbol.is_some() { break; }
                }
                match symbol.expect("a fixed code") {
                    s @ 0..=255 => out.push(s as u8),
                    256 => break,
                    s => {
                        let (base, extra) = LENGTH[s - 257];
                        let len = base + take(extra);
                        let k = (0..5).fold(0, |c, _| c << 1 | take(1));
                        let (base, extra) = if k < 4 { (k + 1, 0) } else {
                            let extra = k / 2 - 1;
                            ((2 + (k & 1)) << extra | 1, extra)
                        };
                        let d = base + take(extra);
                        for _ in 0..len {
                            out.push(out[out.len() - d]);
                        }
                    }
                }
            },
            t => panic!("--png writes no deflate block of type {t}"),
        }
        if last { return out; }
    }
}

/// The colour at the middle of a picture.
fn middle((w, h, rgb): &(usize, usize, Vec<u8>)) -> [u8; 3] {
    let k = 3 * (h / 2 * w + w / 2);
    [rgb[k], rgb[k + 1], rgb[k + 2]]
}

/// Two prisms on one axis, the narrow one standing out of the wide one's top.
const NESTED: &str = "\
unit mm
use std
use std.solids (cut, common)
in std.top {
  hub := point
  fix((0mm, 0mm)) hub
  wide_rim := radius(30mm) circle(center: hub)
  narrow_rim := radius(8mm) circle(center: hub)
  wide := solid(std.solids.Prism(face(wide_rim), from: -5mm, to: 5mm))
  narrow := solid(std.solids.Prism(face(narrow_rim), from: 0mm, to: 20mm))
}
";

/// `--png` keeps, at each pixel, what is nearest the eye (#541): from above, the narrow prism at
/// the middle, drawn as it is drawn alone; from below, the wide one.  Which is drawn first does
/// not decide it, so a painter's order cannot pass both.  A part keeps its instance's colour in
/// a cutaway, and the picture is fitted to what it draws, its longer side `--size`.
#[test]
fn a_png_keeps_what_is_nearest_the_eye() {
    let dir = std::env::temp_dir().join(format!("solventc-png-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("nested.sv");
    std::fs::write(&source, NESTED).unwrap();
    let draw = |name: &str, extra: &[&str]| {
        let png = dir.join(format!("{name}.png"));
        let mut args = vec![source.to_str().unwrap(), "--no-diagnose", "--size", "300", "--png",
                            png.to_str().unwrap()];
        args.extend_from_slice(extra);
        let out = run(&args);
        assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
        read_png(&std::fs::read(png).unwrap())
    };
    let above = draw("above", &["--view", "top"]);
    assert_eq!((above.0, above.1), (300, 300), "a round part seen square on is a square picture");
    let below = draw("below", &["--view", "-90,-90"]);
    let narrow = middle(&draw("narrow", &["--view", "top", "--solid", "narrow"]));
    let wide_below = middle(&draw("wide_below", &["--view", "-90,-90", "--solid", "wide"]));
    let wide_above = middle(&draw("wide_above", &["--view", "top", "--solid", "wide"]));
    let paper = [250, 250, 250];
    assert!(narrow != paper && wide_below != paper && narrow != wide_below);
    assert_eq!(middle(&above), narrow, "from above, the narrow prism is nearest");
    assert_eq!(middle(&below), wide_below, "from below, the wide prism is nearest");
    assert_eq!(middle(&draw("cutaway", &["--view", "top", "--hide", "narrow"])), wide_above,
               "hidden, the narrow prism lets the wide one through, its colour its own");
    // fitted to the narrow prism, the wide one is drawn past it to every corner (#904 C12): the
    // corners are paper where the wide prism is what the picture is fitted to
    let corners = |(w, h, rgb): &(usize, usize, Vec<u8>)| [(0, 0), (w - 1, 0), (0, h - 1), (w - 1, h - 1)]
        .map(|(x, y)| { let k = 3 * (y * w + x); [rgb[k], rgb[k + 1], rgb[k + 2]] });
    let zoomed = draw("zoomed", &["--view", "top", "--zoom", "narrow"]);
    assert_eq!((zoomed.0, zoomed.1, middle(&zoomed)), (300, 300, narrow));
    assert_eq!((corners(&zoomed), corners(&above)), ([wide_above; 4], [paper; 4]));
    // what it is fitted to fills it as it does alone, and with both named it is the whole picture
    let across = |p: &(usize, usize, Vec<u8>)| p.2[3 * p.0 * (p.1 / 2)..3 * p.0 * (p.1 / 2 + 1)]
        .as_chunks::<3>().0.iter().filter(|c| **c == narrow).count();
    assert_eq!(across(&zoomed), across(&draw("only", &["--view", "top", "--solid", "narrow"])));
    assert_eq!(draw("both", &["--view", "top", "--zoom", "narrow,wide"]), above);
    // a name to zoom to that names nothing the picture draws is refused, and nothing written
    let none = dir.join("none.png");
    for more in [&["--zoom", "nothing"][..], &["--hide", "narrow", "--zoom", "narrow"]] {
        let mut args = vec![source.to_str().unwrap(), "--no-diagnose", "--png", none.to_str().unwrap()];
        args.extend_from_slice(more);
        let out = run(&args);
        assert_eq!(out.status.code(), Some(1), "{more:?}");
        assert!(String::from_utf8_lossy(&out.stderr).contains("no solid drawn is called"), "{more:?}");
        assert!(!none.exists(), "{more:?}");
    }
    // an edge is drawn round the wide prism's rim: dark ink across a row through the middle
    let (w, h, rgb) = &above;
    let row = &rgb[3 * w * (h / 2)..3 * w * (h / 2 + 1)];
    assert!(row.as_chunks::<3>().0.iter().any(|p| p.iter().all(|&c| c < 120)), "an edge at the rim");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **`--png` inks the edges the workspace does** (#668): a round's run-out is the lighter tangent
/// ink, where the picture drew it as a crease, and a crease is dark.  The block is looked at square
/// on the face it is rounded all along, so the rectangle where the rounds leave that face stands
/// clear of every other edge: light the whole way round.
#[test]
fn a_png_inks_a_rounds_run_out_lighter_than_a_crease() {
    let dir = std::env::temp_dir().join(format!("solventc-png-tangent-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("rounded.sv");
    std::fs::write(&source, "unit mm\nuse std\nuse std.solids\nuse std.rounds (round)\nin std.front {\n  \
        a := point hint((0, 0))\n  b := point hint((40, 0))\n  c := point hint((40, 20))\n  d := point hint((0, 20))\n  \
        fix((0, 0)) a\n  fix((40, 0)) b\n  fix((40, 20)) c\n  fix((0, 20)) d\n  l1 := line(a, b)\n  l2 := line(b, c)\n  \
        l3 := line(c, d)\n  l4 := line(d, a)\n}\nblock := solid(std.solids.Prism(face(l1, l2, l3, l4), from: -10, to: 0))\n\
        block.near round(r: 4mm) block\n").unwrap();
    let png = dir.join("rounded.png");
    let out = run(&[source.to_str().unwrap(), "--no-diagnose", "--size", "460", "--view", "front", "--png",
                    png.to_str().unwrap()]);
    assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
    let (w, h, rgb) = read_png(&std::fs::read(&png).unwrap());
    // the outline is 40 across where the picture stops being paper, so the run-out is 4 in from it
    let row = |x: &usize| rgb[3 * (h / 2 * w + x)..][..3] != [250; 3];
    let (left, right) = ((0..w).find(row).unwrap(), (0..w).rev().find(row).unwrap());
    let per = (right - left) as f64 / 40.0;
    let at = |x: f64, y: f64| [w as f64 / 2.0 + x * per, h as f64 / 2.0 + y * per];
    let ink = |[x, y]: [f64; 2]| {
        let k = 3 * (y as usize * w + x as usize);
        [rgb[k], rgb[k + 1], rgb[k + 2]]
    };
    let found = |p: [f64; 2], c: [u8; 3]| (-2..=2).any(|dx| (-2..=2).any(|dy|
        ink([p[0] + dx as f64, p[1] + dy as f64]) == c));
    let (edge, tangent) = ([43, 47, 53], [143, 149, 157]);
    for k in -6..=6 {
        let t = k as f64 / 7.0;
        for (what, p) in [("side", at(16.0, 6.0 * t)), ("top", at(16.0 * t, -6.0))] {
            assert!(found(p, tangent) && !found(p, edge), "{what} {k}: the run-out is tangent");
        }
    }
    // and where two of the rounds meet at a corner is a crease
    for (x, y) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
        for d in [1.0, 2.0, 3.0] {
            assert!(found(at(x * (16.0 + d), y * (6.0 + d)), edge), "({x}, {y}) + {d}: the crease is dark");
        }
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// A part file draws its `preview` (#541): the engine's head opened alone, about the world's
/// origin, as the workspace opens it.
#[test]
fn a_part_file_draws_its_preview() {
    let dir = std::env::temp_dir().join(format!("solventc-png-part-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let png = dir.join("head.png");
    let out = run(&[&doc("engine/head.sv"), "--no-diagnose", "--size", "240", "--png",
                    png.to_str().unwrap()]);
    assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
    let (w, h, rgb) = read_png(&std::fs::read(&png).unwrap());
    assert_eq!(w.max(h), 240);
    let inked = rgb.as_chunks::<3>().0.iter().filter(|p| **p != [250, 250, 250]).count();
    assert!(inked > w * h / 4, "the head fills its picture: {inked} of {} pixels", w * h);
    std::fs::remove_dir_all(dir).unwrap();
}

/// What `--png` refuses: an eye it cannot read, a section moved by no length, a name to hide that
/// names nothing, and a drawing rather than a model.
#[test]
fn a_png_is_refused_what_it_cannot_draw() {
    let out = run(&[&doc("solid_pulley.sv"), "--png", "x.png", "--view", "askew"]);
    assert_eq!(out.status.code(), Some(64));
    assert!(String::from_utf8_lossy(&out.stderr).contains("--view needs front, back, right, left, top, bottom, isometric"));
    let out = run(&[&doc("solid_pulley.sv"), "--png", "x.png", "--section", "top@deep"]);
    assert_eq!(out.status.code(), Some(64));
    assert!(String::from_utf8_lossy(&out.stderr).contains("--section moves a plane by a length"));
    for (plane, why) in [("w=5mm", "--section puts a plane across x, y or z, not `w`"),
                         ("y=deep", "--section puts a plane across an axis at a length"),
                         ("y=0±0mm", "--section keeps a slab a length either side of its plane"),
                         ("top+-", "--section keeps a slab a length either side of its plane")] {
        let out = run(&[&doc("solid_pulley.sv"), "--png", "x.png", "--section", plane]);
        assert_eq!(out.status.code(), Some(64), "{plane}");
        assert!(String::from_utf8_lossy(&out.stderr).contains(why), "{plane}: {}",
                String::from_utf8_lossy(&out.stderr));
    }
    let dir = std::env::temp_dir().join(format!("solventc-png-refused-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let png = dir.join("p.png");
    let out = run(&[&doc("solid_pulley.sv"), "--no-diagnose", "--png", png.to_str().unwrap(),
                    "--hide", "nothing_here"]);
    assert_eq!(out.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&out.stderr).contains("no solid called `nothing_here` to hide"));
    // nor a name to zoom to that names nothing, or nothing the picture draws
    for more in [&["--zoom", "nothing_here"][..], &["--solid", "belt", "--zoom", "wheel"]] {
        let mut args = vec!["--no-diagnose", "--png", png.to_str().unwrap()];
        args.extend_from_slice(more);
        let source = doc("solid_pulley.sv");
        args.insert(0, &source);
        let out = run(&args);
        assert_eq!(out.status.code(), Some(1), "{more:?}");
    }
    assert!(!png.exists(), "nothing is written");
    std::fs::remove_dir_all(dir).unwrap();
}

/// A drawing's `--png` is its sheet (#319): the page's own shape at the size asked, a line where
/// the sheet draws one and white where it draws nothing, each output its own size, beside the SVG
/// of the same run.
#[test]
fn a_drawings_sheet_is_a_png() {
    let dir = std::env::temp_dir().join(format!("solventc-sheet-png-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("square.sv"), "use std\nin std.front {\n  a := point hint((0, 0))\n  \
        b := point hint((40, 0))\n}\nab := line(a, b)\nfix((0, 0)) a\nfix((40, 0)) b\n").unwrap();
    let source = dir.join("square.svd");
    std::fs::write(&source, "model m from \"square.sv\"\nsheet s {\n  size (100mm, 50mm)\n  \
        sketch v(m) at (30mm, 25mm)\n  label \"HH\" at (10mm, 10mm)\n  \
        style m.ab { color: #0000ff }\n}\n").unwrap();
    let at = |name: &str| dir.join(name).to_str().unwrap().to_owned();
    let out = run(&[source.to_str().unwrap(), "--sheet", "s", "--output", &at("s.svg"),
                    "--png", &at("s.png"), "--size", "400", "--png", &at("big.png")]);
    assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
    let (w, h, rgb) = read_png(&std::fs::read(at("s.png")).unwrap());
    assert_eq!((w, h), (400, 200), "the page's shape, its longer side as asked");
    let big = read_png(&std::fs::read(at("big.png")).unwrap());
    assert_eq!((big.0, big.1), (1200, 600), "an output told no size takes the default");
    let ink = |x: usize, y: usize| &rgb[3 * (y * w + x)..3 * (y * w + x) + 3];
    let blue = |x: usize, y: usize| ink(x, y)[2] > 200 && ink(x, y)[0] < 90;
    // the line is 40 mm long at four pixels a millimetre, level, in the page's middle
    let row = (0..h).max_by_key(|&y| (0..w).filter(|&x| blue(x, y)).count()).unwrap();
    let drawn = (0..w).filter(|&x| blue(x, row)).count();
    assert!((155..=170).contains(&drawn), "the line is drawn {drawn} px long");
    assert_eq!(ink(w - 1, h - 1), [255, 255, 255], "the page is white");
    assert!((0..60).any(|y| (30..80).any(|x| ink(x, y)[2] < 128)), "the label is lettered");
    assert!(std::fs::read_to_string(at("s.svg")).unwrap().starts_with("<svg"));
    // what only a model answers is refused by name, and nothing is written
    for (flags, why) in [(vec!["--stl", "x.stl"], "export selects geometry from a .sv model"),
                         (vec!["--png", "x.png", "--view", "top"], "`--view` says how a .sv model"),
                         (vec!["--solid", "a", "--png", "x.png"], "`--solid` says how a .sv model")] {
        let file = at(flags.iter().find(|f| f.starts_with("x.")).unwrap());
        let mut args = vec![source.to_str().unwrap()];
        args.extend(flags.iter().map(|f| if f.starts_with("x.") { file.as_str() } else { f }));
        let out = run(&args);
        assert_eq!(out.status.code(), Some(1), "{flags:?}");
        assert!(String::from_utf8_lossy(&out.stderr).contains(why), "{flags:?}: {}",
                String::from_utf8_lossy(&out.stderr));
        assert!(!std::path::Path::new(&file).exists());
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// The picture refuses an element it does not know, so the library's sheets — solids, sections,
/// curves, dimensions, prose — are each drawn whole, and none of their views runs off its paper
/// (#1373).
#[test]
fn the_librarys_sheets_are_pictured() {
    let dir = std::env::temp_dir().join(format!("solventc-sheets-png-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    for name in ["solid_flange", "solid_pulley", "bracket", "belt_wrap", "nurbs", "portal_frame", "house"] {
        let png = dir.join(format!("{name}.png"));
        let out = run(&[&doc(&format!("{name}.svd")), "--png", png.to_str().unwrap(), "--size", "300"]);
        let said = String::from_utf8_lossy(&out.stderr);
        assert_eq!(out.status.code(), Some(0), "{name}: {said}");
        assert!(!said.contains("D002"), "{name}: {said}");
        let (w, h, rgb) = read_png(&std::fs::read(&png).unwrap());
        assert_eq!(w.max(h), 300);
        assert!(rgb.iter().any(|&c| c < 200), "{name} has ink");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// `--section` cuts what a picture draws, the side its plane's normal points to taken away: from
/// above, the nested prisms cut by the top plane through the world's origin leave the wide prism's
/// cut face, hatched, and nothing of the narrow one, which stands all in front of the plane — so
/// the picture is the wide prism's alone, cut the same, byte for byte, as if the narrow one were
/// hidden.  Kept the other way (`-top`), the narrow prism stands whole in the middle.  A plane
/// moved past everything leaves nothing: the run fails and writes nothing, as it does for a plane
/// the document does not have.
#[test]
fn a_section_takes_away_what_is_in_front_of_its_plane() {
    let dir = std::env::temp_dir().join(format!("solventc-png-section-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("nested.sv");
    std::fs::write(&source, NESTED).unwrap();
    let draw = |name: &str, extra: &[&str]| -> Result<(usize, usize, Vec<u8>), String> {
        let png = dir.join(format!("{name}.png"));
        let mut args = vec![source.to_str().unwrap(), "--no-diagnose", "--size", "300", "--view",
                            "top", "--png", png.to_str().unwrap()];
        args.extend_from_slice(extra);
        let out = run(&args);
        let stderr = String::from_utf8_lossy(&out.stderr).to_string();
        if out.status.code() != Some(0) {
            assert!(!png.exists(), "a refused picture is not written");
            return Err(stderr);
        }
        Ok(read_png(&std::fs::read(png).unwrap()))
    };
    let cut = draw("cut", &["--section", "top"]).unwrap();
    assert_eq!(cut, draw("alone", &["--section", "top", "--hide", "narrow"]).unwrap(),
               "what a section takes away whole is drawn as if hidden");
    let whole = draw("whole", &["--solid", "wide"]).unwrap();
    // a stretch of the row through the middle: the wide prism's top flat and one colour, its cut
    // face hatched and more than one
    let stretch = |(w, h, rgb): &(usize, usize, Vec<u8>)| -> std::collections::BTreeSet<[u8; 3]> {
        let row = &rgb[3 * w * (h / 2)..3 * w * (h / 2 + 1)];
        row.as_chunks::<3>().0[w / 2 - 20..w / 2 + 20].iter().copied().collect()
    };
    assert_eq!(stretch(&whole).len(), 1, "a flat face seen square on is one colour");
    assert!(stretch(&cut).len() > 1, "a cut face is hatched");
    assert_ne!(middle(&draw("kept", &["--section", "-top"]).unwrap()), middle(&cut),
               "kept the other way, the narrow prism stands whole in the middle");
    let past = draw("past", &["--section", "top@-30mm"]).unwrap_err();
    assert!(past.contains("the section takes away everything there is to draw"), "{past}");
    let none = draw("none", &["--section", "nowhere"]).unwrap_err();
    assert!(none.contains("`nowhere` is not a model plane"), "{none}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// `--section AXIS=LENGTH` (#657) is the plane square to a world axis at that length, facing the
/// eye: what is nearer the eye taken away, so the cut is seen.  From above, `z=0` is `top`; from
/// below it is `-top`, byte for byte; a length in another unit is the same length (`z=0.5cm` is
/// `top@5mm`).
#[test]
fn a_section_across_an_axis_faces_the_eye() {
    let dir = std::env::temp_dir().join(format!("solventc-png-across-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("nested.sv");
    std::fs::write(&source, NESTED).unwrap();
    let draw = |name: &str, view: &str, section: &str| {
        let png = dir.join(format!("{name}.png"));
        let out = run(&[source.to_str().unwrap(), "--no-diagnose", "--size", "300", "--view", view,
                        "--png", png.to_str().unwrap(), "--section", section]);
        assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
        read_png(&std::fs::read(png).unwrap())
    };
    assert_eq!(draw("z-above", "top", "z=0"), draw("top", "top", "top"));
    assert_eq!(draw("z-below", "bottom", "z=0"), draw("-top", "bottom", "-top"));
    assert_ne!(draw("z-below", "bottom", "z=0"), draw("top-below", "bottom", "top"),
               "from below, the side taken away is the one below");
    assert_eq!(draw("z-cm", "top", "z=0.5cm"), draw("top-5", "top", "top@5mm"));
    std::fs::remove_dir_all(dir).unwrap();
}

/// `--section PLANE±LENGTH` (#657) keeps a slab that thick either side of the plane: the nested
/// prisms kept 2 mm either side of the plane through their axis are, from above, a strip 4 mm
/// across their 60 mm, and from the front the face the slab's near side cuts, hatched.
#[test]
fn a_slab_keeps_a_thickness_either_side() {
    let dir = std::env::temp_dir().join(format!("solventc-png-slab-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("nested.sv");
    std::fs::write(&source, NESTED).unwrap();
    let draw = |name: &str, view: &str, section: &str| {
        let png = dir.join(format!("{name}.png"));
        let out = run(&[source.to_str().unwrap(), "--no-diagnose", "--size", "300", "--view", view,
                        "--png", png.to_str().unwrap(), "--section", section]);
        assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
        read_png(&std::fs::read(png).unwrap())
    };
    let inked_rows = |(w, h, rgb): &(usize, usize, Vec<u8>)| (0..*h).filter(|y| {
        rgb[3 * w * y..3 * w * (y + 1)].as_chunks::<3>().0.iter().any(|p| *p != [250, 250, 250])
    }).count();
    let strip = draw("strip", "top", "y=0±2mm");
    assert_eq!((strip.0, strip.1), (300, 150), "fitted to what is kept, its aspect clamped");
    // 4 mm at the scale 60 mm takes across 276 pixels, and an edge's width either side
    let rows = inked_rows(&strip);
    assert!((14..=26).contains(&rows), "a strip 4 mm wide: {rows} rows inked");
    assert_eq!(strip, draw("ascii", "top", "y=0+-2mm"), "`+-` is `±`");
    let half = draw("half", "top", "y=0");
    assert!(inked_rows(&half) > 2 * rows, "a half-space keeps half the disc");
    let front = draw("front", "front", "y=0±2mm");
    let (w, h, rgb) = &front;
    let row = &rgb[3 * w * (h / 2)..3 * w * (h / 2 + 1)];
    let colours: std::collections::BTreeSet<[u8; 3]> =
        row.as_chunks::<3>().0[w / 2 - 20..w / 2 + 20].iter().copied().collect();
    assert!(colours.len() > 1, "the slab's near face is cut, and hatched");
    std::fs::remove_dir_all(dir).unwrap();
}

/// A star handle swept through a wheel's place, and a block beside it (#614): the star's round
/// tips and fillets leave the sweep's field a crease the mesher cannot protect.
const STAR_WHEEL: &str = "\
unit mm
use std
use std.solids (cut, common)
use std.place (vertical)
use std.shapes
use std.motion (turns)

interface StarSizes {
  span: Length, waist: Length, tip_r: Length, fillet_r: Length
}

component StarOutline(top: plane, s: StarSizes) {
  in top {
    hub := point
    hub coincident top.origin
    ring 4 about hub {
      tip_c := point hint((s.span / 2 - s.tip_r, 0))
      fillet_c := point hint(((s.waist / 2 + s.fillet_r) / sqrt(2),
                              (s.waist / 2 + s.fillet_r) / sqrt(2)))
      apex := point hint((s.span / 2, 0))
      hub distance(s.waist / 2 + s.fillet_r) fillet_c
      line(fillet_c, tip_c) equal line(fillet_c, next.tip_c)
      ccw(hub, tip_c, fillet_c)
      apex in(t == s.span / (s.span - 2 * s.tip_r)) line(hub, tip_c)
      p1 := point hint((tip_c.x, s.tip_r))
      p2 := point hint((fillet_c.x - 0.2 * s.fillet_r, fillet_c.y - 0.98 * s.fillet_r))
      p3 := point hint((fillet_c.x - 0.98 * s.fillet_r, fillet_c.y - 0.2 * s.fillet_r))
      p4 := point hint((s.tip_r, tip_c.x))
      tip_half := arc(center: tip_c, start: apex, end: p1)
      side := line(p1, p2)
      fillet := arc(center: fillet_c, start: p3, end: p2)
      next_side := line(p3, p4)
      next_tip_half := arc(center: next.tip_c, start: p4, end: next.apex)
      radius(s.fillet_r) fillet
      side tangent(at: p1) tip_half
      side tangent(at: p2) fillet
      next_side tangent(at: p1) fillet
      next_side tangent(at: p2) next_tip_half
      ccw(p1, p2, tip_c)
      ccw(p2, p1, fillet_c)
      ccw(p3, p4, next.tip_c)
      ccw(p4, p3, fillet_c)
    }
    hub distance(s.span / 2 - s.tip_r, along: u) tip_c[0]
    hub level(v) tip_c[0]
    outline := face(tip_half[0], side[0], fillet[0], next_side[0], next_tip_half[0],
                    tip_half[1], side[1], fillet[1], next_side[1], next_tip_half[1],
                    tip_half[2], side[2], fillet[2], next_side[2], next_tip_half[2],
                    tip_half[3], side[3], fillet[3], next_side[3], next_tip_half[3])
  }
}

in std.front {
  construction stem := vertical line(std.origin, hint((0, 10)))
  length(10mm) stem
  wc := point hint((-60, 0))
  std.origin distance(-60mm, along: u) wc
  construction spindle := vertical line(wc, hint((-60, 10)))
  length(10mm) spindle
}
top := plane
fix(origin == (0mm, 0mm, -1.1mm)) top
fix(dir == (1, 0, 0)) top.u
fix(dir == (0, 1, 0)) top.v
plan := StarOutline(top, s: {span: 74.2mm, waist: 25.8mm, tip_r: 3.25mm, fillet_r: 4mm})
star := solid(std.solids.Prism(plan.outline, from: -16mm, to: 0mm))
handle_turn := frame
handle_turn turns(1) stem
wheel_turn := frame
wheel_turn turns(-4 / 6) spindle
space := solid({ p | some t in (0deg, 540deg): p in star at(under: handle_turn, seen_from: wheel_turn) t })
in std.top {
  bc := point hint((-60, 70))
  fix((-60mm, 70mm)) bc
  bsq := std.shapes.CenteredRectangle(bc, w: 10mm, h: 10mm)
}
block := solid(std.solids.Prism(face(bsq.loop), from: 0mm, to: 10mm))
";

/// The wheel the star's sweep cuts, of the planar subtraction class: its field fails the mesher
/// as the sweep's does, and the kernel builds it exactly in a tenth of a second.
const STAR_WHEEL_CUT: &str = "\
in std.top {
  wo := point
  wo coincident wc
  rim := radius(46.1mm) circle(center: wo)
}
wheel := solid(std.solids.Prism(face(rim), from: -15.6mm, to: -0.6mm))
space cut wheel
";

/// **A swept object is pictured from its exact build** (#614), as the workspace replaces its
/// field's preview with it: the star wheel is drawn alone and beside the block, each in its own
/// colour, and the run exits 0.
#[test]
fn a_swept_object_is_pictured_from_its_exact_build() {
    let dir = std::env::temp_dir().join(format!("solventc-png-swept-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("star_wheel.sv");
    std::fs::write(&source, format!("{STAR_WHEEL}{STAR_WHEEL_CUT}")).unwrap();
    let draw = |name: &str, extra: &[&str]| {
        let png = dir.join(format!("{name}.png"));
        let mut args = vec![source.to_str().unwrap(), "--no-diagnose", "--no-progress", "--size",
                            "240", "--view", "top", "--png", png.to_str().unwrap()];
        args.extend_from_slice(extra);
        let out = run(&args);
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert_eq!(out.status.code(), Some(0), "{name}: {stderr}");
        assert!(!stderr.contains("could not be protected"), "{name}: {stderr}");
        read_png(&std::fs::read(png).unwrap())
    };
    let (wheel, block) = (middle(&draw("wheel", &["--solid", "wheel"])),
                          middle(&draw("block", &["--solid", "block"])));
    let paper = [250, 250, 250];
    assert!(wheel != paper && block != paper && wheel != block, "{wheel:?} {block:?}");
    let (_, _, rgb) = draw("both", &[]);
    let count = |c: [u8; 3]| rgb.as_chunks::<3>().0.iter().filter(|p| **p == c).count();
    assert!(count(wheel) > 4 * count(block) && count(block) > 0,
            "the wheel drawn beside the block: {} of the wheel's pixels, {} of the block's",
            count(wheel), count(block));
    std::fs::remove_dir_all(dir).unwrap();
}

/// A cone carried past a whole turn about the vertical and kept only where a block it never reaches
/// stands, beside another block.
const NOWHERE: &str = "\
unit mm
use std
use std.solids (common)
use std.place (vertical)
use std.shapes
use std.motion (turns)
in std.front {
  construction stem := vertical line(std.origin, hint((0, 10)))
  length(10mm) stem
}
in std.top {
  a := point
  fix((20mm, 0mm)) a
  top := point
  fix((20mm, 10mm)) top
  wide := point
  fix((24mm, 0mm)) wide
  thin := point
  fix((21mm, 10mm)) thin
  mid := line(a, top)
  end := line(top, thin)
  slope := line(thin, wide)
  base := line(wide, a)
  half := face(mid, end, slope, base)
  b := point hint((-60, 70))
  fix((-60mm, 70mm)) b
  bsq := std.shapes.CenteredRectangle(b, w: 10mm, h: 10mm)
  c := point hint((60, 70))
  fix((60mm, 70mm)) c
  csq := std.shapes.CenteredRectangle(c, w: 10mm, h: 10mm)
}
tool := solid(std.solids.Revolution(half, about: mid))
turn := frame
turn turns(1) stem
swept := solid({ p | some t in (0deg, 400deg): p in tool at(under: turn) t })
far := solid(std.solids.Prism(face(csq.loop), from: 0mm, to: 10mm))
space := solid(swept)
far common space
block := solid(std.solids.Prism(face(bsq.loop), from: 0mm, to: 10mm))
";

/// **A picture missing a solid fails, naming it** (#614): a sweep no kernel builds exactly (a cone
/// turned about a line square to its axis), with no material for its field's mesher to find a boundary of, is left out of the picture — said
/// against the picture with its solid's name, the rest still drawn and written, and the run
/// exits 1, so a picture with a part missing is never taken for the whole.
#[test]
fn a_picture_missing_a_solid_fails_naming_it() {
    let dir = std::env::temp_dir().join(format!("solventc-png-missing-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("nowhere.sv");
    std::fs::write(&source, NOWHERE).unwrap();
    let png = dir.join("p.png");
    let path = png.to_str().unwrap();
    let out = run(&[source.to_str().unwrap(), "--no-diagnose", "--no-progress", "--size", "120",
                    "--png", path]);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(1), "{stderr}");
    assert!(stderr.contains(&format!("solventc: {path}: `space`: ")), "{stderr}");
    let (_, _, rgb) = read_png(&std::fs::read(&png).unwrap());
    assert!(rgb.as_chunks::<3>().0.iter().any(|p| *p != [250, 250, 250]), "the block is drawn");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A picture of nothing says what emptied it** (#1056): a body two solids standing apart leave
/// no material was "the section takes away everything there is to draw", with no section asked.
/// It is refused in the words its export is, naming the statement; beside a solid that is there,
/// the picture is drawn and the empty one said.
#[test]
fn a_picture_of_an_empty_solid_says_what_emptied_it() {
    let dir = std::env::temp_dir().join(format!("solventc-empty-picture-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (source,png) = (dir.join("apart.sv"),dir.join("apart.png"));
    std::fs::write(&source,"unit mm\nuse std\nuse std.solids (common)\nin std.top {\n  a := point\n  \
        fix((0, 0)) a\n  b := point\n  fix((50, 0)) b\n  c := circle(center: a) hint(r: 5)\n  \
        radius(5mm) c\n  d := circle(center: b) hint(r: 5)\n  radius(5mm) d\n}\n\
        p := solid(std.solids.Prism(face(c), from: 0mm, to: 5mm))\n\
        q := solid(std.solids.Prism(face(d), from: 0mm, to: 5mm))\n\
        body := solid(p)\nq common body\n\
        peg := solid(std.solids.Prism(face(c), from: 10mm, to: 15mm))\n").unwrap();
    let (source,png) = (source.to_str().unwrap(),png.to_str().unwrap());
    let why = "`body` is empty: `q common body` leaves no material, so there is nothing to draw";
    let out = run(&[source,"--png",png,"--solid","body"]);
    let said = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(),Some(1),"{said}");
    assert!(said.contains(why) && !said.contains("section"),"{said}");
    assert!(!std::path::Path::new(png).exists(),"a refused picture is not written");
    let out = run(&[source,"--png",png]);
    let said = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(),Some(0),"{said}");
    assert!(said.contains(why) && std::path::Path::new(png).exists(),"{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **`--build` builds every body and says which are empty** (#1056): a check builds none, so a
/// body its own statements leave no material passes it and is met by the export.  Asked, the run
/// names the statement that emptied each, a cutter's too — the plate it would have cut is there and
/// uncut — and fails; a document whose bodies are sound says so and does not.
#[test]
fn building_every_body_names_the_empty_ones() {
    let dir = std::env::temp_dir().join(format!("solventc-all-built-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("apart.sv");
    let written = |rest: &str| std::fs::write(&source,format!("unit mm\nuse std\nuse std.solids (common, cut)\n\
        in std.top {{\n  a := point\n  fix((0, 0)) a\n  b := point\n  fix((50, 0)) b\n  \
        c := circle(center: a) hint(r: 5)\n  radius(5mm) c\n  d := circle(center: b) hint(r: 5)\n  \
        radius(5mm) d\n}}\np := solid(std.solids.Prism(face(c), from: 0mm, to: 5mm))\n\
        q := solid(std.solids.Prism(face(d), from: 0mm, to: 5mm))\n{rest}")).unwrap();
    let path = source.to_str().unwrap();
    written("body := solid(p)\nq common body\n\
        plate := solid(std.solids.Prism(face(c), from: 10mm, to: 15mm))\n\
        tool := solid(p)\nq common tool\ntool cut plate\n");
    let out = run(&[path]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.code() == Some(0) && !said.contains("empty"),"a check builds nothing: {said}");
    let out = run(&[path,"--build"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert_eq!(out.status.code(),Some(1),"{said}");
    assert!(said.contains("build: 3 solids: 2 empty"),"{said}");
    for (at,why) in [(16,"`body`"),(19,"`tool`")] {
        let word = why.trim_matches('`');
        let line = format!("{why} ({path}:{at}:1) is empty: `q common {word}` leaves no material");
        assert!(said.contains(&line),"{line}: {said}");
    }
    let out = run(&[path,"--build","--json"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.code() == Some(1) && said.contains("\"build\"")
        && said.contains("`q common body` leaves no material"),"{said}");
    written("body := solid(p)\n");
    let out = run(&[path,"--build"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.code() == Some(0) && said.contains("build: 2 solids: each holds material"),"{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A piece that holds no point is said** (#993): a region united with a body or cut from it whose
/// bounds have no point in common changes nothing, and the body is built as though the statement
/// were not there. `--build` names it and fails; an export and a picture say it against what they
/// write, the exit unchanged; a piece that holds material says nothing.
#[test]
fn a_piece_that_holds_no_point_is_said() {
    let dir = std::env::temp_dir().join(format!("solventc-empty-piece-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("slab.sv");
    // the slab over the block's top, within the block's walls: its height, and which of its sides
    let written = |up: &str| std::fs::write(&source,format!("unit mm\nuse std\nuse std.solids (union)\n\
        in std.top {{\n  a := point\n  fix((0, 0)) a\n  b := point\n  fix((40, 0)) b\n  c := point\n  \
        fix((40, 30)) c\n  d := point\n  fix((0, 30)) d\n  south := line(a, b)\n  east := line(b, c)\n  \
        north := line(c, d)\n  west := line(d, a)\n}}\n\
        block := solid(std.solids.Prism(face(south, east, north, west), from: 0mm, to: 10mm))\n\
        slab := solid({{ p | p not in block.near.side; p distance({up}, side: outside) block.near\n\
        p in block.south.side; p in block.east.side; p in block.north.side; p in block.west.side\n\
        p {} block.far.side }})\nbody := solid(block)\nslab union body\n",
        if up == "<= 5mm" { "in" } else { "not in" })).unwrap();
    let path = source.to_str().unwrap();
    let [step,png] = ["p.step","p.png"].map(|f| dir.join(f).to_str().unwrap().to_string());
    let files = [path,"--no-check","--no-progress","--size","120","--solid","body","--step",&step,"--png",&png];
    let why = "is empty: its bounds have no point in common";
    written("<= 6mm");
    let out = run(&[path,"--build"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.code() == Some(1) && said.contains(&format!("`slab` ({path}:19:1) {why}")),"{said}");
    let out = run(&files);
    let said = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(),Some(0),"{said}");
    for file in [&step,&png] {
        let line = format!("solventc: {file}: `slab` {why}, so it adds nothing to `body` and takes nothing away");
        assert_eq!(said.matches(&line).count(),1,"{line}: {said}");
    }
    written("<= 5mm");
    let out = run(&[path,"--build"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.code() == Some(0) && said.contains("each holds material"),"{said}");
    let out = run(&files);
    let said = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.code() == Some(0) && !said.contains("empty"),"{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A check that built no solid says so, and what does** (#1056): one line, a note, in the text
/// and in `--json`, the exit and `--lint` as they were.  Nothing is said of a document with no
/// solid, of one that does not solve, or where a solid was built: a claim judged, a picture, an
/// export, a cut list, `--build`.
#[test]
fn a_check_that_builds_no_solid_says_so() {
    let dir = std::env::temp_dir().join(format!("solventc-none-built-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("part.sv");
    let path = source.to_str().unwrap();
    let png = dir.join("p.png");
    let step = dir.join("p.step");
    let note = "note: no solid was built: --build checks that each one builds and holds material";
    let drawn = "unit mm\nuse std\nuse std.solids\nin std.top {\n  a := point\n  fix((0, 0)) a\n  \
        c := circle(center: a) hint(r: 5)\n  radius(5mm) c\n}\n";
    let solid = format!("{drawn}p := solid(std.solids.Prism(face(c), from: 0mm, to: 5mm))\n");
    let claimed = format!("{solid}q := solid(std.solids.Prism(face(c), from: 6mm, to: 9mm))\n\
        claim p clear(0.5mm) q\n");
    let stuck = format!("{solid}radius(6mm) c\n");
    // a round is lowered for what is asked to build it, and never to say that nothing was (#1875)
    let rounded = format!("{solid}part := solid(p)\npart.p.near round(r: 1mm) part.p.c\n")
        .replace("use std.solids\n","use std.solids\nuse std.rounds (round)\n");
    let picture = ["--size","60","--png",png.to_str().unwrap()];
    let export = ["--step",step.to_str().unwrap()];
    let cases: [(&str,&[&str],i32,bool); 15] = [
        (&solid,&[],0,true), (&solid,&["--lint"],0,true), (&solid,&["--no-diagnose"],0,true),
        (&claimed,&["--no-check"],0,true),
        (&claimed,&[],0,false), (&solid,&["--build"],0,false), (&solid,&["--parts"],0,false),
        (&solid,&picture,0,false), (&solid,&export,0,false),
        (drawn,&[],0,false), (&stuck,&[],2,false),
        (&rounded,&[],0,true), (&rounded,&["--no-check"],0,true),
        (&rounded,&["--build"],0,false), (&rounded,&export,0,false),
    ];
    for (text,args,exit,said) in cases {
        std::fs::write(&source,text).unwrap();
        let out = run(&[&[path],args].concat());
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert_eq!((out.status.code(),stdout.matches(note).count()),(Some(exit),said as usize),
            "{args:?}: {stdout}{}",String::from_utf8_lossy(&out.stderr));
        let out = run(&[&[path,"--json"],args].concat());
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert_eq!(stdout.contains("\"notes\"") && stdout.contains(&note[6..]),said,"{args:?}: {stdout}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// A rod of radius 5 mm with its end's rim rounded by a ball of 7: no such round exists.
const ROD: &str = "unit mm\nuse std\nuse std.solids\nuse std.rounds (round)\nin std.top {\n  o := point\n  \
    fix((0, 0)) o\n  c := circle(center: o)\n  radius(5mm) c\n}\n\
    rod := solid(std.solids.Prism(face(c), from: 0mm, to: 20mm))\npart := solid(rod)\n\
    part.rod.near round(r: 7mm) part.rod.c\n";

/// **A picture of a solid not built says so** (#762): a bracket whose round the lowering refuses
/// (`refused_post(false)`) is drawn without it (#961) — the picture written, the run not failed —
/// and said against the picture as not built, in the words an export refuses it with; so a quick
/// look (`--no-check --png`) is not read as "this builds".  A glTF and a faceted STL read from its
/// field say it against their files; a solid the kernel builds (a block shelled, open
/// through a face) is drawn with nothing said.
#[test]
fn a_picture_of_a_solid_not_built_says_so() {
    let dir = std::env::temp_dir().join(format!("solventc-png-unbuilt-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("block.sv");
    let [png, glb, stl] = ["p.png", "p.glb", "p.stl"].map(|f| dir.join(f).to_str().unwrap().to_string());
    let (refused, solid, why) = refused_post(false);
    std::fs::write(&source, refused).unwrap();
    let out = run(&[source.to_str().unwrap(), "--no-check", "--no-progress", "--size", "120",
                    "--png", &png, "--gltf", &glb, "--stl-backend", "mesh", "--stl", &stl]);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(0), "{stderr}");
    for path in [&png, &glb, &stl] {
        let how = if path == &png { "without a round or a chamfer" } else { "from its material field" };
        let said = format!("solventc: {path}: `{solid}` is drawn {how}, not built: ");
        assert!(stderr.contains(&said), "{path}: {stderr}");
        assert!(std::fs::metadata(path).is_ok_and(|m| m.len() > 0), "{path} written");
    }
    assert!(stderr.contains(why), "{stderr}");
    // but where its round cannot exist (a rod's end rounded wider than the rod), the two files end
    // at once with that reason, none written, and no field meshed for them (#1731)
    std::fs::write(&source, ROD).unwrap();
    for path in [&glb, &stl] { std::fs::remove_file(path).unwrap(); }
    let out = run(&[source.to_str().unwrap(), "--no-check", "--progress", "--solid", "part", "--gltf", &glb,
                    "--solid", "part", "--stl-backend", "mesh", "--stl", &stl]);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(1), "{stderr}");
    assert_eq!(stderr.matches("solventc: `part` is not written: no such shape exists, not built: ").count(), 2, "{stderr}");
    assert!(!stderr.contains("material field") && !stderr.contains("evaluated part"), "{stderr}");
    for path in [&glb, &stl] { assert!(!std::path::Path::new(path).exists(), "{path} written"); }
    // built, nothing is said
    let block = "unit mm\nuse std\nuse std.solids (cut, common)\nuse std.rounds (shell)\nin std.front {\n\
        \x20 b0 := point\n  b1 := point\n  b2 := point\n  b3 := point\n\
        \x20 fix((0, 0)) b0\n  fix((40, 0)) b1\n  fix((40, 24)) b2\n  fix((0, 24)) b3\n\
        \x20 (south := line(b0, b1)) -> (east := line(b1, b2)) -> (north := line(b2, b3)) -> \
        (west := line(b3, b0)) -> close\n  outline := face(south, east, north, west)\n}\n\
        block := solid(std.solids.Prism(outline, from: -12mm, to: 0))\n";
    std::fs::write(&source, format!("{block}block.north shell(t: 2mm) block\n")).unwrap();
    let out = run(&[source.to_str().unwrap(), "--no-check", "--no-progress", "--size", "120",
                    "--png", &png]);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(0), "{stderr}");
    assert!(!stderr.contains("not built"), "{stderr}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A picture of a part whose round cannot exist is the part without it** (#961): a pocket's floor
/// rounded wider than its corners is drawn as the same document with no such round is, to the
/// pixel, and said so with the reason; where nothing is refused, nothing is said.
#[test]
fn a_picture_leaves_out_a_round_that_cannot_exist() {
    let dir = std::env::temp_dir().join(format!("solventc-png-without-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let corner = include_str!("../../examples/rounds/corner.sv");
    let drawn = |name: &str, src: String| {
        let (source, png) = (dir.join(format!("{name}.sv")), dir.join(format!("{name}.png")));
        std::fs::write(&source, src).unwrap();
        let out = run(&[source.to_str().unwrap(), "--no-check", "--no-progress", "--size", "240", "--png", png.to_str().unwrap()]);
        let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
        assert_eq!(out.status.code(), Some(0), "{stderr}");
        (std::fs::read(&png).unwrap(), stderr)
    };
    let (over, said) = drawn("over", corner.replace("\nr := 5mm", "\nr := 6mm"));
    let (bare, quiet) = drawn("bare", corner.replace("plate.pocket.far round(r: r) plate.pocket", ""));
    let (round, _) = drawn("round", corner.to_string());
    assert!(over == bare && over != round, "the part without its round: {said}");
    assert_eq!(said.matches("is drawn without a round or a chamfer that cannot exist, not built: ").count(), 1, "{said}");
    assert!(said.contains("tighter than the ball") && !quiet.contains("drawn without"), "{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A picture of a rod whose rim no ball rounds** (#961's fifth item): the rim of a rod of radius 5
/// rounded with a ball of 7, which stands nowhere within it, and two rounds not built yet (a post's
/// under a tilted lid, a bracket's fill across a slot), each drawn to the pixel as the same document without the round, at once — the field of
/// the first ran a minute and a half and closed on nothing — with the reason printed; and refused as
/// before by what exports it.
#[test]
fn a_picture_of_a_part_whose_round_is_refused_is_the_part_without_it() {
    let dir = std::env::temp_dir().join(format!("solventc-round-refused-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let rod = "unit mm\nuse std\nuse std.solids\nuse std.rounds (round)\nin std.top {\n  o := point\n\
        \x20 fix((0, 0)) o\n  c := circle(center: o)\n  radius(5mm) c\n}\n\
        rod := solid(std.solids.Prism(face(c), from: 0mm, to: 20mm))\npart := solid(rod)\n\
        part.rod.near round(r: 7mm) part.rod.c\n";
    // (each statement that rounds, with its line)
    let line = |text: &str, from: &str| {
        let i = text.rfind(from).expect("the round");
        text[i..].split_inclusive('\n').next().unwrap().to_string()
    };
    let (post, bracket) = (refused_post(true), refused_post(false));
    let cannot = "drawn without a round or a chamfer that cannot exist, not built: ";
    let not_yet = "drawn without a round or a chamfer, not built: ";
    for (text, round, name, said, why) in [
        (rod.to_string(), line(rod, "part.rod.near round"), "part", cannot, "no ball of that radius stands"),
        (post.0.clone(), line(&post.0, "drum.lid round"), post.1, not_yet, post.2),
        (bracket.0.clone(), line(&bracket.0, "  body.foot round"), bracket.1, not_yet, bracket.2),
    ] {
        let [source, png, step] = ["p.sv", "p.png", "p.step"].map(|f| dir.join(f).to_str().unwrap().to_string());
        let clock = std::time::Instant::now();
        let drawn = |text: &str| {
            std::fs::write(&source, text).unwrap();
            let out = run(&[&source, "--no-check", "--no-progress", "--size", "120", "--png", &png]);
            let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
            assert_eq!(out.status.code(), Some(0), "{stderr}");
            (std::fs::read(&png).unwrap(), stderr)
        };
        let (bare, quiet) = drawn(&text.replace(&round, ""));
        let (picture, stderr) = drawn(&text);
        assert!(picture == bare, "{name}: the part without its round: {stderr}");
        assert!(stderr.contains(&format!("`{name}` is {said}")) && stderr.contains(why), "{stderr}");
        assert!(!quiet.contains("drawn without"), "{quiet}");
        assert!(clock.elapsed().as_secs_f64() < 30.0, "{name}: {:?}", clock.elapsed());
        let out = run(&[&source, "--no-check", "--solid", name, "--step", &step]);
        assert_ne!(out.status.code(), Some(0), "{name}: exported");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A measure of a stand-in says so, first** (#996): `--where` asked of a solid whose exact build
/// is refused measures its material field's surface, which takes the run's time; the refusal is
/// said before that refinement starts — ahead of the measures, on one stream — and `--timings`
/// gives the time to the stand-in, not to a build: `meshed bracket.body from its material field,
/// its exact build refused`.  The bracket's round is refused by the lowering at once
/// (`refused_post(false)`).
#[test]
fn a_measure_of_a_solid_not_built_says_so_before_it_is_measured() {
    let dir = std::env::temp_dir().join(format!("solventc-where-unbuilt-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("bracket.sv");
    let (refused, solid, why) = refused_post(false);
    std::fs::write(&source, refused).unwrap();
    // both streams into one file, in the order written
    let said = dir.join("said.txt");
    let file = std::fs::File::create(&said).unwrap();
    let volume = format!("{solid}.volume");
    let status = Command::new(env!("CARGO_BIN_EXE_solventc"))
        .args([source.to_str().unwrap(), "--no-check", "--no-progress", "--where", &volume, "--timings"])
        .stdout(file.try_clone().unwrap()).stderr(file).status().expect("solventc runs");
    let text = std::fs::read_to_string(&said).unwrap();
    assert_eq!(status.code(), Some(0), "{text}");
    let ahead = text.find(&format!("solventc: --where: `{solid}` is drawn from its material field, not built: "))
        .unwrap_or_else(|| panic!("the stand-in said: {text}"));
    assert!(text[ahead..].contains(why), "and why: {text}");
    let measured = text.find(&format!("  {volume} = ")).unwrap_or_else(|| panic!("measured: {text}"));
    assert!(ahead < measured, "said before it is measured: {text}");
    assert_eq!(text.matches("is drawn from its material field").count(), 1, "said once: {text}");
    // and that the number is the mesh's
    assert!(text.contains(&format!("note: the volume and the areas of `{solid}` are read off a mesh \
                                    of it, near and not exact")), "{text}");
    assert!(text.contains(&format!("meshed {solid} from its material field, its exact build refused")), "{text}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// A post 14 high on an arc of radius 5 closed by three sides just inside its circle, whose arc's
/// rim is rounded to the post's own radius under a lid tilted 20° (`tilted`): the kernel refuses it
/// (the ball stands still on a stretch of a loop that comes back within the two sides the stretch
/// ends on, past it, #961's refusal).  Closed by one flat, a D, it was the refusal here until the
/// ball's dome was carried past the flat and cut off there (#994), and is built.  Else `bracket.sv`
/// with a short slot across its crease, along it, in place of its slots: the lowering refuses its
/// fill (each run ends on one of the slot's round ends, which its section reaches past).  (The D
/// square-topped was the lowering's refusal here until #962 item 3 carried its ring round to the
/// middle of the flat and built it.)  With the solid pictured and the words an export of it
/// refuses it in.
fn refused_post(tilted: bool) -> (String, &'static str, &'static str) {
    if !tilted {
        let src = include_str!("../../examples/rounds/bracket.sv");
        let slots = src.find("  // a slot along the foot").unwrap();
        let fill = src.find("  body.foot round").unwrap();
        let slot = "  slot := Block(x0: 5.5mm, x1: 6.5mm, y0: -1mm, y1: 1mm, z0: -1mm, z1: 7mm)\n  \
            slot.body cut body\n  near := Post(x: 6mm, y: -1mm, d: 1mm, z0: -1mm, z1: 7mm)\n  \
            near.body cut body\n  far := Post(x: 6mm, y: 1mm, d: 1mm, z0: -1mm, z1: 7mm)\n  \
            far.body cut body\n";
        return (format!("{}{slot}{}", &src[..slots], &src[fill..]), "bracket.body",
                "a run its curved end does not cut off")
    }
    let lid = "across := axis hint(dir: (0, 1, 0))\nacross parallel std.y\n\
        u := axis hint(dir: (0.94, 0, -0.34))\nu perpendicular across\nu angle(20deg, about: std.y) std.x\n\
        slant := plane(u: u, v: across)\nfix(origin == (0mm, 0mm, 10mm)) slant\n\
        in slant {\n  p := point\n  q := point\n  r := point\n  s := point\n\
        \x20 fix((-20, -20)) p\n  fix((20, -20)) q\n  fix((20, 20)) r\n  fix((-20, 20)) s\n\
        \x20 (pq := line(p, q)) -> (qr := line(q, r)) -> (rs := line(r, s)) -> (sp := line(s, p)) -> close\n}\n\
        lid := solid(std.solids.Prism(face(pq, qr, rs, sp), from: 0mm, to: 30mm))\nlid cut drum\n";
    (format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.solids (cut, union, common)\n\
        use std.rounds (round)\nin std.top {{\n  o := point\n  fix((0, 0)) o\n  a := point\n  fix((3, -4)) a\n\
        \x20 b := point\n  fix((3, 4)) b\n  side := arc(center: o, start: b, end: a) hint(r: 5)\n\
        \x20 c := point\n  fix((4.5, -2)) c\n  d := point\n  fix((4.5, 2)) d\n\
        \x20 lower := line(a, c)\n  flat := line(c, d)\n  upper := line(d, b)\n}}\n\
        post := solid(std.solids.Prism(face(side, lower, flat, upper), from: 0mm, to: 14mm))\n\
        drum := solid(post)\n{lid}drum.lid round(r: 5mm) drum.post.side\n"), "drum",
     "a rolled round: the ball between `post.side` with `lid.far` stands still, and their meeting \
      ends where `post.upper` cuts across it: their meeting comes back within the faces it ends on past it")
}

/// `refused_post(tilted)` exported and pictured in `dir`: the export refuses it, and the picture
/// says that refusal once, before the solid's evaluation (which meshes its field) is done, is
/// written, and is done within `bound` seconds.
fn refused_post_pictured(dir: &std::path::Path, tilted: bool, bound: f64) {
    let (text, solid, why) = refused_post(tilted);
    let source = dir.join("post.sv");
    let png = dir.join("post.png").to_str().unwrap().to_string();
    std::fs::write(&source, text).unwrap();
    let step = dir.join("post.step").to_str().unwrap().to_string();
    let out = run(&[source.to_str().unwrap(), "--no-check", "--solid", solid, "--step", &step]);
    assert!(String::from_utf8_lossy(&out.stderr).contains(why), "{}", String::from_utf8_lossy(&out.stderr));
    let clock = std::time::Instant::now();
    let out = run(&[source.to_str().unwrap(), "--no-check", "--progress", "--size", "120", "--png", &png]);
    let took = clock.elapsed().as_secs_f64();
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(0), "{stderr}");
    assert!(std::fs::metadata(&png).is_ok_and(|m| m.len() > 0), "written");
    let said = format!("solventc: {png}: `{solid}` is drawn without a round or a chamfer, not built: ");
    assert_eq!(stderr.matches(&said).count(), 1, "said once: {stderr}");
    let line = stderr.lines().find(|l| l.starts_with(&said)).unwrap();
    assert!(line.contains(why), "{line}");
    // said before the field is meshed, which the solid's evaluation is
    let evaluated = stderr.find(&format!("evaluated {solid} in")).expect("the evaluation said");
    assert!(stderr.find(&said).unwrap() < evaluated, "{stderr}");
    assert!(took < bound, "{took} s");
}

/// **A picture of a solid whose round is refused says so first, and is drawn in bounded time**
/// (#961): the lowering's refusal of a run its curved end does not cut off is said against the
/// picture before its field is meshed (`--progress` puts it before the solid's evaluation is done),
/// once, and the picture is written; the field's round, read from a distance field rather than by
/// a search at every value, is meshed in seconds (a D post's refused round took 18–25 s natively
/// before, about 2.5 s after).  A round the kernel builds is drawn with nothing said.
#[test]
fn a_picture_of_a_refused_round_says_so_first_and_is_drawn_in_bounded_time() {
    let dir = std::env::temp_dir().join(format!("solventc-png-round-refused-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    refused_post_pictured(&dir, false, 60.0);
    let png = dir.join("dome.png").to_str().unwrap().to_string();
    let out = run(&[&doc("rounds/dome.sv"), "--no-check", "--no-progress", "--size", "120", "--png", &png]);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(0), "{stderr}");
    assert!(!stderr.contains("not built"), "{stderr}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// The same for #961's own refusal, the kernel's: a ball standing still on a stretch of a loop.
/// Natively about 6 s where it took about a minute; under the test profile 10–30 s.
#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, 10–30 s: a refused rolled round pictured from its field")]
fn a_picture_of_a_round_the_kernel_refuses_says_so_first_and_is_drawn_in_bounded_time() {
    let dir = std::env::temp_dir().join(format!("solventc-png-kernel-refused-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    refused_post_pictured(&dir, true, 180.0);
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A sliver the solid holds is said against each file and picture** (#836): a bore ending 1 µm
/// over a pocket's ceiling leaves a strip of its walls 1 µm tall, which the STEP, the STL and the
/// picture are each written with and said against, in the core's words — the solid, the faces, the
/// first by name and how thin, and a point — the exit unchanged. Ending 10 nm over it, the end is
/// on the ceiling and nothing is said.
#[test]
fn a_sliver_is_said_against_each_file_and_picture() {
    let dir = std::env::temp_dir().join(format!("solventc-sliver-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("pockets.sv");
    let pockets = |step: &str| format!("unit mm\nuse std\nuse std.solids (cut)\nuse std.shapes\nin std.front {{\n\
        \x20 outer := std.shapes.CenteredRectangle(std.origin, w: 40mm, h: 30mm)\n\
        \x20 wide := std.shapes.CenteredRectangle(std.origin, w: 20mm, h: 10mm)\n\
        \x20 tall := std.shapes.CenteredRectangle(std.origin, w: 10mm, h: 20mm)\n}}\n\
        block := solid(std.solids.Prism(face(outer.loop), from: -10mm, to: 10mm))\n\
        pocket := solid(std.solids.Prism(face(wide.loop), from: -20mm, to: 0mm))\n\
        bore := solid(std.solids.Prism(face(tall.loop), from: -20mm, to: 0mm + {step}))\n\
        pocket cut block\nbore cut block\nbase := solid(block)\n");
    let [step, stl, png] = ["p.step", "p.stl", "p.png"].map(|f| dir.join(f).to_str().unwrap().to_string());
    std::fs::write(&source, pockets("0.001mm")).unwrap();
    let ask = [source.to_str().unwrap(), "--no-check", "--no-progress", "--size", "120", "--solid", "base",
               "--step", &step, "--stl", &stl, "--png", &png];
    let out = run(&ask);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(0), "{stderr}");
    for path in [&step, &stl, &png] {
        let said = format!("solventc: {path}: `base` holds 2 faces thinner than the export's 10.000 µm: the first, `bore.");
        assert!(stderr.contains(&said), "{path}: {stderr}");
        assert!(std::fs::metadata(path).is_ok_and(|m| m.len() > 0), "{path} written");
    }
    assert!(stderr.contains("1.000 µm across"), "{stderr}");
    std::fs::write(&source, pockets("0.00001mm")).unwrap();
    let out = run(&ask);
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(0), "{stderr}");
    assert!(!stderr.contains("holds"), "{stderr}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A solid read in its plane is said** (#510 S2): the corpus's Kirsch plate, `plane stress
/// plate` in its scenario, has its factor of safety said under the scenario — kept — and a
/// buckling asked of it says why it has none; the document still exits 0.
#[test]
fn a_plane_reading_is_said() {
    let dir = std::env::temp_dir().join(format!("solventc-plane-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("kirsch.sv");
    let kirsch = include_str!("../../examples/analysis/kirsch.sv")
        .replace("  claim safety(plate) <= 1.03 * steel.yield / (kt * sigma)\n",
                 "  claim safety(plate) <= 1.03 * steel.yield / (kt * sigma)\n  \
                  claim buckling(plate) >= 1\n");
    let le1 = concat!(env!("CARGO_MANIFEST_DIR"), "/../examples/analysis/nafems_le1.sv");
    let stress = String::from_utf8_lossy(&run(&[le1]).stdout).into_owned();
    let line = stress.lines().find(|l| l.starts_with("  scenario `le1`: stress(d, along: std.z) is "));
    assert!(line.is_some_and(|l| l.contains("MPa ± ") && l.ends_with(", kept")), "{stress}");
    std::fs::write(&source,kirsch).unwrap();
    let path = source.to_str().unwrap();
    let out = run(&[path]);
    assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
    let said = String::from_utf8_lossy(&out.stdout);
    let safety = said.lines().find(|l| l.starts_with("  scenario `pull`: safety(plate) is "));
    assert!(safety.is_some_and(|l| l.ends_with(", kept")), "{said}");
    assert!(said.contains("  scenario `pull`: buckling(plate) has no answer: `plate` is read in \
its plane, and a plate buckles out of its plane, which it has no move for\n"),"{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A solid read in three dimensions is said** (#510 S3): Euler's column of the corpus, its
/// buckling factor with the error estimated beside it, each claim kept; `--json` gives each
/// answer's `error`.
#[test]
fn a_solid_reading_is_said() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../examples/analysis/column.sv");
    let out = run(&[path]);
    assert_eq!(out.status.code(),Some(0),"{}",String::from_utf8_lossy(&out.stderr));
    let said = String::from_utf8_lossy(&out.stdout);
    let lines: Vec<&str> =
        said.lines().filter(|l| l.starts_with("  scenario `press`: buckling(strut) is ")).collect();
    assert_eq!(lines.len(), 2, "{said}");
    assert!(lines.iter().all(|l| l.contains(" ± ") && l.ends_with(", kept")), "{said}");
    let json = String::from_utf8_lossy(&run(&[path,"--json"]).stdout).into_owned();
    assert!(json.contains("\"error\": ") && !json.contains("\"error\": null"),"{json}");
}

/// **`--solid` picks a block's copy by the name the language reads** (#904 A14): copy 1 of the
/// `pin` a `repeat` in the instance `box` makes is `box.pin[1]`, and the `body` of its `planet`
/// `box.planet[1].body`, never the key with the block's statement id; a name left without the
/// copy's index says the copies, and one that names nothing the objects there are.
#[test]
fn solid_picks_a_blocks_copy_by_its_index() {
    let dir = std::env::temp_dir().join(format!("solventc-copy-names-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("box.sv");
    std::fs::write(&source, "unit mm\nuse std\nuse std.solids\n\
        component Gear(c: point) {\n  in std.top {\n    r := radius(3mm) circle(center: c)\n    \
        body := solid(std.solids.Prism(face(r), from: 0, to: 4mm))\n  }\n}\n\
        component Box(n: Int) {\n  repeat n as k {\n    in std.top {\n      c := point\n      \
        fix((10 * k, 0)) c\n      r := radius(1mm) circle(center: c)\n      \
        pin := solid(std.solids.Prism(face(r), from: 0, to: 6mm))\n      planet := Gear(c)\n    \
        }\n  }\n}\nbox := Box(n: 3)\n").unwrap();
    let (source, stl) = (source.to_str().unwrap(), dir.join("x.stl"));
    let stl = stl.to_str().unwrap();
    for name in ["box.pin[1]", "box.planet[1].body"] {
        let out = run(&[source, "--no-diagnose", "--stl", stl, "--solid", name]);
        assert_eq!(out.status.code(), Some(0), "{name}: {}", String::from_utf8_lossy(&out.stderr));
        let bytes = std::fs::read(stl).unwrap();
        assert!(bytes.starts_with(format!("solvent {name}\0").as_bytes()), "{name}");
    }
    let out = run(&[source, "--no-diagnose", "--stl", stl, "--solid", "box.pin"]);
    let said = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(1), "{said}");
    assert!(said.contains("`box.pin[0]`, `box.pin[1]`, `box.pin[2]`"), "{said}");
    let out = run(&[source, "--no-diagnose", "--stl", stl, "--solid", "box.peg"]);
    let said = String::from_utf8_lossy(&out.stderr);
    assert!(said.contains("no solid called `box.peg`: the objects are ")
            && said.contains("`box.planet[2].body`") && !said.contains('#'), "{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A solid asked about whose build is refused says why** (#994): `--where part` over a band
/// rounded where the disc it stands on reaches back over its seams printed "the source names
/// nothing there", though the source names `part`; it prints the refusal, the core's words.
#[test]
fn a_refused_solid_asked_about_says_its_refusal() {
    let dir = std::env::temp_dir().join(format!("solventc-refused-where-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("band.sv");
    std::fs::write(&source,"\
unit mm
use std
use std.solids
use std.solids (union)
use std.rounds (round)
in std.front {
  o := point
  fix((0.000000000000000, 0.000000000000000)) o
  A := point
  fix((-19.283628290596180, 22.981333293569339)) A
  B := point
  fix((19.283628290596180, 22.981333293569339)) B
  ca := point
  fix((-28.925442435894272, 34.471999940354010)) ca
  cb := point
  fix((28.925442435894272, 34.471999940354010)) cb
  ct := point
  fix((0.000000000000000, 15.000000000000000)) ct
  t1 := point
  fix((-16.482214527277044, 26.095480423620984)) t1
  t2 := point
  fix((16.482214527277044, 26.095480423620984)) t2
  eo := circle(center: o) hint(r: 30)
  fix(r == 30mm) eo
  a1 := arc(center: ca, start: A, end: t1) hint(r: 15.0)
  a2 := arc(center: ct, start: t2, end: t1) hint(r: 19.868897341174694)
  a3 := arc(center: cb, start: t2, end: B) hint(r: 15.0)
  k := line(A, B)
  sg := face(k, a3, a2, a1)
}
disc := solid(std.solids.Prism(face(eo), from: -20mm, to: 20mm))
band := solid(std.solids.Prism(sg, from: -10mm, to: 10mm))
part := solid(disc)
band union part
part.band.near round(r: 2mm) part.band
given := {whole: part}
").unwrap();
    let out = run(&[source.to_str().unwrap(),"--where","part.volume"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(!said.contains("names nothing there"),"{said}");
    assert!(said.contains("  where part.volume: `part` is not built: ") && said.contains("back over the section there"),
        "{said}");
    // and asked by the member of a group that names it (#904 B9)
    let out = run(&[source.to_str().unwrap(),"--where","given.whole.volume"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert!(!said.contains("names nothing there"),"{said}");
    assert!(said.contains("  where given.whole.volume: `part` is not built: "),"{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A reader that has gone stops nothing** (#1056): `solventc … | head -1` closes the pipe while
/// the report is still being written.  The run ends as it would have, its files written and its
/// exit code its own, with no panic — the report's pipe closed, and the messages' too.
#[test]
fn a_closed_pipe_is_no_panic() {
    use std::io::Read;
    use std::process::Stdio;
    let dir = std::env::temp_dir().join(format!("solventc-closed-pipe-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("peg.sv");
    std::fs::write(&source,"unit mm\nuse std\nuse std.solids\nuse std.solids (cut)\nin std.top {\n  o := point\n  \
        fix((0, 0)) o\n  c := circle(center: o) hint(r: 5)\n  radius(5mm) c\n}\n\
        peg := solid(std.solids.Prism(face(c), from: 0mm, to: 5mm))\n").unwrap();
    for json in [false, true] {
        let stl = dir.join(format!("peg-{json}.stl"));
        let mut run = Command::new(env!("CARGO_BIN_EXE_solventc"));
        run.args([source.to_str().unwrap(),"--where","peg","--stl",stl.to_str().unwrap()]);
        if json { run.arg("--json"); }
        // the reader gone before a word is written
        let mut child = run.stdout(Stdio::piped()).stderr(Stdio::piped()).spawn().unwrap();
        drop(child.stdout.take());
        let mut said = String::new();
        child.stderr.take().unwrap().read_to_string(&mut said).unwrap();
        assert_eq!(child.wait().unwrap().code(),Some(0),"{said}");
        assert!(!said.contains("panicked"),"{said}");
        assert!(std::fs::metadata(&stl).unwrap().len() > 84,"the file is written all the same");
    }
    // and a refusal's exit is its own, with nobody reading why
    std::fs::write(&source,"unit mm\nnope nope nope\n").unwrap();
    let mut child = Command::new(env!("CARGO_BIN_EXE_solventc")).arg(source.to_str().unwrap())
        .stdout(Stdio::piped()).stderr(Stdio::piped()).spawn().unwrap();
    drop(child.stdout.take());
    drop(child.stderr.take());
    assert_eq!(child.wait().unwrap().code(),Some(1));
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A measure asked of a solid that is not built is no success** (#387): `--where` says why, led by
/// where the round that refused it is written, and the run exits 1, as JSON too.  A repeated
/// block's solids are asked for as a reference writes them, all of them by the block's name, and
/// one that is built is measured so.
#[test]
fn a_measure_of_a_solid_not_built_exits_non_zero_and_says_where() {
    let dir = std::env::temp_dir().join(format!("solventc-where-exit-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("bands.sv");
    std::fs::write(&source,"unit mm
use std
use std.solids (union)
use std.rounds (round)
in std.front {
  o := point
  fix((0.000000000000000, 0.000000000000000)) o
  A := point
  fix((-19.283628290596180, 22.981333293569339)) A
  B := point
  fix((19.283628290596180, 22.981333293569339)) B
  ca := point
  fix((-28.925442435894272, 34.471999940354010)) ca
  cb := point
  fix((28.925442435894272, 34.471999940354010)) cb
  ct := point
  fix((0.000000000000000, 15.000000000000000)) ct
  t1 := point
  fix((-16.482214527277044, 26.095480423620984)) t1
  t2 := point
  fix((16.482214527277044, 26.095480423620984)) t2
  eo := circle(center: o) hint(r: 30)
  fix(r == 30mm) eo
  a1 := arc(center: ca, start: A, end: t1) hint(r: 15.0)
  a2 := arc(center: ct, start: t2, end: t1) hint(r: 19.868897341174694)
  a3 := arc(center: cb, start: t2, end: B) hint(r: 15.0)
  k := line(A, B)
  sg := face(k, a3, a2, a1)
}
repeat 2 as i {
  disc := solid(std.solids.Prism(face(eo), from: -20mm, to: 20mm))
  band := solid(std.solids.Prism(sg, from: -10mm, to: 10mm))
  part := solid(disc)
  band union part
  part.band.near round(r: 2mm) part.band
}
").unwrap();
    let path = source.to_str().unwrap();
    let out = run(&[path,"--no-check","--where","part"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert_eq!(out.status.code(),Some(1),"{said}");
    for i in 0..2 {
        assert!(said.contains(&format!("  where part: `part[{i}]` is not built: 33:3: ")),"{i}: {said}");
    }
    assert!(!said.contains("names nothing there") && !said.contains('#'),"{said}");
    let json = run(&[path,"--no-check","--json","--where","part[1].volume"]);
    let why = String::from_utf8_lossy(&json.stderr);
    assert_eq!(json.status.code(),Some(1),"{why}");
    assert!(why.contains("solventc: --where part[1].volume: `part[1]` is not built: 33:3: "),"{why}");
    let out = run(&[path,"--no-check","--where","disc[1].volume"]);
    let said = String::from_utf8_lossy(&out.stdout);
    assert_eq!(out.status.code(),Some(0),"{said}");
    assert!(said.contains("  disc[1].volume = 113097"),"{said}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// A `use` is looked for as `NAME.sv`, `NAME.step`, then `NAME.stp` in each directory, the
/// document's own first and then its ancestors (#993 stage 2): in one directory the Solvent
/// document wins, and a nearer exchange file wins over a farther document.
#[test]
fn a_use_is_looked_for_as_sv_then_step_then_stp_nearest_first() {
    let dir = std::env::temp_dir().join(format!("solventc-step-order-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("parts")).unwrap();
    let step = std::fs::read(PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../cad-kernel/tests/step_file/drilled_ap214.step")).unwrap();
    let doc = dir.join("parts/doc.sv");
    std::fs::write(&doc, "unit mm\nuse dims\nw := dims.width\n").unwrap();
    let args = [doc.to_str().unwrap(), "--json", "--where", "w"];
    // the Solvent document beside, though an exchange file of the name lies beside it too
    std::fs::write(dir.join("parts/dims.sv"), "width := 20mm\n").unwrap();
    std::fs::write(dir.join("parts/dims.step"), &step).unwrap();
    std::fs::write(dir.join("parts/dims.stp"), &step).unwrap();
    let result = run(&args);
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stdout));
    assert!(String::from_utf8_lossy(&result.stdout).contains("w = 20 mm"));
    // the farther document does not stand in for the nearer exchange file: `dims` is the file's,
    // which has no `width`
    std::fs::remove_file(dir.join("parts/dims.sv")).unwrap();
    std::fs::write(dir.join("dims.sv"), "width := 30mm\n").unwrap();
    let result = run(&args);
    let out = String::from_utf8_lossy(&result.stdout);
    assert!(!result.status.success() && !out.contains("w = 30 mm"), "{out}");
    assert!(!out.contains("no module `dims`"), "the exchange file was read: {out}");
    // with no file of the name beside it, the ancestor's document is the module
    std::fs::remove_file(dir.join("parts/dims.step")).unwrap();
    std::fs::remove_file(dir.join("parts/dims.stp")).unwrap();
    let result = run(&args);
    assert!(String::from_utf8_lossy(&result.stdout).contains("w = 30 mm"));
    std::fs::remove_dir_all(dir).unwrap();
}

/// An exchange file's bytes that are not UTF-8 (Latin-1 in a string, as real files carry) do not
/// make it no module: its text is handed over lossily.  A module file that is there and does not
/// read is said, in the system's words beside its path, and nothing farther stands in for it.
#[test]
fn a_module_file_is_read_lossily_if_an_exchange_file_and_said_if_it_does_not_read() {
    let dir = std::env::temp_dir().join(format!("solventc-step-bytes-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("parts")).unwrap();
    let mut step = std::fs::read(PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../cad-kernel/tests/step_file/drilled_ap214.step")).unwrap();
    // the header's author, as a vendor's file names one
    let at = step.windows(8).position(|w| w == b"'Author'").unwrap();
    step.splice(at..at + 8, b"'M\xfcller'".iter().copied());
    std::fs::write(dir.join("parts/bracket.step"), &step).unwrap();
    let doc = dir.join("parts/doc.sv");
    std::fs::write(&doc, "unit mm\nuse bracket\n").unwrap();
    let result = run(&[doc.to_str().unwrap(), "--json"]);
    let out = String::from_utf8_lossy(&result.stdout);
    assert!(!out.contains("no module `bracket`"), "{out}");
    assert!(result.stderr.is_empty(), "{}", String::from_utf8_lossy(&result.stderr));

    // a Solvent document that is not UTF-8 is said, and the ancestor's copy does not stand in
    std::fs::write(dir.join("parts/dims.sv"), b"width := 20mm // M\xfcller\n").unwrap();
    std::fs::write(dir.join("dims.sv"), "width := 30mm\n").unwrap();
    std::fs::write(&doc, "unit mm\nuse dims\nw := dims.width\n").unwrap();
    let result = run(&[doc.to_str().unwrap(), "--json", "--where", "w"]);
    let (out, err) = (String::from_utf8_lossy(&result.stdout), String::from_utf8_lossy(&result.stderr));
    assert!(!result.status.success() && out.contains("no module `dims`"), "{out}");
    assert!(!out.contains("w = 30 mm"), "{out}");
    assert!(err.contains("parts/dims.sv: ") && err.to_lowercase().contains("utf-8"), "{err}");

    // and a drawing's loader keeps the rule: the model's module is said where it does not read,
    // once, and the ancestor's copy does not stand in for it
    let sheet = dir.join("parts/doc.svd");
    std::fs::write(&doc, "unit mm\nuse dims\nw := dims.width\nin std.top {\n  a := point\n  \
                          fix((0, 0)) a\n  b := point\n  fix((w, 0)) b\n  l := line(a, b)\n}\n")
        .unwrap();
    std::fs::write(&sheet, "model m from \"doc.sv\"\nsheet s { sketch top(m) at (40mm, 110mm) }\n")
        .unwrap();
    let svg = dir.join("parts/doc.svg");
    let result = run(&[sheet.to_str().unwrap(), "--output", svg.to_str().unwrap()]);
    let (out, err) = (String::from_utf8_lossy(&result.stdout), String::from_utf8_lossy(&result.stderr));
    assert!(!result.status.success() && !svg.exists(), "{out}{err}");
    assert!(err.contains("module `dims`: ") && err.contains("parts/dims.sv: ")
            && err.to_lowercase().contains("utf-8"), "{err}");
    assert_eq!(err.matches("dims.sv: ").count(), 1, "said once: {err}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A document is never its own module** (#993 stage 2): `foo.sv` saying `use foo` beside
/// `foo.step` reads the body the file gives, rather than finding itself first; a `use` only the
/// document itself would answer is a module there is none of (E070).
#[test]
fn a_document_named_like_the_file_it_reads_reads_the_file() {
    let dir = std::env::temp_dir().join(format!("solventc-own-name-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::copy(PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../cad-kernel/tests/step_file/drilled_ap214.step"), dir.join("foo.step")).unwrap();
    let doc = dir.join("foo.sv");
    std::fs::write(&doc, "unit mm\nuse foo\npart := solid(foo)\n").unwrap();
    let result = run(&[doc.to_str().unwrap(), "--where", "part.bounds"]);
    let out = String::from_utf8_lossy(&result.stdout);
    assert!(result.status.success() && out.contains("part.bounds.x1 = 40"), "{out}");
    let me = dir.join("self.sv");
    std::fs::write(&me, "unit mm\nuse self\n").unwrap();
    let out = run(&[me.to_str().unwrap()]);
    let out = String::from_utf8_lossy(&out.stderr);
    assert!(out.contains("E070") && out.contains("no module `self`"), "{out}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// **Every spelling of one file finds the same modules** (#1391): how a document's path is typed
/// — bare, `./`, by way of its parent, absolute — says nothing of which of its ancestors are
/// looked in, for a model, for one built, and for the model of a drawing.  A path is said back as
/// it was typed, the module's as the document's.
#[test]
fn every_spelling_of_a_document_finds_the_same_modules() {
    let dir = std::env::temp_dir().join(format!("solventc-spelling-{}", std::process::id()));
    let deep = dir.join("sub/deep");
    std::fs::create_dir_all(&deep).unwrap();
    let within = |at: &std::path::Path, args: &[&str]| Command::new(env!("CARGO_BIN_EXE_solventc"))
        .current_dir(at).args(args).output().expect("solventc runs");
    std::fs::write(dir.join("far.sv"), "unit mm\nw := 40mm\n").unwrap();
    std::fs::write(dir.join("sub/near.sv"), "unit mm\nh := 30mm\n").unwrap();
    std::fs::write(deep.join("child.sv"), "unit mm\nuse std\nuse far (w)\nuse near (h)\n\
        in std.top {\n  a := point\n  fix((0, 0)) a\n  b := point\n  fix((w, h)) b\n  \
        l := line(a, b)\n}\n").unwrap();
    std::fs::write(deep.join("child.svd"),
        "model m from \"child.sv\"\nsheet s { sketch top(m) at (40mm, 110mm) }\n").unwrap();
    let absolute = deep.join("child.sv").to_string_lossy().into_owned();
    let spellings = [(&deep, "child.sv"), (&deep, "./child.sv"), (&deep, "../deep/child.sv"),
        (&deep, "../../sub/./deep/child.sv"), (&dir, "sub/deep/child.sv"), (&deep, &absolute)];
    for (at, typed) in spellings {
        for command in [&[][..], &["build", "--clean"]] {
            let result = within(at, &[command, &[typed, "--where", "b"]].concat());
            let (out, err) = (String::from_utf8_lossy(&result.stdout), String::from_utf8_lossy(&result.stderr));
            assert!(result.status.success(), "{command:?} {typed}: {out}{err}");
            assert!(out.starts_with(&format!("{typed}: ")), "said as typed: {out}");
            assert!(out.contains("b.x = 40") && out.contains("b.y = 30"), "{command:?} {typed}: {out}");
        }
        let drawing = format!("{typed}d");
        let result = within(at, &[&drawing, "--output", "child.svg"]);
        assert!(result.status.success(), "{drawing}: {}", String::from_utf8_lossy(&result.stderr));
    }

    // a module that does not read is said where it was found from the path as typed
    std::fs::write(dir.join("sub/near.sv"), b"h := 30mm // M\xfcller\n").unwrap();
    for (typed, said) in [("child.sv", "solventc: ../near.sv: "),
                          ("../deep/child.sv", "solventc: ../deep/../near.sv: ")] {
        let result = within(&deep, &[typed]);
        let err = String::from_utf8_lossy(&result.stderr);
        assert!(!result.status.success() && err.contains(said), "{typed}: {err}");
        assert!(err.contains(&format!("{typed}:4:1: error[E070]: no module `near`")), "{err}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// A symbolic link is one more spelling (#1391): a document opened through a link to it, or to a
/// directory above it, looks where the file is, as a drawing's model does; and it is never its own
/// module under the link's name.
#[cfg(unix)]
#[test]
fn a_document_opened_through_a_link_looks_where_it_is() {
    use std::os::unix::fs::symlink;
    let dir = std::env::temp_dir().join(format!("solventc-linked-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("project/parts")).unwrap();
    std::fs::create_dir_all(dir.join("desk")).unwrap();
    std::fs::write(dir.join("project/dims.sv"), "w := 40mm\n").unwrap();
    std::fs::write(dir.join("desk/dims.sv"), "w := 7mm\n").unwrap();
    std::fs::write(dir.join("dims.sv"), "w := 9mm\n").unwrap();
    let child = dir.join("project/parts/child.sv");
    std::fs::write(&child, "unit mm\nuse dims\nx := dims.w\n").unwrap();
    symlink(&child, dir.join("desk/child.sv")).unwrap();
    symlink(dir.join("project/parts"), dir.join("parts")).unwrap();
    for (at, typed) in [("project/parts", "child.sv"), ("desk", "child.sv"), ("desk", "./child.sv"),
                        ("", "desk/child.sv"), ("", "parts/child.sv"), ("parts", "child.sv")] {
        let result = Command::new(env!("CARGO_BIN_EXE_solventc")).current_dir(dir.join(at))
            .args([typed, "--where", "x"]).output().unwrap();
        let out = String::from_utf8_lossy(&result.stdout);
        assert!(out.contains("x = 40 mm"), "{at}: {typed}: {out}{}", String::from_utf8_lossy(&result.stderr));
    }

    // `alias.sv` is `me.sv`: neither name of it is a module of its own, for a drawing's model too
    let me = dir.join("project/me.sv");
    std::fs::write(&me, "unit mm\nuse alias\n").unwrap();
    symlink(&me, dir.join("project/alias.sv")).unwrap();
    std::fs::write(dir.join("project/me.svd"),
        "model m from \"alias.sv\"\nsheet s { sketch top(m) at (40mm, 110mm) }\n").unwrap();
    for typed in ["me.sv", "alias.sv", "me.svd"] {
        let out = run(&[dir.join("project").join(typed).to_str().unwrap()]);
        let err = String::from_utf8_lossy(&out.stderr);
        assert!(!out.status.success() && err.contains("no module `alias`"), "{typed}: {err}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A file found as `NAME.step` that is no exchange file** — empty, or text that does not start
/// `ISO-10303-21;` — is refused at the `use` in the kernel's words (E072), once: never linked as
/// an empty Solvent module, never parsed as Solvent.
#[test]
fn a_step_file_that_is_no_exchange_file_is_refused_at_the_use() {
    let dir = std::env::temp_dir().join(format!("solventc-no-step-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let doc = dir.join("doc.sv");
    std::fs::write(&doc, "unit mm\nuse bracket\npart := solid(bracket)\n").unwrap();
    for (ext, text) in [("step", ""), ("stp", "component Rung(a: point) {\n}\nhello world\n")] {
        let file = dir.join(format!("bracket.{ext}"));
        std::fs::write(&file, text).unwrap();
        let out = run(&[doc.to_str().unwrap()]);
        let out = String::from_utf8_lossy(&out.stderr);
        assert!(out.contains("doc.sv:2:1: error[E072]: `bracket`: ")
                && out.contains("the file does not start `ISO-10303-21;`"), "{out}");
        assert!(!out.contains("E100") && !out.contains("E101"), "said once: {out}");
        std::fs::remove_file(file).unwrap();
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// **A document that only names a file exports its body** (#993 stage 2): `bracket.step` beside
/// the document, `use bracket`, `part := solid(bracket)`, written as STEP; and a drawing over that
/// model renders.
#[test]
fn a_document_naming_a_step_file_beside_it_exports_its_body() {
    let dir = std::env::temp_dir().join(format!("solventc-given-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::copy(PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../cad-kernel/tests/step_file/drilled_ap214.step"), dir.join("bracket.step")).unwrap();
    let doc = dir.join("doc.sv");
    std::fs::write(&doc, "unit mm\nuse bracket\npart := solid(bracket)\n").unwrap();
    let out = dir.join("out.step");
    let result = run(&[doc.to_str().unwrap(), "--solid", "part", "--step", out.to_str().unwrap()]);
    assert_eq!(result.status.code(), Some(0), "{}\n{}", String::from_utf8_lossy(&result.stdout),
               String::from_utf8_lossy(&result.stderr));
    assert!(std::fs::read_to_string(&out).unwrap().starts_with("ISO-10303-21;"));

    let sheet = dir.join("doc.svd");
    let svg = dir.join("doc.svg");
    std::fs::write(&sheet, "model m from \"doc.sv\"\nsheet s { sketch v(m) at (30,40) }\n").unwrap();
    let result = run(&[sheet.to_str().unwrap(), "--output", svg.to_str().unwrap()]);
    assert!(result.status.success(), "{}", String::from_utf8_lossy(&result.stderr));
    assert!(std::fs::read_to_string(&svg).unwrap().starts_with("<svg"));
    std::fs::remove_dir_all(dir).unwrap();
}

/// **Every report entry point sees one object for `part := solid(bracket)`, none for a bare `use
/// bracket`** (#993 stage 2): the default report, `--json`, the cut list (`--parts`, in text and
/// in `--json`), `--components`; and a drawing's views over the model draw the body where the
/// file puts it, 40 × 20 from the front and 40 × 30 from the top.
#[test]
fn a_given_body_is_one_object_in_every_report() {
    let dir = std::env::temp_dir().join(format!("solventc-given-reports-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::copy(PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../cad-kernel/tests/step_file/drilled_ap214.step"), dir.join("bracket.step")).unwrap();
    let said = |args: &[&str]| {
        let out = run(args);
        assert_eq!(out.status.code(), Some(0), "{args:?}: {}", String::from_utf8_lossy(&out.stderr));
        String::from_utf8_lossy(&out.stdout).into_owned()
    };
    for (body, objects) in [("part := solid(bracket)\n", vec!["part"]), ("", vec![])] {
        let doc = dir.join("doc.sv");
        std::fs::write(&doc, format!("unit mm\nuse bracket\n{body}")).unwrap();
        let doc = doc.to_str().unwrap();
        let report = said(&[doc]);
        assert!(report.contains(": solved") && !report.contains("bracket"), "{report}");
        let n = objects.len();
        let parts = said(&["--parts", doc]);
        let plural = |n: usize, w: &str| format!("{n} {w}{}", if n == 1 { "" } else { "s" });
        assert!(parts.contains(&format!("cut list: {}, {} ", plural(n, "part"), plural(n, "object"))),
                "{parts}");
        assert!(!parts.contains("× bracket"), "{parts}");
        if n == 1 {
            assert!(parts.contains("1 × part: 40 × 30 × 20 — part"), "{parts}");
        }
        let json = said(&["--json", "--parts", doc]);
        let cut = &json[json.find("\"cutList\"").expect("a cut list")..];
        let cut = &cut[..cut.find(']').unwrap() + 1];
        assert_eq!(cut.matches("\"objects\"").count(), n, "{cut}");
        assert!(!cut.contains("bracket"), "{cut}");
        assert!(!said(&["--json", doc]).contains("bracket"));
        let components = said(&["--components", doc]);
        assert!(!components.contains("bracket"), "{components}");
    }
    std::fs::write(dir.join("doc.sv"), "unit mm\nuse bracket\npart := solid(bracket)\n").unwrap();
    let sheet = dir.join("views.svd");
    let svg = dir.join("views.svg");
    std::fs::write(&sheet, "model m from \"doc.sv\"\nsheet s {\n  view front(m.part) from front at \
                            (60mm, 150mm)\n  view top(m.part) from top at (60mm, 65mm)\n}\n").unwrap();
    said(&[sheet.to_str().unwrap(), "--output", svg.to_str().unwrap()]);
    let svg = std::fs::read_to_string(&svg).unwrap();
    // each view's extent, in the page's pixels (96 a 25.4 mm inch)
    let px = 96.0 / 25.4;
    for (view, w, h) in [("front", 40.0, 20.0), ("top", 40.0, 30.0)] {
        let at = svg.find(&format!("id=\"{view}\"")).unwrap_or_else(|| panic!("no {view}: {svg}"));
        let group = &svg[at..at + svg[at..].find("</g>").unwrap()];
        let pts: Vec<(f64, f64)> = group.split("points=\"").skip(1)
            .flat_map(|s| s[..s.find('"').unwrap()].split_whitespace().map(|p| {
                let (x, y) = p.split_once(',').unwrap();
                (x.parse::<f64>().unwrap(), y.parse::<f64>().unwrap())
            }).collect::<Vec<_>>()).collect();
        let span = |f: fn(&(f64, f64)) -> f64| {
            let v: Vec<f64> = pts.iter().map(f).collect();
            v.iter().cloned().fold(f64::MIN, f64::max) - v.iter().cloned().fold(f64::MAX, f64::min)
        };
        assert!((span(|p| p.0) - w * px).abs() < 1e-3 && (span(|p| p.1) - h * px).abs() < 1e-3,
                "{view}: {} × {}", span(|p| p.0) / px, span(|p| p.1) / px);
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// **`--where` reads a name that is another's** (#904 B9): a group's member naming geometry says
/// where that geometry landed, by the name asked, and the group every member it names, through a
/// group within it too, beside the numbers it carries.  An instance still says each point once, by
/// its own name, and a name the source does not have is still said so.
#[test]
fn where_reads_a_groups_members() {
    let dir = std::env::temp_dir().join(format!("solventc-where-group-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("arm.sv");
    std::fs::write(&source, "unit mm\nuse std\nuse std.place (horizontal)\ncomponent Arm(l: Length) {\n  in std.front {\n    \
        a := point hint((1, 1))\n    b := point hint((9, 1))\n    ab := line(a, b)\n    \
        horizontal ab\n    length(l) ab\n    fix((1mm, 1mm)) a\n  }\n  \
        ends := {foot: a, tip: b, reach: l * 2}\n}\none := Arm(l: 9mm)\n\
        top := {foot: one.ends.foot, arm: one.ends}\n").unwrap();
    let said = |name: &str| {
        let out = run(&[source.to_str().unwrap(), "--where", name]);
        assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
        String::from_utf8_lossy(&out.stdout).lines().map(str::trim)
            .filter(|l| l.contains(" = ") || l.starts_with("where ")).map(str::to_string)
            .collect::<Vec<_>>()
    };
    assert_eq!(said("one.ends.foot"), ["one.ends.foot.x = 1", "one.ends.foot.y = 1"]);
    assert_eq!(said("one.ends"), ["one.ends.foot.x = 1", "one.ends.foot.y = 1",
        "one.ends.tip.x = 10", "one.ends.tip.y = 1", "one.ends.reach = 18 mm"]);
    // through a group a group names, and one number of it
    assert_eq!(said("top.arm.tip.x"), ["top.arm.tip.x = 10"]);
    assert_eq!(said("top.foot"), ["top.foot.x = 1", "top.foot.y = 1"]);
    // the instance: each of its own by its own name, and its group's number
    assert_eq!(said("one").iter().filter(|l| l.contains(".ends.")).collect::<Vec<_>>(),
               ["one.ends.reach = 18 mm"]);
    assert_eq!(said("one.ends.heel"), ["where one.ends.heel: the source names nothing there"]);
    std::fs::remove_dir_all(dir).unwrap();
}

/// A point asked about says where it stands in space beside its own numbers (#904 B9): one drawn in
/// a plane of the world, one in a turned plane, one in a turned frame and one an instance there draws.  One in the
/// front plane at the origin is said once, and the table with no name asked has none of them.
#[test]
fn where_says_where_a_point_stands() {
    let dir = std::env::temp_dir().join(format!("solventc-where-world-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("frame.sv");
    std::fs::write(&source, "unit mm\nuse std\nf := frame\nfix(dir == (0, 1, 0)) f.u\n\
        fix(dir == (0, 0, 1)) f.v\nfix(origin == (10, 20, 30)) f\n\
        in f {\n  p := point\n  fix((1, 2, 3)) p\n  g := Peg()\n}\n\
        leant := plane(u: f.u, v: f.v)\nin leant {\n  q := point\n  fix((4, 5)) q\n}\n\
        component Peg() {\n  in std.front {\n    tip := point\n    fix((1, 2)) tip\n  }\n}\n\
        in std.top {\n  t := point\n  fix((6, 7)) t\n}\n\
        in std.front {\n  r := point\n  fix((8, 9)) r\n}\nout := {eye: p}\n").unwrap();
    let said = |name: &str| {
        let out = run(&[source.to_str().unwrap(), "--where", name]);
        assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
        String::from_utf8_lossy(&out.stdout).lines().map(str::trim)
            .filter(|l| l.contains(" = ")).map(str::to_string).collect::<Vec<_>>()
    };
    assert_eq!(said("p"), ["p.world.x = 13", "p.world.y = 21", "p.world.z = 32",
                           "p.x = 1", "p.y = 2", "p.z = 3"]);
    assert_eq!(said("t"), ["t.world.x = 6", "t.world.y = 7", "t.world.z = 0", "t.x = 6", "t.y = 7"]);
    assert_eq!(said("q.world"), ["q.world.x = 10", "q.world.y = 24", "q.world.z = 35"]);
    // in the front of an instance the frame carries: 1 along its x, 2 up its z
    assert_eq!(said("g.tip"), ["g.tip.world.x = 12", "g.tip.world.y = 21", "g.tip.world.z = 30",
                               "g.tip.x = 1", "g.tip.y = 2"]);
    assert_eq!(said("r"), ["r.x = 8", "r.y = 9"]);
    // by the name asked, where that is another's
    assert_eq!(said("out.eye.world.y"), ["out.eye.world.y = 21"]);
    let all = run(&[source.to_str().unwrap(), "--json"]);
    assert!(!String::from_utf8_lossy(&all.stdout).contains(".world."));
    std::fs::remove_dir_all(dir).unwrap();
}

/// A claim over the drawing's geometry is said whichever way it is judged (#904 B10): the one the
/// document implies as a theorem, beside the refuted one and the one only this pose keeps.  A
/// document with none says nothing of claims.
#[test]
fn a_claim_that_holds_is_said() {
    let dir = std::env::temp_dir().join(format!("solventc-theorem-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let source = dir.join("drawing.sv");
    let drawn = "use std\nuse std.place (horizontal, vertical)\nin std.top {\n  a := point hint((0, 0))\n  b := point hint((40, 0))\n  \
                 c := point hint((20, 30))\n}\nab := line(a, b)\nac := line(a, c)\n\
                 fix((0, 0)) a\nfix((40, 0)) b\n";
    let said = |claims: &str| {
        std::fs::write(&source, format!("{drawn}{claims}")).unwrap();
        let out = run(&[source.to_str().unwrap()]);
        assert_eq!(out.status.code(), Some(0), "{}", String::from_utf8_lossy(&out.stderr));
        String::from_utf8_lossy(&out.stdout).lines().filter(|l| l.contains("claim"))
            .map(|l| l.trim().to_string()).collect::<Vec<_>>()
    };
    assert!(said("").is_empty());
    // what holds is said with the margin proved of it
    assert_eq!(said("claim horizontal ab\nclaim vertical ab\nclaim length(36.05551275463989) ac\n"),
               ["claim theorem: claim horizontal ab — certified to 1.0e-16", "claim refuted: claim vertical ab",
                "claim independent: claim a distance(36.0555) c"]);
    std::fs::remove_dir_all(dir).unwrap();
}

/// Every pair of an assembly checked with no claim written (#539): the pairs that share material,
/// each solid at its statement, as text and as data, and the exit code the document's own.
#[test]
fn an_assemblys_interference_is_reported_and_leaves_the_exit_code() {
    let dir = std::env::temp_dir().join(format!("solventc-interference-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("pressed.sv");
    std::fs::write(&file, "unit mm\nuse std\nuse std.solids (cut)\nin std.front {\n  o := point\n  \
        fix((0, 0)) o\n  rim := radius(20mm) circle(center: o)\n  eye := radius(8mm) circle(center: o)\n  \
        journal := radius(8.005mm) circle(center: o)\n}\n\
        collar := solid(std.solids.Prism(face(rim, holes: eye), from: -10mm, to: 0))\n\
        shaft := solid(std.solids.Prism(face(journal), from: -20mm, to: 10mm))\n").unwrap();
    let path = file.to_str().unwrap();
    let said = run(&[path, "--interference"]);
    let text = String::from_utf8_lossy(&said.stdout);
    assert_eq!(said.status.code(), Some(0), "{text}");
    assert!(text.contains("interference: 2 solids, 1 pair (1 near): 1 sharing material"), "{text}");
    assert!(text.contains("pressed.sv:11:1) and `shaft`"), "{text}");
    let json = run(&[path, "--interference", "--json"]);
    let json = String::from_utf8_lossy(&json.stdout);
    assert!(json.contains("\"interference\"") && json.contains("\"overlapping\""), "{json}");
    let plain = run(&[path]);
    assert!(!String::from_utf8_lossy(&plain.stdout).contains("interference: "), "only where asked");
    std::fs::remove_dir_all(dir).unwrap();
}

/// And claimed in the document (#1894): a plain run says the pair that clashes beside the other
/// claims, one told to judge none says that it did not, and a claim refuted leaves the exit code.
#[test]
fn a_claim_that_no_two_parts_share_material_is_judged_in_a_plain_run() {
    let dir = std::env::temp_dir().join(format!("solventc-clear-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("pressed.sv");
    std::fs::write(&file, "unit mm\nuse std\nuse std.solids (cut)\nin std.front {\n  o := point\n  \
        fix((0, 0)) o\n  rim := radius(20mm) circle(center: o)\n  eye := radius(8mm) circle(center: o)\n  \
        journal := radius(8.02mm) circle(center: o)\n}\n\
        collar := solid(std.solids.Prism(face(rim, holes: eye), from: -10mm, to: 0))\n\
        shaft := solid(std.solids.Prism(face(journal), from: -20mm, to: 10mm))\n\
        claim clear\n").unwrap();
    let path = file.to_str().unwrap();
    let out = run(&[path]);
    let text = String::from_utf8_lossy(&out.stdout);
    assert_eq!(out.status.code(), Some(0), "{text}");
    assert!(text.contains("  claim clear — refuted, 2 solids, 1 pair (1 near): 1 sharing material\n    \
                           `collar` and `shaft` overlap 0.01996"), "{text}");
    assert!(text.contains("\n      deepest at (") && !text.contains("no solid was built"), "{text}");
    let json = run(&[path, "--json"]);
    let json = String::from_utf8_lossy(&json.stdout);
    assert!(json.contains("claim clear") && json.contains("\"overlapping\""), "{json}");
    let left = run(&[path, "--no-check"]);
    let left = String::from_utf8_lossy(&left.stdout);
    assert!(left.contains("1 claim about solids not judged"), "{left}");
    std::fs::remove_dir_all(dir).unwrap();
}

/// `--interference --over NAME[=A..B]` (#540): the pairs of the assembly at their worst as a
/// declared parameter runs, said with the value of the parameter there; a name or a stretch the
/// drawing has not is said, and exits 1.
#[test]
fn interference_is_followed_over_a_declared_parameter() {
    let dir = std::env::temp_dir().join(format!("solventc-swung-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("swung.sv");
    std::fs::write(&file, "unit mm\nuse std\nuse std.solids (union)\n\
        use std.place (vertical, coords, on_u)\nuse std.motion (turns)\nuse std.shapes\n\
        param t: Angle over (0deg, 90deg)\nin std.front {\n  \
        construction pivot := vertical line(std.origin, hint((0, 10)))\n  length(10mm) pivot\n}\n\
        in std.top {\n  ac := point hint((20, 0))\n  ac on_u(d: 20mm) std.top\n  \
        arm_r := std.shapes.CenteredRectangle(ac, w: 40mm, h: 6mm)\n  \
        pc := point hint((25, 25))\n  pc coords(du: 25mm, dv: 25mm) std.top\n  \
        post_r := radius(4mm) circle(center: pc)\n}\nswing := frame\nswing turns(1) pivot\n\
        fix(value == t) swing\n\
        arm := solid(std.solids.Prism(face(arm_r.loop), from: 0mm, to: 5mm))\n\
        arm_at := arm at swing\n\
        post := solid(std.solids.Prism(face(post_r), from: 0mm, to: 5mm))\n").unwrap();
    let path = file.to_str().unwrap();
    let said = run(&[path, "--interference", "--over", "t"]);
    let text = String::from_utf8_lossy(&said.stdout);
    assert_eq!(said.status.code(), Some(0), "{text}{}", String::from_utf8_lossy(&said.stderr));
    assert!(text.contains("interference over t in (0deg, 90deg), sampled at 37"), "{text}");
    // (the arm as drawn is shown beside the one that swings, and shares material with it)
    assert!(text.contains("`post`") && text.contains(" at t = 4"), "{text}");
    // said on stderr as each pair is first found, for a run that is cut short (#1371), and
    // nowhere where nothing is said: the report on stdout is what it was, and the JSON whole
    let going = run(&[path, "--interference", "--over", "t", "--progress"]);
    let told = String::from_utf8_lossy(&going.stderr);
    assert_eq!(String::from_utf8_lossy(&going.stdout), text);
    let of = |told: &str| told.lines().filter(|l| l.contains("interference over t: `")
        && l.contains("`post`") && l.ends_with("the first sample they do")).count();
    assert_eq!(of(&told), 1, "{told}");
    let found = told.find("interference over t: `").unwrap();
    assert!(found < told.find("] checked 3 solids").unwrap(), "said before the sweep is done: {told}");
    assert_eq!(of(&String::from_utf8_lossy(&said.stderr)), 0, "nobody is told unasked");
    let data = run(&[path, "--interference", "--over", "t", "--progress", "--json"]);
    assert_eq!(of(&String::from_utf8_lossy(&data.stderr)), 1);
    let data = gcs_core::json::parse(&String::from_utf8_lossy(&data.stdout)).expect("valid JSON");
    assert!(format!("{data:?}").contains("overlapping"));
    // a stretch that ends before the arm meets the post
    let clear = run(&[path, "--interference", "--over", "t = 0deg..20deg"]);
    let clear = String::from_utf8_lossy(&clear.stdout);
    assert!(clear.contains("interference over t in (0deg, 20deg)") && !clear.contains("`post`"),
        "{clear}");
    for (over, why) in [("u", "`u` is no parameter"), ("t=10deg", "NAME=A..B"),
                        ("t=40deg..20deg", "within (0deg, 90deg)"), ("t=0deg..100deg", "100deg")] {
        let said = run(&[path, "--interference", "--over", over]);
        assert_eq!(said.status.code(), Some(1), "{over}");
        assert!(String::from_utf8_lossy(&said.stderr).contains(why),
            "{over}: {}", String::from_utf8_lossy(&said.stderr));
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// `--diff`: 0 where nothing differs, 1 where something does, 2 where a file is not read, 64 where
/// it is not given two.
#[test]
fn two_step_files_are_compared() {
    let dir = std::env::temp_dir().join(format!("solventc-diff-{}",std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let at = |name: &str| dir.join(name).to_str().unwrap().to_string();
    let block = |to: f64| {
        let b = gcs_core::brep::build::prism(&gcs_core::brep::build::square([0.;3],[0.,0.,1.],5.),0.,to).unwrap();
        gcs_core::brep::step::write(&b,"block",1e-7,gcs_core::brep::step::Fit::Exact).unwrap()
    };
    std::fs::write(at("old.step"),block(3.)).unwrap();
    std::fs::write(at("new.step"),block(4.)).unwrap();
    std::fs::write(at("not.step"),"nothing").unwrap();
    let said = |args: &[&str]| { let o = run(args); (o.status.code(),String::from_utf8_lossy(&o.stdout).into_owned(),String::from_utf8_lossy(&o.stderr).into_owned()) };
    let (old,new,not) = (at("old.step"),at("new.step"),at("not.step"));
    let (code,out,_) = said(&["--diff",&old,&old]);
    assert_eq!((code,out.as_str()),(Some(0),"no difference: 1 body the same\n"));
    let (code,out,_) = said(&["--diff",&old,&new]);
    assert_eq!(code,Some(1));
    assert!(out.contains("reshaped block: volume 400 mm³, was 300, its centre moved by (0, 0, 0.5)"),"{out}");
    let (code,out,_) = said(&["--json","--diff",&old,&new]);
    assert!(code == Some(1) && out.contains("\"reshaped\""),"{out}");
    let (code,_,err) = said(&["--diff",&old,&not]);
    assert!(code == Some(2) && err.contains("not.step"),"{err}");
    assert_eq!(said(&["--diff",&old]).0,Some(64));
    assert_eq!(said(&["--diff",&old,&new,"--lint"]).0,Some(64));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// **No report names what only the program named** (#1723): a face refused in its own words is no
/// missing `#a801` too, a part the document names nowhere is said by what it is, and a solid made
/// for another, not built, by the solids that are named.
#[test]
fn a_report_names_nothing_the_document_does_not() {
    let dir = std::env::temp_dir().join(format!("solventc-named-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    for (name, src, was, to, says) in [
        ("tooth", include_str!("../../examples/solid_tooth.sv"), "N := 40", "N := 20",
         "`u0`: comes to NaN"),
        ("pyramid", include_str!("../../examples/lofts/pyramid.sv"), "over (0, 1)", "over (0, 2)",
         "part unmet: an instance of `std.stations.Apex`"),
        ("enclosure", include_str!("../../examples/shells/enclosure.sv"),
         "fix((8, 0)) p0", "fix((4, 0)) p0",
         "`walled[0]`: `enclosure`'s faces"),
    ] {
        assert!(src.contains(was), "{name}");
        let path = dir.join(format!("{name}.sv"));
        std::fs::write(&path, src.replacen(was, to, 1)).unwrap();
        let out = run(&["--no-progress", path.to_str().unwrap()]);
        let said = format!("{}{}", String::from_utf8_lossy(&out.stdout),
                           String::from_utf8_lossy(&out.stderr));
        assert!(said.contains(says), "{name}: {said}");
        assert!(!said.contains("`#"), "{name}: {said}");
    }
    std::fs::remove_dir_all(&dir).ok();
}

/// A claim over limits (#1898): the sizes nearest to failing with the value as drawn beside, what
/// is judged at the drawing alone, and the limits nothing is judged over, in the text and the JSON.
#[test]
fn a_claim_over_limits_is_said_with_its_sizes() {
    let path = std::env::temp_dir().join(format!("solventc-limits-{}.sv", std::process::id()));
    std::fs::write(&path, "unit mm
use std
bore := 25mm +/- (0mm, 0.021mm)
shaft := 25mm +/- (0.022mm, 0.035mm)
spare := 3mm +/- 0.1mm
in std.front {
  foot := fix((0mm, 0mm)) point
  hole := point
  pin := point
  foot distance(bore, along: u) hole
  foot distance(shaft, along: u) pin
  foot distance(0mm, along: v) hole
  foot distance(0mm, along: v) pin
}
claim distance(hole, pin, along: std.front.u) > 0mm
claim foot distance(25mm, along: u) hole
").unwrap();
    let path = path.to_str().unwrap();
    let out = run(&[path]);
    let said = String::from_utf8_lossy(&out.stdout).into_owned();
    assert_eq!(out.status.code(), Some(0), "{said}");
    for want in ["holds for every size within the limits, nearest to failing at bore = 25.021mm, \
                  shaft = 25.022mm", "as drawn it fails", "claim theorem (as drawn only)",
                 "limits no claim is judged over: spare"] {
        assert!(said.contains(want), "{want}\n{said}");
    }
    let out = run(&["--json", path]);
    let json = String::from_utf8_lossy(&out.stdout).into_owned();
    for want in ["\"within\"", "\"asDrawn\": false", "\"claimsAsDrawnOnly\": true", "\"limitsUnjudged\""] {
        assert!(json.contains(want), "{want}\n{json}");
    }
    assert!(!said.contains("#off") && !json.contains("#off"));
    let _ = std::fs::remove_file(path);
}
