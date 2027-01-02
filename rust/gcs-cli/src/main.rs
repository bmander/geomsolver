//! `solventc` — check a Solvent document without a browser.
//!
//! Parse, elaborate, solve, diagnose, report.  It is the first way to check a drawing in CI, and
//! the natural home for module resolution when that arrives.
//!
//! **The CLI invents no wording of its own.**  A per-document line is `diagnose::summary`, a
//! culprit is `io::describe`, and `--json` is `report::solve_result_json` /
//! `report::diagnosis_json`.  So this and the app cannot come to describe the same drawing
//! differently — which is the same bargain the app already strikes with the core, said again for
//! a second front end.
//!
//! **The core takes text and has no filesystem.**  It has no dependencies and it runs in wasm, so
//! it cannot open a file and must not learn how.  Whatever `use "part.sv"` turns out to mean, the
//! thing that resolves it is the one with a working directory: this binary, handing the core
//! either fully-resolved text or a list of named sources.  So the seam is here from the start — a
//! `Source { name, text }` list in and a report per source out — rather than a loop over `argv`
//! that would have to be turned inside out later.

use std::process::ExitCode;
#[macro_use]
mod streams;
mod cad;
mod objects;
mod paper;
mod picture;
mod png;
mod watch;

use gcs_core::constraints::SpecKind;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::flatten::FacesClaimed;
use gcs_core::json::Json;
use gcs_core::model::Sketch;
use gcs_core::program::{Elaborated, Severity};
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::syntax::{line_col, parse, Program, SynErr};
use gcs_core::{expr, io, json, object, progress, report};

// A released binary is stamped with its tag (`.github/workflows/release.yml` sets the variable);
// a local build says the crate's version.
const VERSION: &str = match option_env!("SOLVENTC_VERSION") {
    Some(v) => v,
    None => env!("CARGO_PKG_VERSION"),
};

const SYNOPSIS: &str = "solventc [OPTIONS] FILE...";

const USAGE: &str = "\
solventc — check a Solvent document

    solventc [OPTIONS] FILE...
    solventc compile MODEL.sv -o MODEL.svo
    solventc solve MODEL.svo -o MODEL.svs
    solventc build MODEL [OPTIONS]
    solventc --diff OLD.step NEW.step [--json]

Each FILE is a model (.sv: geometry, constraints, hints and claims) or a drawing (.svd: sheets,
views and dimensions over the models it imports).  Each is parsed, elaborated, solved and
diagnosed, and the report says where it stands.

    --json              structured output instead of the text report
    --diff OLD NEW      what differs between two STEP files, parts or assemblies, from this program
                        or another: the bodies moved, reshaped, renamed, missing and extra, by name
                        and by place, in mm.  Two bodies are the same where they are one set of
                        points, however their faces are split.  Only --json goes with it
    --set NAME=VALUE    read VALUE for the document's top-level `NAME := …` this run, the file
                        left as it is: an expression in the document's units (--set checks=1,
                        --set travel=3mm), a bare number in the unit of the value it replaces
                        (-6 over 1in is -6in); repeatable, one document, and said in the report.
                        Given a drawing, each model it imports that binds NAME is given VALUE,
                        but where the drawing's own `with` gives it one
    --where NAME        where a name landed: its own numbers and everything under it, and a
                        value the document names, in its unit (repeatable; the whole table in
                        --json when none is given).  A solid's measures (volume, area, bounds,
                        faces) and a panel's are read only under a name given: they build it
    --no-diagnose       solve only; skip the diagnosis, and leave the claims about solids and the
                        curves stated on a face unjudged, as --no-check does, and those over the
                        geometry, which the diagnosis judges: the report says how many of each
    --no-check          judge no claim about solids (clear, fits, inside) and no curve stated on
                        a face, so no solid is built for one: the report says how many were left
                        unjudged.  The claims over values and over the geometry, which build
                        nothing, are judged still, and so is one over a set of faces where
                        elaborating the document has read them already; one that would build a
                        solid, as of a compiled document, is left and counted
    --lint              also say where the text drifts from the language's style, in the document
                        and the files it imports, and draw once each component nothing draws
                        (W201-W206: a pun, a bare component statement, an asserting component, a
                        deep path, a presentation flag, a group threaded unread), and (W207) a
                        part, or a figure at the document's root, whose root its seeds choose,
                        read at the solved pose: advisory, so never a failure.  A component that
                        cannot be drawn is one, and one not checked is named (N082)
    --allow-unsolved    a document that does not solve is not a failure
    --compile PATH      also write an editable compiled .svo before solving
    --compiled PATH     try a trusted .svo or .svs, falling back to source on a miss
    --module NAME=PATH  supply a trusted compiled module for a use (repeatable)
    --cache-dir DIR     persist compiled and solved artifacts in a trusted directory
    --clean             skip automatic artifact reads and writes. By default build and
                        --step-assembly use the user cache under solventc. No background process
    --progress          say each stage on stderr as it is done: the elaboration and the planes
                        it places, the solve, the diagnosis, each march along a parameter, the
                        parts checked and the diagnosis read through them, each solid built and
                        each claim judged, with its time; work still going is said again past
                        5 s.  On a terminal, unasked, the stages of a second or more are said
    --no-progress       say nothing on stderr as the run goes, even on a terminal
    --timings           at the end, every stage in the order run, then the slowest solids,
                        claims and parts' rows, each with its statement
    --parts             a cut list: each part (the objects of one binding one part, as
                        --step-assembly writes them), how many, and the box it is cut from —
                        its length, width and thickness in the document's unit, square to its
                        own faces however it stands — with the objects that are it (#940)
    --build             every body built and no file written: which hold no material, each with
                        the statement that emptied it, and which do not build.  A check builds
                        no solid, and notes that; a cutter that is empty is said too, as it
                        cuts nothing.  The run fails where there is one
    --interference      every pair of the solids shown read for shared material, no claim
                        written: how deep each two overlap and where, deepest first.  Two that
                        touch (a journal in its shell, a head on its gasket) do not overlap: a
                        pair the faceting cannot tell is decided by the exact solids.  A finding,
                        like a claim refuted, not a failure of the document
    --over NAME[=A..B]  with --interference, the same check as the declared parameter NAME
                        runs over its interval, or from A to B of it (t=680deg..760deg):
                        sampled as a claim over it is, each pair at its worst sample, with the
                        solids that do not build and the instants not reached; with --progress,
                        each pair is said as it is first found to overlap
    --components        what each component is against the contract for a reusable solve
                        boundary (#452), read through its first instance: asserts only, leaves
                        freedoms, locally determined, branch chosen, and whether it reads the
                        world.  Advisory: nothing is refused on its word
    -o, --output PATH   write the requested object (compile/solve) or an SVG (one document)
    --stl PATH          write a solid as binary STL (one document; repeatable, each with its own
                        --solid: every output of a run reads the one build of a solid)
    --step PATH         write an analytic STEP solid (by the kernel --kernel names); beside an
                        --stl with no --solid between them, the same solid's
    --step-assembly PATH
                        write every object as one STEP assembly (by the core's kernel): a part
                        each, the objects of one binding one part placed where each instance
                        stands, a sub-assembly each step of their names; --solid narrows it to
                        the objects under a name
    --flat DIR          write each part cut from sheet as its exact flat outline, for a laser, a
                        waterjet or a router: a DXF file a part, named and counted as --parts
                        does, in the document's unit, outer contours on layer OUTER and holes on
                        INNER.  A flat part is two parallel plane faces with every other face
                        square to them; any other is named with the reason, and the run fails.
                        DIR is made if it is not there; --solid narrows it to the objects under
                        a name
    --kernel NAME       rust (default) or occt: which kernel builds a solid's STEP and STL (rust,
                        the core's own B-rep, a swept body of the generating class included;
                        occt, where the build has it, kept as the oracle: static solids alone,
                        a body with swept cuts refused)
    --verify-step HOW   light (default): the written file parsed and checked against the solid,
                        its topology, surfaces and their numbers; full: that, and read back by
                        the kernel, repaired as a reader would, checked and measured
    --stl-backend NAME  occt, mesh or refine; every solid defaults to the kernel's export (the
                        core's, or occt as --kernel says, where the build has it), its exact build
                        held to the tolerance, a body with swept cuts included, refused where it is
                        not built; mesh writes the solid as the workspace draws it, a body read by
                        its material field from the field, said so, and promises no tolerance (none
                        is measured, and --tolerance does not hold it); refine meshes the
                        material field by the core's Delaunay refinement, checked by the
                        field-agreement probe
    --gltf PATH         write a solid as binary glTF: every face a named node
    --png PATH          draw what the workspace shows as a PNG (a part file: its preview), each
                        object shaded in its instance's colour, depth-buffered, with its creases
                        and silhouettes, a swept one from its exact build where the kernel
                        builds it; one drawn from its field or its facets, not built (a round
                        or a shell the kernel refuses), is said, with why; --solid draws one
                        solid or one instance's objects.  Repeatable, each with its own --view,
                        --size, --hide and --zoom.  Of a .svd drawing it is the sheet, as
                        --output's SVG lays it out, on white at --size
    --view VIEW         the eye --png draws from: home (default, as the workspace opens), a view
                        a sheet names (front, back, right, left, top, bottom, isometric), or
                        az,el in degrees
    --size PX           the PNG's longer side in pixels (default 1200)
    --hide NAMES        objects --png leaves out, each a name and everything under it, comma
                        separated (repeatable): a cutaway
    --zoom NAMES        objects --png is fitted to, named as --hide's are: the rest are still
                        drawn, as much of each as comes into the picture
    --section PLANE     cut what --png draws by a plane, the side its normal points to taken
                        away and each cut face hatched: a view's word through the origin (front
                        takes away what is nearer a front view's eye; top, right, …), a model
                        plane by its path (std.top, bracket.mid), or AXIS=LENGTH square to a world
                        axis, what is nearer the eye taken away (y=-12.5mm, z=0); -PLANE keeps the
                        other side, PLANE@LENGTH moves it along its normal (top@5mm,
                        -std.front@-2), PLANE±LENGTH (or +-) keeps a slab that thick either side
                        (y=-12.5mm±5mm)
    --drawing PATH      the drawing whose `fill` rules colour the parts (#677) that
                        --step-assembly and --step write and --png draws; unasked, the .svd
                        beside the document with its stem (bot.svd beside bot.sv) where there is
                        one.  A part no rule colours keeps its palette colour, but in --step,
                        which writes one part and then no colour (nor does --kernel occt)
    --solid NAME        which solid to export; defaults to the only Boolean root
    --tolerance [LENGTH] export for fabrication: the native STEP/STL within LENGTH of the exact
                        surface (default 0.01mm; a bare number is in the document's unit, and
                        mm, um, cm, m, in and thou name their own); a swept body's sheets are
                        refined into it, the STL meshed within it, and --measure judges by it.
                        Without it a body with swept cuts is held to 0.01mm all the same, its
                        STEP's curves as near as the kernel fits them; the surfaces of any other
                        are exact, and its STL is meshed within 0.01mm
    --measure PATH      measure an exported STEP or STL against the solid's exact surface: the
                        solid this run wrote it from, else the one --solid gives before every
                        output (repeatable; STEP requires a native OCCT build)
    --measure-samples N about how many points to measure a file at (default 20000)
    --width PX          the SVG's page width in pixels (default 800)
    --sheet NAME        select a sheet in a .svd drawing (its page size sets SVG size)
    -h, --help          this
    -V, --version       the version of this build (a release says its tag)

--solid, --view, --size, --hide, --zoom and --section qualify an output: given after one, the
last before them that they qualify (--solid any output, the rest a --png); given before every
output, each output told none of its own.  An option that takes one value is refused given twice,
and so is an output given twice to one path.

Examples:
    solventc part.sv                          check a document: solved, and how constrained
    solventc --json part.sv                   the same report, structured
    solventc part.sv --where hinge            the numbers under one name
    solventc --set checks=1 bot.sv            one run with a switch the document leaves off
    solventc drive.sv --where torque          a value, in its unit: torque = 0.0864 N·m
    solventc bot.sv --no-check                the layout, solved, its solids' claims unjudged
    solventc part.sv --png part.png           look at it, as the workspace shows it
    solventc part.sv --stl part.stl --solid body
                                              a solid, for a printer
    solventc bot.sv --stl wheel.stl --solid wheel --stl frame.stl --solid frame
                                              two solids, each built once
    solventc bot.sv --step-assembly bot.step
                                              every part, as one assembly for a CAD system
    solventc kit.sv --flat out                each flat part's outline, as DXF, in out/
    solventc part.sv --png top.png --view top --png iso.png --view isometric
                                              two pictures, the solids built once
    solventc part.sv --png cut.png --section front
                                              the front half taken away, the cut hatched
    solventc bot.sv --png cut.png --view front --section 'y=-12.5mm±5mm'
    solventc part.svd --sheet a --png a.png   a drawing's sheet as a picture
                                              a slab 10mm thick, seen from the front
    solventc drawing.svd --sheet front -o front.svg
                                              one sheet of a drawing, as SVG

Exit codes: 0 every document elaborated and solved; 1 a document failed to parse or
elaborate, or an output was refused or left a solid out (a picture is still written, each solid
missing from it named); 2 a document elaborated but did not solve; 64 the command line was
wrong (an unknown option, an option missing its value, no document).

The language is in the primer: solvent-primer.md beside an installed solventc, or
docs/solvent-primer.md in the repository (https://github.com/bmander/geomsolver/tree/main/docs);
exports, drawings and the app are in docs/usage.md there.
";

/// The exit code of a command line that could not be read (`EX_USAGE`), kept apart from 1 and 2,
/// which say what a document is.
const MISUSE: u8 = 64;

/// What `--over` names: a parameter the drawing declares, over its interval or, `t=A..B`, a stretch
/// of it, its ends read as an instant of it is (`follow::instant`).
fn stretch(sk: &gcs_core::model::Sketch, said: &str) -> Result<gcs_core::model::Running, String> {
    let (name, ends) = match said.split_once('=') {
        Some((name, ends)) => (name.trim(), Some(ends)),
        None => (said.trim(), None),
    };
    let whole = sk.parameters.get(name)
        .ok_or_else(|| format!("`{name}` is no parameter the drawing declares"))?;
    let Some(ends) = ends else { return Ok(whole.clone()) };
    let (a, b) = ends.split_once("..").ok_or("a stretch is written NAME=A..B")?;
    let end = |text: &str| gcs_core::follow::instant(sk, name, text);
    let (a, b) = (end(a)?, end(b)?);
    if !(whole.from <= a && a < b && b <= whole.to) {
        let read = |v: f64| gcs_core::follow::reading(whole, v, sk.units);
        return Err(format!("a stretch runs forward within ({}, {})", read(whole.from), read(whole.to)));
    }
    Ok(gcs_core::model::Running::new(name, whole.dim, a, b))
}

/// Refuse a command line: what was wrong, the synopsis and where the options are, never the whole
/// of `USAGE`, which would push the one line that matters off the screen.
fn misuse(why: impl std::fmt::Display) -> u8 {
    eprintln!("solventc: {why}\nusage: {SYNOPSIS}\n`solventc --help` says every option.");
    MISUSE
}

/// One document, as the core sees it: a name to report against and the text itself.
///
/// The unit an importer would hand over, which is why it exists before there is one.
struct Source {
    name: String,
    text: String,
    /// The values `--set` gave over the ones the text wrote (#656): `text` is the file with them
    /// spliced in, `name` still the file's.
    rebound: Vec<gcs_core::edit::Rebound>,
}

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum Command {
    #[default]
    Check,
    Compile,
    Solve,
    Build,
}

struct Opts {
    command: Command,
    inputs: std::rc::Rc<objects::Inputs>,
    artifact: Option<(Program, Vec<u8>)>,
    solve_to: Option<String>,
    compile: Option<String>,
    compiled: Option<String>,
    json: bool,
    /// `--where NAME` — the names a reader asked about.  Empty asks about nothing in the text
    /// report and about everything in `--json`, which is the difference between a terminal and
    /// a file something else reads.
    wanted: Vec<String>,
    /// `--set NAME=VALUE` — top-level values read other than the document writes them (#656).
    set: Vec<(String, String)>,
    no_diagnose: bool,
    /// `--no-check`: the claims about solids left unjudged, and said, as `no_diagnose`'s are.
    no_check: bool,
    /// `--lint`: what the lint says (`program::lint`) beside elaboration's diagnostics.
    lint: bool,
    allow_unsolved: bool,
    output: Option<String>,
    /// What the run writes of its solids, in the order the command line gives it (#592): every
    /// one reads the sketch the run solved, so a solid two of them read is built once.
    outputs: Vec<Output>,
    /// The qualifiers given before every output: each output's where it is told none of its own.
    run: Qualifiers,
    native_stl: bool,
    /// `--stl-backend refine`: the core's Delaunay refinement of the material field.
    refine: bool,
    /// `--measure PATH` — exported files to measure against the solid's exact surface.
    measure: Vec<String>,
    measure_samples: usize,
    /// `--tolerance` — the export's stated tolerance: a value and the millimetres its unit is
    /// worth, `None` for the document's own unit (known only once the document is read).
    tolerance: Option<(f64,Option<f64>)>,
    /// An SVG has no screen, so the export must choose a `unit` — the world length of one screen
    /// pixel, which every constant size goes through.  A page width fixes it.
    width: f64,
    sheet: Option<String>,
    /// `--drawing PATH`: the `.svd` whose `fill` rules colour the parts (#677).
    drawing: Option<String>,
    /// `--progress`/`--no-progress`, or what a terminal is told unasked.
    say: watch::Say,
    /// `--timings`: the stages, and the slowest solids, claims and parts' rows, said at the end.
    timings: bool,
    /// `--components`: each component classified against the boundary contract (#452).
    components: bool,
    /// `--parts`: each part, how many, and the box it is cut from (#940).
    parts: bool,
    /// `--build`: every body built, and the empty ones said (#1056).
    build: bool,
    /// `--interference`: every pair of the solids shown read for shared material (#539).
    interference: bool,
    /// `--over NAME[=A..B]`: that check run over a declared parameter, or a stretch of it (#540).
    over: Option<String>,
}

impl Default for Opts {
    fn default() -> Opts {
        Opts {
            compile: None, compiled: None, solve_to: None, artifact: None,
            inputs: Default::default(), command: Command::Check,
            json: false,
            wanted: Vec::new(),
            set: Vec::new(),
            no_diagnose: false,
            no_check: false,
            lint: false,
            allow_unsolved: false,
            output: None,
            outputs: Vec::new(),
            run: Qualifiers::default(),
            native_stl: true,
            refine: false,
            measure: Vec::new(),
            measure_samples: 20000,
            tolerance: None,
            width: 800.0,
            sheet: None,
            drawing: None,
            say: watch::Say::Nothing,
            timings: false,
            components: false,
            parts: false,
            build: false,
            interference: false,
            over: None,
        }
    }
}

/// What an output may be told beside its path (#592): which solid, and for a picture its eye, its
/// size and what it leaves out.
#[derive(Default)]
struct Qualifiers {
    solid: Option<String>,
    view: Option<picture::Eye>,
    size: Option<usize>,
    hide: Option<Vec<String>>,
    /// `--zoom`'s objects, what `--png` is fitted to.
    zoom: Option<Vec<String>>,
    /// `--section`: the plane as written, read against the document it cuts.
    section: Option<String>,
}

/// A picture's longer side in pixels where `--size` says none.
const PICTURE_SIZE: usize = 1200;

/// What one output writes.
enum Writes {
    /// `--stl PATH` and `--step PATH`, one solid built once for both: the output of a drawing
    /// that is not a picture, and the reason a printer can be given a part at all.
    Export { stl: Option<String>, step: Option<String> },
    /// `--step-assembly PATH` — the objects as one STEP product structure, a part each.
    Assembly(String),
    /// `--flat DIR` — the parts cut from sheet, each its flat outline as a DXF file in DIR (#1393).
    Flat(String),
    /// `--gltf PATH` — the object as a viewer opens it, every face named.
    Gltf(String),
    /// `--png PATH` — the objects as the workspace shows them, drawn without a page (#541), from
    /// `--view`'s eye at `--size`, less `--hide`'s, fitted to `--zoom`'s.
    Png(String),
}

/// One file a run writes from its solids, and what it was told of its own.
struct Output {
    writes: Writes,
    own: Qualifiers,
}

impl Output {
    fn new(writes: Writes) -> Output {
        Output { writes, own: Qualifiers::default() }
    }

    /// The files it writes.
    fn paths(&self) -> Vec<&str> {
        match &self.writes {
            Writes::Export { stl, step } => stl.iter().chain(step).map(String::as_str).collect(),
            Writes::Assembly(p) | Writes::Flat(p) | Writes::Gltf(p) | Writes::Png(p) => vec![p.as_str()],
        }
    }
}

impl Opts {
    /// The qualifiers a qualifier given now sets, and how a refusal says which: the last output
    /// it qualifies (a picture's alone where `png`), else the run's.
    fn qualified(&mut self, png: bool) -> (&mut Qualifiers, String) {
        match self.outputs.iter_mut().rev().find(|o| !png || matches!(o.writes, Writes::Png(_))) {
            Some(o) => {
                let at = format!("for `{}`", o.paths()[0]);
                (&mut o.own, at)
            }
            None => (&mut self.run, "before every output".into()),
        }
    }

    /// The solid `o` writes: its own, else the run's.
    fn solid<'a>(&'a self, o: &'a Qualifiers) -> Option<&'a str> {
        o.solid.as_deref().or(self.run.solid.as_deref())
    }

    /// The solid `--measure PATH` is measured against: the one this run wrote `path` from, else
    /// the run's.
    fn measured(&self, path: &str) -> Option<&str> {
        self.outputs.iter().find(|o| o.paths().contains(&path))
            .map_or(self.run.solid.as_deref(), |o| self.solid(&o.own))
    }

    /// Whether any output writes a picture.
    fn pictured(&self) -> bool {
        self.outputs.iter().any(|o| matches!(o.writes, Writes::Png(_)))
    }

    /// `--stl PATH` or `--step PATH`: beside the export before it where that writes the other
    /// format and was told no solid of its own since (`--stl a.stl --step a.step --solid body`),
    /// else an export of its own.
    fn add_export(&mut self, stl: Option<String>, step: Option<String>) {
        let last = self.outputs.last_mut();
        if let Some(Output { writes: Writes::Export { stl: s, step: t }, own }) = last {
            let beside = stl.is_some() && s.is_none() || step.is_some() && t.is_none();
            if own.solid.is_none() && beside {
                if stl.is_some() { *s = stl; } else { *t = step; }
                return;
            }
        }
        self.outputs.push(Output::new(Writes::Export { stl, step }));
    }
}

/// `value` for a qualifier's `slot`, refused where `flag` was given it already (`at` says whose).
fn qualify<T>(slot: &mut Option<T>, value: T, flag: &str, at: &str) -> Result<(), String> {
    match slot.replace(value) {
        Some(_) => Err(format!("`{flag}` given twice {at}")),
        None => Ok(()),
    }
}

/// The options that take one value a run, whatever its outputs: each said once (#592), a second
/// refused, never taken over the first.
const ONCE: [&str; 12] = ["--compile", "--compiled", "--cache-dir",
                         "--stl-backend", "--kernel", "--verify-step", "--sheet", "--output",
                         "--width", "--tolerance", "--measure-samples", "--drawing"];

fn main() -> ExitCode {
    // the kernel reads no environment (#1082): what it narrates and how it plans are this
    // process's, read here and handed it
    let _ = gcs_core::brep::swept::dump::refusals(gcs_core::brep::Context::from_vars(|k| std::env::var_os(k))).set_default();
    let args: Vec<_> = std::env::args().skip(1).collect();
    use std::io::IsTerminal;
    ExitCode::from(run(&args, std::io::stderr().is_terminal()))
}

/// What the STEP files `paths` differ by, printed (`differ`): 0 where nothing does, 1 where
/// something does, 2 where one of them could not be read, as `diff` itself exits.
fn diff(paths: &[&String], json: bool) -> u8 {
    let mut read = Vec::new();
    for p in paths {
        let text = std::fs::read(p).map_err(|e| e.to_string());
        // a STEP file is ASCII, and a stray byte of a comment's no reason to refuse one
        match text.and_then(|t| gcs_core::differ::read(&String::from_utf8_lossy(&t)).map_err(|e| e.to_string())) {
            Ok(a) => read.push(a),
            Err(e) => { eprintln!("solventc: {p}: {e}"); return 2; }
        }
    }
    let d = gcs_core::differ::compared(&read[0], &read[1]);
    if json { println!("{}", gcs_core::differ::json(&d, &read[0], &read[1]).dump(Some(2))); } else {
        for l in gcs_core::differ::text(&d, &read[0], &read[1]) { println!("{l}"); }
    }
    u8::from(!d.none())
}

fn run(argv: &[String], terminal: bool) -> u8 {
    if argv.iter().any(|a| a == "--diff") {
        let rest: Vec<&String> = argv.iter().filter(|a| !matches!(a.as_str(), "--diff" | "--json")).collect();
        if rest.len() != 2 || rest.iter().any(|a| a.starts_with('-')) {
            return misuse("--diff needs two STEP files, the old and the new, and takes only --json beside them");
        }
        return diff(&rest, argv.iter().any(|a| a == "--json"));
    }
    let mut opts = Opts::default();
    let mut inputs = objects::Inputs::default();
    let mut args = argv.iter().cloned().peekable();
    opts.command = match args.peek().map(String::as_str) {
        Some("compile") => Command::Compile,
        Some("solve") => Command::Solve,
        Some("build") => Command::Build,
        _ => Command::Check,
    };
    if opts.command != Command::Check { args.next(); }
    let mut clean = false;
    let mut given: std::collections::BTreeSet<&str> = Default::default();
    let mut paths: Vec<String> = Vec::new();
    let mut said: Option<watch::Say> = None;
    while let Some(a) = args.next() {
        let flag = if a == "-o" { "--output" } else { a.as_str() };
        if let Some(&once) = ONCE.iter().find(|&&f| f == flag) {
            if !given.insert(once) {
                return misuse(format!("`{once}` given twice; it takes one value a run"));
            }
        }
        match a.as_str() {
            "--stl-backend" => match args.next().as_deref() {
                Some("occt") => { opts.native_stl = true; cad::ask_occt(); }
                Some("mesh") => opts.native_stl = false,
                Some("refine") => opts.refine = true,
                _ => return misuse("--stl-backend needs occt, mesh or refine"),
            },
            "--step" => match args.next() {
                Some(p) => opts.add_export(None, Some(p)),
                None => return misuse("--step needs a path"),
            },
            "--kernel" => match args.next().as_deref() {
                Some("occt") => cad::ask_occt(),
                Some("rust") => { cad::use_rust_kernel(); opts.native_stl = true; }
                _ => return misuse("--kernel needs occt or rust"),
            },
            "--verify-step" => match args.next().as_deref() {
                Some("light") => {}
                Some("full") => cad::verify_step_fully(),
                _ => return misuse("--verify-step needs light or full"),
            },
            "--drawing" => match args.next() {
                Some(p) => opts.drawing = Some(p),
                None => return misuse("--drawing needs a path"),
            },
            "--sheet" => match args.next() {
                Some(n) => opts.sheet = Some(n),
                None => return misuse("--sheet needs a name"),
            },
            "--output" | "-o" => match args.next() {
                Some(p) => opts.output = Some(p),
                None => return misuse("--output needs a path"),
            },
            "--width" => match args.next().and_then(|v| v.parse::<f64>().ok()) {
                Some(w) if w.is_finite() && w > 0.0 => opts.width = w,
                _ => return misuse("--width needs a page width in pixels"),
            },
            "--step-assembly" => match args.next() {
                Some(p) => opts.outputs.push(Output::new(Writes::Assembly(p))),
                None => return misuse("--step-assembly needs a path"),
            },
            "--flat" => match args.next() {
                Some(p) => opts.outputs.push(Output::new(Writes::Flat(p))),
                None => return misuse("--flat needs a directory"),
            },
            "--gltf" => match args.next() {
                Some(p) => opts.outputs.push(Output::new(Writes::Gltf(p))),
                None => return misuse("--gltf needs a path"),
            },
            "--png" => match args.next() {
                Some(p) => opts.outputs.push(Output::new(Writes::Png(p))),
                None => return misuse("--png needs a path"),
            },
            "--view" => match args.next().as_deref().map(picture::eye) {
                Some(Ok(eye)) => {
                    let (q, at) = opts.qualified(true);
                    if let Err(m) = qualify(&mut q.view, eye, "--view", &at) { return misuse(m); }
                }
                Some(Err(m)) => return misuse(m),
                None => return misuse("--view needs a view"),
            },
            "--size" => match args.next().and_then(|v| v.parse::<usize>().ok()).filter(|n| (16..=4096).contains(n)) {
                Some(n) => {
                    let (q, at) = opts.qualified(true);
                    if let Err(m) = qualify(&mut q.size, n, "--size", &at) { return misuse(m); }
                }
                None => return misuse("--size needs a side in pixels, 16 to 4096"),
            },
            "--hide" => match args.next() {
                Some(n) => {
                    let names = n.split(',').map(str::trim).filter(|n| !n.is_empty());
                    opts.qualified(true).0.hide.get_or_insert_with(Vec::new)
                        .extend(names.map(String::from));
                }
                None => return misuse("--hide needs a name"),
            },
            "--zoom" => match args.next() {
                Some(n) => {
                    let names = n.split(',').map(str::trim).filter(|n| !n.is_empty());
                    opts.qualified(true).0.zoom.get_or_insert_with(Vec::new)
                        .extend(names.map(String::from));
                }
                None => return misuse("--zoom needs a name"),
            },
            "--section" => match args.next() {
                Some(n) => {
                    if let Err(m) = cut_written(&n) { return misuse(m); }
                    let (q, at) = opts.qualified(true);
                    if let Err(m) = qualify(&mut q.section, n, "--section", &at) {
                        return misuse(m);
                    }
                }
                None => return misuse("--section needs a plane"),
            },
            "--stl" => match args.next() {
                Some(p) => opts.add_export(Some(p), None),
                None => return misuse("--stl needs a path"),
            },
            "--solid" => match args.next() {
                Some(n) => {
                    let (q, at) = opts.qualified(false);
                    if let Err(m) = qualify(&mut q.solid, n, "--solid", &at) { return misuse(m); }
                }
                None => return misuse("--solid needs a name"),
            },
            "--measure" => match args.next() {
                Some(p) => opts.measure.push(p),
                None => return misuse("--measure needs a path"),
            },
            // the value is optional: what follows is taken only when it reads as a length
            "--tolerance" => match args.peek().map(|v| length(v)) {
                Some(Some(Ok(t))) if t.0 > 0. => { args.next(); opts.tolerance = Some(t); }
                Some(Some(Ok(_))) => return misuse("--tolerance: a tolerance is a positive length"),
                Some(Some(Err(m))) => return misuse(format!("--tolerance: {m}")),
                _ => opts.tolerance = Some((gcs_core::solid::export::Tolerance::FABRICATION.millimetres,Some(1.))),
            },
            "--measure-samples" => match args.next().and_then(|v| v.parse::<usize>().ok()).filter(|&n| n > 0) {
                Some(n) => opts.measure_samples = n,
                None => return misuse("--measure-samples needs a positive count"),
            },
            "--where" => match args.next() {
                Some(n) => opts.wanted.push(n),
                None => return misuse("--where needs a name"),
            },
            "--set" => match args.next().as_deref().and_then(|v| v.split_once('=')) {
                Some((n, v)) => opts.set.push((n.to_string(), v.to_string())),
                None => return misuse("--set needs NAME=VALUE"),
            },
            "--json" => opts.json = true,
            "--no-diagnose" => opts.no_diagnose = true,
            "--no-check" => opts.no_check = true,
            "--lint" => opts.lint = true,
            "--module" => {
                let Some(arg) = args.next() else { return misuse("--module needs NAME=PATH") };
                if let Err(e) = inputs.import(&arg) { return misuse(e) }
            }
            "--compile" | "--compiled" | "--cache-dir" => {
                let Some(path) = args.next() else { return misuse(format!("{a} needs a path")) };
                match a.as_str() {
                    "--compile" => opts.compile = Some(path),
                    "--compiled" => opts.compiled = Some(path),
                    _ => inputs.directory = Some(objects::Directory(path.into())),
                }
            }
            "--clean" => clean = true,
            "--progress" => said = Some(watch::Say::Everything),
            "--no-progress" => said = Some(watch::Say::Nothing),
            "--timings" => opts.timings = true,
            "--components" => opts.components = true,
            "--parts" => opts.parts = true,
            "--build" => opts.build = true,
            "--interference" => opts.interference = true,
            "--over" => match args.next() {
                Some(v) => opts.over = Some(v.clone()),
                None => return misuse("--over needs the name of a declared parameter"),
            },
            "--allow-unsolved" => opts.allow_unsolved = true,
            "-h" | "--help" => {
                print!("{USAGE}");
                return 0;
            }
            "-V" | "--version" => {
                println!("solventc {VERSION}");
                return 0;
            }
            s if s.starts_with('-') => return misuse(format!("unknown option `{s}`")),
            s => paths.push(s.to_string()),
        }
    }
    if paths.is_empty() {
        return misuse("no document given");
    }
    let input = &paths[0];
    let binary = input.ends_with(".svo") || input.ends_with(".svs");
    let default_plan = std::env::var("SOLVENT_PLAN").as_deref() != Ok("plain")
        && std::env::var_os("SOLVENT_TRIM_EVERY").is_none();
    if opts.command != Command::Check || binary || opts.compile.is_some() || opts.compiled.is_some()
        || inputs.active() {
        if !default_plan { return misuse("object files require the default kernel plan") }
        if paths.len() != 1 || drawing(input) { return misuse("object files take one model") }
    }
    if matches!(opts.command, Command::Compile | Command::Solve) {
        if !opts.outputs.is_empty() || opts.compile.is_some() || opts.compiled.is_some() {
            return misuse("compile and solve each take one -o output")
        }
        let Some(out) = opts.output.take() else { return misuse("compile and solve need -o PATH") };
        if opts.command == Command::Compile {
            if binary { return misuse("compile needs a source model") }
            opts.compile = Some(out);
        } else {
            if !input.ends_with(".svo") || !out.ends_with(".svs") {
                return misuse("solve needs a .svo input and a .svs output")
            }
            inputs.collect = true;
            opts.solve_to = Some(out);
        }
    }
    if opts.compile.as_ref().is_some_and(|p| p == input || !p.ends_with(".svo")) {
        return misuse("--compile needs a separate .svo output")
    }
    if binary {
        if opts.compiled.is_some() { return misuse("an object input already supplies its compiled model") }
        match objects::read(input) {
            Ok(data) => opts.artifact = Some(data),
            Err(why) => { eprintln!("solventc: {why}"); return 1 }
        }
    }
    if let Some(o) = opts.outputs.first().filter(|_| paths.len() != 1) {
        let flag = match o.writes {
            Writes::Export { .. } => "--stl or --step",
            Writes::Assembly(_) => "--step-assembly",
            Writes::Flat(_) => "--flat",
            Writes::Gltf(_) => "--gltf",
            Writes::Png(_) => "--png",
        };
        return misuse(format!("{flag} writes the solids of one document, so it takes one"));
    }
    let native = opts.outputs.iter().any(|o| match &o.writes {
        Writes::Export { stl, step } =>
            step.is_some() || (stl.is_some() && !opts.refine && opts.native_stl),
        Writes::Assembly(_) => true,
        _ => false,
    });
    if opts.tolerance.is_some() && opts.measure.is_empty() && !native {
        return misuse("--tolerance holds a native export (or a measurement) to it; give --step, \
            --step-assembly, --stl by the kernel's export, or --measure");
    }
    if opts.over.is_some() && !opts.interference {
        return misuse("--over runs --interference over a declared parameter; give both");
    }
    if !opts.set.is_empty() && paths.len() != 1 {
        return misuse("--set gives a value of one document, so it takes one");
    }
    if opts.output.is_some() && paths.len() != 1 {
        return misuse("--output writes one file, so it takes one document");
    }
    // two outputs to one file would leave only the second (#592)
    let mut written: Vec<&str> = opts.output.iter().chain(&opts.compile).map(String::as_str).collect();
    if written.len() == 2 && written[0] == written[1] { return misuse("two outputs write the same file") }
    for p in opts.outputs.iter().flat_map(Output::paths) {
        if written.contains(&p) {
            return misuse(format!("two outputs write `{p}`"));
        }
        written.push(p);
    }
    // a qualifier given before every output and qualifying none would be dropped
    let run = &opts.run;
    if run.solid.is_some() && opts.outputs.is_empty() && opts.measure.is_empty() {
        return misuse("`--solid` says which solid an output writes, and none is given");
    }
    let qualified = [("--view", run.view.is_some()), ("--size", run.size.is_some()),
                     ("--hide", run.hide.is_some()), ("--zoom", run.zoom.is_some()),
                     ("--section", run.section.is_some())];
    for (flag, given) in qualified {
        if given && !opts.pictured() {
            return misuse(format!("`{flag}` qualifies a --png, and none is given"));
        }
    }
    if clean {
        inputs.directory = None;
        opts.compiled = None;
    } else if inputs.directory.is_none() && default_plan && opts.compiled.is_none()
        && (opts.command == Command::Build || opts.outputs.iter().any(|o| matches!(o.writes, Writes::Assembly(_)))) {
        inputs.directory = objects::Directory::user();
    }
    // a person watching a terminal is told of slow work unasked; a pipe or a file only on asking
    opts.say = said.unwrap_or(if terminal { watch::Say::Slow } else { watch::Say::Nothing });

    inputs.verbose = opts.say == watch::Say::Everything;
    opts.inputs = std::rc::Rc::new(inputs);
    let mut sources: Vec<Source> = Vec::new();
    for p in &paths {
        let source = match &opts.artifact {
            Some((prog, _)) => Ok(prog.text().to_owned()),
            None => std::fs::read_to_string(p),
        };
        match source {
            // a drawing hands its values on to the models it imports (#940)
            Ok(text) if drawing(p) => {
                sources.push(Source { name: p.clone(), text, rebound: Vec::new() })
            }
            Ok(text) => match gcs_core::edit::rebind(&text, &opts.set) {
                Ok((text, rebound)) => sources.push(Source { name: p.clone(), text, rebound }),
                Err(m) => return misuse(format!("--set: {p}: {m}")),
            },
            Err(e) => {
                eprintln!("solventc: {p}: {e}");
                return 1;
            }
        }
    }

    // the exit code is the worst of them, and every document is reported on whatever the others
    // did: a run over a directory should say everything it found, not stop at the first fault
    let mut worst = 0u8;
    let mut docs: Vec<Json> = Vec::new();
    for s in &sources {
        let (code, doc) = check(s, &opts);
        worst = worst.max(code);
        docs.extend(doc);
    }
    if opts.json {
        println!("{}", json::object([("documents", Json::Arr(docs))]).dump(Some(2)));
    }
    worst
}

/// Whether `path` names a drawing (`.svd`) rather than a model.
fn drawing(path: &str) -> bool {
    std::path::Path::new(path).extension().is_some_and(|e| e == "svd")
}

/// One document: its exit code, and its JSON report when one was asked for.
fn check(s: &Source, opts: &Opts) -> (u8, Option<Json>) {
    if drawing(&s.name) {
        return check_drawing(s, opts);
    }
    if opts.say == watch::Say::Nothing && !opts.timings {
        return check_model(s, opts, &mut Default::default());
    }
    let watch = watch::Watch::new(opts.say);
    let mut places = Places::new();
    // the whole run is work of its own, so time no stage names is still said (#851)
    let out = progress::listen(watch.clone(), || {
        progress::during(|| progress::Work::run(&s.name), || check_model(s, opts, &mut places))
    });
    if opts.say == watch::Say::Everything {
        watch.summary();
    }
    if opts.timings {
        timings(s, opts, &watch.timings.borrow(), &places);
    }
    out
}

/// How many of the slowest solids, claims and parts' rows `--timings` lists.
const TIMINGS: usize = 12;

/// Where each solid and each claim about solids was written, by `progress::At`: the offset of its
/// statement in the document, for those the document itself wrote.
type Places = std::collections::BTreeMap<progress::At, u32>;

/// `--timings`: the core's lines, every stage of the run first (#851), then the slowest objects,
/// each at its statement.  Beside the JSON report rather than in it, as `--measure`'s lines are.
fn timings(s: &Source, opts: &Opts, timings: &progress::Timings, places: &Places) {
    let line = |l: String| if opts.json { eprintln!("{l}") } else { println!("{l}") };
    line(format!("{}: {}", s.name, timings.stages_heading()));
    for text in timings.stages() {
        line(format!("  {text}"));
    }
    line(format!("{}: {}", s.name, timings.heading()));
    for (text, work) in timings.lines(TIMINGS) {
        match work.at.and_then(|a| places.get(&a)) {
            Some(&lo) => {
                let (l, c) = line_col(&s.text, lo);
                line(format!("  {text}  {}:{l}:{c}", s.name));
            }
            None => line(format!("  {text}")),
        }
    }
}

/// The `Places` of a document: a solid a module's component made is where the document made that
/// instance of it.
fn where_written(prog: &Program, e: &Elaborated) -> Places {
    use gcs_core::ir::PathStep;
    use gcs_core::progress::At;
    let mut places = Places::new();
    for i in 0..e.sketch.solids.len() {
        let Some(site) = e.map.site_of(gcs_core::model::EntRef::solid(i)) else { continue };
        let lo = if prog.document_stmt(site.stmt).is_some() { Some(site.span.lo) } else {
            site.path.0.iter().rev().find_map(|step| match step {
                PathStep::Instance(id) | PathStep::Copy { block: id, .. } =>
                    prog.document_stmt(*id).map(|st| st.span.lo),
            })
        };
        if let Some(lo) = lo { places.insert(At::Solid(i), lo); }
    }
    let claims = e.sketch.solid_claims.iter().map(|c| c.stmt())
        .chain(e.sketch.clear_among.iter().map(|c| c.stmt));
    for stmt in claims {
        if let Some(st) = prog.document_stmt(gcs_core::syntax::StmtId(stmt)) {
            places.insert(At::Stmt(stmt), st.span.lo);
        }
    }
    places
}

/// Each invocation links its own input graph. Only the definitions are independent
/// of their caller. A model or solution must also match the entire linked graph.
fn read_model(s: &Source, opts: &Opts)
    -> (Program, Vec<SynErr>, Elaborated, Option<object::Solution>) {
    let (mut prog, errs) = match &opts.artifact {
        Some((p, _)) if p.text() == s.text => (p.clone(), Vec::new()),
        _ => parse(&s.text),
    };
    let inputs = &opts.inputs;
    // Preserve the rule that a document cannot import itself when opened
    // through its compiled or solved sibling.
    let source = match &opts.artifact {
        Some(_) => std::path::Path::new(&s.name).with_extension("sv").to_string_lossy().into_owned(),
        None => s.name.clone(),
    };
    let mut resolve = |name: &str| inputs.resolve(name).or_else(|| beside(name, &source));
    let linked = if inputs.active() {
        gcs_core::modules::link_with(&mut prog, &mut resolve, inputs.as_ref())
    } else {
        gcs_core::modules::link(&mut prog, &mut resolve)
    };
    let hit = if !errs.is_empty() || !linked.is_empty() {
        None
    } else if let Some((_, data)) = &opts.artifact {
        object::restore(&prog, data)
    } else if let Some(path) = &opts.compiled {
        std::fs::read(path).ok().and_then(|bytes| object::restore(&prog, &bytes))
    } else {
        inputs.directory.as_ref().and_then(|dir| dir.model(&prog))
    };
    let mut geometry = gcs_core::solid::Incremental::default();
    geometry.store = Some(inputs.clone());
    let geometry = std::rc::Rc::new(geometry);
    let (mut e, solution) = match hit {
        Some((mut e, mut answer, parts)) => {
            progress::made(progress::Made::ElaborationReused, String::new);
            if inputs.verbose { cad::progress::stage("loaded compiled model"); }
            inputs.parts.borrow_mut().extend(parts);
            e.sketch.caches.incremental = Some(geometry.clone());
            if let Some((sk, _)) = &mut answer { sk.caches.incremental = Some(geometry); }
            (e, answer)
        }
        None => {
            // Rebinding a solved snapshot discards its pose, but the same exact
            // parts remain available under their own, independent recipe keys.
            if let Some((_, data)) = &opts.artifact {
                if let Some(parts) = object::parts(data) { inputs.parts.borrow_mut().extend(parts); }
            }
            (gcs_core::program::elaborate_with(&prog, inputs.active().then_some(geometry)), None)
        }
    };
    // a module's diagnostics are the document's to hear, before the elaboration's
    let mut diags = linked;
    diags.append(&mut e.diags);
    e.diags = diags;
    (prog, errs, e, solution)
}

/// A document's first line, what came of it, then each value the run read over the one it
/// writes, so a pasted report says how it was run (#656).
fn headline(s: &Source, outcome: &str) {
    println!("{}: {outcome}", s.name);
    for b in &s.rebound {
        println!("  {}", report::rebound_text(b));
    }
}

/// What a refused document's own numbers fail of what is claimed of them, which is often why: a bend's
/// `claim r > 0mm` beside the solid no such bend has.
fn refuted(e: &Elaborated) -> Vec<String> {
    e.value_claims.iter().filter(|c| !c.holds)
        .map(|c| report::value_claim_text(e.sketch.units, c)).collect()
}

fn check_model(s: &Source, opts: &Opts, places: &mut Places) -> (u8, Option<Json>) {
    let elaborating = || progress::Work::elaborate(&s.name);
    let (prog, errs, mut e, solution) = progress::during(elaborating, || read_model(s, opts));
    let compiled_diags = e.diags.len();
    if opts.lint {
        let library = |name: &str| opts.inputs.resolve(name).is_none() && file_beside(name, &s.name).is_none();
        let said = gcs_core::program::lint(&prog, &e, &library);
        e.diags.extend(said);
    }
    if opts.timings || opts.interference || opts.build {
        *places = where_written(&prog, &e);
    }
    // Nothing is said in `--json` mode, so nothing is worked out either: the collapse below is
    // part of deciding what to print, and running it to feed a function that discards every line
    // is work done for no reader.
    if !opts.json {
        // a syntax error is a diagnostic like any other; it just has no `Code` of its own yet
        for x in &errs {
            say(s, x.span.lo, "error", "E001", &x.message);
        }
        // the same reference can be reported by expansion and again by the build that follows
        // it; saying it twice is a repetition and not a second finding, so identical lines
        // collapse.  The *wording* is still the core's — this is paging, like `SHOW` below.
        let mut said: std::collections::BTreeSet<(u32, &str, &str)> = Default::default();
        for d in &e.diags {
            let (sev, code) = (severity(d.severity()), d.code.as_str());
            if said.insert((d.span.lo, code, &d.message)) {
                say(s, d.span.lo, sev, code, &d.message);
            }
        }
    }
    if !errs.is_empty() || !e.ok() {
        if !opts.json {
            headline(s, "did not elaborate");
            for line in refuted(&e) { println!("  {line}"); }
        }
        return (1, opts.json.then(|| {
            doc_json(s, &errs, None, None, &e, &[], Json::Null, Json::Null, &opts.wanted)
        }));
    }

    let write_cache = solution.is_none() && opts.inputs.directory.is_some();
    if opts.compile.is_some() || write_cache {
        let lint = e.diags.split_off(compiled_diags);
        let bytes = object::compile(&e, None);
        e.diags.extend(lint);
        if let Some(path) = &opts.compile {
            let written = bytes.as_deref().ok_or_else(|| "model cannot be archived".to_string())
                .and_then(|b| cad::output::write(path, b));
            if let Err(why) = written {
                eprintln!("solventc: {path}: {why}");
                return (1, None);
            }
        }
        if let (Some(dir), Some(bytes)) = (&opts.inputs.directory, bytes) {
            dir.write("model", object::key(&prog), &bytes);
        }
    }
    if opts.command == Command::Compile {
        if !opts.json { headline(s, "compiled"); }
        return (0, opts.json.then(|| doc_json(s, &errs, None, None, &e, &[], Json::Null, Json::Null, &opts.wanted)));
    }
    let (mut sk, r) = match solution {
        Some(answer) => {
            if opts.say == watch::Say::Everything { cad::progress::stage("reused settled solution"); }
            answer
        }
        None => {
            let mut sk = e.sketch.clone();
            let solving = || progress::Work::solve(&e.sketch);
            let r = progress::during(solving, || solve(&mut sk, SolveOpts::default()));
            (sk, r)
        }
    };
    if r.settled() && (write_cache || opts.solve_to.is_some()) {
        if opts.solve_to.is_some() {
            for i in gcs_core::overview::objects(&sk) {
                gcs_core::brep::export::prebuild(&sk, i);
            }
        }
        let lint = e.diags.split_off(compiled_diags);
        let bytes = object::archive(&e, Some((&sk, &r)), &opts.inputs.parts.borrow());
        e.diags.extend(lint);
        if let Some(path) = &opts.solve_to {
            let result = bytes.as_deref().ok_or_else(|| "solution cannot be archived".to_owned())
                .and_then(|b| cad::output::write(path, b));
            if let Err(why) = result {
                eprintln!("solventc: {path}: {why}");
                return (1, None);
            }
        }
        if let (Some(dir), Some(bytes)) = (&opts.inputs.directory, bytes) {
            dir.write("solution", object::key(&prog), &bytes);
        }
    }
    // a solve that stopped on its iteration limit is no answer, whatever its residual (#449)
    let solved = r.settled();
    let mut invalid = gcs_core::program::solid_diagnostics(&sk, &e.map, &e.program);
    // read at a pose the solve did not settle on, they are no finding about the document: said
    // under the solve's report, never in place of it, and never the exit (#571)
    let unbuilt = if solved { Vec::new() } else { std::mem::take(&mut invalid) };
    let failed = invalid.iter().any(|d| d.severity() == Severity::Error);
    // a part that leaves its root to its seeds, read at the solved pose (#461 PT5)
    if opts.lint && !failed && unbuilt.is_empty() {
        invalid.extend(gcs_core::parts::roots(&e, &sk));
        // a part by what it says and a tool by its use (#1056)
        invalid.extend(gcs_core::program::cutters(&e, &sk));
    }
    if !opts.json {
        for d in &invalid { say(s, d.span.lo, severity(d.severity()), d.code.as_str(), &d.message); }
        if failed {
            for line in refuted(&e) { println!("{}: {line}", s.name); }
        }
    }
    e.diags.extend(invalid);
    if failed {
        return (1, opts.json.then(|| {
            doc_json(s, &[], Some(&r), None, &e, &[], Json::Null, Json::Null, &opts.wanted)
        }));
    }
    let diagnosing = || progress::Work::diagnose(&s.name);
    let d = (!opts.no_diagnose)
        .then(|| progress::during(diagnosing, || {
            diagnose(&mut sk, DiagnoseOptions {
                settled: solved, solid_claims: !opts.no_check, certify: true,
                ..DiagnoseOptions::default()
            })
        }));
    // the claims about solids, and the curves said to lie on one's face, a quick run leaves: under
    // `--no-diagnose` as under `--no-check` (#1852)
    let leaves = opts.no_check || opts.no_diagnose;
    let claimed = sk.solid_claims.len() + sk.clear_among.len() + sk.on_faces.len()
        + sk.face_touches.len();
    let unjudged = if leaves { claimed } else { 0 };
    // the claims over a set of faces (#993) to judge, and how many are left (#1867): under
    // `--no-check` those a solid would be built for, asked before anything below builds one
    let judges = |c: &&FacesClaimed| {
        solved && (!opts.no_check || gcs_core::program::faces_read(&sk, &e.map, c))
    };
    let faces: Vec<FacesClaimed> = e.face_claims.iter().filter(judges).cloned().collect();
    let faces_left = if leaves { e.face_claims.len() - faces.len() } else { 0 };
    // and those over the geometry, which the diagnosis judges
    let drawn_left = if opts.no_diagnose { report::geometry_claims(&sk, &e.map) } else { 0 };
    let say_unjudged = || if leaves {
        for line in report::solid_claims_unjudged_texts(&sk).into_iter()
            .chain(report::face_claims_unjudged_text(faces_left))
            .chain(report::geometry_claims_unjudged_text(drawn_left)) { println!("  {line}"); }
    };
    // read at the solved pose, before anything below builds or exports
    let components = opts.components.then(|| gcs_core::boundary::classify(&e, &sk));

    // whether a solid `--where` asked for is not built (#387)
    let mut unmeasured = false;
    if !opts.json {
        headline(s, r.outcome());
        if !solved {
            println!("  {} (max residual {:.3e})", r.message, r.max_residual);
        }
        // each material the document states, and what is made of it (#510 P3)
        for name in sk.materials.keys() {
            println!("  material {}", gcs_core::report::material_text(&sk, name));
        }
        // each claim over the document's values, judged before the solve (#596)
        for c in &e.value_claims {
            println!("  {}", gcs_core::report::value_claim_text(sk.units, c));
        }
        // what each scenario's supports leave free, and where a stress it asks for is
        // unbounded (#510 P7), then what its frames answer of each requirement (#510 S0): read
        // at the solved pose, a line only where there is something
        if solved {
            for st in &e.scenarios {
                let (words, read) = gcs_core::diagnose::analysis::scenario_read(&sk, &st.scenario);
                for w in words {
                    println!("  {w}");
                }
                for a in gcs_core::report::scenario_answers(&sk, st, &read) {
                    println!("  {}", a.text);
                }
            }
            // and what the drawing states a beam or a solid is made of (#510)
            for a in gcs_core::report::measure_answers(&sk, &e.measures) {
                println!("  {}", a.text);
            }
            // each claim over what the solve gives, judged where it landed (#940)
            let measured: Vec<_> = e.measured_claims.iter()
                .map(|c| gcs_core::program::judge_measured(&sk, &e.map, c)).collect();
            for j in &measured {
                println!("  {}", gcs_core::report::measured_claim_text(sk.units, j));
            }
            // and the limits none of them reads (#1898)
            let unread = gcs_core::report::unread_limits_text(&sk, &e.value_claims, &measured);
            if let Some(line) = unread {
                println!("  {line}");
            }
            // and each over a set of faces (#993), which reads the solid they are of
            for c in &faces {
                let judged = gcs_core::program::judge_faces(&sk, &e.map, c);
                let said = gcs_core::report::face_claim_text(sk.units, &judged);
                println!("  {}", gcs_core::report::as_drawn(&sk, &said));
            }
        }
        if let Some(d) = &d {
            println!("  {}", gcs_core::diagnose::summary(d));
            // a plane's freedoms by the ledger's names; a line only where one is left
            let views = gcs_core::diagnose::view_freedoms(&sk, d);
            if !views.is_empty() {
                println!("  free views: {}", views.join(", "));
                // a plane is over any two directions: where nothing holds its own square, that
                // is the row to write (#1056)
                for p in gcs_core::diagnose::leaning_views(&sk, d) {
                    println!("  {}", gcs_core::diagnose::leaning_said(&p));
                }
            }
            // each set a point is put on, as the curve it is (#106)
            for s in gcs_core::report::set_texts(&sk, &|r| e.map.said(r)) {
                println!("  {s}");
            }
            // each bound read along a curve (#74), and that it is sampled
            for s in gcs_core::report::ranged_texts(&sk, &e.map) {
                println!("  {s}");
            }
            // each spline through corners that runs against the line its end is held along
            for s in gcs_core::report::against_texts(&sk, &e.map) {
                println!("  {s}");
            }
            // each declared parameter: what reads it, and how far the drawing runs over it (#391)
            for p in d.parameters.iter().filter(|p| !p.readers.is_empty()) {
                report_set(&sk, &e.map, &format!("driven by {}", p.name), &p.readers);
                println!("  {}", gcs_core::report::parameter_text(&sk, &p.name));
            }
            // a requirement out of reach is the whole conflict, said with why (#510 P7), not as
            // one to remove
            if d.out_of_reach.is_empty() {
                report_set(&sk, &e.map, "conflict", d.conflicts.as_deref().unwrap_or(&[]));
                for k in &d.conflict_turns {
                    if let Some(text) = gcs_core::report::orientation_text(&sk, k, &|r| e.map.said(r)) {
                        println!("  conflict: {text}");
                    }
                }
            }
            // nor one of a figure's own rows, which no statement is: the figure, with why
            for &f in &d.undrawable {
                let name = e.map.said(f).unwrap_or_else(|| gcs_core::model::entity_name(f));
                println!("  conflict: {name}: {}", gcs_core::diagnose::undrawable_text(&sk, f));
            }
            for (id, why) in &d.out_of_reach {
                if let Some(c) = sk.constraint(*id) {
                    println!("  {}: {why}",
                             io::describe_with(c, e.map.word_of(c.id), &|r| e.map.said(r)));
                }
            }
            report_set(&sk, &e.map, "over", &d.over);
            // the numbers that make a linkage move: change one and it locks (#67)
            report_set(&sk, &e.map, "moves by", &d.moving);
            report_set(&sk, &e.map, "implied", &d.implied);
            // a row said twice across statements none of which can go whole (#850)
            report_set(&sk, &e.map, "said twice among", &d.said_twice);
            // every claim is answered, the one that holds too (#904 B10)
            // — one of a curve's points in the core's own words, with its place (#1669)
            let plain = |ids: &[u32]| -> Vec<u32> {
                ids.iter().copied()
                    .filter(|&id| sk.constraint(id)
                        .is_none_or(|c| c.ranged.is_none() && c.over.is_none())).collect()
            };
            let claim = |word: &str| gcs_core::report::as_drawn(&sk, &format!("claim {word}"));
            // a bound claimed, with what it reads
            let reads = |id: u32| gcs_core::report::claimed_bound_text(&sk, id);
            report_with(&sk, &e.map, &claim("theorem"), &plain(&d.claims_theorem), |id| {
                let proved = d.claims_certified.iter().find(|c| c.0 == id);
                proved.map(|p| gcs_core::report::certified_text(p.1)).or_else(|| reads(id))
            });
            report_with(&sk, &e.map, &claim("refuted"), &plain(&d.claims_violated), reads);
            report_with(&sk, &e.map, &claim("independent"), &d.claims_consuming, reads);
            for line in gcs_core::report::claims_along_texts(&sk, d, &e.map) {
                println!("  {line}");
            }
            report_set(&sk, &e.map, "bound broken", &d.bounds_violated);
            // each limit along a parameter, and where it is only just met (#74)
            let said = |id: u32| sk.constraint(id).map_or(String::new(), |c| {
                io::describe_with(c, e.map.word_of(c.id), &|r| e.map.said(r))
            });
            for line in gcs_core::report::limits_text(&sk, d, &said).into_iter()
                .chain(gcs_core::report::claims_over_texts(&sk, d, &said)) {
                println!("  {line}");
            }
            // each orientation the document states that the solution breaks (#157)
            for k in &d.orientations_violated {
                let name = |r| e.map.said(r);
                if let Some(text) = gcs_core::report::orientation_text(&sk, k, &name) {
                    println!("  orientation broken: {text}");
                }
            }
            report_set(&sk, &e.map, "degenerate", &d.collapsed);
            // what it says of the document's parts, in their terms (#461 D1–D3)
            for line in gcs_core::parts::text(&gcs_core::parts::read(&e, &sk, d, solved)) {
                println!("  {line}");
            }
            // what each energy came to, in its statement's words (#121)
            for &(id, v) in &d.extrema {
                if let Some(c) = sk.constraint(id) {
                    let said = io::describe_with(c, e.map.word_of(c.id), &|r| e.map.said(r));
                    println!("  {}", gcs_core::report::energy_text(v, &said));
                }
            }
            // what each `least` came to (§9.13, #74)
            for s in &d.leasts {
                println!("  {}", gcs_core::report::least_text(&sk, s, &|r| e.map.said(r)));
            }
            // the claims about solids, in the core's own words: what was asked, what was
            // measured, and — for one the faceting cannot decide — that it could not
            for v in &d.solid_claims {
                let said = gcs_core::report::solid_claim_text(v);
                println!("  {}", gcs_core::report::as_drawn(&sk, &said));
            }
            if let Some(line) = gcs_core::report::certified_solids_text(&d.solid_claims) {
                println!("  {line}");
            }
            // and each that no two of several solids share material (#1894), with the pairs that do
            for line in d.clear_among.iter()
                .flat_map(|v| gcs_core::report::clear_among_texts(&sk, v)) {
                println!("  {}", line.replace('\n', "\n  "));
            }
            // each curve said to lie on a face (#1394): a claim answered, a statement said where
            // it does not hold
            for v in d.on_faces.iter().filter(|v| v.on.claim || v.holds() != Some(true)) {
                let said = gcs_core::report::on_face_text(sk.units, v);
                let said = if v.on.claim { gcs_core::report::as_drawn(&sk, &said) } else { said };
                println!("  {said}");
            }
            // each two faces claimed to touch (#1895)
            for v in &d.face_touches {
                let said = gcs_core::report::touch_text(sk.units, v);
                println!("  {}", gcs_core::report::as_drawn(&sk, &said));
            }
            say_unjudged();
            // each meshing's contact over its phase, in the core's words (#283)
            for i in 0..sk.meshings.len() {
                println!("  {}", gcs_core::report::meshing_text(&sk, i));
            }
            // each body traced in space, and whether it is regular over its domain (#326)
            let owned = sk.undrawn();
            for i in (0..sk.traced.len()).filter(|&i| {
                !owned.contains(&gcs_core::model::EntRef::new(gcs_core::model::EntKind::Traced, i))
            }) {
                println!("  {}", gcs_core::report::traced_text(&sk, i));
            }
            // each curve whose body states a rate: how far it is integrated (#339 D2)
            for i in 0..sk.curves.len() {
                if let Some(text) = gcs_core::report::rates_text(&sk, i) {
                    let r = gcs_core::model::EntRef::new(gcs_core::model::EntKind::Curve, i);
                    let name = e.map.said(r).unwrap_or_else(|| format!("curve {i}"));
                    println!("  {name}: {text}");
                }
            }
            // a solid's failure at an unsolved pose is said once, under `NOT_BUILT` below
            // — and one the document names nowhere, by the names of those that are
            let said = |w: &str| unbuilt.iter().any(|u| u.message == w)
                || !unbuilt.is_empty() && w.starts_with("`#");
            for w in d.warnings.iter().filter(|w| !said(w)) {
                println!("  note: {w}");
            }
        } else {
            say_unjudged();
        }
        if !unbuilt.is_empty() {
            println!("  {}", gcs_core::program::NOT_BUILT);
            for d in &unbuilt {
                let (line, col) = line_col(&s.text, d.span.lo);
                println!("    {}:{line}:{col}: note[{}]: {}", s.name, d.code.as_str(), d.message);
            }
        }
        // (the JSON's are read with its positions, below)
        for q in &opts.wanted {
            let rows = wanted(&sk, &e.map, std::slice::from_ref(q));
            let values = values_wanted(&e, std::slice::from_ref(q));
            let unanswered = rows.is_empty() && values.is_empty();
            let refused = refused_where(&sk, &e, q, unanswered);
            let parts = report::given_parts(&e.program, sk.units, &|n| under(n, q));
            if unanswered && refused.is_empty() && parts.is_empty() {
                println!("  where {q}: {}", report::nothing_named(&e.map, q));
            }
            unmeasured |= !refused.is_empty();
            for why in refused {
                println!("  where {q}: {why}");
            }
            for (n, v) in rows {
                // a position is one of an entity's own numbers, which is `SpecKind::Scalar`
                // exactly — so it is read to `READING_SIG` like every other number a person is
                // shown, and converted by nothing: it is already in the units of the drawing
                println!("  {n} = {}", expr::reading(SpecKind::Scalar, v));
            }
            for note in off_a_mesh(&sk, &e.map, std::slice::from_ref(q)).into_iter()
                .chain(report::past_ends(&sk, &e.map, q)) {
                println!("  note: {note}");
            }
            // a body a file gives has no face a path names: each by what it is (#993 stage 3)
            for (n, faces) in faces_wanted(&sk, &e.map, std::slice::from_ref(q)) {
                println!("  {n}: {} face{} the file gives", faces.len(), if faces.len() == 1 { "" } else { "s" });
                for f in &faces { println!("    {}", report::face_text(f)); }
            }
            // each part of a file of several solids, by the name it is read by (#1610)
            for p in &parts { println!("  {}", report::part_text(p)); }
            // and a number the document names, in the unit it reads in (#596)
            for (n, v) in values {
                println!("  {}", report::value_text(sk.units, n, v));
            }
        }
    }
    if !opts.json {
        for line in components.iter().flatten().flat_map(gcs_core::boundary::text) {
            println!("  {line}");
        }
    }
    // the cut list (#940), read where the solve landed
    let mut code = if solved || (opts.allow_unsolved && opts.solve_to.is_none()) { 0 } else { 2 };
    // a curve stated on a face it is off is a drawing that is not what it says (#1394)
    if solved && d.as_ref().is_some_and(|d| d.on_faces.iter().any(|v| v.broken())) {
        code = 1;
    }
    let cut = opts.parts.then(|| gcs_core::stock::cut_list(&sk));
    match &cut {
        Some(Ok(parts)) if !opts.json => {
            for line in gcs_core::stock::text(&sk, parts) {
                println!("  {line}");
            }
        }
        Some(Err(why)) => {
            eprintln!("solventc: --parts: {why}");
            code = 1;
        }
        _ => {}
    }
    let site = |i: usize| places.get(&progress::At::Solid(i)).map(|&lo| {
        let (line, col) = line_col(&s.text, lo);
        format!("{}:{line}:{col}", s.name)
    });
    // every body built and the empty ones said (#1056), where the solve landed
    let mut built = None;
    if opts.build && solved {
        let found = gcs_core::brep::export::all_built(&sk, &gcs_core::overview::objects(&sk));
        if !opts.json {
            for line in report::all_built_text(&sk, &found, &site) {
                println!("  {line}");
            }
        }
        if !found.sound() { code = 1; }
        built = Some(report::all_built_json(&sk, &found));
    }
    // every pair of the solids shown (#539), where the solve landed or over a parameter (#540)
    let mut interference = None;
    if opts.interference && solved {
        let shown = gcs_core::overview::shown_objects(&sk);
        let (lines, json) = match &opts.over {
            None => {
                let found = gcs_core::clear::interference(&sk, &shown);
                (report::interference_text(&sk, &found, &site), report::interference_json(&sk, &found))
            }
            Some(over) => {
                // each pair as it is first found, so a sweep cut short has said it (#1371): on
                // stderr, as the rest of what is said as the run goes
                let found = stretch(&sk, over).and_then(|over| {
                    gcs_core::clear::interference_over(&sk, &over, &shown, &mut |w| {
                        if opts.say != watch::Say::Nothing {
                            cad::progress::stage(&report::interference_first_text(&sk, &over, w, &site));
                        }
                    })
                });
                match found {
                    Ok(found) => (report::interference_over_text(&sk, &found, &site),
                                  report::interference_over_json(&sk, &found)),
                    Err(why) => {
                        eprintln!("solventc: --over {over}: {why}");
                        code = 1;
                        (vec![], Json::Null)
                    }
                }
            }
        };
        if !opts.json {
            for line in lines {
                println!("  {line}");
            }
        }
        interference = Some(json);
    }
    // each export in its turn, then the pictures, of one solved sketch and its memo, so a solid
    // two of them read is built once (#592).  The pictures read a copy of it given what each
    // export built: an export's own build is the same solid as the memo's, its faces named by its
    // recipe, which a picture never reads and every other output does
    let exports: Vec<&Output> = opts.outputs.iter()
        .filter(|o| matches!(o.writes, Writes::Export { .. } | Writes::Assembly(_))).collect();
    let seen = (opts.pictured() && !exports.is_empty()).then(|| sk.clone());
    // each part's colour where an output carries it (#677): the drawing's, and the palette's for
    // the rest where parts are told apart; one solid's STEP takes the drawing's alone (#668)
    let coloured = opts.pictured() || exports.iter()
        .any(|o| matches!(o.writes, Writes::Assembly(_) | Writes::Export { step: Some(_), .. }));
    let drawn = if !coloured { Default::default() } else {
        drawn_colours(&sk, &e, s, opts).unwrap_or_else(|message| {
            eprintln!("solventc: {message}");
            code = 1;
            Default::default()
        })
    };
    let mut colours = if coloured { gcs_core::colours::palette(&sk) } else { Default::default() };
    colours.extend(&drawn);
    // what the drawing leaves free, read once for every export it refuses (#996)
    let free = gcs_core::program::Free::default();
    for o in exports {
        let written = match &o.writes {
            Writes::Assembly(path) => assembly(&sk, &mut e, s, opts, path, opts.solid(&o.own), &colours,
                                               seen.as_ref(), solved, &free),
            _ => export(&sk, &mut e, s, opts, o, &drawn, seen.as_ref(), solved, &free),
        };
        if !written {
            code = 1;
        }
    }
    if let Some(path) = &opts.output {
        // the writer is `gcs_core::svg`, not this crate's: an "export SVG" button in the web app
        // must not be a second implementation, the same reason callout layout is in the core
        if let Err(err) = std::fs::write(path, gcs_core::svg::render(&sk, opts.width)) {
            eprintln!("solventc: {path}: {err}");
            code = 1;
        }
    }
    let mut cuts: Vec<Json> = Vec::new();
    for o in &opts.outputs {
        let solid = opts.solid(&o.own);
        match &o.writes {
            Writes::Export { .. } | Writes::Assembly(_) => {}
            Writes::Flat(dir) => match flat(&sk, opts, dir, solid, solved) {
                Ok((cut, whole)) => {
                    if !whole { code = 1; }
                    cuts.push(gcs_core::flat::json(&sk, &cut));
                }
                Err(message) => { eprintln!("solventc: {message}"); code = 1; }
            },
            Writes::Gltf(path) => {
                // a named solid, or **every object the document has** — glTF holds a scene, so
                // unlike an STL it need not be told which one part of an assembly to be
                let which: Vec<usize> = match solid {
                    Some(_) => match pick_solid(&sk, solid) {
                        Ok(i) => vec![i],
                        Err(m) => {
                            eprintln!("solventc: {m}");
                            code = 1;
                            Vec::new()
                        }
                    },
                    None => gcs_core::overview::objects(&sk),
                };
                if which.is_empty() && solid.is_none() {
                    eprintln!("solventc: this document has no solid to write");
                    code = 1;
                } else if !which.is_empty() {
                    let said = say_ahead(&sk, &which, path, true);
                    match gcs_core::gltf::checked_glb(&sk, &which, gcs_core::solid::ApproximationPolicy::Mesh) {
                        Ok(bytes) => {
                            for &i in &which { say_unbuilt(&sk, i, path, &said); }
                            // a mark the file does not carry (#1394)
                            for unmarked in gcs_core::brep::export::unmarked(&sk, &which) {
                                eprintln!("solventc: {path}: {unmarked}");
                            }
                            if let Err(err) = cad::output::write(path, &bytes) {
                                eprintln!("solventc: {err}"); code = 1;
                            }
                        }
                        Err(message) => { eprintln!("solventc: {message}"); code = 1; }
                    }
                }
            }
            Writes::Png(path) => {
                // what the workspace shows, at the pose the run reached: a drawing that did not
                // solve is still looked at, as its SVG is still written
                let (own, run) = (&o.own, &opts.run);
                let hide = own.hide.as_ref().or(run.hide.as_ref()).map_or(&[][..], Vec::as_slice);
                let zoom = own.zoom.as_ref().or(run.zoom.as_ref()).map_or(&[][..], Vec::as_slice);
                let eye = own.view.or(run.view).unwrap_or(picture::HOME);
                let toward = gcs_core::overview::workspace::eye_frame(eye.az, eye.el)[2];
                let section = match own.section.as_ref().or(run.section.as_ref())
                    .map(|n| cut_plane(&sk, &e.map, n, toward)).transpose() {
                    Ok(c) => c.unwrap_or_default(),
                    Err(m) => { eprintln!("solventc: {path}: {m}"); code = 1; continue; }
                };
                let ask = picture::Ask {
                    eye,
                    size: own.size.or(run.size).unwrap_or(PICTURE_SIZE),
                    solid,
                    hide,
                    zoom,
                    section,
                    colours: &colours,
                    tolerance: tolerance(&sk, opts).ok().flatten(),
                };
                // each solid to be meshed from its field said before it is: that refinement is
                // what a picture of a refused build waits on (#961)
                let mut said: Vec<String> = Vec::new();
                let mut ahead = |line: String| {
                    eprintln!("solventc: {path}: {line}");
                    said.push(line);
                };
                match picture::render(seen.as_ref().unwrap_or(&sk), &ask, &mut ahead) {
                    Ok(drawn) => {
                        // an object that does not evaluate is left out, as the box leaves it, and
                        // said against the picture it is missing from: the picture is written, and
                        // the run fails, since it is not the whole of what was asked (#614); one
                        // drawn from its field or its facets is in the picture, and said against it
                        // as not built, the run not failed: an export of it is refused (#762)
                        let unbuilt = drawn.unbuilt.iter().filter(|u| !said.contains(u));
                        for why in drawn.missing.iter().chain(unbuilt).chain(&drawn.slivers)
                            .chain(&drawn.empty) {
                            eprintln!("solventc: {path}: {why}");
                        }
                        if !drawn.missing.is_empty() { code = 1; }
                        if let Err(err) = cad::output::write(path, &drawn.png) {
                            eprintln!("solventc: {err}");
                            code = 1;
                        }
                    }
                    Err(m) => { eprintln!("solventc: {m}"); code = 1; }
                }
            }
        }
    }
    // measured after anything written, so one run may export a file and measure it
    for path in &opts.measure {
        let lines = if solved { pick_solid(&sk,opts.measured(path)).and_then(|i| {
            let t = tolerance(&sk,opts)?.map(|t| t.millimetres);
            cad::measure::report(&sk,i,path,opts.measure_samples,t)
        }) }
            else { Err("measuring an export requires a solved model".into()) };
        match lines {
            Ok(lines) => for l in lines { if opts.json { eprintln!("{l}"); } else { println!("{l}"); } },
            Err(m) => { eprintln!("solventc: {m}"); code = 1; }
        }
    }
    let positions = opts.json.then(|| {
        let rows = wanted(&sk, &e.map, &opts.wanted);
        for q in &opts.wanted {
            let unanswered = values_wanted(&e, std::slice::from_ref(q)).is_empty()
                && !rows.iter().any(|(n, _)| under(n, q));
            for why in refused_where(&sk, &e, q, unanswered) {
                eprintln!("solventc: --where {q}: {why}");
                unmeasured = true;
            }
        }
        Json::Obj(rows.into_iter().map(|(n, v)| (n, Json::Num(v))).collect())
    });
    // a measure asked for and not there is no success (#387)
    if unmeasured {
        code = code.max(1);
    }
    // a check builds no solid, and says so (#1056): read last, once everything asked has built what
    // it builds, and never where the run was asked to build, whatever came of it
    let asked = opts.build || opts.interference || !opts.outputs.is_empty() || !opts.measure.is_empty();
    let judged = d.as_ref().is_some_and(|d| {
        !d.solid_claims.is_empty() || !d.clear_among.is_empty()
    });
    let none_built = (solved && !asked).then(|| report::none_built_text(&sk, judged)).flatten();
    if let Some(note) = none_built.as_ref().filter(|_| !opts.json) {
        println!("  note: {note}");
    }
    (
        code,
        opts.json.then(|| {
            let components = components.as_ref()
                .map(|cs| Json::Arr(cs.iter().map(gcs_core::boundary::json).collect()));
            let mut doc = doc_json(s, &[], Some(&r), Some((&sk, d.as_ref())), &e, &unbuilt,
                                   positions.unwrap_or(Json::Null),
                                   components.unwrap_or(Json::Null), &opts.wanted);
            // each claim over a set of faces (#993), where the drawing solved
            if !faces.is_empty() {
                let judged: Vec<_> = faces.iter()
                    .map(|c| gcs_core::program::judge_faces(&sk, &e.map, c)).collect();
                let claims = report::face_claims_json(sk.units, &judged);
                doc.set("faceClaims", Json::Arr(claims.arr().iter().cloned()
                    .map(|c| report::as_drawn_json(&sk, c)).collect()));
            }
            // each given body's faces, asked for by its name (#993 stage 3)
            let faces = faces_wanted(&sk, &e.map, &opts.wanted);
            if !faces.is_empty() {
                doc.set("givenFaces", report::given_faces_json(&faces));
            }
            // and each part of a file of several solids (#1610)
            let parts = report::given_parts(&e.program, sk.units,
                                            &|n| opts.wanted.iter().any(|q| under(n, q)));
            if !parts.is_empty() {
                doc.set("givenParts", report::given_parts_json(&parts));
            }
            if let Some(Ok(parts)) = &cut {
                doc.set("cutList", gcs_core::stock::json(&sk, parts));
            }
            if !cuts.is_empty() {
                doc.set("flat", Json::Arr(std::mem::take(&mut cuts)));
            }
            if let Some(found) = built.take() {
                doc.set("build", found);
            }
            if let Some(found) = interference.take() {
                doc.set("interference", found);
            }
            let notes: Vec<Json> = none_built.iter().cloned()
                .chain(off_a_mesh(&sk, &e.map, &opts.wanted)).map(Json::Str).collect();
            if !notes.is_empty() {
                doc.set("notes", Json::Arr(notes));
            }
            // the claims `solidClaims` leaves out, so an empty list is not read as none stated
            if unjudged > 0 {
                doc.set("solidClaimsUnjudged", Json::Int(unjudged as i64));
            }
            // and those the other lists do
            if faces_left > 0 {
                doc.set("faceClaimsUnjudged", Json::Int(faces_left as i64));
            }
            if drawn_left > 0 {
                doc.set("geometryClaimsUnjudged", Json::Int(drawn_left as i64));
            }
            doc
        }),
    )
}

/// One export of a solid (`--stl` and `--step`, #592): admitted, built once for both formats and
/// written, each refusal said in the core's words and recorded at the solid's statement; whether
/// all of it was.  `seen`, where the run draws pictures, is the sketch they read, given what it
/// built.
#[allow(clippy::too_many_arguments)]
#[allow(clippy::too_many_arguments)]
fn export(sk: &Sketch, e: &mut Elaborated, s: &Source, opts: &Opts, o: &Output,
          drawn: &std::collections::BTreeMap<usize, [u8; 3]>, seen: Option<&Sketch>, solved: bool,
          free: &gcs_core::program::Free) -> bool {
    let Writes::Export { stl, step } = &o.writes else { return true };
    let (mut stl, mut step, solid) = (stl.clone(), step.clone(), opts.solid(&o.own));
    let mut ok = true;
    // a developable panel's band has no exact walls to write (#645): its STL is its faceting,
    // exact to its rulings, whatever kernel would write a solid's; its STEP is refused once below
    let faceted = pick_solid(sk, solid).is_ok_and(|i| gcs_core::solid::sheet::is_band(sk, i));
    let native_stl = opts.native_stl && !faceted;
    // A body with swept cuts is built only when every sweep is in the generating class
    // (docs/generating-sweeps.md): a refusal names the row it fails and a point where, and
    // nothing is written, so an earlier output stays as it was. The class is what the native
    // boundary construction needs; the core's field refinement (`--stl-backend refine`) needs
    // only the field, and is gated by the field-agreement probe instead.
    // OCCT builds no swept cut, so one asked of it is refused by `cad::export` without being read.
    // The faceted STL (`--stl-backend mesh`) is the solid's evaluation, its field's mesh where the
    // field is its boundary: no class is asked of it, and an exact output refused names it where
    // it writes the solid (#904 A15).
    let exact_stl = stl.is_some() && native_stl && !opts.refine;
    let mut body = None;
    if (step.is_some() || exact_stl) && solved {
        if let Ok(i) = pick_solid(sk,solid) {
            let mut b = cad::Body::read(sk,i);
            if b.swept() && cad::rust_kernel() {
                if let Err(refusal) = b.admit(sk) {
                    refused(s,sk,e,i,refusal,free);
                    if exact_stl { say_field_read(sk,i); }
                    ok = false;
                    stl = None;
                    step = None;
                }
            }
            body = Some(b);
        }
    }
    if let Some(path) = stl.clone().filter(|_| opts.refine && solved) {
        match pick_solid(sk,solid) {
            Ok(i) => if let Err(refusal) = cad::field_mesh::export_refine(sk,i,&path) {
                refused(s,sk,e,i,refusal,free);
                ok = false;
            },
            Err(m) => { eprintln!("solventc: {m}"); ok = false; }
        }
        stl = None;
    }
    if step.is_some() || (stl.is_some() && native_stl) {
        match (solved,pick_solid(sk,solid)) {
            (false,_) => {
                let message = "native STEP/STL export requires a solved model".to_string();
                eprintln!("solventc: {message}");
                e.diags.push(gcs_core::program::Diag::new(gcs_core::program::Code::E080,
                    Default::default(),None,message));
                ok = false;
            }
            (true,Err(message)) => {
                eprintln!("solventc: {message}");
                e.diags.push(gcs_core::program::Diag::new(gcs_core::program::Code::E080,
                    Default::default(),None,message));
                ok = false;
            }
            (true,Ok(i)) => {
                let body = body.take().filter(|b| b.index == i).unwrap_or_else(|| cad::Body::read(sk,i));
                match tolerance(sk,opts) {
                    Err(message) => { eprintln!("solventc: {message}"); ok = false; }
                    Ok(t) => if let Err(refusal) = cad::export(sk,&body,step.as_deref(),stl.as_deref().filter(|_| native_stl),
                        drawn.get(&i).map(|&c| gcs_core::colours::unit(c)),t,seen) {
                        // refused admission, nothing is written (the mesh backend's STL included)
                        if refusal.stage == cad::Stage::Admission { stl = None; }
                        refused(s,sk,e,i,refusal,free);
                        if exact_stl { say_field_read(sk,i); }
                        ok = false;
                    },
                }
            }
        }
    }
    if let Some(path) = stl.as_ref().filter(|_| !native_stl) {
        // the mesh is `gcs_core::mesh`'s for `svg`'s reason: a printer's file and a drawing are
        // two readings of one boundary, and a second walk would be a second object
        match pick_solid(sk, solid) {
            Ok(i) => {
                // cut to the *object*, not to the report: a printer resolves a tenth of a
                // millimetre and a volume is quoted to four digits, and those are not one number
                let said = say_ahead(sk, &[i], path, true);
                match sk.evaluated_for_file(i, gcs_core::solid::ApproximationPolicy::Mesh).and_then(|s| s.stl()) {
                    Ok(bytes) => {
                        say_unbuilt(sk, i, path, &said);
                        if let Err(err) = cad::output::write(path, &bytes) {
                            eprintln!("solventc: {err}");
                            ok = false;
                        }
                    }
                    Err(message) => {
                        let site = e.map.site_of(gcs_core::model::EntRef::solid(i));
                        e.diags.push(gcs_core::program::Diag::new(
                            gcs_core::program::Code::E080,
                            site.map(|s| s.span).unwrap_or_default(),
                            site.map(|s| s.stmt), message.clone(),
                        ));
                        if !opts.json { eprintln!("solventc: {message}"); }
                        ok = false;
                    }
                }
            }
            Err(m) => {
                eprintln!("solventc: {m}");
                ok = false;
            }
        }
    }
    ok
}

/// What a run asks of a drawing that only a model answers: a file of its solids, or a picture's
/// words for an eye on them.  A sheet's views are the drawing's own, so its picture has a size
/// and nothing else to say.
fn not_a_sheets(opts: &Opts) -> Option<String> {
    let solids = opts.outputs.iter().any(|o| !matches!(o.writes, Writes::Png(_)));
    if solids || opts.outputs.is_empty() && opts.run.solid.is_some() {
        return Some("STL/STEP/glTF export selects geometry from a .sv model, not a .svd drawing".into());
    }
    let told = |q: &Qualifiers| [("--solid", q.solid.is_some()), ("--view", q.view.is_some()),
                                 ("--hide", q.hide.is_some()), ("--zoom", q.zoom.is_some()),
                                 ("--section", q.section.is_some())];
    opts.outputs.iter().map(|o| &o.own).chain([&opts.run]).flat_map(told).find(|(_, given)| *given)
        .map(|(flag, _)| format!("`{flag}` says how a .sv model is pictured; a .svd drawing's sheet \
            lays out its own views"))
}

fn check_drawing(s: &Source, opts: &Opts) -> (u8, Option<Json>) {
    let result = match not_a_sheets(opts) {
        Some(message) => Err(gcs_core::drawing::Error { span: Default::default(), message }),
        None => gcs_core::drawing::compile_with(&s.text, &s.name, opts.sheet.as_deref(), &opts.set,
                                                &mut load_beside),
    };
    match result {
        Ok(compiled) => {
            for o in &opts.outputs {
                let Writes::Png(path) = &o.writes else { continue };
                let size = o.own.size.or(opts.run.size).unwrap_or(PICTURE_SIZE);
                let written = paper::render(&compiled.svg, size)
                    .and_then(|p| cad::output::write(path, &png::encode(p.width, p.height, &p.rgb)));
                if let Err(e) = written {
                    eprintln!("solventc: {path}: {e}"); return (1, None);
                }
            }
            if let Some(path) = &opts.output {
                if let Err(e) = std::fs::write(path, compiled.svg) {
                    eprintln!("solventc: {path}: {e}"); return (1, None);
                }
            }
            if !opts.json {
                println!("{}: drawing compiled", s.name);
                // each value a model was drawn with over the one its file writes (#940)
                for (alias, rebound) in &compiled.rebound {
                    for b in rebound {
                        println!("  {alias}: {}", report::rebound_text(b));
                    }
                }
                for w in &compiled.warnings { say(s, w.span.lo, "warning", w.code, &w.message); }
            }
            (0, opts.json.then(|| {
                let set = compiled.rebound.iter().filter(|(_, r)| !r.is_empty())
                    .map(|(alias, r)| (alias.clone(), report::rebound_json(r)));
                let warnings = compiled.warnings.iter().map(|w| {
                    let (line, column) = line_col(&s.text, w.span.lo);
                    json::object([("code", Json::Str(w.code.into())),
                        ("severity", Json::Str("warning".into())),
                        ("line", Json::Int(line as i64)), ("column", Json::Int(column as i64)),
                        ("message", Json::Str(w.message.clone()))])
                });
                json::object([("file", Json::Str(s.name.clone())),
                    ("drawing", Json::Bool(true)), ("ok", Json::Bool(true)),
                    ("set", Json::Obj(set.collect())),
                    ("diagnostics", Json::Arr(warnings.collect()))])
            }))
        }
        Err(e) => {
            if !opts.json { say(s, e.span.lo, "error", "D001", &e.message); }
            (1, opts.json.then(|| json::object([("file", Json::Str(s.name.clone())),
                ("drawing", Json::Bool(true)), ("ok", Json::Bool(false)),
                ("error", Json::Str(e.message))])))
        }
    }
}

/// How many culprits a set prints before it says how many more there are.  A conflict on a truss
/// can name every member of it; the wording is the core's, the paging is the terminal's.
const SHOW: usize = 8;

/// The constraints in one of the diagnosis's sets, worded by the core and named as the source
/// names them — `over: corner distance(60) along`, so the reader can find the statement.
fn report_set(sk: &Sketch, map: &gcs_core::program::SourceMap, what: &str, ids: &[u32]) {
    report_with(sk, map, what, ids, |_| None);
}

/// `report_set`, with what `more` says of each statement after it.
fn report_with(
    sk: &Sketch,
    map: &gcs_core::program::SourceMap,
    what: &str,
    ids: &[u32],
    more: impl Fn(u32) -> Option<String>,
) {
    for id in ids.iter().take(SHOW) {
        if let Some(c) = sk.constraint(*id) {
            let name = |e| map.said(e);
            let more = more(*id).map(|m| format!(" — {m}")).unwrap_or_default();
            println!("  {what}: {}{more}", io::describe_among(sk, map, c, ids, &name));
        }
    }
    if ids.len() > SHOW {
        println!("  {what}: … and {} more", ids.len() - SHOW);
    }
}

/// The rows of `report::positions` a reader asked for: a name matches its own numbers
/// (`o` gives `o.x`, `o.y`) and everything written under it (`cyl` gives the whole instance,
/// `cyl.pivot.x` gives the one number).  Three questions, one rule, since a scalar, an
/// entity and an instance are all just names with dots in them.  Empty asks for every number the
/// drawing holds, and for no body's measures (#904 A12).
fn wanted(
    sk: &Sketch,
    map: &gcs_core::program::SourceMap,
    names: &[String],
) -> Vec<(String, f64)> {
    // a body — a solid, a panel, a development — is built and measured only where a name asked
    // reaches it, or it reaches a name asked: a swept solid from its exact surface where one
    // builds, as a drawing reads it.  Never for the whole table `--json` gives unasked: the text
    // report builds nothing unasked, so the JSON costs what it costs, and `--where` asks in both
    // (and what a name asked is another's name for, #904 B9: a group's member, a formal)
    let through: Vec<(String, String)> = names.iter().flat_map(|q| map.read_through(q)).collect();
    let asked = |n: &str| names.iter().chain(through.iter().map(|(_, to)| to))
        .any(|q| under(n, q) || under(q, n));
    gcs_core::brep::export::supply_exact_where(sk, &|i| asked(&sk.solids[i].name) || asked(&sk.solid_name(i)));
    // a body measured from its material field or its facet term, its exact build refused, is said
    // so (#996): first where its field is to be meshed, which can take the run's time, and after
    // where its facets are read — never a measure given as the build's that is not
    let measured: Vec<usize> = (0..sk.solids.len())
        .filter(|&i| asked(&sk.solids[i].name) || asked(&sk.solid_name(i))).collect();
    let said = say_ahead(sk, &measured, "--where", false);
    let all = report::positions_where(sk, map, &asked);
    for &i in &measured {
        // (one whose stand-in could not be made either measures nothing: `refused_where` says why)
        if let Some(Ok(solid)) = sk.built_solid(i, gcs_core::solid::ApproximationPolicy::Report) {
            say_drawn_from(sk, i, &solid, "--where", &said);
        }
    }
    if names.is_empty() {
        return all;
    }
    // its own numbers, then those of what it names, said by the name asked
    let named = through.iter().flat_map(|(shown, to)| {
        all.iter().filter(move |(n, _)| under(n, to))
            .map(move |(n, v)| (format!("{shown}{}", &n[to.len()..]), *v))
    });
    let own = all.iter().filter(|(n, _)| names.iter().any(|q| under(n, q))).cloned();
    let rows: std::collections::BTreeMap<String, f64> = named.chain(own).collect();
    rows.into_iter().collect()
}

/// Each solid `names` measures, by the rule `wanted` reads it by, whose measures are a mesh's and
/// not an exact build's, said so (`report::off_a_mesh_text`): asked after they are read.
fn off_a_mesh(sk: &Sketch, map: &gcs_core::program::SourceMap, names: &[String]) -> Vec<String> {
    let through: Vec<String> = names.iter().flat_map(|q| map.read_through(q)).map(|(_, to)| to).collect();
    (0..sk.solids.len())
        .filter(|&i| names.iter().chain(&through)
            .any(|q| solid_under(sk, i, q) || under(q, &sk.solids[i].name) || under(q, &sk.solid_name(i))))
        .filter_map(|i| report::off_a_mesh_text(sk, i)).collect()
}

/// The faces a file gave of each solid `names` asks for whole (`report::given_faces`): by its name
/// or one it stands under, never by one of its measures.
fn faces_wanted(sk: &Sketch, map: &gcs_core::program::SourceMap, names: &[String])
    -> Vec<(String, Vec<report::FaceRead>)> {
    let through: Vec<String> = names.iter().flat_map(|q| map.read_through(q)).map(|(_, to)| to).collect();
    report::given_faces(sk, map, &|n| names.iter().chain(&through).any(|q| under(n, q)))
}

/// **The solids `--where q` asks for that are not built, each with why**, in the core's words
/// (`report::solids_refused_where`), and what makes the run exit 1 (#387): the measure asked for is
/// not there.  Those under `q` whatever else is (`--where part` of an instance with points of its
/// own and a solid refused); and, where nothing else answers `q` (`unanswered`), the one it is a
/// measure of (`part.volume`).  A name that is another's is asked as that one (#904 B9).
fn refused_where(sk: &Sketch, e: &Elaborated, q: &str, unanswered: bool) -> Vec<String> {
    let through = e.map.read_through(q);
    let asked = |n: &str| through.iter().map(|(_, to)| to.as_str()).chain([q])
        .any(|q| under(n, q) || (unanswered && under(q, n)));
    report::solids_refused_where(sk, &e.map, &e.program, &asked)
}

/// The numbers the document names (#596) a reader asked for, by the rule `wanted` reads
/// positions by: a name matches itself and everything under it.  Empty asks for every one.
fn values_wanted<'e>(e: &'e Elaborated, names: &[String])
    -> Vec<(&'e String, &'e gcs_core::flatten::Valued)>
{
    e.values.iter().filter(|(n, _)| names.is_empty() || names.iter().any(|q| under(n, q)))
        .collect()
}

/// Whether `name` is `asked` or something under it: `cyl` reaches `cyl.pivot.x`, and `head`
/// reaches `head.casting`.
fn under(name: &str, asked: &str) -> bool {
    gcs_core::vocab::reaches(name, asked)
}

/// Whether solid `i` is `asked` or something under it (`under`), by its key or by the name the
/// document calls it (`Sketch::solid_name`: a block's copy by its index).  `wanted` reads the key
/// alone.
fn solid_under(sk: &Sketch, i: usize, asked: &str) -> bool {
    under(&sk.solids[i].name, asked) || under(&sk.solid_name(i), asked)
}

/// `file:line:col: error[Exxx]: message`.
///
/// Offsets cross from the core in **UTF-8 bytes** and a column counts characters, which
/// `syntax::line_col` already knows — `gear.sv` has an em dash in its second line, so this is the
/// ordinary case and not a corner one.
fn say(s: &Source, off: u32, sev: &str, code: &str, msg: &str) {
    let (line, col) = line_col(&s.text, off);
    eprintln!("{}:{line}:{col}: {sev}[{code}]: {msg}", s.name);
}

/// A file written from solid `i`'s evaluation (a glTF, a faceted STL) where that is its field's
/// or its facet term's, not its exact build: said against the file in the core's words (#762).
/// The evaluation is the one the file was written from, remembered.
fn say_unbuilt(sk: &Sketch, i: usize, path: &str, said: &[String]) {
    if let Ok(solid) = sk.evaluated_solid(i, gcs_core::solid::ApproximationPolicy::Mesh) {
        say_drawn_from(sk, i, &solid, path, said);
    }
}

/// `say_unbuilt` of the evaluation `solid` of solid `i`, the one read.
fn say_drawn_from(sk: &Sketch, i: usize, solid: &gcs_core::solid::EvaluatedSolid, path: &str, said: &[String]) {
    if let Some(u) = solid.unbuilt() {
        let line = gcs_core::report::unbuilt_text(sk, i, u);
        if !said.contains(&line) { eprintln!("solventc: {path}: {line}"); }
    }
}

/// **Said before a look at solid `i` is made, where it is to be meshed from its field** (#961):
/// the same line `say_unbuilt` says after (`Sketch::field_meshed_ahead`, `report::unbuilt_text`),
/// said first, since the refinement it waits on can take the run's time — so a slow look at a
/// refused build is told from a hang, and its cause known at once.  The lines said, which are
/// not said again.  Of a `file`, one whose round cannot exist is not said, for it is not written
/// (`Sketch::evaluated_for_file`, #1731).
fn say_ahead(sk: &Sketch, which: &[usize], path: &str, file: bool) -> Vec<String> {
    let mut said = Vec::new();
    for &i in which {
        if let Some(u) = sk.field_meshed_ahead(i).filter(|u| !(file && u.impossible)) {
            let line = gcs_core::report::unbuilt_text(sk, i, &u);
            if !said.contains(&line) {
                eprintln!("solventc: {path}: {line}");
                said.push(line);
            }
        }
    }
    said
}

/// Beside an exact STL refused, what writes solid `i` from its material field instead, where its
/// boundary is the field's (#904 A15): the core's words, given this host's name for its faceted STL.
fn say_field_read(sk: &Sketch, i: usize) {
    if let Some(line) = gcs_core::report::field_read_instead(sk, i, "`--stl-backend mesh`") {
        eprintln!("solventc: {line}");
    }
}

fn severity(s: Severity) -> &'static str {
    match s {
        Severity::Error => "error",
        Severity::Warning => "warning",
        Severity::Note => "note",
    }
}

/// An export refused: said on stderr in the core's words, recorded at the stage it was met at
/// for a harness, and reported as a diagnostic at the statement that made the solid at its root
/// (a round's piece at its round, #881: `file:line:col`, as every diagnostic), else at the
/// solid's own statement.  Placed, it says its cause's words alone, once: every solid built on a
/// round the kernel refused reaches it, and each would say it again (#948).
fn refused(s: &Source,sk: &Sketch,e: &mut gcs_core::program::Elaborated,solid: usize,refusal: gcs_core::solid::export::ExportRefusal,
           free: &gcs_core::program::Free) {
    cad::progress::refused(refusal.stage);
    let cause = gcs_core::program::refusal_cause(sk,&e.map,&e.program,&refusal.message);
    let (span,stmt) = cause.map(|(span,stmt,_)| (span,stmt))
        .or_else(|| e.map.site_of(gcs_core::model::EntRef::solid(solid))
            .map(|s| (s.span,Some(s.stmt))))
        .unwrap_or_default();
    // placed by the words as the core wrote them, then said as the document reads them
    let words = cause.map_or(refusal.message.as_str(),|(_,_,from)| &refusal.message[from..]);
    // and what the solid is built from that the drawing leaves free, in the core's words (#996)
    let message = free.with_free(sk,&e.map,solid,gcs_core::vocab::public_words(words));
    let d = gcs_core::program::Diag::new(gcs_core::program::Code::E080,span,stmt,message);
    let again = |said: &gcs_core::program::Diag| said.code == d.code && said.span == d.span
        && said.message == d.message;
    if e.diags.iter().any(again) {
        return;
    }
    match cause {
        Some(_) => say(s,d.span.lo,severity(d.severity()),d.code.as_str(),&d.message),
        None => eprintln!("solventc: {}",d.message),
    }
    e.diags.push(d);
}

/// A length as `--tolerance` and `--section` take it: a number, nought or more, and the
/// millimetres its unit is worth (`None` for none written, the document's own). `None` when the
/// text is no length at all.
fn length(text: &str) -> Option<Result<(f64,Option<f64>),String>> {
    let split = text.find(|c: char| !(c.is_ascii_digit() || c == '.')).unwrap_or(text.len());
    let (number,unit) = text.split_at(split);
    let value: f64 = number.parse().ok()?;
    let per = match unit {
        "" => None,
        "um" | "µm" => Some(1e-3),
        u => match gcs_core::units::unit(u) {
            Some(x) if x.dim == gcs_core::units::Dim::LENGTH => Some(x.per),
            _ => return (!unit.contains('.') && !unit.contains('/')).then(|| Err(format!("`{unit}` is not a length unit"))),
        },
    };
    Some(if value.is_finite() { Ok((value,per)) } else { Err("a length is a finite number".into()) })
}

/// A length as `--section` writes one: a [`length`] with a sign before it.
type Signed = (f64, Option<f64>);

fn signed(text: &str) -> Option<Signed> {
    let (sign, magnitude) = match text.strip_prefix('-') {
        Some(m) => (-1.0, m),
        None => (1.0, text.strip_prefix('+').unwrap_or(text)),
    };
    match length(magnitude) {
        Some(Ok((v, per))) => Some((sign * v, per)),
        _ => None,
    }
}

/// The plane `--section` names: a plane read by the core, or one square to a world axis at a
/// length along it (`y=-12.5mm`), facing the eye.
enum Named<'a> {
    Plane(&'a str),
    Across(usize, Signed),
}

/// `--section`'s plane as written, read apart from any document: whether it keeps the other side
/// (a leading `-`), the plane it names, how far it is moved along its normal (after `@`), and
/// the half-thickness of the slab it keeps (after `±` or `+-`).  A length is a number and the
/// millimetres its unit is worth, `None` for the document's own.
struct Written<'a> {
    flip: bool,
    plane: Named<'a>,
    by: Option<Signed>,
    slab: Option<Signed>,
}

fn cut_written(text: &str) -> Result<Written<'_>, String> {
    let (flip, rest) = text.strip_prefix('-').map_or((false, text), |r| (true, r));
    let (rest, slab) = match rest.split_once('±').or_else(|| rest.split_once("+-")) {
        None => (rest, None),
        Some((r, h)) => match signed(h).filter(|h| h.0 > 0.0) {
            Some(h) => (r, Some(h)),
            None => return Err(format!("--section keeps a slab a length either side of its plane, \
                `y=5mm±2mm`, not `±{h}`")),
        },
    };
    let (name, by) = rest.split_once('@').map_or((rest, None), |(n, b)| (n, Some(b)));
    if name.is_empty() {
        return Err(format!("--section needs a plane's name, not `{text}`"));
    }
    let by = match by {
        None => None,
        Some(b) => match signed(b) {
            Some(b) => Some(b),
            None => return Err(format!("--section moves a plane by a length, `{name}@5mm`, \
                not `@{b}`")),
        },
    };
    let plane = match name.split_once('=') {
        None => Named::Plane(name),
        Some((axis, at)) => {
            let Some(axis) = ["x", "y", "z"].iter().position(|a| *a == axis) else {
                return Err(format!("--section puts a plane across x, y or z, not `{axis}`"));
            };
            match signed(at) {
                Some(at) => Named::Across(axis, at),
                None => return Err(format!("--section puts a plane across an axis at a length, \
                    `y=-12.5mm`, not `{name}`")),
            }
        }
    };
    Ok(Written { flip, plane, by, slab })
}

/// `--section`'s planes in the world, read against the solved document and the eye it is seen
/// from (`toward` it): the plane it names (`drawing::plane_named`, or `plane_across` facing the
/// eye), moved and turned as written — or, for a slab, that plane moved out either way and
/// facing out, so the two keep what lies between them.
fn cut_plane(sk: &Sketch, map: &gcs_core::program::SourceMap, text: &str, toward: [f64; 3])
    -> Result<Vec<gcs_core::plane::Basis>, String> {
    let w = cut_written(text)?;
    let native = |(v, per): Signed| match per {
        Some(per) => v * per / gcs_core::solid::cad::millimetres(sk),
        None => v,
    };
    let plane = match w.plane {
        Named::Plane(name) => gcs_core::drawing::plane_named(sk, map, name)?,
        Named::Across(axis, at) => gcs_core::drawing::plane_across(axis, native(at), toward),
    };
    let by = w.by.map_or(0.0, native);
    Ok(match w.slab.map(native) {
        None => vec![plane.moved_along(by, w.flip)],
        Some(half) => vec![plane.moved_along(by + half, false), plane.moved_along(by - half, true)],
    })
}

/// The export tolerance `--tolerance` asked for, in native millimetres: a bare number is in the
/// document's unit.
fn tolerance(sk: &Sketch,opts: &Opts) -> Result<Option<gcs_core::solid::export::Tolerance>,String> {
    let Some((value,per)) = opts.tolerance else { return Ok(None) };
    let per = match per { Some(p) => p, None => gcs_core::solid::cad::millimetres(sk) };
    gcs_core::solid::export::Tolerance::new(value*per).map(Some).map_err(String::from)
}

/// `--step-assembly PATH` (`cad::brep::export_assembly`): the objects under `solid`, else every
/// object, as one assembly named for the document; whether it was written. A refusal is said in
/// the core's words and, where one solid's build refused, recorded at its statement.
#[allow(clippy::too_many_arguments)]
fn assembly(sk: &Sketch, e: &mut Elaborated, s: &Source, opts: &Opts, path: &str, solid: Option<&str>,
            colours: &std::collections::BTreeMap<usize, [u8; 3]>, seen: Option<&Sketch>, solved: bool,
            free: &gcs_core::program::Free) -> bool {
    let fail = |e: &mut Elaborated, message: String| {
        eprintln!("solventc: {message}");
        e.diags.push(gcs_core::program::Diag::new(gcs_core::program::Code::E080,
            Default::default(), None, message));
        false
    };
    if !solved {
        return fail(e, "native STEP/STL export requires a solved model".into());
    }
    if !cad::rust_kernel() {
        return fail(e, "--step-assembly is written by the core's kernel; --kernel occt writes one solid \
            (--step)".into());
    }
    let objects: Vec<usize> = gcs_core::overview::objects(sk).into_iter()
        .filter(|&i| solid.is_none_or(|n| solid_under(sk, i, n))).collect();
    if objects.is_empty() {
        return fail(e, match solid {
            Some(n) => format!("no object called `{n}`, or under it, to write"),
            None => "this document has no solid to write".into(),
        });
    }
    let name = std::path::Path::new(&s.name).file_stem().and_then(|n| n.to_str()).unwrap_or("assembly");
    let name = match solid { Some(n) => format!("{name}.{n}"), None => name.to_string() };
    let t = match tolerance(sk, opts) {
        Ok(t) => t,
        Err(message) => { eprintln!("solventc: {message}"); return false }
    };
    match cad::brep::export_assembly(sk, &objects, &name, path, t,
        &|i| colours.get(&i).map(|&c| gcs_core::colours::unit(c)), seen) {
        Ok(()) => true,
        Err((Some(i), refusal)) => { refused(s, sk, e, i, refusal, free); false }
        Err((None, refusal)) => {
            cad::progress::refused(refusal.stage);
            fail(e, refusal.to_string())
        }
    }
}

/// `--flat DIR` (`gcs_core::flat`): the objects under `solid`, else every object, that are cut from
/// sheet, each part's outline a file in `dir`, all of them written or none; what was found, and
/// whether every part was one.  Each part that is not is said, in the core's words.
fn flat(sk: &Sketch, opts: &Opts, dir: &str, solid: Option<&str>, solved: bool)
    -> Result<(gcs_core::flat::Cut, bool), String> {
    if !solved {
        return Err(format!("{dir}: a flat outline requires a solved model"));
    }
    if !cad::rust_kernel() {
        return Err("--flat reads the core's kernel's solids; --kernel occt writes one solid (--step)".into());
    }
    let objects: Vec<usize> = gcs_core::overview::objects(sk).into_iter()
        .filter(|&i| solid.is_none_or(|n| solid_under(sk, i, n))).collect();
    if objects.is_empty() {
        return Err(match solid {
            Some(n) => format!("no object called `{n}`, or under it, to write"),
            None => "this document has no solid to write".into(),
        });
    }
    let cut = gcs_core::flat::read(sk, &objects)?;
    for r in &cut.refused {
        eprintln!("solventc: {dir}: {}", r.said());
    }
    for unwritten in &cut.unwritten {
        eprintln!("solventc: {dir}: {unwritten}");
    }
    if !cut.parts.is_empty() {
        std::fs::create_dir_all(dir).map_err(|err| format!("{dir}: {err}"))?;
        let mut staged = cad::output::Staged::new();
        for p in &cut.parts {
            let text = p.dxf(sk).map_err(|why| format!("{dir}: `{}`: {why}", p.name))?;
            let path = std::path::Path::new(dir).join(&p.file);
            staged.write(&path.to_string_lossy(), "dxf", text.as_bytes())?;
        }
        staged.commit()?;
        if !opts.json {
            for line in gcs_core::flat::text(sk, &cut, dir) {
                println!("  {line}");
            }
        }
    }
    let whole = cut.refused.is_empty();
    Ok((cut, whole))
}

/// **The colour the drawing gives each object** (#677): its `fill` where `--drawing` names a
/// `.svd`, or unasked one stands beside the document with its stem (`bot.svd` beside `bot.sv`);
/// a part it leaves is not in it (`colours::palette` colours those).  The drawing's `model` imports and
/// `use`s are read relative to it; it colours the document where one of its models is this file.
/// Refused where the drawing does not read.
fn drawn_colours(sk: &Sketch, e: &Elaborated, s: &Source, opts: &Opts)
    -> Result<std::collections::BTreeMap<usize, [u8; 3]>, String> {
    let beside = std::path::Path::new(&s.name).with_extension("svd");
    let path = match &opts.drawing {
        Some(p) => p.clone(),
        None if s.name.ends_with(".sv") && beside.is_file() => beside.to_string_lossy().into_owned(),
        None => return Ok(Default::default()),
    };
    let text = std::fs::read_to_string(&path).map_err(|err| format!("--drawing {path}: {err}"))?;
    let model = canonical(std::path::Path::new(&s.name)).unwrap_or_else(|| s.name.clone());
    let names = gcs_core::drawing::Model { sketch: sk, names: &e.map };
    gcs_core::drawing::colours(&text, &path, &model, names, &mut load_beside)
        .map_err(|err| {
            let (line, col) = line_col(&text, err.span.lo);
            format!("{path}:{line}:{col}: {}", err.message)
        })
}

/// A file a drawing reads (a `model`, a `use`), `path` relative to the file `from` that names it:
/// its canonical path, which an import cycle and a model's identity are told by, and its text —
/// or, for one that is there and does not read, why, which the drawing's compiler says.
fn load_beside(path: &str, from: &str) -> gcs_core::drawing::Loaded {
    let p = std::path::Path::new(from).parent().unwrap_or(std::path::Path::new(".")).join(path);
    let text = match read(&p)? {
        Ok(text) => text,
        Err(why) => return Some(Err(why)),
    };
    Some(Ok((canonical(&p)?, text)))
}

/// The module `name` a document at `source` `use`s: the first of `modules::search_paths` that is
/// a file — `NAME.sv`, `NAME.step`, `NAME.stp` beside the document, then in each of its
/// ancestors up to the root, never the document itself — else the module library compiled in.  The
/// core opens no file; this is where one is opened for it, and where it was found is said with its
/// text.
fn beside(name: &str, source: &str) -> Option<gcs_core::modules::Found> {
    match file_beside(name, source) {
        // one that is there and does not read is said and resolves nothing (E070 at the `use`),
        // rather than a farther file or the library's copy standing in for it
        Some(p) => read_file(&p).map(|t| gcs_core::modules::Found::at(&p.to_string_lossy(), t)),
        None => gcs_core::library::resolve(name).map(Into::into),
    }
}

/// The file `beside` reads for a `use`, or `None` where there is none and the library answers.
fn file_beside(name: &str, source: &str) -> Option<std::path::PathBuf> {
    let (dir, path) = whereabouts(source);
    let own = |p: &std::path::Path| canonical(p).is_some_and(|c| c == path);
    gcs_core::modules::search_paths(name, &path).iter()
        .map(|rel| dir.join(rel)).find(|p| p.is_file() && !own(p))
}

/// Where the document typed as `source` is: the directory its modules are looked for from, and its
/// canonical path, which says how many ancestors that has.  **The spelling decides neither**
/// (#1391): `child.sv` names no ancestor and has them all the same, and a link to a document is the
/// document it links to, as a drawing's `model` is (`load_beside`).  The directory is left as it
/// was typed where that is the document's own, so a path under it is said as the author wrote it.
/// A document that is not there (a compiled model's, moved without its source) is placed by the
/// directory it would be in.
fn whereabouts(source: &str) -> (std::path::PathBuf, String) {
    let typed = std::path::Path::new(source);
    let dir = typed.parent().unwrap_or(std::path::Path::new(""));
    let here = if dir.as_os_str().is_empty() { std::path::Path::new(".") } else { dir };
    let here = here.canonicalize().unwrap_or_else(|_| here.to_path_buf());
    let file = typed.canonicalize()
        .unwrap_or_else(|_| here.join(typed.file_name().unwrap_or_default()));
    let dir = match file.parent() {
        Some(p) if p != here => p.to_path_buf(),
        _ => dir.to_path_buf(),
    };
    (dir, file.to_string_lossy().into_owned())
}

/// A file a document reads (a module, a drawing's model or style), as `modules::decode` reads
/// its bytes where it found them: UTF-8, or an exchange file whose few other bytes are in its
/// strings.  `None` for one that is not there; one that is there and does not read is said on
/// stderr, in the system's words, as a document that does not read is.
fn read_file(p: &std::path::Path) -> Option<String> {
    match read(p)? {
        Ok(text) => Some(text),
        Err(why) => {
            eprintln!("solventc: {why}");
            None
        }
    }
}

/// `read_file`, saying nothing: why a file that is there does not read, beside its path.
fn read(p: &std::path::Path) -> Option<Result<String, String>> {
    let read = std::fs::read(p).and_then(|bytes| {
        gcs_core::modules::decode(&p.to_string_lossy(), bytes)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))
    });
    match read {
        Ok(text) => Some(Ok(text)),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => Some(Err(format!("{}: {e}", p.display()))),
    }
}

fn canonical(p: &std::path::Path) -> Option<String> {
    p.canonicalize().ok().map(|c| c.to_string_lossy().into_owned())
}

/// Which solid `--stl` writes.  Named as the document calls it (`Sketch::solid_called`, a
/// block's copy by its index), or the only one there is — a document with one part in it should
/// not have to say which part.
fn pick_solid(sk: &gcs_core::model::Sketch, name: Option<&str>) -> Result<usize, String> {
    match name {
        Some(n) => sk.solid_called(n),
        None if sk.solids.is_empty() => Err("this document has no solid to write".into()),
        None => {
            let roots = gcs_core::overview::objects(sk);
            if roots.len() == 1 { return Ok(roots[0]); }
            let names: Vec<String> = roots.iter().map(|&i| sk.solid_name(i)).collect();
            Err(format!("say which solid with --solid: {}", names.join(", ")))
        }
    }
}

/// One document's report.  `positions` is where the names landed (`--where`, or all of them),
/// and is `Null` for a document that never got as far as a drawing; `wanted` is the names
/// `--where` asked, which the document's values are read by too (#596).  `unbuilt` is what the
/// solids said of a pose the solve did not settle on (#571), apart from the document's
/// `diagnostics`.
fn doc_json(
    s: &Source,
    syntax: &[SynErr],
    r: Option<&gcs_core::solve::SolveResult>,
    drawn: Option<(&Sketch, Option<&gcs_core::diagnose::Diagnosis>)>,
    e: &Elaborated,
    unbuilt: &[gcs_core::program::Diag],
    positions: Json,
    components: Json,
    wanted: &[String],
) -> Json {
    let place = |lo: u32| {
        let (line, col) = line_col(&s.text, lo);
        [("line", Json::Int(line as i64)), ("column", Json::Int(col as i64))]
    };
    let said = |lo: u32, code: &str, sev: &str, message: &str, cause: Option<u32>| {
        let [line, column] = place(lo);
        let mut d = json::object([
            ("code", Json::Str(code.to_string())),
            ("severity", Json::Str(sev.to_string())),
            line,
            column,
            ("message", Json::Str(message.to_string())),
        ]);
        // where the fault a note follows from is said (#572): the diagnostic it points back at
        if let (Some(at), Json::Obj(fields)) = (cause, &mut d) {
            fields.push(("cause".into(), json::object(place(at))));
        }
        d
    };
    // a syntax error first, as the text report says it (`E001`, no `Code` of its own yet)
    let diags: Vec<Json> = syntax.iter().map(|x| said(x.span.lo, "E001", "error", &x.message, None))
        .chain(e.diags.iter().map(|x| {
            said(x.span.lo, x.code.as_str(), severity(x.severity()), &x.message,
                x.cause.map(|c| c.lo))
        }))
        .collect();
    // the drawing, and its diagnosis where one was made (`--no-diagnose`)
    let (sk, d) = (drawn.map(|(sk, _)| sk), drawn.and_then(|(sk, d)| Some((sk, d?))));
    let mut doc = json::object([
        ("name", Json::Str(s.name.clone())),
        ("diagnostics", Json::Arr(diags)),
        ("solve", r.map(report::solve_result_json).unwrap_or(Json::Null)),
        ("diagnosis", d.map(|(sk, d)| report::diagnosis_json(sk, d)).unwrap_or(Json::Null)),
        ("positions", positions),
        ("meshings", d.map(|(sk, _)| report::meshings_json(sk)).unwrap_or(Json::Null)),
        ("components", components),
    ]);
    if !s.rebound.is_empty() {
        doc.set("set", report::rebound_json(&s.rebound));
    }
    if !unbuilt.is_empty() {
        let notes = unbuilt.iter().map(|x| said(x.span.lo, x.code.as_str(), "note", &x.message,
            x.cause.map(|c| c.lo)));
        doc.set("notBuilt", json::object([
            ("why", Json::Str(gcs_core::program::NOT_BUILT.to_string())),
            ("diagnostics", Json::Arr(notes.collect())),
        ]));
    }
    // the numbers the document names, as `--where` asks (or every one), and each claim over
    // them, judged before the solve (#596)
    if !e.values.is_empty() {
        doc.set("values", report::values_json(e.sketch.units, values_wanted(e, wanted)));
    }
    if !e.value_claims.is_empty() {
        doc.set("valueClaims", report::value_claims_json(e.sketch.units, &e.value_claims));
    }
    // each scenario's words (#510 P7) at the solved pose, where the document states any: read off
    // the drawing, as the text report's are, whether or not it was diagnosed (#1867)
    let settled = r.is_some_and(|r| r.settled());
    if let Some(sk) = sk.filter(|_| settled && !e.scenarios.is_empty()) {
        doc.set("scenarios", report::scenarios_json(sk, &e.scenarios));
    }
    // and the masses and volumes the drawing states (#510), at the solved pose
    if let Some(sk) = sk.filter(|_| settled && !e.measures.is_empty()) {
        doc.set("measures", report::measures_json(sk, &e.measures));
    }
    // and each claim over measurements of the drawing, where it solved to (#940), and the limits no
    // claim is judged over (#1898)
    if let Some(sk) = sk.filter(|_| settled) {
        let judged: Vec<_> = e.measured_claims.iter()
            .map(|c| gcs_core::program::judge_measured(sk, &e.map, c)).collect();
        if !judged.is_empty() {
            doc.set("measuredClaims", report::measured_claims_json(sk.units, &judged));
        }
        if let Some(line) = report::unread_limits_text(sk, &e.value_claims, &judged) {
            doc.set("limitsUnjudged", line.into());
        }
    }
    // the document's parts, read through the diagnosis (#461), where it has any
    if let Some((sk, d)) = d {
        let parts = gcs_core::parts::read(e, sk, d, settled);
        if parts.instances > 0 {
            doc.set("parts", gcs_core::parts::json(&parts));
        }
    }
    doc
}

