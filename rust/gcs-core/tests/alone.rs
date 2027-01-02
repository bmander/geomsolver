//! **What the lint reads past the document's own drawing** (#1985, `program::alone`): the files a
//! document imports, each as a document of its own, and the components nothing draws, each drawn
//! once for the check.  A fault of a definition is said where it is written, what only a call
//! could give is no fault, and what was not checked is said so.

use std::path::{Path, PathBuf};

use gcs_core::program::{elaborate, lint, Code, Diag, Severity};
use gcs_core::syntax::Program;

/// `src` linked over `beside`, files `(name, text)`, and the library.
fn linked(src: &str, beside: &[(&str, &str)]) -> Program {
    let (mut p, errs) = gcs_core::syntax::parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let mut resolve = |name: &str| {
        beside.iter().find(|(n, _)| *n == name).map(|(_, t)| t.to_string())
            .or_else(|| gcs_core::library::resolve(name))
    };
    let diags = gcs_core::modules::link(&mut p, &mut resolve);
    assert!(diags.is_empty(), "{diags:?}");
    p
}

/// What the lint says of `src`, its files `beside`.
fn said(src: &str, beside: &[(&str, &str)]) -> Vec<Diag> {
    let p = linked(src, beside);
    lint(&p, &elaborate(&p), &|name| !beside.iter().any(|(n, _)| *n == name))
}

/// Each finding as `CODE line: message`, the line the document's.
fn lines(src: &str, found: &[Diag]) -> Vec<String> {
    found.iter().map(|d| {
        let line = gcs_core::syntax::line_col(src, d.span.lo).0;
        format!("{} {line}: {}", d.code.as_str(), d.message)
    }).collect()
}

/// The issue's unit, its last line reading `read`.
fn unit(read: &str) -> String {
    format!("unit mm
use std
component Pin() {{
  tip := fix((1mm, 2mm, 0mm)) point
}}
component Arm() {{
  pin := Pin()
}}
component Unit() {{
  arm := Arm()
  p := point hint((1mm, 1mm, 0mm))
  p coincident {read}
}}
")
}

const WHOLE: &str = "unit mm
use std
use kit.unit (Unit)
unit_ := Unit()
";

#[test]
fn an_imported_files_drift_is_said_by_its_file_and_line() {
    let kit = unit("arm.pin.tip");
    let said = lines(WHOLE, &said(WHOLE, &[("kit.unit", &kit)]));
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].starts_with("W204 3: kit.unit:12:16: `arm.pin.tip` reads through"), "{said:?}");
}

/// A file reached through another is read too, and once by each `use` of it.
#[test]
fn a_file_an_imported_file_imports_is_read_once() {
    let kit = unit("arm.pin.tip");
    let mid = "use std\nuse kit.unit\ncomponent Mid() { u := kit.unit.Unit() }\n";
    let src = "use mid\nuse kit.unit\nm := mid.Mid()\n";
    let said = lines(src, &said(src, &[("mid", mid), ("kit.unit", &kit)]));
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].contains(": kit.unit:12:16: "), "{said:?}");
}

#[test]
fn the_librarys_files_are_not_read() {
    let src = "use std\nuse std.sets\nuse std.solids\np := point\n";
    assert!(said(src, &[]).is_empty(), "{:?}", lines(src, &said(src, &[])));
    // `std.sets` has components no call here draws: read, it would have said so
    let p = linked(src, &[]);
    let read = lint(&p, &elaborate(&p), &|name| name != "std.sets");
    assert!(read.iter().any(|d| d.message.starts_with("std.sets:")), "{read:?}");
}

#[test]
fn a_component_nothing_draws_is_drawn_for_the_check() {
    let src = unit("arm.pin.top");
    let p = linked(&src, &[]);
    assert!(elaborate(&p).ok(), "its own drawing is empty");
    let found = said(&src, &[]);
    let errors: Vec<&Diag> = found.iter().filter(|d| d.severity() == Severity::Error).collect();
    assert_eq!(errors.len(), 1, "{:?}", lines(&src, &found));
    let line = gcs_core::syntax::line_col(&src, errors[0].span.lo).0;
    assert_eq!((errors[0].code, line), (Code::E040, 12));
    // and a sound one says nothing
    let src = unit("arm.pin.tip");
    let found = said(&src, &[]);
    assert!(found.iter().all(|d| d.code == Code::W204), "{:?}", lines(&src, &found));
}

/// One of an imported file the importing drawing does not use is as unread, and its fault is at the
/// `use`, its own place named.
#[test]
fn an_imported_component_the_drawing_leaves_is_drawn_for_the_check() {
    let kit = unit("arm.pin.top");
    let src = "use kit.unit\np := point\n";
    let said = lines(src, &said(src, &[("kit.unit", &kit)]));
    assert!(said.iter().any(|l| l.starts_with("E040 1: kit.unit:12:5: ")), "{said:?}");
}

/// A fault in what two components nothing draws both call is one, and no message names the
/// check's own instance.
#[test]
fn a_fault_two_components_come_to_is_said_once_in_the_files_own_names() {
    let src = "use std
component Bad() {
  p := point
  p coincident q.nowhere
}
component One() { b := Bad() }
component Two() { b := Bad() }
";
    let said = lines(src, &said(src, &[]));
    // the name nothing has, at the argument and nowhere else (#1970)
    let at: Vec<&str> = said.iter().map(|l| &l[..7]).collect();
    assert_eq!(at, ["E101 4:"], "{said:?}");
    assert!(said.iter().all(|l| !l.contains('#')), "{said:?}");
}

/// What a call chooses is no fault: a figure that is drawn in a view, a number that must be a
/// value, and two ends that must differ.
#[test]
fn what_only_a_call_gives_is_no_fault() {
    let src = "unit mm
use std
use std.solids
component Flat() {
  c := fix((1mm, 2mm)) point
  k := radius(3mm) circle(center: c)
}
component Free(r: Length) {
  in std.front { c := fix((0mm, 0mm)) point; k := radius(r) circle(center: c) }
}
component Valued(head: Length) {
  in std.front { p := fix((0.2 * head * head / 1mm, 0mm)) point }
}
component Bar(lo: Length, hi: Length) {
  c := fix((1mm, 2mm)) point
  k := radius(3mm) circle(center: c)
  body := solid(std.solids.Prism(face(k), from: lo, to: hi))
}
component Apart(a: Length = 4mm) {
  in std.front { p := fix((a, 0mm)) point }
}
";
    let found = said(src, &[]);
    assert!(found.is_empty(), "{:?}", lines(src, &found));
}

/// And a fault is one whatever a call gives: in a figure drawn in a view, over a number left out.
#[test]
fn a_fault_is_found_past_what_a_call_gives() {
    let src = "unit mm
component Flat(r: Length) {
  c := fix((1mm, 2mm)) point
  k := radius(2 * r * r / 1mm) circle(center: c)
  c coincident k.rim.top
}
";
    let said = lines(src, &said(src, &[]));
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].starts_with('E') && said[0].contains(" 5: "), "{said:?}");
}

#[test]
fn what_a_check_cannot_give_is_said_not_drawn() {
    let src = "use std
component Ring(c: point, n: Int, w: Length) {
  p := point
  p coincident c.nowhere
}
component Alone() { p := fix((0mm, 0mm, 0mm)) point }
";
    let found = said(src, &[]);
    let said_ = lines(src, &found);
    assert_eq!(said_.len(), 1, "{said_:?}");
    assert_eq!((found[0].code, found[0].severity()), (Code::N082, Severity::Note));
    assert!(said_[0].starts_with("N082 2: 1 component of this file was not drawn"), "{said_:?}");
    assert!(said_[0].contains("`Ring` (needs `c`, `n`)"), "{said_:?}");
    // drawn by the file, it is checked there, and no note is owed
    let sound = "use std
component Ring(c: point) { p := point; p coincident c }
o := point
r := Ring(o)
";
    assert!(said(sound, &[]).is_empty(), "{:?}", lines(sound, &said(sound, &[])));
}

/// A file's own preview draws what the importing document leaves, as it does when it is opened.
#[test]
fn an_imported_files_preview_is_drawn_where_a_component_of_it_is_left() {
    let kit = |read: &str| format!("use std
component Ring(c: point) {{ p := point; p coincident {read} }}
preview {{
  o := point
  r := Ring(o)
}}
");
    let src = "use kit\np := point\n";
    let sound = kit("c");
    let found = said(src, &[("kit", &sound)]);
    assert!(found.is_empty(), "{:?}", lines(src, &found));
    let broken = kit("c.nowhere");
    let said = lines(src, &said(src, &[("kit", &broken)]));
    assert!(said.iter().any(|l| l.starts_with("E") && l.contains(" 1: kit:2:")), "{said:?}");
}

/// A component with every number it needs is solved: rows that cannot be met are a warning, as a
/// drawing that does not solve is no refusal of its text.
#[test]
fn a_component_that_does_not_solve_alone_is_said() {
    let src = "unit mm
use std
component Torn() {
  in std.front {
    a := fix((0mm, 0mm)) point
    b := fix((5mm, 0mm)) point
    c := point hint((1mm, 1mm))
    c distance(1mm) a
    c distance(1mm) b
  }
}
";
    let found = said(src, &[]);
    assert_eq!(found.iter().map(|d| d.code).collect::<Vec<_>>(), [Code::W209], "{found:?}");
    assert!(found[0].message.starts_with("`Torn`, drawn alone for the check, does not solve"));
}

/// A document that did not elaborate is read as text alone.
#[test]
fn a_refused_document_is_read_as_text() {
    let src = "use std\ncomponent Bad() { p := point; p coincident q }\n\
               a := point\na coincident b\n";
    assert!(said(src, &[]).is_empty(), "{:?}", lines(src, &said(src, &[])));
}

/// Every `.sv` under `of`, read as `solventc --lint` reads it: nothing it draws for the check is
/// refused or unsolved.  A file whose own drawing is refused is another gate's.
fn sound(of: &[&str]) {
    fn sources(dir: &Path, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<_> =
            std::fs::read_dir(dir).unwrap().flatten().map(|e| e.path()).collect();
        entries.sort();
        for p in entries {
            if p.is_dir() { sources(&p, out) }
            else if p.extension().is_some_and(|e| e == "sv") { out.push(p) }
        }
    }
    let rust = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let mut files = Vec::new();
    for dir in of { sources(&rust.join(dir), &mut files) }
    assert!(!files.is_empty());
    let mut wrong = Vec::new();
    for path in files {
        let name = path.strip_prefix(&rust).unwrap().to_string_lossy().to_string();
        let text = std::fs::read_to_string(&path).unwrap();
        let (mut p, _) = gcs_core::syntax::parse(&text);
        let dir = path.parent().unwrap().to_path_buf();
        let mut resolve = |m: &str| fixtures::module_beside(&dir, &name, m);
        let _ = gcs_core::modules::link(&mut p, &mut resolve);
        // each file is read here for itself, so none for what it imports
        for d in lint(&p, &elaborate(&p), &|_| true) {
            if d.severity() == Severity::Error || d.code == Code::W209 {
                wrong.push(format!("{name}: {} {}", d.code.as_str(), d.message));
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

#[test]
fn the_librarys_components_are_sound_alone() {
    sound(&["lib"]);
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, draws every component of the examples")]
fn the_examples_components_are_sound_alone() {
    sound(&["examples"]);
}
