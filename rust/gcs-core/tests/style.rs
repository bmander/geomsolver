//! Presentation, and the line between it and what the drawing *is*.
//!
//! A class on a declaration and a `style` block that says what the class looks like are the
//! whole of it, and the property under test is mostly a *negative* one: changing how a drawing
//! is presented changes nothing the core computes.  Same solve, same DOF, same diagnosis.

use gcs_core::diagnose::{diagnose, DiagnoseOptions, State};
use gcs_core::model::{EntKind, EntRef, Sketch};
use gcs_core::program::elaborate;
use gcs_core::drawing;
use gcs_core::style::{Classes, Presented, Sheet};
use crate::common::presented;

/// `src` elaborated, drawn in the front plane (`common::front`), its `class` and `at (t, r)`
/// clauses carried (`common::presented`).
fn read(src: &str) -> Sketch {
    let src = &crate::common::front(src);
    let e = elaborate(&presented(src));
    assert!(e.ok(), "{src}: {:?}", e.errors().map(|d| &d.message).collect::<Vec<_>>());
    e.sketch
}

/// `src` read under the rules of a drawing, `style .construction { … }`, as `drawing::render`
/// lays them: the sketch's sheet.
fn styled(rules: &str, src: &str) -> Sketch {
    let doc = drawing::parse(rules).unwrap_or_else(|e| panic!("{rules}: {}", e.message));
    let mut sheet = Sheet::new();
    for r in &doc.styles {
        sheet.entry(r.selector.trim_start_matches('.').to_string()).or_default().over(&r.style);
    }
    let mut sk = read(src);
    sk.set_sheet(sheet);
    sk
}

const PLAIN: &str = "\
a := point
b := point hint((60, 0))
ab := line(a, b) class construction
a distance(60) b
horizontal ab
fix((0, 0)) a
";

/// `class construction` draws exactly as the retired keyword did — from the base sheet, which is
/// the one rule the implementation ships and a document may override.
#[test]
fn the_base_sheet_is_what_makes_construction_dashed() {
    let sk = read(PLAIN);
    let l = EntRef::new(EntKind::Line, 0);
    assert!(sk.class_of(l).has("construction"));
    assert_eq!(sk.style_of(l).dash, Some(vec![7.0, 4.0]));
    assert_eq!(sk.style_of(l).width, None, "the base sheet says nothing else");
    assert_eq!(sk.style_of(l).color, None);
}

/// **A document that overrides `.construction` changes how it draws and nothing else.**
///
/// Same drawing, same freedoms, same verdict — and a JSON export that differs in nothing, since
/// a sheet is not a fact about any entity.
#[test]
fn overriding_a_class_changes_only_how_it_draws() {
    let mut a = read(PLAIN);
    let mut b = styled("style .construction { dash: 2 2; width: 0.5; color: #888888 }", PLAIN);
    assert_eq!(gcs_core::io::dumps(&a, Some(1)), gcs_core::io::dumps(&b, Some(1)));
    let opts = DiagnoseOptions::default();
    let (da, db) = (diagnose(&mut a, opts), diagnose(&mut b, opts));
    assert_eq!(da.dof, db.dof);
    assert_eq!(da.status, db.status);
    assert_eq!(da.status, State::Well);

    let l = EntRef::new(EntKind::Line, 0);
    let s = b.style_of(l);
    assert_eq!(s.dash, Some(vec![2.0, 2.0]), "the document's rule wins over the base sheet");
    assert_eq!(s.width, Some(0.5));
    assert_eq!(s.color.as_deref(), Some("#888888"));
}

/// **The sheet rides on the sketch, held by the model and read only here** (#409, step 5): the
/// rebuild walk keeps it, a copy shares it, and replacing it on one copy leaves the other as it
/// was — `model::Annex` is replaced whole, never written through.
#[test]
fn the_sheet_rides_the_rebuild_and_a_copy_keeps_its_own() {
    let sk = styled("style .construction { dash: 2 2 }", PLAIN);
    let l = EntRef::new(EntKind::Line, 0);
    let rebuilt = gcs_core::graft::copy(&sk, &sk.primitives());
    assert_eq!(rebuilt.sheet(), sk.sheet());
    assert_eq!(rebuilt.style_of(l).dash, Some(vec![2.0, 2.0]));

    let mut other = sk.clone();
    let epoch = other.style_epoch;
    other.set_sheet(Default::default());
    assert!(other.sheet().is_empty());
    assert_ne!(other.style_epoch, epoch, "a new sheet is a new epoch");
    assert_eq!(other.style_of(l).dash, Some(vec![7.0, 4.0]), "the base sheet is still under it");
    assert_eq!(sk.style_of(l).dash, Some(vec![2.0, 2.0]), "the original keeps its own");
    assert!(Sketch::new().sheet().is_empty(), "no sheet until elaboration sets one");
}

/// Several classes cascade, later over earlier, and only on the properties the later one states.
#[test]
fn a_later_class_wins_only_what_it_says() {
    let rules = "\
style .centerline { dash: 12 3 2 3; width: 0.5; color: #888888 }
style .heavy      { width: 2.5 }
";
    let src = "\
a := point hint((0, 0))
b := point hint((60, 0))
ab := line(a, b) class centerline heavy
";
    let sk = styled(rules, src);
    let s = sk.style_of(EntRef::new(EntKind::Line, 0));
    assert_eq!(s.width, Some(2.5), "a centreline drawn thick");
    assert_eq!(s.dash, Some(vec![12.0, 3.0, 2.0, 3.0]), "and still a centreline");
    assert_eq!(s.color.as_deref(), Some("#888888"));
}

/// An unmatched class draws as plain geometry and is not a diagnostic — exactly as in CSS, which
/// is also what makes paste work: a figure keeps its class names and picks up whatever the
/// destination says about them, or nothing.
#[test]
fn an_unmatched_class_is_not_an_error() {
    let sk = read("a := point hint((0, 0))\nb := point hint((1, 0))\nab := line(a, b) class nobody\n");
    let l = EntRef::new(EntKind::Line, 0);
    assert!(sk.class_of(l).has("nobody"));
    assert_eq!(sk.style_of(l), gcs_core::style::Style::default());
}

/// Copy and paste carry classes: a figure copied out of a document brings its presentation.
#[test]
fn copy_and_paste_carry_classes() {
    let sk = read(PLAIN);
    let clip = gcs_core::graft::copy(&sk, &[EntRef::new(EntKind::Line, 0)]);
    assert!(clip.lines[0].class.has("construction"));
    let mut dst = Sketch::new();
    gcs_core::graft::paste(&mut dst, &clip, 10.0, 10.0);
    assert!(dst.lines[0].class.has("construction"));
}

/// The one key JSON reads and never writes: an export from before there were classes still opens.
#[test]
fn an_old_export_still_loads() {
    let src = r#"{"version":1,"points":[{"x":0,"y":0},{"x":10,"y":0}],
                  "lines":[{"p1":0,"p2":1,"construction":true}],"constraints":[]}"#;
    let sk = gcs_core::io::loads(src).expect("an old export loads");
    assert_eq!(sk.lines[0].class, Classes::one("construction"));
    let out = gcs_core::io::dumps(&sk, None);
    assert!(!out.contains("\"construction\":"), "the old key is never written back: {out}");
    assert!(out.contains("\"class\""));
}

/// A model holds no presentation (§13): each of a drawing's statements is refused where it stands,
/// once — a rule's own lines not said again — and the model beside it still read.
#[test]
fn a_drawings_statement_is_refused_in_a_model() {
    for stmt in ["style .centerline { dash: 12 3 2 3; width: 0.5; color: #888888 }",
                 "style .heavy {\n  width: 2.5\n  dash: ;\n}",
                 "view(body) in std.front", "section(body, at: std.front) in std.front",
                 "sheet := dimensions(body) in std.front"] {
        let (p, errs) = crate::common::parse(&format!("a := point\n{stmt}\nb := point\n"));
        let said: Vec<&str> = errs.iter().map(|e| e.message.as_str()).collect();
        assert_eq!(said.len(), 1, "{stmt}: {said:?}");
        assert!(said[0].starts_with("presentation belongs in a Solvent Drawing"), "{said:?}");
        assert_eq!(p.root().body.len(), 2, "{stmt}: the points are read");
    }
}

/* -- a callout's placement (spec §13.1) ---------------------------------------------------- */

/// **A placement stays on the statement it qualifies, and everything a callout *shares* is in
/// the sheet.**
///
/// That is the whole of the decision issue #16 asked for.  A class is a rule many statements
/// share; a placement is a fact about one.  The sheet owns the ink, the weight and the dash —
/// what every callout in a document has in common — and the statement keeps the one pair of
/// numbers that is about that statement alone.
#[test]
fn a_callouts_shared_presentation_is_in_the_sheet() {
    let sk = read(PLAIN);
    // the three rules a callout is drawn with, and nothing in them about *where* one sits.  A
    // claimed dimension is drawn with two of them: it *is* a dimension, and `.reference` says
    // the one thing that differs, so it takes the shared weight and its own lighter ink.
    assert_eq!(sk.style_named("dimension").color.as_deref(), Some("#0f6f7a"));
    assert_eq!(sk.style_named("dimension reference").color.as_deref(), Some("#7aa7ad"));
    assert_eq!(sk.style_named("dimension reference").width, sk.style_named("dimension").width);
    assert_eq!(sk.style_named("extension").dash, Some(vec![4.0, 3.0]));

    // and a document may say otherwise, changing nothing about what the drawing is
    let b = styled("style .dimension { color: #b00020; width: 2 }", PLAIN);
    assert_eq!(b.style_named("dimension").color.as_deref(), Some("#b00020"));
    assert_eq!(b.style_named("dimension").width, Some(2.0));
    assert_eq!(gcs_core::io::dumps(&read(PLAIN), Some(1)), gcs_core::io::dumps(&b, Some(1)));
}

/// **What a document says beats what the implementation ships, whichever class it is written
/// on.**  The base sheet is a layer *under* the document's, not a rule interleaved between its
/// classes — so one `style .dimension` recolours every callout, and not the half of them that
/// are not also `.reference`.
#[test]
fn a_document_rule_beats_a_shipped_one_on_a_later_class() {
    let b = styled("style .dimension { color: #b00020; width: 2 }", PLAIN);
    let claimed = b.style_named("dimension reference");
    assert_eq!(claimed.color.as_deref(), Some("#b00020"), "a stated colour reaches a claim too");
    assert_eq!(claimed.width, Some(2.0));
    // and the document may still say how a reference dimension differs
    let sheet = "style .dimension { color: #b00020 }\nstyle .reference { color: #e5989b }\n";
    let c = styled(sheet, PLAIN);
    assert_eq!(c.style_named("dimension").color.as_deref(), Some("#b00020"));
    assert_eq!(c.style_named("dimension reference").color.as_deref(), Some("#e5989b"));
}

/// **Both front ends ask the same thing of a claimed callout.**  `svg::render` is the second one
/// that strokes a sheet, so the rule that a reference dimension is drawn `dimension reference`
/// is pinned here too: written once per front end, it is the pair that drifts.
#[test]
fn an_svg_export_draws_a_claimed_dimension_in_the_documents_ink() {
    let src = "\
a := point
b := point hint((60, 0))
fix((0, 0)) a
ab := line(a, b)
horizontal ab
a distance(60) b at (10, -20)
claim a distance(60, along: u) b at (10, 20)
";
    let out = gcs_core::svg::render(&styled("style .dimension { color: #b00020 }", src), 400.0);
    assert!(out.contains("(60)"), "the claim is drawn as a reference dimension:\n{out}");
    assert!(!out.contains("#7aa7ad"), "and takes the document's ink, not the shipped one:\n{out}");
}

/// A property whose value the sheet cannot read is **refused** (issue #43.20) — `color:` with
/// nothing after it stored an empty string, which travelled to `ctx.fillStyle`, where an
/// unparseable assignment is ignored and leaves the previous colour standing, drawing every
/// dimension's label in the background colour.  A mistyped sheet must not look like a working one.
#[test]
fn a_property_with_no_value_is_refused() {
    for rule in ["color: ;", "width: ;", "width: }", "width: nope;", "color: }"] {
        let text = format!("style .dimension {{ {rule} }}");
        assert!(drawing::parse(&text).is_err(), "{text}");
    }
    // `dash` is the one that reads an empty list: absent or empty is solid, so it states solid
    let d = styled("style .construction { dash: }", PLAIN);
    assert_eq!(d.style_named("construction").dash, Some(vec![]));
}

/// Inserting or deleting a statement above a dimension does not move its callout — the failure
/// §13.1 names, and the reason a placement is keyed by neither position nor entity index.
#[test]
fn a_statement_inserted_above_does_not_move_a_callout() {
    let src = "\
a := point hint((0, 0))
b := point hint((60, 0))
a distance(60) b at (12, -4)
a horizontal b at (3, 5)
";
    let before = read(src);
    let after = read(&src.replace("a := point hint", "z := point hint((9, 9))\na := point hint"));
    let places = |sk: &Sketch| -> Vec<(f64, f64)> {
        sk.user_constraints().iter().filter_map(|c| sk.placements.get(&c.id).copied()).collect()
    };
    assert_eq!(places(&before), vec![(12.0, -4.0), (3.0, 5.0)]);
    assert_eq!(places(&after), places(&before), "a callout did not follow a position");
}

/// A placement whose dimension is gone is **gone** — never silently inert while the document
/// still carries it.  It rides on the statement, so deleting the statement takes it; and in the
/// sketch, `Sketch::remove` drops it with the constraint.
#[test]
fn a_placement_dies_with_its_dimension() {
    let mut sk = read("a := point hint((0, 0))\nb := point hint((60, 0))\na distance(60) b at (12, -4)\n");
    let id = sk.user_constraints()[0].id;
    assert_eq!(sk.placements.get(&id).copied(), Some((12.0, -4.0)));
    sk.remove(id);
    assert!(sk.placements.is_empty(), "a placement outlived the dimension it qualified");
    assert!(!gcs_core::io::dumps(&sk, None).contains("place"));
}

/// Copying a figure brings its callouts, and pasting it twice gives two sets.
#[test]
fn copying_a_figure_brings_its_callouts() {
    let sk = read("a := point hint((0, 0))\nb := point hint((60, 0))\na distance(60) b at (12, -4)\n");
    let clip = gcs_core::graft::copy(&sk, &[EntRef::point(0), EntRef::point(1)]);
    assert_eq!(clip.placements.len(), 1, "the callout came with the figure");
    let mut dst = Sketch::new();
    gcs_core::graft::paste(&mut dst, &clip, 0.0, 0.0);
    gcs_core::graft::paste(&mut dst, &clip, 100.0, 0.0);
    assert_eq!(dst.placements.len(), 2, "two pastes, two sets");
}

/// A relation statement carries a class as a declaration does (§13.2), and `display: none` on
/// it leaves its callout out of the layout — where a draughtsman decides which of a drawing's
/// dimensions the sheet shows.  Nothing about the solve changes.
#[test]
fn a_relations_class_says_how_its_callout_looks() {
    let src = "\
a := point
b := point hint((60, 0))
c := point hint((60, 40))
ab := line(a, b)
bc := line(b, c)
a distance(60) b class shown
b distance(40) c
horizontal ab
vertical bc
fix((0, 0)) a
";
    let rules = "\
style .dimension { display: none }
style .shown { display: inline; color: #ff0000 }
";
    let sk = styled(rules, src);
    let shown: Vec<u32> = gcs_core::callout::layout(&sk, 1.0).iter().map(|c| c.id).collect();
    assert_eq!(shown.len(), 1, "one dimension shown, one hidden");
    let c = sk.constraint(shown[0]).unwrap();
    assert!(c.class.has("shown"));
    assert_eq!(gcs_core::callout::style_of(&sk, c).color.as_deref(), Some("#ff0000"));
    // the same solve and DOF as with no style at all
    let plain = read(&src.replace(" class shown", ""));
    let mut a = sk.clone();
    let mut b = plain.clone();
    gcs_core::solve::solve(&mut a, Default::default());
    gcs_core::solve::solve(&mut b, Default::default());
    assert_eq!(diagnose(&mut a, DiagnoseOptions::default()).dof, diagnose(&mut b, DiagnoseOptions::default()).dof);
    // it travels: the export writes it and a paste keeps it
    let dumped = gcs_core::io::dumps(&sk, None);
    assert!(dumped.contains("\"class\""), "{dumped}");
    let back = gcs_core::io::from_json(&gcs_core::json::parse(&dumped).unwrap()).expect("loads");
    assert!(back.constraints.iter().any(|c| c.class.has("shown")));
    let copy = gcs_core::graft::copy(&sk, &sk.primitives());
    assert!(copy.constraints.iter().any(|c| c.class.has("shown")));
    // and prints back on the statement
    let prog = presented(src);
    let mut out = String::new();
    let st = prog.root().body.iter().find(|s| matches!(&s.kind, gcs_core::syntax::StmtKind::Relation(r) if !r.class.is_empty())).unwrap();
    gcs_core::syntax::write_stmt_to(&mut out, &st.kind).unwrap();
    assert!(out.contains("class shown"), "{out}");
}

/// `display: none` on an entity's class is honoured by the export, and `.point` is the implicit
/// class every point's handle is drawn under.
#[test]
fn display_none_leaves_a_thing_out_of_the_export() {
    let src = "\
a := point
b := point hint((60, 0))
ab := line(a, b)
cd := line(hint((0, 20)), hint((60, 20))) class gone
fix((0, 0)) a
";
    let rules = "style .gone { display: none }\nstyle .point { display: none }\n";
    let sk = styled(rules, src);
    assert!(!sk.style_of(EntRef::new(EntKind::Line, 1)).shown());
    assert!(sk.style_of(EntRef::new(EntKind::Line, 0)).shown());
    assert!(!sk.style_of(EntRef::new(EntKind::Point, 0)).shown());
    let svg = gcs_core::svg::render(&sk, 400.0);
    assert_eq!(svg.matches("<line").count(), 1, "{svg}");
    assert_eq!(svg.matches("<circle").count(), 0, "no point handles: {svg}");
    // a later class shows again what an earlier one hid
    let sk = styled(&format!("{rules}style .back {{ display: inline }}\n"),
                    &src.replace("class gone", "class gone back"));
    assert!(sk.style_of(EntRef::new(EntKind::Line, 1)).shown());
}

/// `t := Throw(…) class phantom` — every declaration the instance makes carries the class, under
/// its own (§13.2), the way `in` puts the whole instance in a view.
#[test]
fn an_instance_takes_a_class_whole() {
    let sk = read(
        "component Two(a: point) {\n\
           l := line(a, hint((1, 1)))\n\
           k := circle(center: a) hint(r: 2) class heavy\n\
           fix((1, 1)) l.p2\n\
           radius(2) k\n\
         }\n\
         o := point hint((0, 0))\n\
         t := Two(o) class phantom\n\
         u := Two(o)\n",
    );
    assert_eq!(sk.class_of(EntRef::new(EntKind::Line, 0)), Classes::one("phantom"));
    // the assembly's word is the later, stronger one: over the declaration's own
    assert_eq!(sk.class_of(EntRef::new(EntKind::Circle, 0)).0, vec!["heavy", "phantom"]);
    assert!(sk.class_of(EntRef::new(EntKind::Line, 1)).is_empty());
}

/// `display: geometry` draws a thing and never dimensions it — a phantom position — and an
/// instance's class reaches its relations as well as its declarations, so one class on the
/// instance is the whole of what a ghosted copy of a dimensioned part needs.
#[test]
fn display_geometry_draws_without_dimensioning() {
    let src = "\
component Bar(a: point) {
  b := point hint((a.x + 30mm, a.y))
  l := line(a, b)
  a distance(30) b class shown
  horizontal l
}
o := point
fix((0, 0)) o
r := Bar(o)
g := Bar(o) class phantom
";
    let rules = "\
style .dimension { display: none }
style .shown { display: inline }
style .phantom { dash: 6 3; display: geometry }
";
    let sk = styled(rules, src);
    let shown: Vec<u32> = gcs_core::callout::layout(&sk, 1.0).iter().map(|c| c.id).collect();
    assert_eq!(shown.len(), 1, "the real bar's dimension, and not the phantom's");
    let c = sk.constraint(shown[0]).unwrap();
    assert!(!c.class.has("phantom"));
    // the phantom's line is drawn, dashed
    let l = EntRef::new(EntKind::Line, 1);
    assert!(sk.style_of(l).shown());
    assert_eq!(sk.style_of(l).dash, Some(vec![6.0, 3.0]));
    let svg = gcs_core::svg::render(&sk, 400.0);
    assert_eq!(svg.matches("<line").count(), 2, "both bars drawn: {svg}");
    assert_eq!(svg.matches("stroke-dasharray=\"6 3\"").count(), 1, "one of them dashed: {svg}");
}
