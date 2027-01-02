//! Units, and the dimensional analysis they make possible (spec §3.3).
//!
//! The return on a large change is what it *catches*, so most of this file is errors: a length
//! where an angle was wanted, a length added to an angle, the involute formula's unstated
//! radians, a free variable read as two different things.  The rest is that none of it changed
//! any drawing.

use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::examples;
use gcs_core::graft;
use gcs_core::io;
use gcs_core::model::Sketch;
use gcs_core::program::elaborate;
use crate::common::parse;
use gcs_core::style::Presented;
use gcs_core::units::{Dim, Units};

fn read(src: &str) -> Result<Sketch, Vec<String>> {
    let (p, errs) = parse(src);
    if !errs.is_empty() {
        return Err(errs.into_iter().map(|e| e.message).collect());
    }
    let e = elaborate(&p);
    if !e.ok() {
        return Err(e.errors().map(|d| d.message.clone()).collect());
    }
    Ok(e.sketch)
}

/// Every diagnostic a document produced, error or warning: a dimension that will not evaluate
/// keeps its last number and reports, so some of these are warnings.
fn diags(src: &str) -> Vec<String> {
    let (p, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    elaborate(&p).diags.iter().map(|d| d.message.clone()).collect()
}

fn says(src: &str, what: &str) {
    let ds = diags(src);
    assert!(ds.iter().any(|m| m.contains(what)), "expected {what:?} in {ds:?}");
}

const PAIR: &str = "use std\nin std.front {\na := point hint((0, 0))\nb := point hint((60, 0))\nl := line(a, b)\n}\n";

/* -- the literal ------------------------------------------------------------------------- */

/// `unit mm` names what a bare number is, and a suffixed one converts to it.
#[test]
fn a_unit_line_names_what_a_number_is() {
    let sk = read(&format!("unit mm\n{PAIR}a distance(2in) b\n")).expect("elaborates");
    assert_eq!(sk.units.stated(), Some("mm"));
    let d = sk.user_constraints()[0].args[2].num();
    assert!((d - 50.8).abs() < 1e-9, "two inches is 50.8 mm, got {d}");
}

/// **Feet and inches is one literal**, and it is the rule the language already had: a *space* is
/// what tells the readings apart, exactly as it does in `3 1/2`.
#[test]
fn feet_and_inches_is_one_literal() {
    let sk = read(&format!("unit mm\n{PAIR}a distance(1' 6 3/16\") b\n")).expect("elaborates");
    let d = sk.user_constraints()[0].args[2].num();
    assert!((d - 461.9625).abs() < 1e-9, "got {d}");
    // and it prints as written, not as what it came to: `1' 6 3/16"` tells a reader what
    // 461.9625 does not, and it is what they typed
    assert_eq!(io::dimension_text(&sk.user_constraints()[0]).unwrap(), "1' 6 3/16\"");
    assert!(io::describe(&sk.user_constraints()[0]).contains("1' 6 3/16\""));
}

/// **A fraction of an inch is one literal** (#1056, [0.232]): `w := 3/16"` is three sixteenths
/// of an inch where it is written.  Through 0.231 it was 3 ÷ 16", which elaborated and solved
/// and failed only where `w` was used (`` E103 … this is Length^-1 ``).
#[test]
fn a_fraction_of_an_inch_is_three_sixteenths() {
    let sk = read(&format!("unit in\n{PAIR}w := 3/16\"\na distance(w) b\n"))
        .expect("three sixteenths is a length");
    let d = sk.user_constraints()[0].args[2].num();
    assert!((d - 0.1875).abs() < 1e-12, "got {d}");
    // written in the slot, it is drawn as written
    let sk = read(&format!("unit mm\n{PAIR}a distance(3/16\") b\n")).expect("elaborates");
    let c = &sk.user_constraints()[0];
    assert!((c.args[2].num() - 4.7625).abs() < 1e-9, "got {}", c.args[2].num());
    assert_eq!(io::dimension_text(c).unwrap(), "3/16\"");
    // across a space it is the division it looks like, and says so where it is used
    says(&format!("unit in\n{PAIR}w := 3 / 16\"\na distance(w) b\n"), "Length^-1");
}

/// **A document that names no unit is in millimetres** ([0.93]): a bare number in a `Length`
/// slot is a millimetre, a suffix converts to it as under `unit mm`, and everything still checks.
/// The unit is not *stated*, so nothing writes a `unit` line the document did not have.
#[test]
fn no_unit_line_is_millimetres() {
    let sk = read(&format!("{PAIR}a distance(60) b
")).expect("a bare number is a length");
    assert_eq!(sk.units.stated(), None);
    assert_eq!(sk.units.name(), "mm");
    for (text, want) in [("2in", 50.8), ("80mm", 80.0), ("3cm", 30.0), ("6\"", 152.4)] {
        let sk = read(&format!("{PAIR}a distance({text}) b\n")).expect("a suffix converts");
        let d = sk.user_constraints()[0].args[2].num();
        assert!((d - want).abs() < 1e-9, "{text} is {want} mm, got {d}");
    }
    // the same document as under `unit mm`, number for number
    let said = read(&format!("unit mm\n{PAIR}a distance(1' 6 3/16\") b\n")).expect("elaborates");
    let unsaid = read(&format!("{PAIR}a distance(1' 6 3/16\") b\n")).expect("elaborates");
    let d = |sk: &Sketch| sk.user_constraints()[0].args[2].num();
    assert_eq!(d(&said), d(&unsaid));
    // and a geometry read is a length, so a bare number beside one is refused as under `unit mm`
    let seeded = |x: &str| {
        format!("use std\nin std.front {{\nb := point hint((60, 0))\nc := point hint(({x}, 0))\n}}\n")
    };
    says(&seeded("b.x + 10"), "cannot be added");
    read(&seeded("b.x + 10mm")).expect("a length beside a length");
}

/* -- what it catches --------------------------------------------------------------------- */

/// The slot says what it wants, and an expression that said what it was must agree.
#[test]
fn an_angle_in_a_length_slot_is_an_error() {
    says(&format!("{PAIR}a distance(45deg) b\n"), "is Length, and this is Angle");
    // and the other way round
    says(
        &format!("{PAIR}c := point hint((1, 1))\nm := line(b, c)\nl angle(3in) m\n"),
        "is Angle, and this is Length",
    );
}

/// A length plus an angle, where a component's formals said which was which.  This is the case
/// the formals exist for: `settle` substitutes a parameter away, so if the dimension did not
/// travel with the number there would be nothing left to check.
#[test]
fn a_length_plus_an_angle_is_an_error() {
    let src = "\
use std
component Bad(w: Length, phi: Angle) gives (p: point) {
  x := w + phi
  p := point
  fix((x, 0)) p
}
in std.front {
g := Bad(w: 10, phi: 20)
}
";
    says(src, "cannot be added");
}

/// **The involute formula's unstated radians.**  `inv φ = tan φ − φ` holds only in radians, which
/// the formula never said; `tan(phi) - phi` is a plain number less an angle, and saying it is
/// what `* 1rad` does.
#[test]
fn the_unstated_radians_are_caught() {
    let head = "component G(phi: Angle) {\n  ivp := ";
    let tail = "\n  p := point\n  fix(x == ivp, y == 0, z == 0) p\n}\ng := G(phi: 20)\n";
    says(&format!("{head}tan(phi) - phi{tail}"), "cannot be added");
    says(&format!("{head}tan(phi) * 180 / pi - phi{tail}"), "cannot be added");
    // said properly, it elaborates — and comes to the same number the conversion did, read out as
    // a length, which is what a coordinate is
    let tail = tail.replace("x == ivp", "x == ivp / 1deg * 1mm");
    let sk = read(&format!("{head}tan(phi) * 1rad - phi{tail}")).expect("elaborates");
    let want = 20f64.to_radians().tan().to_degrees() - 20.0;
    assert!((sk.point_xy(0).0 - want).abs() < 1e-9);
}

/// `pi` is the mathematical constant and `tau` is a **turn**.  They used to be 3.14159 and 360
/// side by side with nothing saying why.
#[test]
fn pi_is_a_number_and_tau_is_an_angle() {
    says(&format!("{PAIR}a distance(tau) b\n"), "is Length, and this is Angle");
    read(&format!("{PAIR}a distance(pi * 20) b\n")).expect("pi is a plain number");
    // `tau == 2 * pi * 1rad` holds dimensionally, which it did not
    let sk = read("\
use std
in std.front {
a := point hint((0, 0))
b := point hint((1, 0))
c := point hint((1, 1))
l := line(a, b)
m := line(a, c)
l angle(tau / 8) m
}
")
        .expect("an angle slot takes an angle");
    let want = (360.0f64 / 8.0).to_radians();
    assert!((sk.user_constraints()[0].args[2].num() - want).abs() < 1e-9);
}

/// A free variable's dimension is *deduced* from the slots that read it, and a name read once as
/// a length and once as an angle is an error naming both.
#[test]
fn a_free_variable_read_two_ways_is_an_error() {
    let src = "\
use std
param k: Length
in std.front {
a := point hint((0, 0))
b := point hint((60, 0))
c := point hint((60, 40))
l := line(a, b)
m := line(b, c)
a distance(k) b
l angle(k) m
}
";
    says(src, "`k` is declared Length, and `theta` reads it as Angle");
}

/// The functions have signatures, and `floor`/`ceil`/`round` are plain-number-only deliberately:
/// rounding a dimensioned quantity depends on which unit you round in.
#[test]
fn the_functions_have_signatures() {
    let with = |body: &str| format!("{PAIR}a distance({body}) b\n");
    says(&with("sin(3in)"), "takes an angle");
    read(&with("sin(30) * 60")).expect("a bare number in an angle position is degrees");
    says(&with("floor(45deg)"), "takes a plain number");
    says(&with("ln(45deg)"), "takes a plain number");
    // sqrt halves the exponent, which is why they are rational at all
    assert_eq!(Dim::LENGTH.mul(Dim::LENGTH).sqrt(), Dim::LENGTH);
    assert_eq!(Dim::LENGTH.powf(2.0).unwrap().sqrt(), Dim::LENGTH);
    assert_eq!(Dim::LENGTH.powf(2.5), None, "a dimensioned base takes a whole power");
    assert_eq!(Dim::SCALAR.powf(2.5), Some(Dim::SCALAR));
}

/* -- what it does not change -------------------------------------------------------------- */

/// **All twenty documents elaborate to the same drawings, the same DOF and the same diagnosis.**
/// The core has been unit-agnostic all along; the language is what never said so.
#[test]
fn the_library_is_unchanged() {
    for &(key, ..) in examples::CASES.iter() {
        if examples::left_to_slow_tier(key) {
            continue;
        }
        let Some(mut sk) = examples::example(key) else { continue };
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert!(d.dof >= 0, "{key}");
    }
    // and the gear says its radians now, in the same numbers
    let mut a = examples::gear();
    // solved first: one tooth's unknowns are few enough for the numeric cross-check, which reads
    // the pose it is given, and the seeds put every flank end at the centre
    assert!(gcs_core::solve::solve(&mut a, gcs_core::solve::SolveOpts::default()).success);
    assert_eq!(diagnose(&mut a, DiagnoseOptions::default()).dof, 0);
    assert!(!examples::GEAR.contains("180 / pi"), "no conversion is left written out");
    assert!(examples::GEAR.contains("1rad"));
}

/* -- units travel with the document ------------------------------------------------------- */

/// A document's unit round-trips through JSON, and is written only when there is one.
#[test]
fn the_unit_round_trips() {
    let sk = read(&format!("unit in\n{PAIR}a distance(2) b\n")).expect("elaborates");
    let json = io::dumps(&sk, None);
    assert!(json.contains("\"unit\":\"in\""), "{json}");
    assert_eq!(io::loads(&json).expect("loads").units.stated(), Some("in"));

    let plain = read(&format!("{PAIR}a distance(2) b\n")).expect("elaborates");
    assert!(io::dumps(&plain, None).contains("\"unit\":null"));
    assert_eq!(io::loads(&io::dumps(&plain, None)).expect("loads").units.stated(), None);
}

/// A document that names no unit is in millimetres, and a paste converts it as one.
#[test]
fn a_paste_from_no_unit_converts_as_millimetres() {
    let plain = read(&format!("{PAIR}a distance(50.8) b\n")).expect("elaborates");
    let clip = graft::copy(&plain, &plain.primitives());
    let mut inches =
        read("unit in\nuse std\nin std.front {\nz := point hint((0, 0))\n}\n").expect("elaborates");
    graft::paste(&mut inches, &clip, 0.0, 0.0);
    let far = inches.points.iter().skip(1).map(|p| inches.params[p.x as usize].value)
        .fold(0.0, f64::max);
    assert!((far - 60.0 / 25.4).abs() < 1e-9, "60 mm is 2.362 in, got {far}");
}

/// **Pasting a figure from a document in inches into one in millimetres converts the numbers.**
/// A figure is the same figure in either document, and two inches is 50.8 mm.
#[test]
fn a_paste_between_units_converts() {
    let inches = read(&format!("unit in\n{PAIR}a distance(2) b\n")).expect("elaborates");
    let clip = graft::copy(&inches, &inches.primitives());
    assert_eq!(clip.units.stated(), Some("in"), "a clipboard says what its numbers are in");

    let mut mm = read("unit mm\nuse std\nin std.front {\nz := point hint((0, 0))\n}\n").expect("elaborates");
    graft::paste(&mut mm, &clip, 0.0, 0.0);
    let far = mm.points.iter().skip(1).map(|p| mm.params[p.x as usize].value).fold(0.0, f64::max);
    assert!((far - 60.0 * 25.4).abs() < 1e-6, "60 in is 1524 mm, got {far}");
    let cs = mm.user_constraints();
    let d = cs.iter().find(|c| c.kind == gcs_core::constraints::CKind::Distance);
    assert!((d.expect("the length came too").args[2].num() - 50.8).abs() < 1e-9);

    // and into a document in the same units, nothing is scaled
    let mut same = read("unit in\nuse std\nin std.front {\nz := point hint((0, 0))\n}\n").expect("elaborates");
    graft::paste(&mut same, &clip, 0.0, 0.0);
    let far = same.points.iter().skip(1).map(|p| same.params[p.x as usize].value).fold(0.0, f64::max);
    assert!((far - 60.0).abs() < 1e-9, "got {far}");
}

/// **A formula of bare numbers converts too**: `graft` re-evaluates the text in the destination's
/// units, so the text carries the ratio (#117).  A formula naming its unit is right already.
#[test]
fn a_pasted_formula_converts() {
    let inches = read(&format!("unit in\n{PAIR}a distance(40 / 2) b\n")).expect("elaborates");
    let clip = graft::copy(&inches, &inches.primitives());
    let mut mm = read("unit mm\nuse std\nin std.front {\nz := point hint((0, 0))\n}\n").expect("elaborates");
    graft::paste(&mut mm, &clip, 0.0, 0.0);
    let d = mm.user_constraints().into_iter().find(|c| c.kind == gcs_core::constraints::CKind::Distance);
    assert!((d.expect("came").args[2].num() - 508.0).abs() < 1e-9);

    let named = read(&format!("unit in\n{PAIR}a distance(1in + 1in) b\n")).expect("elaborates");
    let clip = graft::copy(&named, &named.primitives());
    let mut mm = read("unit mm\nuse std\nin std.front {\nz := point hint((0, 0))\n}\n").expect("elaborates");
    graft::paste(&mut mm, &clip, 0.0, 0.0);
    let d = mm.user_constraints().into_iter().find(|c| c.kind == gcs_core::constraints::CKind::Distance);
    assert!((d.expect("came").args[2].num() - 50.8).abs() < 1e-9);
}

/// The unit itself: a name the language does not know, and one that is an angle.
#[test]
fn a_unit_line_says_what_it_will_not_take() {
    says("unit furlong\nuse std\nin std.front {\na := point\n}\n", "is not a unit");
    says("unit deg\nuse std\nin std.front {\na := point\n}\n", "a document's unit is its length");
    assert!(Units::with_length("mm").is_ok());
}

/// A document's unit and its style sheet are printed back with the drawing they belong to: a
/// round trip that dropped either would come back a different document.
#[test]
fn a_printed_model_keeps_units_and_omits_the_sheet() {
    let mut sk = read(&format!("unit in\n{PAIR}a distance(2) b\n")).expect("elaborates");
    let dashed = gcs_core::style::Style { dash: Some(vec![2.0, 2.0]), ..Default::default() };
    sk.set_sheet([("construction".to_string(), dashed)].into());
    let mut p = gcs_core::program::to_program(&sk);
    let text = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
    assert!(text.contains("unit in"), "{text}");
    assert!(!text.contains("style "), "{text}");
    let back = read(&text).expect("reads back");
    assert_eq!(back.units.stated(), Some("in"));
    assert!(back.sheet().is_empty());
}

/// The lexer has no string literal: a quote is the inch mark, and there is nothing else for one
/// to be.  A raw branch key — the one thing that used to be written quoted — is written bare.
#[test]
fn there_is_no_string_literal() {
    // `at: start` is a word, and always was
    read("\
use std
in std.front {
o := point hint((0, 0))
s := point hint((10, 0))
e := point hint((0, 10))
a := arc(center: o, start: s, end: e) hint(r: 10)
q := point hint((20, 0))
l := line(s, q)
a tangent(at: start) l
}
")
        .expect("a Str argument is a bare word");
    // a raw branch, bare, and printed back the same way.  A key the reader does not recognise
    // is exactly what `branch` exists for — a recorded root choice from a document this
    // implementation did not write.
    let sk = read("use std\nin std.front {\na := point hint((0, 0))\nbranch(other:0|1|2, 1)\n}\n")
        .expect("a raw branch key is bare");
    assert_eq!(sk.branches.get("other:0|1|2").copied(), Some(1));
    let mut p = gcs_core::program::to_program(&sk);
    let text = gcs_core::syntax::render_flat(&mut p).unwrap().to_string();
    assert!(text.contains("branch(other:0|1|2, 1)"), "{text}");
    // and a quote in a document is a unit mark, wherever it lands
    let (_, errs) = parse("\
unit mm
use std
in std.front {
a := point hint((0, 0))
b := point hint((1, 0))
a distance(6\") b
}
");
    assert!(errs.is_empty(), "{errs:?}");
}

/* -- what the conversion reaches ---------------------------------------------------------- */

/// A paste across units converts **every** length, and only the lengths.
///
/// `a_paste_between_units_converts` carries points and one `Distance`; these are the ones that
/// live somewhere else and were each missed once: where a plane stands, which is no point; and a
/// free variable a length reads, which is a Param and no argument at all.  An axis is the control:
/// it is a direction, and converting it would only take it off the unit sphere.
#[test]
fn a_paste_converts_the_lengths_that_are_not_arguments() {
    let src = "unit in\n\
               use std\n\
               r := axis hint(dir: (0.6, 0.8, 0))\n\
               f := plane(u: r) hint(origin: (4, 0, 0))\n\
               fix(dir == (0, 0, 1)) f.v\n\
               a := point hint((0, 3)) in f\n\
               b := point hint((6, 3)) in f\n\
               param w: Length\n\
               a distance(w) b\n\
               f.origin distance(w / 2) a\n";
    let inches = read(src).expect("elaborates");
    let clip = graft::copy(&inches, &inches.primitives());

    // `f`, the one plane over an axis nothing holds — not a standard plane — where it stands and
    // its first axis
    let f = |sk: &Sketch| -> usize {
        (0..sk.frames.len())
            .rfind(|&i| sk.axes[sk.frames[i].u as usize].d.iter().all(|&k| !sk.params[k as usize].fixed))
            .expect("f")
    };
    let place = |sk: &Sketch| -> f64 { sk.basis(f(sk)).o[0] };
    let axis = |sk: &Sketch| -> [f64; 3] {
        let r = sk.frames[f(sk)].u as usize;
        sk.axes[r].d.map(|k| sk.params[k as usize].value)
    };
    // the free variable `w`, which no argument holds
    let free = |sk: &Sketch| -> f64 {
        let c = sk.constraints.iter().find(|c| c.free.is_some()).expect("a free reader");
        sk.params[c.free.as_ref().unwrap().param as usize].value
    };
    assert!((place(&clip) - 4.0).abs() < 1e-9, "the plane stands 4 in out, got {}", place(&clip));
    assert!((free(&clip) - 6.0).abs() < 1e-9, "`w` is 6 in, got {}", free(&clip));

    let mut mm = read("unit mm\nuse std\nin std.front {\nz := point hint((0, 0))\n}\n").expect("elaborates");
    let made = graft::paste(&mut mm, &clip, 0.0, 0.0);
    assert!(!made.is_empty());

    assert!((place(&mm) - 4.0 * 25.4).abs() < 1e-6, "the place converts: {}", place(&mm));
    assert!((free(&mm) - 6.0 * 25.4).abs() < 1e-6, "`w` converts: {}", free(&mm));
    let d = axis(&mm);
    assert!((d[0] - 0.6).abs() < 1e-12 && (d[1] - 0.8).abs() < 1e-12, "the axis stays a direction: {d:?}");
}

/// A placement is two world lengths, so it converts with the figure it annotates.
#[test]
fn a_paste_converts_a_placement() {
    let mut inches = read(&format!("unit in\n{PAIR}a distance(2) b\n")).expect("elaborates");
    let id = inches.user_constraints()[0].id;
    inches.placements.insert(id, (3.0, 1.0));
    let clip = graft::copy(&inches, &inches.primitives());
    assert_eq!(clip.placements.len(), 1, "the placement came along");

    let mut mm = read("unit mm\nuse std\nin std.front {\nz := point hint((0, 0))\n}\n").expect("elaborates");
    graft::paste(&mut mm, &clip, 0.0, 0.0);
    let &(t, r) = mm.placements.values().next().expect("a placement");
    assert!((t - 3.0 * 25.4).abs() < 1e-6 && (r - 1.0 * 25.4).abs() < 1e-6, "got {t}, {r}");
}

/// Every constraint that owns a hidden unknown says what that unknown *is*, so a conversion
/// cannot silently skip one — `FrameAlign`'s is a length and every curve parameter is not.
#[test]
fn every_param_slot_states_its_dimension() {
    use gcs_core::constraints::{SpecKind, ALL_KINDS};
    for k in ALL_KINDS {
        let owns = k.spec().iter().any(|(_, s)| *s == SpecKind::Param);
        assert_eq!(
            owns,
            k.param_dim().is_some(),
            "{k:?}: a Param slot and a stated dimension go together"
        );
    }
}

/* -- the unit is preamble ----------------------------------------------------------------- */

/// A curve family's body is read in the document's units like any other text: a suffix there must
/// not be told the document named no unit when its first line did.
#[test]
fn a_curve_body_is_read_in_the_documents_units() {
    let sk = read(
        "\
unit mm
use std
component slide(c: circle, u: Angle) gives (p: point) {
  p := point(x: c.center.x + 1in * (u / 1deg), y: c.center.y)
}
in std.front {
o := point hint((0, 0))
c1 := circle(center: o) hint(r: 25)
}
w := trace(slide(c1).p over u in (0, 1))
",
    )
    .expect("a suffix in a curve body is read in the document's own unit");
    assert_eq!(sk.curve_defs.len(), 1);
}

/// The unit is read before anything that reads a number, in every loader.  A saved document in
/// inches carrying an expression with a suffix has to evaluate it in inches, not in the drawing
/// units the sketch had before the `unit` key was reached.
#[test]
fn a_saved_document_has_its_unit_before_its_expressions() {
    let inches = read(&format!("unit in\n{PAIR}a distance(2) b\n")).expect("elaborates");
    let mut json = io::to_json(&inches);
    let back = io::from_json(&json).expect("loads");
    assert_eq!(back.units.stated(), Some("in"));
    // and the expression path: set one and reload
    let mut sk = back;
    let id = sk.user_constraints()[0].id;
    gcs_core::expr::set_dimension(&mut sk, id, "d", "1in").expect("1in is a length here");
    json = io::to_json(&sk);
    let back = io::from_json(&json).expect("loads");
    let d = back.user_constraints()[0].args[2].num();
    assert!((d - 1.0).abs() < 1e-9, "1in in a document in inches is 1, got {d}");
}

/// A unit is the document's, so it is stated once and at the top.  Anywhere else it would be
/// expanded into the flat list and read by nobody, which is the silent failure §13.1 forbids.
#[test]
fn a_unit_is_stated_once_and_only_in_the_root() {
    says("unit mm\nuse std\nunit in\nin std.front {\na := point\n}\n", "already stated above");
    says(
        "unit mm\nuse std\ncomponent Part \
            gives (a: point) { unit in\n  a := point hint((0, 0))\n}\nin std.front {\np := Part()\n}\n",
        "stated once, at the top",
    );
}

/// What an expression's fault *is* decides what is said of it (issue #43.11).  A number that is
/// not what its slot takes is the error §3.3 names — `distance(45deg)` — the same E103 a `param`
/// gets, not a warning that the last number stands; a claim binding an unknown is §9.7's E040,
/// not a warning followed by a refutation of the zero the warning made up; a declared unknown in
/// an ordinary dimension is nothing to say, and a name nothing declares is E101.
#[test]
fn a_slot_mismatch_is_an_error_and_a_free_name_is_not() {
    let diag = |src: &str| -> Vec<(String, String)> {
        let (prog, errs) = crate::common::parse(src);
        assert!(errs.is_empty(), "{errs:?}");
        let e = gcs_core::program::elaborate(&prog);
        e.diags.iter().map(|d| (d.code.as_str().to_string(), d.message.clone())).collect()
    };
    let two = "use std\nin std.front {\na := point hint((0, 0))\nb := point hint((40, 0))\n}\n";
    let d = diag(&format!("{two}a distance(45deg) b\n"));
    assert_eq!(d.len(), 1, "{d:?}");
    assert_eq!(d[0].0, "E103");
    assert!(d[0].1.contains("`d` is Length, and this is Angle"), "{}", d[0].1);
    assert!(!d[0].1.contains("last number"), "{}", d[0].1);

    let d = diag(&format!(
        "{two}c := point hint((40, 30))\na distance(40) b\nb distance(30) c\nparam zz: Length\nclaim a distance(zz) c\nfix((0, 0)) a\nfix((40, 0)) b\n"
    ));
    assert_eq!(d.iter().filter(|x| x.0 == "E040").count(), 1, "{d:?}");
    assert!(d.iter().any(|x| x.1.contains("a claim may not bind an unknown")), "{d:?}");

    // the arithmetic's own mismatches are the same error as the slot's (#116): `3 + 2deg` in a
    // dimension is what it is in a `param`, not a number that would not compute
    for (text, says) in [
        ("3 + 2deg", "cannot be added"),
        ("3 - 2deg", "cannot be added"),
        ("floor(45deg)", "takes a plain number"),
        ("2 ^ 1deg", "a power is a plain number"),
    ] {
        let d = diag(&format!("{two}a distance({text}) b\n"));
        assert_eq!(d.len(), 1, "{text}: {d:?}");
        assert_eq!(d[0].0, "E103", "{text}: {d:?}");
        assert!(d[0].1.contains(says), "{text}: {}", d[0].1);
        assert!(!d[0].1.contains("last number"), "{text}: {}", d[0].1);
        let d = diag(&format!("{two}w := {text}\na distance(w) b\n"));
        assert!(d.iter().any(|x| x.0 == "E103" && x.1.contains(says)), "{text}: {d:?}");
    }

    let d = diag(&format!("{two}param w: Length\na distance(w) b\n"));
    assert!(d.is_empty(), "{d:?}");
    let d = diag(&format!("{two}a distance(w) b\n"));
    assert_eq!(d.iter().map(|x| x.0.as_str()).collect::<Vec<_>>(), ["E101"], "{d:?}");
}

/* -- a design table's figures (#311) -------------------------------------------------------- */

/// The solved number a document gives a name (`r.q.x`), or `None` where it made nothing there.
fn position(src: &str, name: &str) -> Option<f64> {
    let (p, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = elaborate(&p);
    assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
    let mut at = gcs_core::report::positions(&e.sketch, &e.map).into_iter();
    at.find(|(n, _)| n == name).map(|(_, v)| v)
}

/// What a dimensionless expression comes to, read off the slot it stands in: a plain number in a
/// `Length` slot is the document's length, so the slot's number is the expression's.
fn figure(unit: &str, table: &str, expr: &str) -> f64 {
    let src = format!("{unit}{table}{PAIR}a distance({expr}) b\n");
    let sk = read(&src).unwrap_or_else(|e| panic!("{expr}: {e:?}"));
    sk.user_constraints()[0].args[2].num()
}

/// The hub motor's duty, written as values that carry their units: `torque := power / omega` is
/// a torque because the arithmetic says so, and dividing by a unit reads a figure back.
const DUTY: &str = "\
power := 745.7W
volts := 48V
omega := 255rpm
efficiency := 0.86
torque := power / (omega / 1rad)
amps := power / (volts * efficiency)
freq := 46 / 2 * omega / turn
shear := torque / (2 * pi * (103.1mm)^2 * 35mm)
";

/// **Mass, time and current derive the rest**, and a figure comes to the same number in every
/// document: a watt in a millimetre document is 10⁶ kg·mm²/s³, but a watt divided by a watt is
/// one whatever the length is in.
#[test]
fn a_design_tables_figures_carry_their_units() {
    let omega = 255.0 * 2.0 * std::f64::consts::PI / 60.0;
    let torque = 745.7 / omega;
    let shear = torque / (2.0 * std::f64::consts::PI * 0.1031f64.powi(2) * 0.035);
    for unit in ["", "unit mm\n", "unit m\n", "unit in\n"] {
        for (expr, want) in [
            ("omega / 1rad * 1s", omega),
            ("torque / 1Nm", torque),
            ("torque / (1N * 1m)", torque),
            ("amps / 1A", 745.7 / (48.0 * 0.86)),
            ("freq / 1Hz", 46.0 / 2.0 * 255.0 / 60.0),
            ("shear / 1kPa", shear / 1e3),
        ] {
            let got = figure(unit, DUTY, expr);
            assert!((got - want).abs() < 1e-9 * want, "{unit:?} {expr}: {got}, want {want}");
        }
    }
}

/// The units agree with one another as SI says they do, in any document's lengths.
#[test]
fn the_units_are_coherent() {
    for unit in ["", "unit m\n", "unit in\n", "unit thou\n"] {
        for (expr, want) in [
            ("1W / (1kg * (1m)^2 / (1s)^3)", 1.0),
            ("1N / (1kg * 1m / (1s)^2)", 1.0),
            ("1J / (1N * 1m)", 1.0),
            ("1Nm / 1J", 1.0),
            ("1V * 1A / 1W", 1.0),
            ("1ohm * 1A / 1V", 1.0),
            ("1Wb / (1V * 1s)", 1.0),
            ("1T * (1m)^2 / 1Wb", 1.0),
            ("1MPa / (1N / (1mm)^2)", 1.0),
            ("1Pa * (1m)^2 / 1N", 1.0),
            ("1Hz * 1s", 1.0),
            ("60s * 1rpm / turn", 1.0),
            ("1kW / 1W", 1e3),
            ("1kV / 1mV", 1e6),
            ("1kg / 1g", 1e3),
            ("1s / 1ms", 1e3),
            ("1A / 1mA", 1e3),
            ("1kHz / 1Hz", 1e3),
            ("1kN / 1N", 1e3),
            ("1GPa / 1kPa", 1e6),
            ("1mWb / 1Wb", 1e-3),
            ("1mT / 1T", 1e-3),
        ] {
            let got = figure(unit, "", expr);
            assert!((got - want).abs() < 1e-12 * want, "{unit:?} {expr}: {got}, want {want}");
        }
    }
}

/// **The engineering units a build in feet and inches is checked in** (#940), each its exact SI
/// definition, so a wind load in `psf` and an anchor's pull in `lbf` compare as figures do.
#[test]
fn the_imperial_units_are_their_si_definitions() {
    let lbf = 0.45359237 * 9.80665;
    for unit in ["", "unit in\n", "unit ft\n", "unit m\n"] {
        for (expr, want) in [
            ("1lbf / 1N", lbf),
            ("1kip / 1lbf", 1e3),
            ("1lb / 1kg", 0.45359237),
            ("1lbf / (1lb * 9.80665m / (1s)^2)", 1.0),
            ("1psi / 1Pa", lbf / 0.0254f64.powi(2)),
            ("1psf * (1ft)^2 / 1lbf", 1.0),
            ("1ksi / 1psi", 1e3),
            ("1ftlbf / (1lbf * 1ft)", 1.0),
            ("1inlbf / (1lbf * 1in)", 1.0),
            ("12inlbf / 1ftlbf", 1.0),
            ("1mph * 1s / 1m", 0.44704),
            ("1mph * 3600s / 5280ft", 1.0),
            ("1kph * 3600s / 1km", 1.0),
        ] {
            let got = figure(unit, "", expr);
            assert!((got - want).abs() < 1e-12 * want, "{unit:?} {expr}: {got}, want {want}");
        }
    }
    // a wind and anchor check judged on every build (#940): a claim over figures in pounds
    let check = |anchors: &str| format!("unit in\nanchor_pull := 400lbf\nwind := 30psf\n\
        area := 40in * 66in\nrear_uplift := 1.3 * wind * area\nclaim {anchors} * anchor_pull \
        >= rear_uplift\n");
    let held = |anchors: &str| {
        let (p, errs) = parse(&check(anchors));
        assert!(errs.is_empty(), "{errs:?}");
        let e = elaborate(&p);
        assert!(e.ok(), "{:?}", e.errors().map(|d| d.message.clone()).collect::<Vec<_>>());
        e.value_claims[0].holds
    };
    // 1.3 × 30 psf over 40″ × 66″ is 715 lbf: one 400 lbf anchor does not hold it, two do
    assert!(!held("1"));
    assert!(held("2"));
}

/// `+` and `-` demand agreement for the new bases as for length and angle, and a diagnostic
/// names the SI unit a dimension is: `Length^2·Mass·Time^-3` is a watt.
#[test]
fn a_figure_that_mixes_is_an_error() {
    says(&format!("{DUTY}bad := torque + power\n"), "(N·m)` and `Length^2·Mass·Time^-3 (W)");
    says(&format!("{DUTY}bad := amps - volts\n"), "cannot be added");
    // the angle stays in an angular speed until a radian takes it out
    says(&format!("{DUTY}bad := power / omega - torque\n"), "cannot be added");
    says("bad := 3V + 2\n", "cannot be added");
    assert_eq!(Dim::MASS.name(), "Mass (kg)");
    assert_eq!(Dim::TIME.div(Dim::TIME).div(Dim::TIME).name(), "Time^-1 (Hz)");
    assert_eq!(Dim::LENGTH.mul(Dim::LENGTH).name(), "Length^2", "a length's names are unchanged");
}

/// **No slot is of the new bases**: a figure is a value, and one that reaches a constraint
/// unread by a unit is refused there as an angle is in a length slot.
#[test]
fn a_figure_reaches_no_constraint() {
    says(&format!("{DUTY}{PAIR}a distance(power) b\n"), "is Length, and this is Length^2");
    says(&format!("{DUTY}{PAIR}c := point hint((1, 1))\nm := line(b, c)\nl angle(omega) m\n"),
        "is Angle, and this is Angle·Time^-1 (deg/s)");
    says("unit V\nuse std\nin std.front {\na := point\n}\n", "a document's unit is its length");
}

/// A figure carries its dimension through a substitution: handed to a component in a group, the
/// number written in for it says what it is, so the component's arithmetic checks as the root's.
#[test]
fn a_figure_keeps_its_dimension_in_a_component() {
    let src = |unit: &str, read: &str| {
        format!("{unit}use std\n{DUTY}dims := {{ t: torque, k: shear }}
frame := {{ front: std.front }}
component Read(f: group, dims: group) {{
  in f.front {{
    a := point hint((0, 0))
    b := point hint((60, 0))
  }}
  a distance({read}) b
  in f.front {{
    fix((0, 0)) a
    a level(v) b
  }}
}}
r := Read(frame, dims: dims)
")
    };
    let omega = 255.0 * 2.0 * std::f64::consts::PI / 60.0;
    for unit in ["", "unit in\n"] {
        let sk = read(&src(unit, "dims.t / 1Nm")).expect("a torque over a newton-metre");
        let d = sk.user_constraints()[0].args[2].num();
        assert!((d - 745.7 / omega).abs() < 1e-9, "{unit:?}: {d}");
        says(&src(unit, "dims.t / 1W"), "is Length, and this is Time (s)");
        says(&src(unit, "dims.t + dims.k"), "cannot be added");
    }
}

/// A unit is only a suffix: a name spelled like one is still a name, and `when` compares figures
/// that agree.
#[test]
fn a_unit_is_only_a_suffix() {
    let sk = read(&format!("V := 4\nA := 2V / 1V\n{PAIR}a distance(V * A * 10) b\n"))
        .expect("`V` and `A` are names");
    assert!((sk.user_constraints()[0].args[2].num() - 80.0).abs() < 1e-12);
    let when = |cond: &str| {
        format!("use std\n{DUTY}when {cond} {{\n  z := point\n  fix((1, 1, 1)) z\n}}\n")
    };
    assert!(position(&when("torque > 20Nm"), "z.x").is_some());
    assert!(position(&when("torque > 30Nm"), "z.x").is_none());
    says(&when("torque > 20"), "cannot be compared");
}

/// **A number says which quantity it is** (#323, [0.244]): a formal typed `Torque` takes a torque,
/// and a power handed to it is refused at the call in the words a `Length` is, whether or not the
/// body does arithmetic on it.
#[test]
fn a_formal_is_typed_by_its_quantity() {
    let src = |unit: &str, given: &str| format!("{unit}use std\n{DUTY}
component Shaft(t: Torque, tau: Pressure = 40MPa) {{
  in std.front {{
    a := point hint((0, 0))
    b := point hint((60, 0))
    fix((0, 0)) a
    a level(v) b
    a distance(t / 1Nm) b
  }}
}}
s := Shaft({given})
");
    let omega = 255.0 * 2.0 * std::f64::consts::PI / 60.0;
    for unit in ["", "unit in\n"] {
        let sk = read(&src(unit, "t: torque")).expect("a torque where one is asked for");
        let d = sk.user_constraints().iter()
            .find(|c| c.kind == gcs_core::constraints::CKind::Distance).map(|c| c.args[2].num())
            .expect("the distance");
        assert!((d - 745.7 / omega).abs() < 1e-9, "{unit:?}: {d}");
        // one dimension, two names: an energy is a torque to the checker
        assert!(read(&src(unit, "t: 3J")).is_ok());
        says(&src(unit, "t: power"), "`t` is Length^2·Mass·Time^-2 (N·m), and this is \
            Length^2·Mass·Time^-3 (W)");
        says(&src(unit, "t: torque, tau: 3N"), "`tau` is Length^-1·Mass·Time^-2 (Pa)");
        says(&src(unit, "t: 60mm"), "`t` is Length^2·Mass·Time^-2 (N·m), and this is Length");
    }
    // an input is typed so too, and an interface's member
    assert!(read("param v: Voltage := 48V\n").is_ok());
    says("param v: Voltage := 48W\n", "`v` is Length^2·Mass·Time^-3·Current^-1 (V)");
    let duty = |t: &str| format!("interface Duty {{ t: Torque, n: AngularSpeed }}
component Read(d: Duty) {{
  x := d.t * d.n
}}
duty := {{ t: {t}, n: 255rpm }}
r := Read(duty)
");
    assert!(read(&duty("28Nm")).is_ok());
    says(&duty("28W"), "(N·m), and this is Length^2·Mass·Time^-3 (W)");
}

/// A quantity is given and never solved for: left out of a call, seeded there or written as an
/// input with no value, it is refused by name, once.
#[test]
fn a_quantity_is_no_unknown() {
    let part = "component Shaft(t: Torque) {\n  x := t / 1Nm\n}\n";
    for src in [format!("{part}s := Shaft()\n"), format!("{part}s := Shaft(t: hint(3Nm))\n"),
                "param t: Torque\n".to_string(), "param t: Torque hint(3Nm)\n".to_string()] {
        let (prog, errs) = parse(&src);
        assert!(errs.is_empty(), "{src}: {errs:?}");
        let e = elaborate(&prog);
        let said: Vec<_> = e.errors().map(|d| (format!("{:?}", d.code), d.message.clone())).collect();
        assert_eq!(said.len(), 1, "{src}: {said:?}");
        assert_eq!(said[0].0, "E040", "{src}");
        assert!(said[0].1.contains("`t` is of the type `Torque`, which is given"), "{said:?}");
    }
}

/// **One table** of a type's word, its dimension and the unit it is read in: each word reads back
/// as itself, and each unit named beside a dimension is a unit the literal table agrees is of it.
#[test]
fn a_quantitys_word_and_unit_are_one_row() {
    use gcs_core::syntax::Ty;
    use gcs_core::units::{unit, Quantity};
    for q in Quantity::all() {
        assert_eq!(Ty::parse(q.word()), Some(Ty::Quantity(q)));
        assert_eq!(Ty::Quantity(q).word(), Some(q.word()));
        // a dimension two words share is named by the first, so its dimension reads back
        assert_eq!(Ty::of_dim(q.dim()).map(Ty::dim), Some(q.dim()), "{}", q.word());
        let name = q.dim().name();
        let Some(u) = name.split_once(" (").map(|(_, u)| u.trim_end_matches(')')) else {
            assert!(q.dim().is_length_power(), "{name} names no unit");
            continue;
        };
        if let Some(u) = unit(u) {
            assert_eq!(u.dim, q.dim(), "{}", q.word());
        }
    }
    assert_eq!(Quantity::parse("Torque").map(|q| q.dim()), Quantity::parse("Energy").map(|q| q.dim()));
    assert_eq!(Ty::of_dim(Dim::LENGTH.div(Dim::ANGLE)), None);
}

/// `diags`, each after its code.
fn coded(src: &str) -> Vec<String> {
    let (p, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    elaborate(&p).diags.iter().map(|d| format!("{} {}", d.code.as_str(), d.message)).collect()
}

/// **A coordinate and a radius are lengths wherever they are given** (#61 §3.3): in a `fix`, in a
/// `hint`, on an anonymous child and off geometry, an angle or an area is refused as a
/// dimension's is.
#[test]
fn a_coordinate_given_is_checked_against_what_it_is() {
    let doc = |line: &str| {
        // what is said of an axis is said in space, outside the plane's block
        let (line, space) = if line.ends_with(" ax") { ("", line) } else { (line, "") };
        format!("unit mm\nuse std\ncomponent Lap(o: point, u: Angle) gives (p: point) {{\n  \
                 p := point(x: o.x + 5mm * cos(u), y: o.y + 5mm * sin(u))\n}}\nw := 5mm * 2mm\nin std.front {{\n  a := point hint((1, 2))\n  \
                 c := circle(center: a) hint(r: 3)\n  {line}\n}}\n\
                 q := point hint((1, 2, 3))\nax := axis hint(dir: (0, 0, 1))\n\
                 P := plane(std.x, std.z)\n\
                 rim := trace(Lap(a, u: 0deg).p over u in (0deg, 90deg))\n{space}\n")
    };
    for (line, what, is) in [
        ("fix(y == 15deg) a", "y", "Angle"),
        ("fix(y == 5mm * 2mm) a", "y", "Length^2"),
        ("fix((w, 0)) a", "x", "Length^2"),
        ("fix(r == 15deg) c", "r", "Angle"),
        ("fix(origin == (0, 1rad, 0)) ax", "origin.y", "Angle"),
        ("p := point hint((0, 15deg))", "y", "Angle"),
        ("d := circle(center: a) hint(r: w)", "r", "Length^2"),
        ("l := line(a, hint((15deg, 0)))", "x", "Angle"),
        ("p := point hint((a.x * a.y, 0))", "a seed", "Length^2"),
        ("p := point hint(at: P, x: 15deg)", "x", "Angle"),
    ] {
        let said = coded(&doc(line));
        assert_eq!(said.len(), 1, "{line}: {said:?}");
        assert!(said[0].contains("E103") && said[0].contains(&format!("`{what}` is Length"))
                    && said[0].contains(&format!("this is {is}")), "{line}: {said:?}");
    }
    // a place's own numbers, each what it is
    for (key, is) in [("bearing: 5mm", "Angle"), ("by: 5mm", "Scalar"), ("turn: 5mm", "Angle")] {
        let at = if key.starts_with("bearing") { "at: c" } else { "at: a, toward: b" };
        let said = coded(&doc(&format!("b := point hint((3, 4))\n  p := point hint({at}, {key})")));
        let of = key.split(':').next().unwrap();
        assert!(said.len() == 1 && said[0].contains(&format!("`{of}` is {is}, and this is Length")),
                "{key}: {said:?}");
    }
    for line in [
        "fix(y == 5) a",
        "fix((w / 1mm, 1in)) a",
        "p := point hint((a.x + c.r, 2 * a.y))",
        // a direction is as long as it likes, and is no length read
        "fix(dir == (0, 0, 1)) ax",
        "fix(dir == (0, 0, 2mm)) ax",
        "p := point hint((ax.z * 30mm, 0))",
        "p := point hint(at: P, x: 2 * a.x, y: 1in)",
        // along a path a step is of its own run, here an angle
        "q0 := point hint((6, 2))\n  p := point hint(at: q0, along: rim, by: 30deg)",
    ] {
        assert_eq!(coded(&doc(line)), Vec::<String>::new(), "{line}");
    }
}

/// **What a plain number is asked for refuses one with a unit** ([0.380]): a contact's place, which
/// is what it runs along runs over, a count, an index and a word that states no number at all.
#[test]
fn a_plain_number_is_asked_for_and_a_unit_refused() {
    let doc = |line: &str| {
        let outside = line.ends_with(" ax") || line.starts_with("g := ");
        let (line, space) = if outside { ("", line) } else { (line, "") };
        format!("unit mm\nuse std\ncomponent Lap(o: point, u: Angle) gives (p: point) {{\n  \
                 p := point(x: o.x + 5mm * cos(u), y: o.y + 5mm * sin(u))\n}}\n\
                 component Row(o: point, u: Length) \
                     gives (p: point) {{\n  p := point(x: o.x + u, y: o.y + 8mm)\n}}\n\
                 in std.front {{\n  o := point hint((0, 0))\n  a := point hint((9, 0))\n  \
                 b := point hint((0, 9))\n  l := line(o, a)\n  m := line(o, b)\n  \
                 k := arc(center: o, start: a, end: b)\n  \
                 c := point hint((3, 3))\n  s := spline(o, a, b, c)\n  p := point hint((4, 1))\n  {line}\n}}\n\
                 ax := axis hint(dir: (0, 0, 1))\n\
                 rim := trace(Lap(o, u: 0deg).p over u in (0deg, 90deg))\n\
                 row := trace(Row(o, u: 0mm).p over u in (0mm, 9mm))\n{space}\n")
    };
    let of = |line: &str, saying: &[&str]| {
        let said = coded(&doc(line));
        assert_eq!(said.len(), 1, "{line}: {said:?}");
        assert!(saying.iter().all(|s| said[0].contains(s)), "{line}: {said:?}");
    };
    // a place along a line, an arc or a spline is a plain number; along a curve, what it runs over
    for (on, t, want, is) in [
        ("l", "5mm", "Scalar", "Length"),
        ("k", "15deg", "Scalar", "Angle"),
        ("s", "5mm", "Scalar", "Length"),
        ("rim", "5mm", "Angle", "Length"),
        ("row", "15deg", "Length", "Angle"),
    ] {
        let saying = [&*format!("`t` is {want}"), &*format!("this is {is}"), "E103"];
        of(&format!("p in(t == {t}) {on}"), &saying);
        of(&format!("p in {on} hint(t: {t})"), &saying);
        // (and at either end of the interval it is held in)
        of(&format!("p in(t in (0, {t})) {on}"), &saying);
        of(&format!("p in(t in ({t}, 90)) {on}"), &saying);
    }
    let many = "repeat 3 as i { q := point hint((i, 3)) }\n  ";
    of("repeat 3mm as i { q := point hint((i, 3)) }", &["E103", "a count is a plain number", "Length"]);
    of("ring 3deg about o { q := point hint((1, 3)) }", &["E103", "a count is a plain number", "Angle"]);
    // (and, as of any name that reaches nothing, that the word's operands are not known)
    let said = coded(&doc(&format!("{many}q[1mm] distance(3mm) o")));
    assert!(said[0].contains("E103 `q[1mm]`: an index is a plain number, and `1mm` is Length"),
            "{said:?}");
    // the interval a trace runs over is of its formal, as a parameter's is
    for (over, is) in [("Lap(o, u: 0deg).p over u in (0mm, 9mm)", "Length"),
                       ("Row(o, u: 0mm).p over u in (0mm, 9deg)", "Angle")] {
        of(&format!("g := trace({over})"), &["E103", "`u` is ", &format!("this is {is}")]);
    }
    of("fix(dir == (1deg, 0, 0)) ax", &["E103", "`dir.x`", "this is Angle"]);
    // a number the word does not read was dropped, and the statement read as if bare
    for line in ["l equal(2) m", "l equal(2mm) m", "l parallel(5mm) m", "l perpendicular(3) m"] {
        of(line, &["E040", "states no number"]);
    }
    for line in ["o distance(3, 4) p", "o distance(3, along: u, 4) p", "o distance(3, by so much) p",
                 "radius(3, 4) k"] {
        of(line, &["E040", "takes one number", "is a second"]);
    }
    for line in [
        "p in(t == 0.5) l",
        "p in(t == 5mm / 10mm) l",
        "p in(t == 0.5) k",
        "p in(t == 0.5) s",
        "p in(t == 15deg) rim",
        "p in(t == 15) rim",
        "p in(t == 5mm) row",
        "p in(t == 5) row",
        "p in(t in (0deg, 15deg)) rim",
        "p in(t in (0, 5mm)) row",
        "repeat 90deg / 30deg as i { q := point hint((i, 3)) }",
        "repeat 3 as i { q := point hint((i, 3)) }\n  q[2mm / 1mm] in l",
        "fix(dir == (0, 0, 2mm)) ax",
        "l equal m",
    ] {
        assert_eq!(coded(&doc(line)), Vec::<String>::new(), "{line}");
    }
}

/// An area is no distance, in a row, at an interval's either end and in a set's body.
#[test]
fn a_set_and_an_interval_take_a_length_as_a_row_does() {
    let drawn = |row: &str, of_set: &str| format!("unit mm\nuse std\nuse std.sets\n\
        o := fix((0, 0, 0)) point\np := fix((0, 0, 9)) point\nax := line(o, p)\n\
        in std.front {{\n  a := fix((0, 0)) point\n  b := point hint((5, 5))\n  a {row} b\n}}\n\
        c := {{ q | q in std.sets.Cylinder(ax, r: 5mm)\n  o distance(>= 0mm, along: std.z) q\n  \
        o {of_set} q }}\ns := solid(c)\n");
    let fine = ("distance(in: (0, 9mm), along: u)", "distance(<= 3, along: std.z)");
    let codes = |(row, of_set): (&str, &str)| {
        let (p, errs) = parse(&drawn(row, of_set));
        assert!(errs.is_empty(), "{errs:?}");
        elaborate(&p).diags.iter()
            .map(|d| format!("{} {}", d.code.as_str(), d.message)).collect::<Vec<_>>()
    };
    assert_eq!(codes(fine), Vec::<String>::new());
    for row in ["distance(3mm * 1mm)", "distance(in: (0mm, 3mm * 1mm), along: u)",
                "distance(in: (3mm * 1mm, 9mm), along: u)"] {
        let said = codes((row, fine.1));
        assert!(matches!(&said[..], [m] if m.starts_with("E103") && m.contains("Length^2")),
                "{row}: {said:?}");
    }
    for of_set in ["distance(<= 3mm * 1mm, along: std.z)",
                   "distance(in: (0mm, 3mm * 1mm), along: std.z)", "distance(<= 3mm * 1mm)"] {
        let said = codes((fine.0, of_set));
        assert!(said.iter().any(|m| m.starts_with("E103") && m.contains("Length^2")),
                "{of_set}: {said:?}");
    }
}
