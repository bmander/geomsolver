//! Dimension expressions: the language, its evaluation over the document, its errors, and how
//! an expression travels through the document's I/O and rebuilds.
use gcs_core::constraints::{Arg, CKind, Constraint};
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::examples;
use gcs_core::expr::{self, eval, parse, Expr};
use gcs_core::graft;
use gcs_core::io;
use gcs_core::model::{EntRef, Sketch};
use gcs_core::report;
use gcs_core::solve::{solve, SolveOpts};
use std::collections::BTreeMap;

fn ev(text: &str) -> f64 {
    eval(&parse(text).unwrap().body, &BTreeMap::new()).unwrap().number().expect("a number")
}

/// `text` worked out in a document of length unit `unit`: its number and its dimension.
fn ev_in(text: &str, unit: &str) -> (f64, gcs_core::units::Dim) {
    let units = gcs_core::units::Units::with_length(unit).unwrap();
    let a = eval(&expr::parse_in(text, units).unwrap().body, &BTreeMap::new()).unwrap();
    (a.number().expect("a number"), a.dim)
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * (1.0 + a.abs().max(b.abs()))
}

#[test]
fn arithmetic_reads_as_on_paper() {
    assert_eq!(ev("1 + 2 * 3"), 7.0);
    assert_eq!(ev("(1 + 2) * 3"), 9.0);
    assert_eq!(ev("2 ^ 3 ^ 2"), 512.0);         // right-associative
    assert_eq!(ev("-2 ^ 2"), -4.0);             // the sign binds looser than the power
    assert_eq!(ev("2 ^ -1"), 0.5);
    assert_eq!(ev("2 ** 3"), 8.0);
    assert_eq!(ev("10 / 4"), 2.5);
    assert_eq!(ev("1e3 + .5"), 1000.5);
    assert_eq!(ev("--3"), 3.0);
    assert!(close(ev("pi"), std::f64::consts::PI));
}

/// **A power after a literal of one unit is its unit's** (#905, [0.231]): `10mm^3` is ten cubic
/// millimetres, as SI writes `10 mm³` and as a reading prints `10 mm^3`, and the cube of the
/// length is bracketed, `(10mm)^3`.  A bare number's power is the number's, a name's is what the
/// name stands for, and a power after feet and inches is no one unit's, so it is refused.
#[test]
fn a_power_after_a_unit_is_the_units() {
    use gcs_core::units::{Dim, Units};
    let volume = Dim::LENGTH.powf(3.0).unwrap();
    let area = Dim::LENGTH.powf(2.0).unwrap();
    assert_eq!(ev_in("10mm^3", "mm"), (10.0, volume));
    assert_eq!(ev_in("10mm**3", "mm"), (10.0, volume));
    assert_eq!(ev_in("10 * 1mm^3", "mm"), (10.0, volume));
    assert_eq!(ev_in("(10mm)^3", "mm"), (1000.0, volume));
    assert_eq!(ev_in("-10mm^2", "mm"), (-10.0, area));
    assert_eq!(ev_in("2^3", "mm"), (8.0, Dim::SCALAR));
    assert_eq!(ev_in("4mm^-1", "mm"), (4.0, Dim::LENGTH.powf(-1.0).unwrap()));
    assert_eq!(ev_in("10mm^(1 + 2)", "mm"), (10.0, volume));
    // the unit converts to the document's, raised to the power, and the number stays as written;
    // feet and inches bracketed are the length's power
    for (text, unit, want, dim) in [
        ("42cm^3", "mm", 42000.0, volume),
        ("42cm^3", "m", 42e-6, volume),
        ("3 1/2in^2", "mm", 3.5 * 25.4 * 25.4, area),
        ("6\"^2", "in", 6.0, area),
        ("2ft^2", "in", 288.0, area),
        ("(1' 6\")^2", "in", 324.0, area),
        ("7850kg / 1m^3", "mm", 7850e-9, Dim::DENSITY),
    ] {
        let (v, d) = ev_in(text, unit);
        assert!(close(v, want) && d == dim, "{text} in {unit}: {v}");
    }
    // a name is what it stands for, so a power after one is the whole value's
    let mut env = BTreeMap::new();
    env.insert("w".to_string(), eval(&parse("10mm").unwrap().body, &BTreeMap::new()).unwrap());
    let a = eval(&parse("w^3").unwrap().body, &env).unwrap();
    assert_eq!((a.number(), a.dim), (Some(1000.0), volume));
    // feet and inches are two units, and a power of the pair is no one unit's
    let e = parse("1' 6\"^2").unwrap_err();
    assert!(e.contains("feet and inches") && e.contains("(1' 6\")^2"), "{e}");
    // a reading prints a volume as its number of the unit cubed, and that text reads back
    let printed = volume.reading(42000.0, Units::with_length("mm").unwrap(), 6);
    assert_eq!(printed, "42000 mm^3");
    assert_eq!(ev_in(&printed.replace(' ', ""), "mm"), (42000.0, volume));
}

#[test]
fn functions_work_in_degrees() {
    assert!(close(ev("sin(30)"), 0.5));
    assert!(close(ev("cos(60)"), 0.5));
    assert!(close(ev("tan(45)"), 1.0));
    assert!(close(ev("asin(0.5)"), 30.0));
    assert!(close(ev("atan2(1, 1)"), 45.0));
    assert!(close(ev("sqrt(16) + abs(-2) + hypot(3, 4)"), 11.0));
    assert!(close(ev("min(3, 1, 2) + max(3, 1, 2)"), 4.0));
    assert!(close(ev("floor(2.7) + ceil(2.2) + round(2.5)"), 8.0));
    assert!(close(ev("ln(exp(2))"), 2.0));
    assert!(close(ev("log(1000)"), 3.0));
}

#[test]
fn syntax_errors_say_where() {
    assert!(parse("1 +").unwrap_err().contains("end"));
    assert!(parse("(1 + 2").unwrap_err().contains("expected `)`"));
    assert!(parse("1 2").unwrap_err().contains("unexpected"));
    assert!(parse("1 $ 2").unwrap_err().contains("`$`"));
    assert!(parse("foo(1)").unwrap_err().contains("unknown function"));
    assert!(parse("sin(1, 2)").unwrap_err().contains("takes 1"));
    assert!(parse("min(1)").unwrap_err().contains("at least 2"));
    // an expression defines nothing: a name is defined in the source, `w := 1`, or declared
    // an input, `param w: Length`, and a dimension's number only reads it
    assert!(parse("w := 1").is_err());
    let deep = "(".repeat(200) + "1" + &")".repeat(200);
    assert!(parse(&deep).unwrap_err().contains("deeply"));
    assert!(parse(&"1+".repeat(600)).unwrap_err().contains("longer"));
}

#[test]
fn names_and_dependencies() {
    let p = parse("w * 2 + sin(a) - pi").unwrap();
    let deps: Vec<String> = p.body.deps().into_iter().collect();
    assert_eq!(deps, vec!["a".to_string(), "w".to_string()]);   // pi is not a dependency
    assert_eq!(expr::literal(" -2.5 "), Some(-2.5));
    assert_eq!(expr::literal("1e3"), Some(1000.0));
    assert_eq!(expr::literal("inf"), None);
    assert_eq!(expr::literal("w"), None);
}

/// Three free segments with one dimension each.
fn three(exprs: [&str; 3]) -> (Sketch, [u32; 3]) {
    let mut sk = Sketch::new();
    let mut ids = [0u32; 3];
    for (i, text) in exprs.iter().enumerate() {
        let a = sk.point(10.0 * i as f64, 0.0, false, "a");
        let b = sk.point(10.0 * i as f64 + 5.0, 0.0, false, "b");
        let c = Constraint::new(
            CKind::Distance,
            vec![
                Arg::Ent(EntRef::point(a)),
                Arg::Ent(EntRef::point(b)),
                Arg::Expr(Expr::new(*text, 0.0)),
            ],
        );
        ids[i] = sk.add(c);
    }
    (sk, ids)
}

fn value(sk: &Sketch, id: u32) -> f64 {
    sk.constraint(id).unwrap().args[2].num()
}

#[test]
fn evaluated_in_document_order() {
    let (mut sk, ids) = three(["sin(30) * 4", "2 * 3", "8 / 2"]);
    let items = expr::evaluate(&mut sk);
    assert!(items.iter().all(|it| it.error.is_none()), "{items:?}");
    let order: Vec<u32> = items.iter().map(|it| it.id).collect();
    assert_eq!(order, ids.to_vec());
    assert!(close(value(&sk, ids[0]), 2.0));
    assert_eq!(value(&sk, ids[1]), 6.0);
    assert_eq!(value(&sk, ids[2]), 4.0);
    assert!(items.iter().all(|it| it.deps.is_empty() && it.free.is_empty()));
    // and the solver sees the numbers
    assert!(solve(&mut sk, SolveOpts::default()).success);
    assert!(close(sk.line_length_of(ids[1]), 6.0));
}

trait Len {
    fn line_length_of(&self, id: u32) -> f64;
}
impl Len for Sketch {
    fn line_length_of(&self, id: u32) -> f64 {
        let c = self.constraint(id).unwrap();
        let (ax, ay) = self.point_xy(c.args[0].ent().i());
        let (bx, by) = self.point_xy(c.args[1].ent().i());
        (ax - bx).hypot(ay - by)
    }
}

#[test]
fn a_constant_added_as_text_is_evaluated_on_add() {
    // `Sketch::add` evaluates when the new constraint carries an expression
    let (sk, ids) = three(["2 * 2", "8 / 4", "1"]);
    assert_eq!(value(&sk, ids[0]), 4.0);
    assert_eq!(value(&sk, ids[1]), 2.0);
    assert_eq!(value(&sk, ids[2]), 1.0);
}

#[test]
fn angles_are_written_in_degrees() {
    let mut sk = Sketch::new();
    let l1 = sk.line_xy(0.0, 0.0, 10.0, 0.0, "l1");
    let l2 = sk.line_xy(0.0, 0.0, 10.0, 5.0, "l2");
    let ang = sk.add(Constraint::new(
        CKind::Angle,
        vec![
            Arg::Ent(EntRef::line(l1)),
            Arg::Ent(EntRef::line(l2)),
            Arg::Expr(Expr::new("15 * 2", 0.0)),
        ],
    ));
    let p = sk.point(0.0, 0.0, false, "p");
    let q = sk.point(1.0, 0.0, false, "q");
    let d = sk.add(Constraint::new(
        CKind::Distance,
        vec![Arg::Ent(EntRef::point(p)), Arg::Ent(EntRef::point(q)),
             Arg::Expr(Expr::new("cos(60) * 120", 0.0))],
    ));
    // the argument holds radians; the text is the degrees a person wrote
    assert!(close(value(&sk, ang), 30f64.to_radians()));
    assert!(close(value(&sk, d), 60.0));
    let items = expr::evaluate(&mut sk);
    assert!(close(items[0].value, 30.0));
    assert_eq!(io::dimension_text(sk.constraint(ang).unwrap()).unwrap(), "15 * 2°");
    assert_eq!(io::describe(sk.constraint(d).unwrap()), "P4 distance(cos(60) * 120 = 60) P5");
}

#[test]
fn errors_name_the_problem_and_keep_the_last_value() {
    // `q * q` is not a thing a free name can be: it can be scaled and offset and no more
    let (mut sk, ids) = three(["1", "q * q", "2 * q + 1"]);
    let items = expr::evaluate(&mut sk);
    let by_id = |id: u32| items.iter().find(|it| it.id == id).unwrap();
    assert!(by_id(ids[0]).error.is_none());
    assert!(by_id(ids[1]).error.as_ref().unwrap().message.contains("`q` is free"));
    assert!(by_id(ids[2]).error.is_none(), "an affine reading of the same name is fine");
    assert_eq!(value(&sk, ids[1]), 0.0);   // what it had
    // written affine, it is tied to the other reader
    assert_eq!(expr::set_dimension(&mut sk, ids[1], "d", "q / 2").unwrap(), None);
    // a plain number drops the expression
    assert_eq!(expr::set_dimension(&mut sk, ids[1], "d", "7").unwrap(), None);
    assert_eq!(sk.constraint(ids[1]).unwrap().args[2], Arg::Num(7.0));
}

#[test]
fn non_numbers() {
    let (mut sk, ids) = three(["sqrt(-1)", "1 / 0", "2"]);
    let items = expr::evaluate(&mut sk);
    let by_id = |id: u32| items.iter().find(|it| it.id == id).unwrap().error.clone();
    assert_eq!(by_id(ids[0]).unwrap().message, "does not evaluate to a number");
    assert_eq!(by_id(ids[1]).unwrap().message, "does not evaluate to a number");
    assert_eq!(by_id(ids[2]), None);
    assert_eq!(value(&sk, ids[0]), 0.0);
}

#[test]
fn set_dimension_rejects_what_does_not_parse_and_reports_what_cannot_compute() {
    let (mut sk, ids) = three(["1", "2", "3"]);
    assert!(expr::set_dimension(&mut sk, ids[0], "d", "1 +").is_err());
    let defines = expr::set_dimension(&mut sk, ids[0], "d", "w := 1");
    assert!(defines.is_err(), "a number defines nothing");
    assert_eq!(value(&sk, ids[0]), 1.0);
    assert!(expr::set_dimension(&mut sk, ids[0], "p", "1").unwrap_err().contains("not a dimension"));
    assert!(expr::set_dimension(&mut sk, 999, "d", "1").is_err());
    assert!(expr::set_dimension(&mut sk, ids[0], "d", "sin(w)").unwrap().unwrap()
        .contains("`w` is free"));
    assert_eq!(sk.constraint(ids[0]).unwrap().expr_text("d"), Some("sin(w)"));
    assert_eq!(value(&sk, ids[0]), 1.0);   // the old number stands until it computes
    // a bare number for an angle is degrees, like the expression would be
    let mut sk2 = Sketch::new();
    let l1 = sk2.line_xy(0.0, 0.0, 10.0, 0.0, "l1");
    let l2 = sk2.line_xy(0.0, 0.0, 10.0, 5.0, "l2");
    let ang = sk2.add(Constraint::new(
        CKind::Angle,
        vec![Arg::Ent(EntRef::line(l1)), Arg::Ent(EntRef::line(l2)), Arg::Num(0.0)],
    ));
    expr::set_dimension(&mut sk2, ang, "theta", "45").unwrap();
    assert_eq!(sk2.constraint(ang).unwrap().args[2], Arg::Num(45f64.to_radians()));
    // set_num on an expression means the number
    let mut c = sk.constraint(ids[0]).unwrap().clone();
    assert!(c.set_num("d", 9.0));
    assert_eq!(c.args[2], Arg::Num(9.0));
}

#[test]
fn documents_carry_text_and_value_and_accept_bare_strings() {
    let (sk, ids) = three(["1 + 2", "3 * 2", "5"]);
    let s = io::dumps(&sk, Some(1));
    assert!(s.contains("\"expr\": \"3 * 2\""), "{s}");
    let sk2 = io::loads(&s).unwrap();
    assert_eq!(io::dumps(&sk2, Some(1)), s);
    assert_eq!(sk2.constraint(ids[1]).unwrap().args[2], Arg::Expr(Expr::new("3 * 2", 6.0)));
    // a hand-written document: a string is an expression, evaluated on load
    let hand = r#"{"points": [{"x": 0, "y": 0}, {"x": 5, "y": 0}],
                   "constraints": [{"type": "Distance", "args": [["point", 0], ["point", 1], "2 + 2"]}]}"#;
    let sk3 = io::loads(hand).unwrap();
    assert_eq!(sk3.constraints[0].args[2].num(), 4.0);
    // a broken one loads with the value it carried
    let stale = r#"{"points": [{"x": 0, "y": 0}, {"x": 5, "y": 0}],
                    "constraints": [{"type": "Distance", "args": [["point", 0], ["point", 1],
                                     {"expr": "gone * gone", "value": 8}]}]}"#;
    let sk4 = io::loads(stale).unwrap();
    assert_eq!(sk4.constraints[0].args[2].num(), 8.0);
    // and text that is not an expression at all is refused
    let bad = r#"{"points": [{"x": 0, "y": 0}, {"x": 5, "y": 0}],
                  "constraints": [{"type": "Distance", "args": [["point", 0], ["point", 1], true]}]}"#;
    assert!(io::loads(bad).is_err());
}

#[test]
fn the_binding_record_keeps_numbers_and_adds_the_text() {
    let (mut sk, ids) = three(["1 + 2", "3 * 2", "5"]);
    expr::set_dimension(&mut sk, ids[2], "d", "5").unwrap();   // a bare number: no expression
    let j = report::constraint_json(&sk, sk.constraint(ids[1]).unwrap());
    assert_eq!(j.get("args").unwrap().arr()[2].as_f64(), 6.0);
    assert_eq!(j.get("exprs").unwrap().get("d").unwrap().as_str(), "3 * 2");
    let j = report::constraint_json(&sk, sk.constraint(ids[2]).unwrap());
    assert!(j.get("exprs").is_none());
    // a binding may also add a constraint with a text dimension
    let v = gcs_core::json::parse(
        r#"{"type": "Distance", "args": [["point", 0], ["point", 1], "3 + 1"]}"#).unwrap();
    let c = report::constraint_from_json(&sk, &v).unwrap();
    let id = sk.add(c);
    assert_eq!(value(&sk, id), 4.0);
    let bad = gcs_core::json::parse(
        r#"{"type": "Distance", "args": [["point", 0], ["point", 1], "w +"]}"#).unwrap();
    assert!(report::constraint_from_json(&sk, &bad).is_err());
    // a bare number as text is a constant, in the units a person writes — the rule a dimension
    // typed into the app at creation follows, the same as `set_dimension`'s
    let num = gcs_core::json::parse(
        r#"{"type": "Distance", "args": [["point", 0], ["point", 1], " 7 "]}"#).unwrap();
    assert_eq!(report::constraint_from_json(&sk, &num).unwrap().args[2], Arg::Num(7.0));
    let mut sk2 = Sketch::new();
    let l1 = sk2.line_xy(0.0, 0.0, 10.0, 0.0, "l1");
    let l2 = sk2.line_xy(0.0, 0.0, 10.0, 5.0, "l2");
    let ang = gcs_core::json::parse(
        r#"{"type": "Angle", "args": [["line", 0], ["line", 1], "30"]}"#).unwrap();
    let _ = (l1, l2);
    assert_eq!(report::constraint_from_json(&sk2, &ang).unwrap().args[2],
               Arg::Num(30f64.to_radians()));
    let ang = gcs_core::json::parse(
        r#"{"type": "Angle", "args": [["line", 0], ["line", 1], "15 * 2"]}"#).unwrap();
    let id = sk2.add(report::constraint_from_json(&sk2, &ang).unwrap());
    assert!((value(&sk2, id) - 30f64.to_radians()).abs() < 1e-12);
    // the report lists them in document order
    let items = report::exprs_json(&mut sk);
    let texts: Vec<&str> = items.arr().iter().map(|it| it.get("text").unwrap().as_str()).collect();
    assert_eq!(texts, vec!["1 + 2", "3 * 2", "3 + 1"]);
}

#[test]
fn describe_and_callout_text() {
    let (sk, ids) = three(["1 + 2", "3 * 2", "sin(6 * 5)"]);
    let c = |i: usize| sk.constraint(ids[i]).unwrap();
    assert_eq!(io::describe(c(0)), "P0 distance(1 + 2 = 3) P1");
    assert_eq!(io::describe(c(2)), "P4 distance(sin(6 * 5) = 0.5) P5");
    // the drawing carries the expression; what it came to is in the list, above
    assert_eq!(io::dimension_text(c(0)).unwrap(), "1 + 2");
    assert_eq!(io::dimension_text(c(2)).unwrap(), "sin(6 * 5)");
}

#[test]
fn expressions_survive_rebuilds_and_a_paste() {
    let (sk, ids) = three(["1 + 2", "3 * 2", "6 + 1"]);
    // deleting one: the others keep their texts and numbers
    let mut sk2 = graft::without(&sk, &[], &[ids[0]]);
    assert_eq!(sk2.constraints.len(), 2);
    assert_eq!(sk2.constraints[0].args[2].num(), 6.0);
    assert!(expr::evaluate(&mut sk2).iter().all(|it| it.error.is_none()));
    // a copy of everything pasted back keeps them too
    let clip = graft::copy(&sk, &sk.primitives());
    let mut doc = sk.clone();
    graft::paste(&mut doc, &clip, 100.0, 0.0);
    assert_eq!(doc.constraints.len(), 6);
    assert!(expr::evaluate(&mut doc).iter().all(|it| it.error.is_none()));
    assert_eq!(doc.constraints[4].args[2].num(), 6.0);
    // the part a drag works on is a rebuild too: its expressions come along as numbers
    let part = graft::Part::around(&sk, EntRef::point(2));
    assert_eq!(part.sketch.constraints[0].args[2].num(), 6.0);
}

/// The graphical proof of the Pythagorean theorem, as a sketch: four a×b right triangles in a
/// square of side a + b leave a square whose side is *claimed* to be `c = hypot(a, b)`.  The
/// figure satisfies the claim without being made to — the diagnosis judges it a theorem — and
/// goes on satisfying it when a leg is edited, which is what makes it a proof and not a
/// coincidence.
#[test]
fn pythagoras_drawn_with_expressions_holds_and_stays_true_when_a_leg_is_edited() {
    let hypotenuses = |sk: &Sketch| -> Vec<f64> {
        let n = sk.lines.len();
        (n - 4..n).map(|i| sk.line_length(i)).collect()
    };
    let check = |a: f64, b: f64| {
        let mut sk = examples::pythagoras(a, b);
        assert!(solve(&mut sk, SolveOpts::default()).success);
        let c = a.hypot(b);
        for h in hypotenuses(&sk) {
            assert!((h - c).abs() < 1e-6, "hypotenuse {h} for legs {a}, {b}");
        }
        let cc = sk.constraints.iter().find(|c| c.claim).unwrap();
        assert!((cc.args[2].num() - c).abs() < 1e-9);   // the source computed it
        assert!(cc.error(&sk) < 1e-6);                     // and the figure agrees
        assert_eq!(cc.written.as_deref(), Some("c"));     // drawn as written
        let cc_id = cc.id;
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert_eq!((d.dof, d.n_redundant), (0, 0), "a claim is no equation");
        assert_eq!(d.claims_theorem, vec![cc_id], "the construction already holds it");
        assert!(d.claims_violated.is_empty() && d.claims_consuming.is_empty());
        assert!(d.violated.is_empty() && d.conflicts.as_deref().unwrap_or(&[]).is_empty());
    };
    // the legs are the document's inputs: everything that reads `a` follows, and the theorem
    // still holds
    check(30.0, 40.0);
    check(50.0, 40.0);
    check(50.0, 12.0);
    // and the case library builds it with any legs
    let sk2 = examples::case("pythagoras:5:12").unwrap();
    assert!((hypotenuses(&sk2)[0] - 13.0).abs() < 1e-9);
}

/* -- mixed numbers ------------------------------------------------------------ */

fn val(text: &str) -> f64 {
    let p = expr::parse(text).unwrap_or_else(|e| panic!("{text}: {e}"));
    expr::eval(&p.body, &BTreeMap::new())
        .unwrap_or_else(|e| panic!("{text}: {e}"))
        .number()
        .unwrap_or_else(|| panic!("{text}: not a number"))
}

#[test]
fn a_number_may_be_written_as_a_mixed_fraction() {
    for (text, want) in [
        ("3 1/2", 3.5),
        ("0 3/4", 0.75),
        ("12 15/16", 12.9375),
        ("3   1/2", 3.5),          // any run of space
        ("-3 1/2", -3.5),          // the sign is the parser's, as for any number
        ("2 * 3 1/2", 7.0),        // it is one number, so it multiplies as one
        ("3 1/2 + 1/4", 3.75),
        ("(1 1/2) * 4", 6.0),
    ] {
        assert!((val(text) - want).abs() < 1e-12, "{text} came to {}", val(text));
    }
}

#[test]
fn a_fraction_without_a_whole_number_is_still_a_division() {
    assert_eq!(val("1/2"), 0.5);
    assert_eq!(val("31/2"), 15.5); // no space: not three-and-a-bit
    assert_eq!(val("3.5/2"), 1.75); // a decimal takes no fraction
}

#[test]
fn what_only_looks_like_a_mixed_number_is_read_the_ordinary_way() {
    // a name is not a numerator, so this stays three, x, over two — and juxtaposition is an error
    assert!(expr::parse("3 x/2").is_err());
    assert!(expr::parse("3 1/").is_err());
    assert!(expr::parse("3 1/0").is_err(), "a fraction over nothing is not a number");
    // a whole number followed by another whole number is not a number either
    assert!(expr::parse("3 1").is_err());
    // the fraction is written tight, the way a drawing writes it; loosening it would only
    // widen what can be mistaken for a mixed number
    assert!(expr::parse("3 1 / 2").is_err());
}

/// **A fraction of a unit written tight is one literal** (#1056): `3/16"` is three sixteenths of
/// an inch, as a drawing writes it, where it was three over sixteen inches — a `Length^-1` that
/// elaborated and only failed where it was used.  Whole numbers, no space, the unit straight
/// after; anything else is the division it always was.
#[test]
fn a_fraction_of_a_unit_is_one_literal() {
    let near = |a: &str, b: &str| assert!(close(val(a), val(b)), "{a} is not {b}");
    near("3/16\"", "0.1875\"");
    near("1/2deg", "0.5deg");
    near("5/8in", "0.625in");
    near("15/16mm", "0.9375mm");
    near("-3/16\"", "-0.1875\"");
    near("2 * 3/16\"", "0.375\""); // one number, so it multiplies as one
    near("1\" - 3/16\"", "0.8125\"");
    near("3/16\"^2", "0.1875\"^2"); // a power after it is the unit's (#905)
    near("1' 1/2\"", "12.5\""); // and feet and inches takes one too
    near("1' 6 3/16\"", "18.1875\"");
    assert!(expr::notation("3/16\""), "one literal, printed as written");
    assert!(expr::names_unit("3/16\""));
    assert!(expr::parse("3/0\"").is_err(), "a fraction over nothing is not a number");

    // what is not written tight, or not over a whole number, is still a division
    let dim = |t: &str| ev_in(t, "mm").1;
    let per_length = gcs_core::units::Dim::SCALAR.div(gcs_core::units::Dim::LENGTH);
    assert_eq!(dim("3 / 16\""), per_length, "across a space it divides");
    assert_eq!(dim("3/ 16\""), per_length);
    assert_eq!(dim("3/16.5\""), per_length, "a decimal takes no fraction");
    assert_eq!(dim("3.0/16\""), per_length);
    assert_eq!(val("3/16"), 0.1875, "a bare fraction is the same number either way");
    assert_eq!(val("1/2e3"), 0.0005, "an exponent is no unit");
    assert!(!expr::notation("3 / 16\""));
}

#[test]
fn a_mixed_number_is_kept_as_written_rather_than_collapsed() {
    // `literal` decides whether typed text is stored as a bare number or kept as text.  A mixed
    // fraction is deliberately kept: it is a number, but written a particular way, and the way
    // is worth having.
    assert_eq!(expr::literal("3 1/2"), None);
    assert_eq!(expr::literal("  5  "), Some(5.0));
    assert_eq!(expr::literal("-2.5"), Some(-2.5));
    assert_eq!(expr::literal("1e3"), Some(1000.0));
    assert_eq!(expr::literal("inf"), None);

    // `notation` is what says the kept text is a number and not a computation, so the drawing
    // prints it as written.  A *verdict*, not a number: `1' 6 3/16"` is worth different numbers
    // in different documents, and what this answers is only whether the text is one token.
    assert!(expr::notation("3 1/2"));
    assert!(expr::notation("-2 3/8"));
    assert!(expr::notation("  12 15/16 "));
    assert!(expr::notation("80mm"), "a unit is part of the number");
    assert!(expr::notation("45deg"));
    assert!(expr::notation("1' 6 3/16\""), "feet and inches is one literal");
    assert!(!expr::notation("5"), "digits already; nothing to remember");
    assert!(!expr::notation("-2.5"));
    assert!(!expr::notation("3 1/2 + w"));
    assert!(!expr::notation("1/2"), "a division is a computation");
}

#[test]
fn a_dimension_written_as_a_fraction_is_drawn_as_one() {
    let mut sk = Sketch::new();
    let a = sk.point(0.0, 0.0, true, "a");
    let b = sk.point(3.125, 0.0, false, "b");
    let id = sk.add(Constraint::distance(EntRef::point(a), EntRef::point(b), 1.0));
    expr::set_dimension(&mut sk, id, "d", "3 1/8").unwrap();
    let c = sk.constraint(id).unwrap();

    assert_eq!(io::dimension_text(c).as_deref(), Some("3 1/8"), "the callout lost the fraction");
    assert_eq!(io::describe(c), "P0 distance(3 1/8) P1");
    assert_eq!(c.args[2].num(), 3.125, "and the graph still has the number");
    assert!(solve(&mut sk, SolveOpts::default()).success);

}

#[test]
fn an_angle_written_as_a_fraction_keeps_its_degrees() {
    let mut sk = Sketch::new();
    let l1 = sk.line_xy(0.0, 0.0, 10.0, 0.0, "l1");
    let l2 = sk.line_xy(0.0, 0.0, 10.0, 1.0, "l2");
    let id = sk.add(Constraint::new(
        CKind::Angle,
        vec![Arg::Ent(EntRef::line(l1)), Arg::Ent(EntRef::line(l2)), Arg::Num(0.1)],
    ));
    expr::set_dimension(&mut sk, id, "theta", "22 1/2").unwrap();
    let c = sk.constraint(id).unwrap();
    assert_eq!(io::dimension_text(c).as_deref(), Some("22 1/2°"));
    // the text is degrees, the value is radians, as for every other written angle
    assert!((c.args[2].num() - 22.5_f64.to_radians()).abs() < 1e-12);
}

/* -- free variables ------------------------------------------------------------- */

/// Two segments whose lengths are written in terms of the same free variable, with the first
/// point of each pinned so only the lengths are in question.
fn tied(first: &str, second: &str, l1: f64, l2: f64) -> (Sketch, [u32; 2]) {
    let mut sk = Sketch::new();
    let mut ids = [0u32; 2];
    for (i, (text, len)) in [(first, l1), (second, l2)].into_iter().enumerate() {
        let a = sk.point(0.0, 10.0 * i as f64, true, "a");
        let b = sk.point(len, 10.0 * i as f64, false, "b");
        ids[i] = sk.add(Constraint::new(
            CKind::Distance,
            vec![
                Arg::Ent(EntRef::point(a)),
                Arg::Ent(EntRef::point(b)),
                Arg::Expr(Expr::new(text, len)),
            ],
        ));
    }
    (sk, ids)
}

fn length(sk: &Sketch, i: usize) -> f64 {
    let (ax, ay) = sk.point_xy(2 * i);
    let (bx, by) = sk.point_xy(2 * i + 1);
    (bx - ax).hypot(by - ay)
}

/// A name nothing defines is a *free variable*: an unknown of the sketch.  Two dimensions
/// reading it say the same thing about themselves, so they are tied to each other — and what
/// they come to is left open, which is one degree of freedom two stated numbers would not have
/// left.
#[test]
fn a_name_nothing_defines_ties_the_dimensions_that_read_it() {
    let (mut sk, ids) = tied("q", "q", 30.0, 12.0);
    let items = expr::evaluate(&mut sk);
    assert!(items.iter().all(|it| it.error.is_none()), "{items:?}");
    assert_eq!(items[0].free, vec!["q".to_string()]);
    assert_eq!(sk.free_vars.len(), 1);
    assert!(solve(&mut sk, SolveOpts::default()).success);
    assert!(close(length(&sk, 0), length(&sk, 1)), "{} {}", length(&sk, 0), length(&sk, 1));

    // one degree of freedom more than the same drawing with the numbers stated
    let free = diagnose(&mut sk, DiagnoseOptions::default()).dof;
    for &id in &ids {
        assert!(sk.set_constraint_num(id, "d", 20.0));
    }
    // retired with its last reader: it keeps its slot, so reading the name again reuses the
    // unknown rather than leaking a new one, but it is no longer a degree of freedom
    let q = sk.free_vars["q"] as usize;
    assert!(sk.params[q].fixed);
    assert!(sk.constraints.iter().all(|c| c.free.is_none()));
    assert_eq!(free, diagnose(&mut sk, DiagnoseOptions::default()).dof + 1);
}

/// The tie may be scaled and offset — `q / 2` is half of `q`, `q + 10` ten more than it — which
/// is the whole of what an affine form can carry, and what a drawing actually asks for.
#[test]
fn a_free_variable_may_be_scaled_and_offset() {
    let (mut sk, _) = tied("q", "q / 2 + 4", 30.0, 12.0);
    expr::evaluate(&mut sk);
    assert!(solve(&mut sk, SolveOpts::default()).success);
    assert!(close(length(&sk, 1), length(&sk, 0) / 2.0 + 4.0),
            "{} {}", length(&sk, 0), length(&sk, 1));
    // and it stays tied when the drawing moves: pull the first segment out and the second follows
    let bx = sk.points[1].x as usize;
    sk.params[bx].value = 60.0;
    assert!(solve(&mut sk, SolveOpts::default()).success);
    assert!(close(length(&sk, 1), length(&sk, 0) / 2.0 + 4.0),
            "{} {}", length(&sk, 0), length(&sk, 1));
}

/// The first dimension to read a free name seeds it with the number it already stated, so
/// writing a name over a number does not move the drawing.  A second one reading it is stating a
/// relation, and it is the geometry that gives way.
#[test]
fn a_free_variable_starts_at_the_number_the_dimension_already_stated() {
    let mut sk = Sketch::new();
    let a = sk.point(0.0, 0.0, true, "a");
    let b = sk.point(30.0, 0.0, false, "b");
    let id = sk.add(Constraint::distance(EntRef::point(a), EntRef::point(b), 30.0));
    assert_eq!(expr::set_dimension(&mut sk, id, "d", "q").unwrap(), None);
    assert_eq!(value(&sk, id), 30.0);
    assert!(solve(&mut sk, SolveOpts::default()).success);
    assert!(close(length(&sk, 0), 30.0));
}

/// What a free dimension is worth moves with the solve, and the number a reader is shown moves
/// with it: `set_x` is the seam every solve and every drag comes through.
#[test]
fn the_number_a_free_dimension_shows_follows_the_solver() {
    let (mut sk, ids) = tied("q", "q", 30.0, 12.0);
    expr::evaluate(&mut sk);
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let settled = length(&sk, 0);
    assert!(close(value(&sk, ids[0]), settled), "{} {settled}", value(&sk, ids[0]));
    // the drawing says what was written; the list says that and where it stands, marked as the
    // reading it is rather than a number anybody stated
    assert_eq!(io::dimension_text(sk.constraint(ids[0]).unwrap()).unwrap(), "q");
    let said = io::describe(sk.constraint(ids[0]).unwrap());
    // the nearest place both lengths are `q`: the mean of 30, 12 and the 30 `q` starts at
    assert!(said.contains("q = 24") && said.contains(" (free)"), "{said}");
}

/// A free variable is not document state: the text and the number are, and evaluating them
/// again works out the rest — so a save, a load, a copy and a paste all carry the tie.
#[test]
fn a_free_variable_survives_the_document_and_a_rebuild() {
    let (mut sk, _) = tied("q", "q / 2", 30.0, 12.0);
    expr::evaluate(&mut sk);
    solve(&mut sk, SolveOpts::default());
    let (l0, l1) = (length(&sk, 0), length(&sk, 1));
    let text = io::dumps(&sk, Some(1));
    let mut back = io::loads(&text).unwrap();
    assert_eq!(io::dumps(&back, Some(1)), text);
    assert_eq!(back.free_vars.len(), 1);
    assert!(close(length(&back, 0), l0) && close(length(&back, 1), l1));
    // and it is still a tie, not two numbers that happen to agree
    let bx = back.points[1].x as usize;
    back.params[bx].value = 50.0;
    assert!(solve(&mut back, SolveOpts::default()).success);
    assert!(close(length(&back, 1), length(&back, 0) / 2.0));
}

/// The part a drag works on follows a free variable the way it follows a shared point: the two
/// dimensions move together, so they must be in the part together.
#[test]
fn the_part_a_drag_works_on_follows_a_free_variable() {
    let (mut sk, _) = tied("q", "q", 30.0, 12.0);
    expr::evaluate(&mut sk);
    // the second segment shares no point with the first, and comes along regardless
    let mut part = graft::Part::around(&sk, EntRef::point(1));
    assert_eq!(part.sketch.points.len(), 4);
    assert_eq!(part.sketch.free_vars.len(), 1);
    // the part starts where the document is, and what its solve makes of the variable comes back
    let q = |s: &Sketch| s.params[*s.free_vars.get("q").unwrap() as usize].value;
    assert!(close(q(&part.sketch), q(&sk)));
    assert!(solve(&mut part.sketch, SolveOpts::default()).success);
    let moved = q(&part.sketch);
    assert!(!close(moved, q(&sk)), "the part's solve should have moved it");
    part.write_back(&mut sk);
    assert!(close(q(&sk), moved));
    // writing a part back is a parameter write of its own, so the number the dimensions carry
    // has to come with it: a plan drag goes through here and nowhere near `Sketch::set_x`
    assert!(close(value(&sk, sk.constraints[0].id), moved),
            "{} {moved}", value(&sk, sk.constraints[0].id));
}

/// A free name can be scaled and offset and no more, and a dimension can only follow one of
/// them.  Anything else keeps the number it had and says what is wrong.
#[test]
fn a_free_name_used_in_a_way_an_affine_form_cannot_hold() {
    let bad = |text: &str, want: &str| {
        let (mut sk, ids) = three([text, "1", "2"]);
        let items = expr::evaluate(&mut sk);
        let mine = items.iter().find(|it| it.id == ids[0]).unwrap();
        assert!(mine.error.as_deref().unwrap_or("").contains(want), "{text}: {mine:?}");
        assert!(sk.constraint(ids[0]).unwrap().free.is_none(), "{text}");
    };
    bad("q * q", "`q` is free");
    bad("sin(q)", "`q` is free");
    bad("2 ^ q", "`q` is free");
    bad("1 / q", "`q` is free");
    bad("q * r", "both free");
    bad("q + r", "both free");
    // a form that does not move with the variable says nothing about it, and there would be no
    // way back from the dimension to a value for it
    bad("q * 0", "does not affect");
}

/// A drag through a free variable: the two dimensions are tied by an unknown, not by a shared
/// point, so pulling one segment has to move the other.  A free dimension is `unsupported` in
/// the cluster graph — the vocabulary has no element for a relation between dimensions — so this
/// is also the check that the numeric fallback picks it up.
#[test]
fn dragging_one_of_two_tied_segments_moves_the_other() {
    use gcs_core::decompose::PlanDrag;
    let (mut sk, _) = tied("q", "q / 2", 30.0, 15.0);
    expr::evaluate(&mut sk);
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let (x0, y0) = sk.point_xy(1);
    let mut drag = PlanDrag::new(&mut sk, 1, x0, y0, None, 0.05);
    for i in 1..=8 {
        let res = drag.move_to(&mut sk, None, x0 + 5.0 * i as f64, y0);
        assert!(res.success, "{res:?}");
        assert!(close(length(&sk, 1), length(&sk, 0) / 2.0),
                "frame {i}: {} {}", length(&sk, 0), length(&sk, 1));
    }
    assert!(length(&sk, 0) > 50.0, "the drag should have made it longer: {}", length(&sk, 0));
}

/// An angle written in terms of a free variable.  Expression values are degrees and the argument
/// is radians, so the map onto the unknown carries the conversion — and the unknown itself is in
/// the units a person writes, like every other expression value here.
#[test]
fn an_angle_may_be_written_in_terms_of_a_free_variable() {
    let mut sk = Sketch::new();
    let l1 = sk.line_xy(0.0, 0.0, 10.0, 0.0, "l1");
    let l2 = sk.line_xy(0.0, 0.0, 10.0, 5.0, "l2");
    let l3 = sk.line_xy(0.0, 0.0, 10.0, 1.0, "l3");
    let a1 = sk.add(Constraint::new(
        CKind::Angle,
        vec![Arg::Ent(EntRef::line(l1)), Arg::Ent(EntRef::line(l2)), Arg::Expr(Expr::new("q", 0.0))],
    ));
    sk.add(Constraint::new(
        CKind::Angle,
        vec![
            Arg::Ent(EntRef::line(l1)),
            Arg::Ent(EntRef::line(l3)),
            Arg::Expr(Expr::new("q / 2", 0.0)),
        ],
    ));
    let items = expr::evaluate(&mut sk);
    assert!(items.iter().all(|it| it.error.is_none()), "{items:?}");
    // nothing was stated, so the variable started at what the drawing already read: l1 to l2
    let drawn = (5.0f64 / 10.0).atan().to_degrees();
    assert!(close(items[0].value, drawn), "{} {drawn}", items[0].value);
    assert!(close(value(&sk, a1), drawn.to_radians()));
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let ang = |l: usize| {
        let [ax, ay, bx, by] = sk.line_params(l);
        let g = |p: u32| sk.params[p as usize].value;
        (g(by) - g(ay)).atan2(g(bx) - g(ax)).to_degrees()
    };
    assert!(close(ang(l3) - ang(l1), (ang(l2) - ang(l1)) / 2.0),
            "{} {} {}", ang(l1), ang(l2), ang(l3));
}

/// A dot *between* identifier characters is part of the name, so a curve can be written over
/// `c.center.x`.  Everything a dot used to mean it still means: `.5` is a number, `3 1/2` is a
/// mixed fraction, and a trailing dot is still not a name.
#[test]
fn a_dotted_name_is_one_name_and_a_decimal_point_is_not() {
    assert_eq!(
        expr::parse("c.center.x + 1").unwrap().body,
        expr::Ast::Bin(
            expr::Op::Add,
            Box::new(expr::Ast::Var("c.center.x".to_string())),
            Box::new(expr::Ast::Num(1.0, Default::default())),
        ),
    );
    // and the numbers a dot has always started or split
    for (text, want) in [(".5", 0.5), ("1.5", 1.5), ("2 * .25", 0.5), ("3 1/2", 3.5),
                         ("31/2", 15.5), ("1e3", 1000.0)] {
        let p = expr::parse(text).unwrap();
        let got = expr::eval(&p.body, &std::collections::BTreeMap::new()).unwrap().number();
        assert_eq!(got, Some(want), "{text}");
    }
}

/// **Affine as it is written** (#391 S5): what a joint's value is recognised as a constant twist
/// by — a sum of terms each the name times a factor not reading it — never by sampling.
#[test]
fn affinity_is_read_off_how_a_number_is_written() {
    let affine = |t: &str| parse(t).unwrap().body.affine_in("s");
    for t in ["360deg * turns * s", "-(2 * s - 1) / 4 + k", "a * (s + b) - s * 3", "w ^ 2 * s",
              "sin(k) * s", "7"] {
        assert!(affine(t), "{t}");
    }
    for t in ["900deg * s + 30deg * sin(360deg * s)", "s * s", "s ^ 2", "1 / s", "abs(s)",
              "(s + 1) * (s - 1)", "min(s, 1)"] {
        assert!(!affine(t), "{t}");
    }
}

/// A value after `:=` ends where its statement does (#904 B3): not at a line's end inside brackets,
/// but at its body's `}`; a comment inside it is no part of it.  An edit
/// splices the whole of it.
#[test]
fn a_value_ends_where_its_statement_does() {
    let src = "unit mm\na := 4mm\nb := 2mm\n\
               eps := (a + b\n    - 1mm) / 5 // a fifth\n\
               most := max(a, // the first\n  /* or */ b)\n\
               component c() { w := 3mm }\n\
               one := (\n  a\n); two := 2 * eps\n\
               param five: Length := (a +\n 1mm)\ni := c()\n";
    let (prog, errs) = gcs_core::syntax::parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let e = gcs_core::program::elaborate(&prog);
    let said: Vec<_> = e.errors().map(|d| &d.message).collect();
    assert!(said.is_empty(), "{said:?}");
    for (name, want) in [("eps", 1.0), ("most", 4.0), ("one", 4.0), ("two", 2.0), ("five", 5.0), ("i.w", 3.0)] {
        let v = e.values.get(name).unwrap_or_else(|| panic!("no value `{name}`"));
        close_to(v.value, want, name);
    }
    let (text, _) = gcs_core::edit::rebind(&src.replace("eps := ", "param eps := "),
                                           &[("eps".into(), "7mm".into())]).unwrap();
    assert!(text.contains("param eps := 7mm // a fifth\n"), "{text}");
    // what is not the value's is said, never dropped
    let (prog, errs) = gcs_core::syntax::parse("w := 3mm at (1, 2)\n");
    assert!(!errs.is_empty() || gcs_core::program::elaborate(&prog).errors().next().is_some());
}

fn close_to(got: f64, want: f64, what: &str) {
    assert!(close(got, want), "`{what}` is {got}, not {want}");
}
