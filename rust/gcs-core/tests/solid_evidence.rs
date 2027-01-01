//! Issue #54: derive verdicts from validated arguments, geometry and complete sampled coverage.
use gcs_core::{
    clear,
    diagnose::{self, SolidOutcome},
    json::{self, Json},
    model::SolidRequirement,
    program, report,
};
use crate::common::parsed::read;

fn fixture() -> String {
    include_str!("fixtures/solid_issue51/sweep_possible.sv").into()
}
fn verdict(src: &str) -> diagnose::SolidVerdict {
    let mut e = read(src);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    diagnose::judge_solids(&e.sketch).remove(0)
}

#[test]
fn interval_and_length_constructors_reject_nonfinite_or_inverted_values() {
    for (lo, hi) in [(1.0, 0.0), (f64::NAN, 1.0), (0.0, f64::INFINITY), (f64::NEG_INFINITY, 0.0)] {
        assert!(clear::Interval::new(lo, hi).is_err());
    }
    let i = clear::Interval::new(-f64::MAX, f64::MAX).unwrap();
    assert_eq!(i.midpoint(), 0.0);
    assert_eq!(i.uncertainty(), f64::MAX);
    let rounded = clear::Interval::around(1e100, 1e-100).unwrap();
    assert!(rounded.lower() < 1e100 && rounded.upper() > 1e100);
    assert!(clear::Interval::around(f64::MAX, 1.0).is_err());
    assert!(clear::Interval::around(1.0, -1.0).is_err());
    let smallest = f64::from_bits(1);
    assert!(clear::Interval::new(0.0, smallest).unwrap().uncertainty() > 0.0);
    assert_eq!(clear::Interval::new(smallest, smallest).unwrap().midpoint(), smallest);
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(gcs_core::model::Length::new(value).is_err());
    }
}

#[test]
fn parsing_preserves_only_complete_valid_variants() {
    let src = fixture();
    for form in [
        "inside(1mm)",
        "inside(1mm,2mm)",
        "fits",
        "fits(1mm,2mm)",
        "clear(1deg)",
        "clear(1mm,2mm)",
        "clear(1e309mm)",
        "clear(true)",
    ] {
        let (p, errors) = crate::common::parse(&src.replace("clear(1mm)", form));
        let e = program::elaborate(&p);
        assert!(!errors.is_empty() || !e.ok(), "accepted {form}");
        assert!(e.sketch.solid_claims.is_empty(), "valid claim created for {form}");
    }
    for bounds in ["(10deg,30deg)", "(0.1mm,30deg)", "(1e309mm,2mm)"] {
        let (p, errors) = crate::common::parse(&src.replace("(0.1mm,0.9mm)", bounds));
        let e = program::elaborate(&p);
        assert!(!errors.is_empty() || !e.ok());
        assert!(e.sketch.solid_claims.is_empty());
    }
    let e = read(&src);
    assert!(
        matches!(e.sketch.solid_claims[0].requirement(), SolidRequirement::Clear { gap } if gap.value() == 1.0)
    );
    let e = read(&src.replace("result clear(1mm) other", "every q in result: q in other"));
    assert!(matches!(e.sketch.solid_claims[0].requirement(), SolidRequirement::Inside));
}

#[test]
fn coverage_derives_success_partial_failure_and_counterexamples() {
    let src = fixture();
    for (bounds, gap, expected) in [
        ("(0.1mm,0.9mm)", "1mm", SolidOutcome::SampledSuccess),
        ("(0.1mm,0.9mm)", "4mm", SolidOutcome::SampledSuccess), // exact planar equality
        ("(0.1mm,0.9mm)", "5mm", SolidOutcome::Refuted),
        ("(0.1mm,2mm)", "1mm", SolidOutcome::Indeterminate),
        ("(0.1mm,2mm)", "5mm", SolidOutcome::Refuted),
        ("(2mm,3mm)", "1mm", SolidOutcome::Indeterminate),
    ] {
        let v = verdict(
            &src.replace("(0.1mm,0.9mm)", bounds).replace("clear(1mm)", &format!("clear({gap})")),
        );
        assert_eq!(v.outcome(), expected, "{bounds}, {gap}: {v:?}");
        assert_eq!(v.poses().len(), 37);
        assert_eq!(v.valid_samples().count() + v.failures().count(), 37);
        assert!(v.failures().all(|p| !p.evaluation().unwrap_err().is_empty()));
        let j = report::solid_claim_json(&v);
        let encoded = j.dump(None);
        assert_eq!(json::parse(&encoded).unwrap().dump(None), encoded);
        assert_eq!(j.get("text").unwrap().as_str(), report::solid_claim_text(&v));
        assert_eq!(j.get("continuousProof"), Some(&Json::Bool(false)));
        if expected == SolidOutcome::Refuted {
            let witness = v.counterexample().unwrap();
            assert_eq!(witness.holds(), Some(false));
            assert_eq!(v.worst(), witness.parameter());
            assert!(report::solid_claim_text(&v).contains("counterexample at"));
        }
        if v.valid_samples().count() == 0 {
            assert!(v.measured().is_none() && v.measurement().is_none() && v.worst().is_none());
            assert_eq!(j.get("tolerance"), Some(&Json::Null));
            assert_eq!(j.get("counterexample"), Some(&Json::Null));
            let text = report::solid_claim_text(&v);
            assert!(text.contains("no solved valid poses"));
            assert_eq!(text.matches("unresolved at").count(), 37);
        }
    }
}

fn round_claim(form: &str) -> String {
    // containment is what holds of every point of one, `every q in a: q in b` (#783 P3)
    let claim = match form {
        "inside" => "every q in result: q in other".to_string(),
        _ => format!("result {form} other"),
    };
    format!("unit mm\nuse std\nuse std.solids (cut)\nin std.front {{\na := point\nfix((0, 0)) a\nac := circle(center:a)\nradius(1mm) ac\nb := point\nfix((2, 0)) b\nbc := circle(center:b)\nradius(1mm) bc\n}}\naf := face(ac)\nbf := face(bc)\nresult := solid(std.solids.Prism(af, from: -1mm, to: 0))\nother := solid(std.solids.Prism(bf, from: -1mm, to: 0))\nclaim {claim}\n")
}

#[test]
fn an_unresolved_predicate_is_not_certified_by_its_spacing() {
    let v = verdict(&round_claim("clear(1mm)"));
    assert_eq!(v.holds(), Some(false));
    let e = v.poses()[0].evaluation().unwrap();
    assert!(matches!(e.predicate(), clear::Predicate::Unresolved(_)));
    let i = e.measurement().interval().unwrap();
    assert!(i.lower() < 0.0 && i.upper() > 0.0);
    // Asked no room, the two that touch share nothing, by the exact solids (#1936).
    assert_eq!(verdict(&round_claim("clear(0mm)")).holds(), Some(true));
    // A clearance below none is decided by the exact solids ([0.299]): the two touch, and hold.
    assert_eq!(verdict(&round_claim("clear(-100mm)")).holds(), Some(true));
    // Equal curved solids share a boundary: faceting cannot certify containment at contact.
    for form in ["inside", "fits(-100mm)"] {
        let v = verdict(
            &round_claim(form).replace("fix((2, 0)) b", "fix((0, 0)) b"),
        );
        assert_eq!(v.holds(), None);
        assert!(report::solid_claim_text(&v).contains("containment"));
    }
    // A sampled, valid but uncertain pose also prevents sampled success.
    // the fixture up to its first solid's corners, its `in` block closed there
    let prefix = fixture().split("resultfp0 := point").next().unwrap().to_string() + "\n}\n";
    let src = prefix
        + &round_claim("fits(-100mm)").replace("unit mm\nuse std\n", "").replace(
            "claim result fits(-100mm) other",
            "claim over reach in (0.1mm,0.9mm) { result fits(-100mm) other }",
        ).replace("fix((2, 0)) b", "fix((0, 0)) b");
    let v = verdict(&src);
    assert_eq!(v.outcome(), SolidOutcome::Indeterminate);
    assert_eq!(v.valid_samples().count(), 37);
    assert_eq!(v.failures().count(), 0);
}

#[test]
fn finite_extreme_sweep_interpolation_preserves_endpoints_and_units() {
    for (from, to) in [
        (-f64::MAX, f64::MAX),
        (f64::MAX, f64::MAX),
        (f64::MAX, f64::MAX / 2.0),
        (f64::MAX, -f64::MAX),
    ] {
        let src = fixture().replace("(0.1mm,0.9mm)", &format!("({from}mm,{to}mm)"));
        let e = read(&src);
        let sw = e.sketch.solid_claims[0].over().unwrap();
        assert_eq!(sw.sample(0, 36), Some(from));
        assert_eq!(sw.sample(36, 36), Some(to));
        for k in 0..=36 {
            let t = sw.sample(k, 36).unwrap();
            assert!(t.is_finite() && t >= from.min(to) && t <= from.max(to));
        }
    }
    let e = read(&fixture().replace("unit mm", "unit cm"));
    let sw = e.sketch.solid_claims[0].over().unwrap();
    assert!((sw.from() - 0.01).abs() < 1e-12);
    assert!((sw.to() - 0.09).abs() < 1e-12);
}

#[test]
fn invalid_geometry_and_invalid_legacy_arguments_have_explicit_failures() {
    let mut e = read(&fixture());
    let a = e.map.ent_named("result").unwrap().i();
    let b = e.map.ent_named("other").unwrap().i();
    let invalid =
        clear::judge(&e.sketch, gcs_core::constraints::SolidWord::Clear, a, b, f64::NAN, 0.0);
    assert!(invalid.evidence().is_err());
    assert_eq!(invalid.holds(), None);
    assert!(invalid.measured().is_none());
    if let gcs_core::model::SolidDef::Prism { from, to, .. } = &mut e.sketch.solids[a].def {
        to.value = from.value;
    }
    let v = diagnose::judge_solids(&e.sketch).remove(0);
    assert_eq!(v.failures().count(), 37);
    assert!(v.failures().all(|p| p.evaluation().unwrap_err().contains("distinct")));
    assert_eq!(v.outcome(), SolidOutcome::Indeterminate);
}

#[test]
fn empty_boundaries_are_explicitly_unbounded_and_cannot_certify() {
    let src = fixture()
        .replace("claim over", "removed := solid(result)\nresult cut removed\nclaim over")
        .replace("use std.solids\n", "use std.solids (cut)\n")
        .replace("{ result clear(1mm) other }", "{ removed clear(1mm) other }");
    let v = verdict(&src);
    assert_eq!(v.outcome(), SolidOutcome::Indeterminate);
    assert_eq!(v.valid_samples().count(), 37);
    assert!(matches!(v.measurement(), Some(clear::Measurement::Unbounded)));
    assert!(v.measured().is_none() && v.tolerance().is_none());
    let j = report::solid_claim_json(&v);
    assert_eq!(j.get("measurement").unwrap().get("kind").unwrap().as_str(), "unbounded");
    assert!(json::parse(&j.dump(None)).is_ok());
}

#[test]
fn angular_coverage_and_failure_reports_keep_degrees() {
    let src = fixture()
        .replace("c := circle(center:o)", "q := point\nfix((1, 0)) q\nc := circle(center:o)")
        .replace(
            "o distance(reach,along:u) p",
            "datum := line(o,q)\nradial := line(o,p)\ndatum angle(reach) radial",
        )
        .replace("param reach: Length", "param reach: Angle")
        .replace("(0.1mm,0.9mm)", "(10deg,30deg)");
    let v = verdict(&src);
    assert_eq!(v.outcome(), SolidOutcome::SampledSuccess);
    assert_eq!(v.poses().first().unwrap().parameter(), Some(10.0));
    assert_eq!(v.poses().last().unwrap().parameter(), Some(30.0));
    let j = report::solid_claim_json(&v);
    assert_eq!(j.get("coverage").unwrap().get("units").unwrap().as_str(), "degrees");
    assert!(report::solid_claim_text(&v).contains("[10deg, 30deg]"));
}

#[test]
fn a_counterexample_refutes_a_sweep_with_uncertain_contact_and_successful_poses() {
    let src = round_claim("clear(0mm)")
        .replace("fix((2, 0)) b\n", "a distance(reach,along:u) b\na horizontal b\n")
        .replace("use std\n", "use std\nuse std.place (horizontal)\nparam reach: Length\n")
        .replace(
            "claim result clear(0mm) other",
            "claim over reach in (1mm,3mm) { result clear(0mm) other }",
        );
    let v = verdict(&src);
    assert_eq!(v.outcome(), SolidOutcome::Refuted);
    assert_eq!(v.valid_samples().count(), 37);
    assert_eq!(v.poses()[18].parameter(), Some(2.0));
    // the one where the two touch, which shares nothing (#1936)
    assert_eq!(v.poses()[18].holds(), Some(true));
    assert_eq!(v.poses().last().unwrap().holds(), Some(true));
    assert_eq!(v.counterexample().unwrap().holds(), Some(false));
    assert_eq!(v.worst(), v.counterexample().unwrap().parameter());
}

#[test]
fn a_single_pose_claim_cannot_silently_solve_a_different_pose() {
    let mut e =
        read(&round_claim("clear(1mm)").replace("fix((2, 0)) b", "fix((20, 0)) b"));
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let radius = e.sketch.circles[0].radius as usize;
    e.sketch.params[radius].value = 5.0; // Valid geometry, but violates radius(1mm).
    let before: Vec<_> = e.sketch.params.iter().map(|p| p.value).collect();
    let v = diagnose::judge_solids(&e.sketch).remove(0);
    assert_eq!(v.outcome(), SolidOutcome::Indeterminate);
    assert!(v.poses()[0].evaluation().unwrap_err().contains("current pose"));
    assert!(v.measured().is_none());
    assert_eq!(e.sketch.params.iter().map(|p| p.value).collect::<Vec<_>>(), before);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    assert_eq!(diagnose::judge_solids(&e.sketch)[0].outcome(), SolidOutcome::Holds);
}

#[test]
fn reported_midpoint_and_uncertainty_enclose_the_interval() {
    for (lower, upper) in [
        (1.0, 1.0f64.next_up()),
        (f64::from_bits(1), f64::from_bits(3)),
        (-f64::MAX, f64::MAX),
        (f64::MAX.next_down(), f64::MAX),
        (-1.0, 2.0),
    ] {
        let i = clear::Interval::new(lower, upper).unwrap();
        let m = i.midpoint();
        let r = i.uncertainty();
        assert!(lower <= m && m <= upper);
        assert!(r.is_finite() && r >= m - lower && r >= upper - m);
    }
}
