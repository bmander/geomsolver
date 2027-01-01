//! **A clearance claimed at the figure the drawing gives** (#1372): decided where the nearest faces
//! are parallel planes or cylinders about parallel axes, by the distance of the two whole solids,
//! and left to the facets' interval everywhere else.
//!
//! Each case is held to its closed form at spacings under, at and over it.  What no spacing may
//! ever get is the wrong answer (`sound`), whatever pair it is asked of.
use crate::common::lenient::solved;
use gcs_core::clear::{interference, CONTACT};
use gcs_core::diagnose::{judge_solids, SolidOutcome, SolidVerdict};
use gcs_core::report::solid_claim_text;

const HEAD: &str = "unit mm\nuse std\nuse std.place (vertical)\nuse std.solids (cut, union)\n";

fn verdicts(src: &str) -> Vec<SolidVerdict> {
    judge_solids(&solved(src).sketch)
}

/// A disc `name` of radius `r` about `(x, y)` in the top, standing from `lo` to `hi`.
fn disc(name: &str, (x, y): (f64, f64), r: f64, lo: f64, hi: f64) -> String {
    format!("in std.top {{\n{name}o := point\nfix(({x}, {y})) {name}o\n\
        {name}c := radius({r}mm) circle(center: {name}o)\n}}\n\
        {name} := solid(std.solids.Prism(face({name}c), from: {lo}mm, to: {hi}mm))\n")
}

/// A sleeve `name` of outer radius 20 bored at `r` about `(x, y)`, from `lo` to `hi`.
fn sleeve(name: &str, at: (f64, f64), r: f64, lo: f64, hi: f64) -> String {
    let bore = disc("bore", at, r, lo - 5.0, hi + 5.0);
    format!("{}{bore}bore cut {name}\n", disc(name, (0.0, 0.0), 20.0, lo, hi))
}

/// `a word(d) b` asked of `body` at each of `gaps`: whether each holds.
fn asked(body: &str, word: &str, gaps: &[f64]) -> Vec<Option<bool>> {
    let claims: String = gaps.iter().map(|d| format!("claim a {word}({d}mm) b\n")).collect();
    verdicts(&format!("{HEAD}{body}{claims}")).iter().map(|v| v.holds()).collect()
}

/// Spacings about the distance `d`: near it, at it, and where the facets alone tell.
fn about(d: f64) -> Vec<f64> {
    let by = [-1e-2, -1e-3, -1e-4, 0.0, 1e-4, 1e-3, 1e-2];
    by.iter().map(|o| d + o).filter(|d| *d > 0.0).collect()
}

/// `a clear(…) b` decided at every spacing about their distance `d`, and rightly.
fn decided(body: &str, d: f64) {
    let gaps = about(d);
    let want: Vec<_> = gaps.iter().map(|g| Some(*g <= d)).collect();
    assert_eq!(asked(body, "clear", &gaps), want, "about {d}: {gaps:?}\n{body}");
}

/// `a clear(…) b` answered wrongly at no spacing about `d`, their true distance.
fn sound(body: &str, d: f64) -> Vec<Option<bool>> {
    let gaps = about(d);
    let found = asked(body, "clear", &gaps);
    for (g, found) in gaps.iter().zip(&found) {
        // (a spacing is met to what a solve leaves, under half the least step here)
        assert!(found.is_none_or(|h| h == (*g <= d + 5e-5)), "{g} of {d}: {found:?}\n{body}");
    }
    found
}

#[test]
fn a_clearance_at_the_drawings_own_figure_holds() {
    // the issue's document: two coaxial cylinders, and two parallel planes
    let v = verdicts("unit in\nuse std\nuse std.solids\nin std.top {\n  o := point\n  \
        fix((0, 0)) o\n  \
        a := radius(0.5in) circle(center: o)\n  b := radius(17/32in) circle(center: o)\n  \
        c := radius(0.75in) circle(center: o)\n}\n\
        rod := solid(std.solids.Prism(face(a), from: 0in, to: 1in))\n\
        sleeve := solid(std.solids.Prism(face(c, holes: b), from: 0in, to: 1in))\n\
        cap := solid(std.solids.Prism(face(a), from: 17/16in, to: 1.5in))\n\
        claim rod clear(1/32in) sleeve\nclaim rod clear(1/16in) cap\n");
    for (v, d) in v.iter().zip([1.0 / 32.0, 1.0 / 16.0]) {
        assert_eq!(v.outcome(), SolidOutcome::Holds, "{}", solid_claim_text(v));
        assert!((v.measured().unwrap() - d).abs() < 1e-12, "{:?}", v.measured());
        assert!(v.tolerance().unwrap() < 1e-12, "{:?}", v.tolerance());
        // read at a point of each, as far apart as they stand
        let n = v.nearest().unwrap();
        let apart = (0..3).map(|k| (n.at_a[k] - n.at_b[k]).powi(2)).sum::<f64>().sqrt();
        assert!((apart - d).abs() < 1e-12, "{n:?}");
    }
}

#[test]
fn a_spacing_is_decided_under_at_and_over_the_distance() {
    // coaxial, whichever is asked of which, and one end standing out of the other
    decided(&format!("{}{}", disc("a", (0.0, 0.0), 8.0, 0.0, 10.0),
        sleeve("b", (0.0, 0.0), 8.25, 0.0, 10.0)), 0.25);
    decided(&format!("{}{}", sleeve("a", (0.0, 0.0), 8.25, 0.0, 10.0),
        disc("b", (0.0, 0.0), 8.0, -5.0, 25.0)), 0.25);
    // face to face, discs that overlap in part and one that covers the other
    decided(&format!("{}{}", disc("a", (0.0, 0.0), 8.0, 0.0, 10.0),
        disc("b", (9.0, 0.0), 8.0, 10.1, 20.0)), 0.1);
    decided(&format!("{}{}", disc("a", (0.0, 0.0), 8.0, 0.0, 10.0),
        disc("b", (1.0, 0.0), 2.0, 10.1, 20.0)), 0.1);
    // side by side, two cylinders about parallel axes
    decided(&format!("{}{}", disc("a", (0.0, 0.0), 8.0, 0.0, 10.0),
        disc("b", (13.3, 0.0), 5.0, 0.0, 10.0)), 0.3);
}

#[test]
fn a_spacing_is_met_to_what_a_solve_leaves_and_no_farther() {
    // the larger solid's diagonal is 57.4, so a spacing is met to 5.7e-5 under it
    let body = format!("{}{}", disc("a", (0.0, 0.0), 8.0, 0.0, 10.0),
        sleeve("b", (0.0, 0.0), 8.25, 0.0, 10.0));
    let slack = CONTACT * (40.0f64 * 40.0 * 2.0 + 100.0).sqrt();
    let found = asked(&body, "clear", &[0.25 + 0.9 * slack, 0.25 + 1.1 * slack]);
    assert_eq!(found, [Some(true), Some(false)], "{slack}");
    // a spacing under that is not met by contact: no more than a thousandth of it is given
    let body = format!("{}{}", disc("a", (0.0, 0.0), 8.0, 0.0, 10.0),
        sleeve("b", (0.0, 0.0), 8.001, 0.0, 10.0));
    assert_eq!(asked(&body, "clear", &[0.001, 0.00101]), [Some(true), Some(false)]);
    // flat solids, whose facets are exact, are met by the one rule: 0.3 − 0.2 is under 0.1
    let square = |n: &str, lo: f64, hi: f64| format!("in std.top {{\n{n}p := point\n{n}q := point\n\
        {n}r := point\nfix((0, 0)) {n}p\nfix((1, 0)) {n}q\nfix((0, 1)) {n}r\n}}\n\
        {n} := solid(std.solids.Prism(face({n}p, {n}q, {n}r, -> close), \
        from: {lo}mm, to: {hi}mm))\n");
    let body = format!("{}{}", square("a", 0.0, 0.2), square("b", 0.3, 1.0));
    let found = asked(&body, "clear", &[0.0999, 0.1, 0.1001]);
    assert_eq!(found, [Some(true), Some(true), Some(false)]);
}

#[test]
fn contact_is_not_clearance() {
    // a shaft as wide as its bore: clear of it by nothing (#1936), and not by a hair
    let body = format!("{}{}", disc("a", (0.0, 0.0), 8.0, 0.0, 10.0),
        sleeve("b", (0.0, 0.0), 8.0, 0.0, 10.0));
    assert_eq!(asked(&body, "clear", &[0.0]), [Some(true)]);
    assert!(asked(&body, "clear", &[1e-6, 1e-3]).iter().all(|h| *h != Some(true)));
    // and one pressed in is not
    let body = format!("{}{}", disc("a", (0.0, 0.0), 8.0005, 0.0, 10.0),
        sleeve("b", (0.0, 0.0), 8.0, 0.0, 10.0));
    assert_eq!(asked(&body, "clear", &[0.0]), [Some(false)]);
    assert_ne!(asked(&body, "clear", &[5e-4]), [Some(true)]);
}

#[test]
fn a_bore_off_its_shafts_axis_is_no_nominal_gap() {
    // the radii differ by 0.25, and the bore stands off the axis: nearer by the offset
    for off in [1e-3, 1e-2, 0.1] {
        let body = format!("{}{}", disc("a", (0.0, 0.0), 8.0, 0.0, 10.0),
            sleeve("b", (off, 0.0), 8.25, 0.0, 10.0));
        assert_eq!(asked(&body, "clear", &[0.25]), [Some(false)], "off by {off}");
        decided(&body, 0.25 - off);
    }
}

/// A block `b` over a disc of radius 8 topped at 10: from `rise(-w)` to `rise(w)` above it, its
/// under side leaning in the front.
fn lintel(w: f64, left: f64, right: f64) -> String {
    format!("{}in std.front {{\np := point\nq := point\nr := point\ns := point\n\
        fix((-{w}, {})) p\nfix(({w}, {})) q\nfix(({w}, 30)) r\nfix((-{w}, 30)) s\n}}\n\
        b := solid(std.solids.Prism(face(p, q, r, s, -> close), from: -20mm, to: 20mm))\n",
        disc("a", (0.0, 0.0), 8.0, 0.0, 10.0), 10.0 + left, 10.0 + right)
}

#[test]
fn planes_that_lean_are_no_nominal_gap() {
    // level, the block stands 0.2 above the disc's top
    decided(&lintel(20.0, 0.2, 0.2), 0.2);
    // leaning, the disc's rim comes nearer it than the middle does: by the rise over its radius
    for lean in [1e-5f64, 1e-4, 1e-3, 1e-2] {
        let (left, right) = (0.2 - 20.0 * lean, 0.2 + 20.0 * lean);
        let d = (0.2 - 8.0 * lean) / lean.hypot(1.0);
        sound(&lintel(20.0, left, right), d);
        if lean >= 1e-3 {
            let mid = asked(&lintel(20.0, left, right), "clear", &[0.2]);
            assert_eq!(mid, [Some(false)], "leaning {lean}");
        }
    }
}

#[test]
fn another_face_nearer_than_the_coaxial_ones_is_what_is_measured() {
    let shaft = disc("a", (0.0, 0.0), 8.0, 0.0, 10.0);
    let bored = sleeve("b", (0.0, 0.0), 8.25, 0.0, 10.0);
    // a collar on the shaft, coaxial too: 0.25 between the long faces, 0.1 at the collar
    let collar = format!("{shaft}{}collar union a\n{bored}",
        disc("collar", (0.0, 0.0), 8.15, 4.0, 6.0));
    decided(&collar, 0.1);
    // a floor under the shaft, nearer than the bore: a plane, and no cylinder
    let floor = format!("{shaft}{}{}bore cut b\n", disc("b", (0.0, 0.0), 20.0, -3.0, 10.0),
        disc("bore", (0.0, 0.0), 8.25, -0.05, 15.0));
    decided(&floor, 0.05);
    // a pin across the bore, its end a plane square to a radius: a pair with no closed form here.
    // Within what the facets can tell, it is never said to clear by the bore's figure
    // (joined to the wall once it is bored: a body's cuts take from all that is in union with it)
    let wall = sleeve("wall", (0.0, 0.0), 8.25, 0.0, 10.0);
    let pin = |d: f64| format!("{shaft}{wall}b := solid(wall)\nin std.side {{\npo := point\nfix((0, 5)) po\n\
        pc := radius(1mm) circle(center: po)\n}}\n\
        pin := solid(std.solids.Prism(face(pc), from: {}mm, to: 15mm))\npin union b\n", 8.0 + d);
    for d in [0.1, 0.2, 0.249, 0.2499] {
        let found = sound(&pin(d), d);
        assert_ne!(asked(&pin(d), "clear", &[0.25]), [Some(true)], "a pin at {d}");
        assert_eq!((found.first(), found.last()), (Some(&Some(true)), Some(&Some(false))), "{d}");
    }
}

#[test]
fn a_feature_farther_off_leaves_the_nominal_decided() {
    // a chamfered end, a keyway down the shaft and a hole across the sleeve's wall, none nearer
    let shaft = disc("a", (0.0, 0.0), 8.0, -5.0, 15.0);
    let bored = sleeve("b", (0.0, 0.0), 8.25, 0.0, 10.0);
    let key = "in std.top {\nk1 := point\nk2 := point\nk3 := point\nk4 := point\nfix((6, -1)) k1\n\
        fix((10, -1)) k2\nfix((10, 1)) k3\nfix((6, 1)) k4\n}\n\
        key := solid(std.solids.Prism(face(k1, k2, k3, k4, -> close), from: -20mm, to: 20mm))\n\
        key cut a\n";
    decided(&format!("{shaft}{key}{bored}"), 0.25);
    let oil = "in std.side {\npo := point\nfix((0, 5)) po\n\
        pc := radius(1mm) circle(center: po)\n}\n\
        oil := solid(std.solids.Prism(face(pc), from: 2mm, to: 30mm))\noil cut b\n";
    decided(&format!("{shaft}{bored}{oil}"), 0.25);
}

#[test]
fn a_fit_is_decided_at_its_own_figure() {
    let pair = |r: f64| format!("{}{}", disc("a", (0.0, 0.0), r, 0.0, 10.0),
        disc("b", (0.0, 0.0), 8.25, -5.0, 15.0));
    let gaps = about(0.25);
    let want: Vec<_> = gaps.iter().map(|g| Some(*g <= 0.25)).collect();
    assert_eq!(asked(&pair(8.0), "fits", &gaps), want);
    // held within by less than the facets can tell: the same reading says the containment
    let v = verdicts(&format!("{HEAD}{}claim every q in a: q in b\nclaim a clear(0mm) b\n",
        pair(8.2495)));
    assert_eq!(v[0].holds(), Some(true), "{}", solid_claim_text(&v[0]));
    assert_ne!(v[1].holds(), Some(true), "{}", solid_claim_text(&v[1]));
    // and one standing beside it is not in it
    let beside = format!("{}{}", disc("a", (13.2505, 0.0), 5.0, 0.0, 10.0),
        disc("b", (0.0, 0.0), 8.25, -5.0, 15.0));
    assert_ne!(asked(&beside, "fits", &[0.0]), [Some(true)]);
}

#[test]
fn a_nominal_gap_holds_at_every_pose_it_is_swept_through() {
    // the shaft turned in its bore about their axis: 0.25 at every sample, however its facets lie
    let src = format!("{HEAD}use std.motion (turns)\nparam t: Angle over (0deg, 90deg)\n\
        in std.front {{\n  construction pivot := vertical line(std.origin, hint((0, 10)))\n  \
        length(10mm) pivot\n}}\n{}{}swing := frame\nswing turns(1) pivot\nfix(value == t) swing\n\
        shown := a at swing\nclaim over t {{ shown clear(0.25mm) b }}\n\
        claim over t {{ shown clear(0.2501mm) b }}\n",
        disc("a", (0.0, 0.0), 8.0, 0.0, 10.0), sleeve("b", (0.0, 0.0), 8.25, 0.0, 10.0));
    let v = verdicts(&src);
    assert_eq!(v[0].outcome(), SolidOutcome::SampledSuccess, "{}", solid_claim_text(&v[0]));
    assert_eq!(v[1].outcome(), SolidOutcome::Refuted, "{}", solid_claim_text(&v[1]));
}

#[test]
fn a_lump_inside_the_other_is_no_clearance() {
    // two lumps, the first far off and the second wholly in the other solid: one point of the
    // first says nothing of the second
    let two = format!("{}{}within union a\n", disc("a", (0.0, 0.0), 1.0, 0.0, 1.0),
        disc("within", (50.0, 0.0), 1.0, 0.0, 1.0));
    let big = disc("b", (50.0, 0.0), 9.0, -9.0, 9.0);
    let v = verdicts(&format!("{HEAD}{two}{big}claim a clear(1mm) b\nclaim b clear(1mm) a\n"));
    for v in &v {
        assert_eq!(v.holds(), Some(false), "{}", solid_claim_text(v));
        assert!(v.measured().unwrap() < 0.0, "{}", solid_claim_text(v));
    }
    // nor where the lump within stands a hair inside the other's wall, under the faceting, which is
    // read by its faces and then finer: either would find the boundaries apart
    let snug = format!("{}{}within union a\n", disc("a", (0.0, 0.0), 1.0, 0.0, 1.0),
        disc("within", (50.0, 0.0), 8.9995, -5.0, 5.0));
    for (one, other) in [("a", "b"), ("b", "a")] {
        let v = verdicts(&format!("{HEAD}{snug}{big}claim {one} clear(0.0001mm) {other}\n"));
        assert_ne!(v[0].holds(), Some(true), "{}", solid_claim_text(&v[0]));
    }
}

#[test]
fn a_tight_running_fit_is_no_interference() {
    // the check of every pair reads the same gap: half a micrometre round, under any faceting
    let sk = solved(&format!("{HEAD}{}{}", disc("a", (0.0, 0.0), 8.0, 0.0, 10.0),
        sleeve("b", (0.0, 0.0), 8.0005, 0.0, 10.0))).sketch;
    let of = |n: &str| sk.solids.iter().position(|s| s.name == n).unwrap();
    let found = interference(&sk, &[of("a"), of("b")]);
    assert!(found.clear() && found.near == 1, "{found:?}");
}
