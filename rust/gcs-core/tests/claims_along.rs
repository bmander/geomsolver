//! **A claim of every point of a curve, or of some** (§9.7, #1669): `claim every q in path: q
//! distance(<= 2mm) l`, proved over the whole curve, refuted at a place it names, or said to be
//! neither.  It moves nothing.
use gcs_core::diagnose::{diagnose, Diagnosis, DiagnoseOptions};
use gcs_core::program::Elaborated;
use gcs_core::report::{claims_along_texts, diagnosis_json};
use gcs_core::solve::ranged::proved::{Judged, Outcome};

use crate::common::{refused, text::solved};

fn diagnosed(src: &str) -> (Elaborated, Diagnosis) {
    let mut e = solved(src);
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    (e, d)
}

/// `head` with each of `lines` after it, claimed: what each came to, in order.
fn judged(head: &str, lines: &[String]) -> Vec<Judged> {
    let claims: String = lines.iter().map(|l| format!("claim {l}\n")).collect();
    let (_, d) = diagnosed(&format!("{head}{claims}"));
    assert_eq!(d.claims_along.len(), lines.len());
    d.claims_along
}

/// The bound a hair inside the curve's own farthest and nearest is proved, and one a hair outside
/// refuted, of every point and of some: `far` and `near` are how far `on` goes from `from`.
fn told_to_a_hair(head: &str, on: &str, from: &str, [near, far]: [f64; 2]) {
    let hair = 1e-3;
    // nothing is nearer than nought, and no bound says so
    let line = |q: &str, b: &str, v: f64| {
        let v = v.max(0.0);
        format!("{q} q in {on}: q distance({b} {v}mm) {from}")
    };
    let lines = [
        line("every", "<=", far + hair), line("every", ">=", near - hair),
        line("some", "<=", near + hair), line("some", ">=", far - hair),
        line("every", "<=", far - hair), line("every", ">=", near + hair),
        line("some", "<=", near - hair), line("some", ">=", far + hair),
    ];
    for (k, (j, line)) in judged(head, &lines).iter().zip(&lines).enumerate() {
        if near == 0.0 && k == 6 {
            continue;
        }
        let want = if k < 4 { Outcome::Holds } else { Outcome::Broken };
        assert_eq!(j.outcome, want, "{line}: {:?}", j.place);
        let p = j.place.unwrap();
        let edge = if line.contains("<=") == line.contains("every") { far } else { near };
        assert!((p.reading - edge).abs() < 1e-5, "{line}: {p:?}");
        if k >= 4 {
            assert!((p.over - hair).abs() < 1e-5, "{line}: {p:?}");
        }
    }
}

const PAGE: &str = "unit mm\nuse std\nuse std.sets\nin std.front {\n  a := fix((0, 0)) point\n  b := fix((40, 0)) \
                    point\n  far := fix((60, 0)) point\n  c := fix((20, -30)) point\n  k := \
                    circle(center: c)\n  radius(5mm) k\n  l := line(a, b)\n  p := fix((10, 9)) \
                    point\n  w := fix((30, 9)) point\n  bow := spline(a, p, w, b)\n}\n";

/// A segment, a circle and a spline, in a plane and in space.
#[test]
fn a_drawn_curve_is_told_to_a_hair() {
    told_to_a_hair(PAGE, "std.sets.Segment(a, b)", "far", [20.0, 60.0]);
    told_to_a_hair(PAGE, "k", "l", [25.0, 35.0]);
    let off = 40f64.hypot(30.0);
    told_to_a_hair(PAGE, "k", "far", [off - 5.0, off + 5.0]);
    // a cubic of heights 0, 9, 9, 0 is at 3·9·t(1−t), its most 6.75
    told_to_a_hair(PAGE, "bow", "std.x", [0.0, 6.75]);
    // across the line it is measured from, whose distance is a magnitude
    let across = PAGE.replace("  bow :=", "  deep := fix((30, -18)) point\n  r := line(p, deep)\n  bow :=");
    told_to_a_hair(&across, "std.sets.Segment(p, deep)", "l", [0.0, 18.0]);
    let space = "unit mm\nuse std\na := fix((0, 0, 0)) point\nb := fix((10, 9, 12)) point\nc := \
                 fix((30, 9, 12)) point\nd := fix((40, 0, 0)) point\nbow := spline(a, b, c, d)\nl := \
                 line(a, d)\n";
    told_to_a_hair(space, "bow", "l", [0.0, 11.25]);
}

/// A crank's pin about the centre and from a point off it: a trace in its plane.
const CRANK: &str = "unit mm\nuse std\nparam t: Angle over (0deg, 90deg)\nin std.front {\n  o := \
                     fix((0, 0)) point\n  far := fix((30, 0)) point\n  p := point hint((10, 0))\n  \
                     arm := line(o, p)\n  length(10mm) arm\n  g := line(o, far)\n  g angle(t) arm\n}\n\
                     path := trace(p over t)\n";

#[test]
fn a_trace_is_told_to_a_hair() {
    told_to_a_hair(CRANK, "path", "far", [20.0, 1000f64.sqrt()]);
}

/// A helix of a radius 10, a rise 30: a trace in space, its two ends the nearest and the farthest
/// from the centre.
#[test]
fn a_trace_in_space_is_told_to_a_hair() {
    let helix = "unit mm\nuse std\nin std.top {\n  o := fix((0, 0)) point\n  x1 := fix((10, 0)) point\n\
                 \x20 y1 := fix((0, 10)) point\n}\nz1 := fix((0, 0, 10)) point\nxl := line(o, x1)\nyl := \
                 line(o, y1)\nzl := line(o, z1)\ncomponent Helix(o: point, x: line, y: line, z: line, \
                 u: Scalar) \
                     gives (p: point) {\n  p := point hint((10mm * cos(360deg * u), 10mm * sin(360deg * u), \
                 30mm * u))\n  o distance(10mm * cos(360deg * u), along: x) p\n  o distance(10mm * \
                 sin(360deg * u), along: y) p\n  o distance(30mm * u, along: z) p\n}\nhelix := \
                 trace(Helix(o, xl, yl, zl).p over u in (0, 1))\n";
    told_to_a_hair(helix, "helix", "o", [10.0, 1000f64.sqrt()]);
    told_to_a_hair(helix, "helix", "zl", [10.0, 10.0]);
}

/// **The band documents, claimed as they are stated**: each is moved to keep its band, and the same
/// band claimed is proved.  A hair narrower it is refuted.
#[test]
fn a_band_stated_and_the_same_band_claimed_agree() {
    for (src, bands) in [
        (include_str!("../../examples/generation/level_stride.sv"), 1),
        (include_str!("../../examples/generation/flattest_stride.sv"), 2),
    ] {
        let stated: Vec<&str> = src.lines().filter(|l| l.starts_with("every q in ")).collect();
        assert_eq!(stated.len(), bands);
        let claims: String = stated.iter().map(|l| format!("claim {l}\n")).collect();
        let (e, d) = diagnosed(&format!("{src}\n{claims}"));
        assert!(d.bounds_violated.is_empty());
        assert_eq!(d.claims_along.len(), bands);
        for j in &d.claims_along {
            assert_eq!(j.outcome, Outcome::Holds, "{:?}", claims_along_texts(&e.sketch, &d, &e.map));
            assert!(d.claims_theorem.contains(&j.id));
        }
    }
    let level = include_str!("../../examples/generation/level_stride.sv");
    let (_, d) = diagnosed(&format!(
        "{level}\nclaim every q in path: ground distance(in: (0mm, 0.249mm), along: std.z) q\n"));
    assert_eq!(d.claims_along[0].outcome, Outcome::Broken);
    assert!((d.claims_along[0].place.unwrap().over - 1e-3).abs() < 1e-4);
}

/// The place that breaks it is named, with what is measured there and by how much.
#[test]
fn a_refuted_claim_names_the_place() {
    let (e, d) = diagnosed(&format!("{CRANK}claim every q in path: q distance(<= 30mm) far\n"));
    assert_eq!(claims_along_texts(&e.sketch, &d, &e.map),
               ["claim every q in path: q distance(<= 30mm) far — refuted: 31.6228mm at (0mm, 0mm, \
                 10mm), 1.62278mm past its edge"]);
    assert_eq!(d.claims_violated.len(), 1);
    let (e, d) = diagnosed(&format!("{CRANK}claim some q in path: q distance(<= 19mm) far\n"));
    assert_eq!(claims_along_texts(&e.sketch, &d, &e.map),
               ["claim some q in path: q distance(<= 19mm) far — refuted, proved all along `path`: \
                 nearest it 20mm at (10mm, 0mm, 0mm), 1mm past its edge"]);
}

/// **A curve whose bound is not proved says so**, and is in no list of claims that hold: one that
/// states a rate, however far off its edge is.  One place refutes it all the same.
#[test]
fn what_is_not_proved_is_said_and_does_not_pass() {
    let src = include_str!("../../examples/rates/clothoid.sv");
    let claim = |r: &str| diagnosed(&format!(
        "{src}\nzz := fix((0, 0, 0)) point\nclaim every q in transition: q distance(<= {r}) zz\n"));
    let (e, d) = claim("10m");
    let said = claims_along_texts(&e.sketch, &d, &e.map);
    assert!(said[0].contains(" — not proved: it states a rate"), "{said:?}");
    let id = d.claims_along[0].id;
    assert!(!d.claims_theorem.contains(&id) && !d.claims_violated.contains(&id)
        && !d.claims_consuming.contains(&id));
    let json = diagnosis_json(&e.sketch, &d).dump(None);
    assert!(json.contains("\"holds\":null,\"why\":\"it states a rate"), "{json}");
    assert_eq!(claim("20mm").1.claims_along[0].outcome, Outcome::Broken);
}

/// **A spike no sample falls on**: a curve level but for a rise a ten-thousandth of its run wide,
/// between two of the places it is read at, is not said to be level.
#[test]
fn a_spike_between_the_samples_is_found() {
    let spike = |at: &str| format!(
        "unit mm\nuse std\ncomponent Spike(o: point, u: Scalar) gives (p: point) {{\n  p := point(x: 100mm * u, y: 5mm / \
         (1 + ((u - {at}) * 20000)^2))\n}}\nin std.front {{\n  o := fix((0, 0)) point\n}}\ns := \
         trace(Spike(o).p over u in (0, 1))\nclaim every q in s: q distance(<= 1mm) std.x\n");
    for at in ["0.3021", "0.61", "0.9479"] {
        let (_, d) = diagnosed(&spike(at));
        let j = &d.claims_along[0];
        assert_eq!(j.outcome, Outcome::Broken, "{at}: {j:?}");
        assert!((j.place.unwrap().at - at.parse::<f64>().unwrap()).abs() < 1e-3, "{at}: {j:?}");
    }
}

/// It moves nothing and takes nothing: the drawing is the one it is without it, a claim it breaks
/// included, and the same bound stated moves it.
#[test]
fn a_claim_moves_nothing() {
    let bow = "unit mm\nuse std\nin std.front {\n  o := fix((0, 0)) point\n  c := fix((60, 0)) point\n\
               \x20 g := line(o, c)\n  a := point hint((20, 25))\n  b := point hint((40, -5))\n  path := \
               spline(o, a, b, c)\n}\n";
    let (bare, d0) = diagnosed(bow);
    let (e, d) = diagnosed(&format!("{bow}claim every q in path: q distance(<= 4mm) g\n"));
    assert_eq!(d.claims_along[0].outcome, Outcome::Broken);
    assert!(d.bounds_violated.is_empty());
    assert_eq!((d.dof, d.status), (d0.dof, d0.status));
    for n in ["a", "b"] {
        assert_eq!(crate::common::at(&e, n), crate::common::at(&bare, n));
    }
    // and stated after a claim, on the next line, it is stated
    let (e, d) = diagnosed(&format!("{bow}claim every q in path: q distance(<= 4mm) g\nevery q in \
                                     path: q distance(<= 4mm) g\n"));
    assert_eq!(d.claims_along[0].outcome, Outcome::Holds);
    assert_ne!(crate::common::at(&e, "a"), crate::common::at(&bare, "a"));
}

/// Printed as written, carried by JSON, and lifted back.
#[test]
fn the_claim_goes_round() {
    for line in ["claim every q in bow: q distance(<= 9mm) l", "claim some q in bow: far distance(<= 35mm) q",
                 "claim every q in k: a distance(in: (1mm, 90mm)) q"] {
        let src = format!("{PAGE}{line}\n");
        let (mut prog, errs) = crate::common::parse(&src);
        assert!(errs.is_empty(), "{errs:?}");
        let printed = gcs_core::syntax::render_flat(&mut prog).unwrap().to_string();
        assert!(printed.contains(line) && !printed.contains('#'), "{printed}");
        let (e, d) = diagnosed(&src);
        assert_eq!(d.claims_along[0].outcome, Outcome::Holds);
        let mut back = gcs_core::io::from_json(&gcs_core::io::to_json(&e.sketch)).unwrap();
        let again = diagnose(&mut back, DiagnoseOptions::default());
        assert_eq!(again.claims_along[0].outcome, Outcome::Holds, "{line}");
        let lifted = gcs_core::program::dumps(&e.sketch);
        assert!(lifted.contains("claim every") || lifted.contains("claim some"), "{lifted}");
        let (_, d) = diagnosed(&lifted);
        assert_eq!(d.claims_along[0].outcome, Outcome::Holds, "{lifted}");
    }
}

/// What is no bound along a curve is refused as it is stated, once; containment is still what
/// `claim every q in a: q in b` is; and a claim's own block draws by equations, never a bound.
#[test]
fn what_is_no_claim_along_a_curve_is_refused() {
    let no = |line: &str, needle: &str, at: &str| {
        refused(&format!("{PAGE}{line}\n"), "E040", needle, at);
    };
    no("claim every q in k: q distance(4mm) far", "is a bound", "q distance(4mm) far");
    no("claim {\n  a distance(<= 4mm) far\n}", "a bound states none", "a distance(<= 4mm) far");
    no("claim {\n  some q in k: q distance(<= 4mm) far\n}", "is claimed by itself",
       "q distance(<= 4mm) far");
    let src = format!("{PAGE}claim every q in far: q distance(<= 4mm) a\n");
    let (prog, _, _) = gcs_core::library::parse_linked(&src);
    let said: Vec<String> =
        gcs_core::program::elaborate(&prog).diags.into_iter().map(|d| d.message).collect();
    assert!(said.len() == 1 && said[0].contains("this is a point"), "{said:?}");
}

/// **A line's own points are named as the segment they are** (#1922): the reading along
/// `std.sets.Segment(a, b)`, or along a set named, speaks of it as the author wrote it — no name
/// for the line its body draws, no line about the segment's own ends, nothing not drawn.
#[test]
fn a_segment_is_read_in_the_authors_words() {
    const AB: &str = "use std\nuse std.sets\nin std.front {\n  a := point hint((0, 0))\n  \
        b := point hint((40, 0))\n  fix((0mm, 0mm)) a\n  fix((40mm, 0mm)) b\n}\n";
    let said = |lines: &str| {
        let (e, d) = diagnosed(&format!("{AB}{lines}"));
        let mut lines = gcs_core::report::ranged_texts(&e.sketch, &e.map);
        lines.extend(gcs_core::report::set_texts(&e.sketch, &|r| e.map.said(r)));
        (lines.join("\n"), claims_along_texts(&e.sketch, &d, &e.map))
    };
    let (report, claims) = said("claim every q in std.sets.Segment(a, b): q distance(<= 41mm) a\n\
        claim every q in std.sets.Segment(a, b): q distance(<= 31mm) a\n");
    assert_eq!(claims, [
        "claim every q in std.sets.Segment(a, b): q distance(<= 41mm) a — holds, proved all along \
         `std.sets.Segment(a, b)`: at its nearest to breaking 40mm at (40mm, 0mm, 0mm)",
        "claim every q in std.sets.Segment(a, b): q distance(<= 31mm) a — refuted: 40mm at (40mm, \
         0mm, 0mm), 9mm past its edge"]);
    assert!(!report.contains("L0") && !report.contains("not drawn"), "{report}");
    let (report, claims) = said("s := std.sets.Segment(a, b)\n\
        claim some q in s: q distance(<= 1mm) b\nevery q in s: q distance(<= 42mm) a\n");
    assert_eq!(claims, ["claim some q in s: q distance(<= 1mm) b — holds, proved: 0mm at (40mm, \
                         0mm, 0mm)"]);
    assert!(report.contains("every q in s: q distance(<= 42mm) a holds"), "{report}");
    assert!(!report.contains("s.l") && !report.contains("not drawn"), "{report}");
    // some of it is written in place as all of it is, and a second statement with it
    let (_, claims) = said("claim every q in std.sets.Segment(a, b): q distance(<= 41mm) a\n\
        claim some q in std.sets.Segment(a, b): q distance(<= 1mm) b\n");
    assert_eq!(claims[1], "claim some q in std.sets.Segment(a, b): q distance(<= 1mm) b — holds, \
                           proved: 0mm at (40mm, 0mm, 0mm)");
}
