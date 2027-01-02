//! **`x at(along: l) d` is `x` slid the length `d` along `l`** (#1056): a solid, a point and a
//! frame read under the slide along a line or an axis, minted once per line as the turn about it is
//! (`motions::slide`), its instant a length — with no frame, so no unknown.
use crate::common::{at, at_path, close, parse, read, refused, text::solved};
use gcs_core::constraints::CKind;
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::model::SolidDef;
use gcs_core::program::Elaborated;
use gcs_core::solid::ApproximationPolicy;

/// A brick, drawn in the plan and 2 thick, and a line `up` that leans, three long over (1, 2, 2).
const BRICK: &str = "unit mm\nuse std\nuse std.solids (Prism)\nin std.top {\n  \
    c := fix((4mm, 5mm)) point\n  disc := radius(2mm) circle(center: c)\n}\n\
    brick := solid(Prism(face(disc), from: 0mm, to: 2mm))\n\
    o := fix((1mm, 1mm, 1mm)) point\nq := fix((2mm, 3mm, 3mm)) point\nup := line(o, q)\n";

/// The volume of the solid `name` and the corners of its bounds.
fn measured(e: &Elaborated, name: &str) -> (f64, [f64; 3], [f64; 3]) {
    let s = e.sketch.evaluated_solid(at_path(e, name).i(), ApproximationPolicy::Report)
        .unwrap_or_else(|m| panic!("`{name}`: {m}"));
    let b = s.world_bounds();
    (s.volume(), b.lo, b.hi)
}

/// **One brick stood many times** along an axis and up a drawn line, whichever way the length runs:
/// each copy the brick moved by its length, a placement of the one solid under the one slide along
/// its line, and nothing added to the drawing but the copies — no frame, no unknown and no row.
#[test]
fn a_solid_slid_along_a_line_is_one_part_placed() {
    let e = solved(&format!("{BRICK}repeat 5 as i {{ course := brick at(along: std.z) 7mm * i }}\n\
        repeat 3 as i {{ step := brick at(along: up) 6mm * i }}\n\
        down := brick at(along: std.z) -4mm\nagain := course[1] at(along: std.x) 1cm\n"));
    let brick = measured(&e, "brick");
    let moved = |name: &str, by: [f64; 3]| {
        let m = measured(&e, name);
        close(m.0, brick.0);
        for k in 0..3 {
            assert!((m.1[k] - brick.1[k] - by[k]).abs() < 1e-9
                    && (m.2[k] - brick.2[k] - by[k]).abs() < 1e-9, "{name}: {m:?} of {brick:?}");
        }
    };
    for i in 0..5 {
        moved(&format!("course[{i}]"), [0.0, 0.0, 7.0 * i as f64]);
    }
    for i in 0..3 {
        let d = 2.0 * i as f64;
        moved(&format!("step[{i}]"), [d, 2.0 * d, 2.0 * d]);
    }
    moved("down", [0.0, 0.0, -4.0]);
    moved("again", [10.0, 0.0, 7.0]);
    let bare = read(BRICK).sketch;
    assert_eq!(e.sketch.params.len(), bare.params.len());
    assert_eq!(e.sketch.frames.len(), bare.frames.len());
    assert_eq!(e.sketch.constraints.len(), bare.constraints.len());
    // the slides along `std.z`, `up` and `std.x`, one each
    assert_eq!(e.sketch.motions.iter().filter(|m| m.about).count(), 3);
    assert!(matches!(e.sketch.solids[at_path(&e, "course[4]").i()].def, SolidDef::Placed { .. }));
    // and one part in the cut list
    let parts = gcs_core::stock::cut_list(&e.sketch).unwrap();
    assert_eq!(parts.len(), 1, "{:?}", gcs_core::stock::text(&e.sketch, &parts));
}

/// **A copy slid has its other hand, and an image is slid** as any solid is.
#[test]
fn a_slide_and_a_mirror_image_compose() {
    let e = solved(&format!("{BRICK}course := brick at(along: std.z) 7mm\n\
        other := course mirrored(side)\nraised := other at(along: std.z) 7mm\n"));
    let (_, lo, hi) = measured(&e, "raised");
    for (got, want) in lo.into_iter().chain(hi).zip([-6.0, 3.0, 14.0, -2.0, 7.0, 16.0]) {
        assert!((got - want).abs() < 1e-9, "{lo:?} {hi:?}");
    }
}

/// **A point and a plane slid**: the point declared by name and one held there, the plane whole
/// and drawn in; the length in any unit, a bare number the document's.  What rides on a jointed
/// frame is slid from where it is drawn.
#[test]
fn a_point_and_a_plane_are_slid_along_a_line() {
    let e = solved(&format!("{BRICK}use std.motion (turns)\nx := fix((9mm, -4mm, 6mm)) point\n\
        P := x at(along: up) 6mm\nQ := point hint((9, -4, 0))\n\
        Q coincident x at(along: std.z) 1in\nB := x at(along: std.z) 7\nfloor := std.top at(along: std.z) 2.7m\n\
        in floor {{ f := fix((3mm, 4mm)) point }}\n\
        arm := frame\narm turns(1) std.z\nin arm {{ h := fix((3mm, 0mm, 0mm)) point }}\n\
        H := h at(along: std.z) 7mm\n"));
    for (name, want) in [("P", [11.0, 0.0, 10.0]), ("Q", [9.0, -4.0, 31.4]),
                         ("B", [9.0, -4.0, 13.0]), ("f", [3.0, 4.0, 2700.0]), ("H", [3.0, 0.0, 7.0])] {
        let p = at(&e, name);
        assert!((0..3).all(|k| (p[k] - want[k]).abs() < 1e-8), "{name}: {p:?} for {want:?}");
    }
    // in a document of inches a unit is an inch
    let e = solved("unit in\nuse std\nx := fix((1in, 2in, 3in)) point\n\
        X := x at(along: std.z) 25.4mm\n");
    assert!((at(&e, "X")[2] - 4.0).abs() < 1e-9, "{:?}", at(&e, "X"));
}

/// **The length may be an unknown** the drawing settles, and a parameter's number: a station stated
/// so carries its section straight up, and what it sweeps is the prism.
#[test]
fn the_length_is_solved_for_and_run() {
    let e = solved(&format!("{BRICK}param k: Length hint(5mm)\nx := fix((0mm, 0mm, 3mm)) point\n\
        X := x at(along: std.z) 2 * k\nY := x at(along: std.x) k\n\
        std.origin distance(9mm, along: std.z) X\n"));
    assert!((at(&e, "Y")[0] - 3.0).abs() < 1e-8, "{:?}", at(&e, "Y"));
    let e = solved(&format!("{BRICK}param s: Scalar over (0, 1)\n\
        st := std.top at(along: std.z) 10mm * s\n\
        in st {{\n  m := fix((4mm, 5mm)) point\n  \
        r := radius(2mm) circle(center: m)\n  sec := face(r)\n}}\n\
        post := solid({{ p | some s: p in sec at s }})\n"));
    let (v, lo, hi) = measured(&e, "post");
    assert!((v - 40.0 * std::f64::consts::PI).abs() < 0.05, "{v}");
    assert!(lo[2].abs() < 1e-9 && (hi[2] - 10.0).abs() < 1e-9, "{lo:?} {hi:?}");
}

/// **What is no slide is refused by name**: a number that is no length, a plane for a line, a frame
/// beside the line, a name nothing gives.
#[test]
fn what_is_no_slide_is_refused() {
    let said = "`at(along: std.z)` takes a length, and `7deg` is Angle";
    for x in ["brick", "o", "std.top"] {
        refused(&format!("{BRICK}n := {x} at(along: std.z) 7deg\n"), "E103", said, "7deg");
    }
    refused(&format!("{BRICK}n := o at(along: std.front) 7mm\n"), "E040",
            "`std.front` is a plane, and a slide is along a line or an axis", "std.front");
    refused(&format!("{BRICK}n := brick at(along: std.front) 7mm\n"), "E080",
            "`std.front` is a plane, and a slide is along a line or an axis", "std.front");
    for (at, needle) in [("along: std.z, seen_from: std.x", "`along:` is named alone"),
                         ("under: up, along: std.z", "`along:` is named alone"),
                         ("over: std.z", "or `along:` the line it is slid along, not `over:`")] {
        let (_, errs) = parse(&format!("n := brick at({at}) 7mm\n"));
        assert!(errs.iter().any(|e| e.message.contains(needle)), "{at}: {errs:?}");
    }
}

/// **It is said as it is written**: a statement prints back, and a row reads as the length along
/// the line's name, never as the roll the slide is read at.
#[test]
fn a_slide_is_said_as_the_length_it_is() {
    for line in ["course := brick at(along: std.z) 7mm * i",
                 "P coincident x at(along: up) -2.5mm"] {
        let (p, errs) = parse(line);
        assert!(errs.is_empty(), "{errs:?}");
        let mut out = String::new();
        gcs_core::syntax::write_stmt_to(&mut out, &p.root().body[0].kind).expect("printable");
        assert_eq!(out.trim_end(), line);
    }
    let mut e = read(&format!("{BRICK}P := o at(along: up) 6mm\nQ := o at(along: std.z) 3mm * 2\n\
        R := o at(along: std.z) 7\nT := o at(under: up) 90deg\n"));
    let said: Vec<String> = e.sketch.user_constraints().iter()
        .filter(|c| c.kind == CKind::CarriedPoint)
        .map(|c| gcs_core::io::describe_with(c, e.map.word_of(c.id),
                                             &|x| e.map.name_of(x).cloned())).collect();
    assert_eq!(said, ["P coincident o at(along: up) 6mm",
                      "Q coincident o at(along: std.z) 3mm * 2 = 6",
                      "R coincident o at(along: std.z) 7mm", "T coincident o at(under: up) 90deg"]);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
}

/// **A point is slid whatever it is a point of**: the standard origin, a plane's, a line's end,
/// one of an instance's, a slid point's own copy, and any of them handed to a component.
#[test]
fn a_point_of_anything_is_slid() {
    let e = solved(&format!("{BRICK}component Post() \
        gives (spine: line) {{\n  foot := fix((1, 2, 3)) point\n  \
        head := fix((1, 2, 9)) point\n  spine := line(foot, head)\n}}\n\
        component Lift(g: point) {{\n  top := g at(along: std.z) 5mm\n  \
        own := std.origin at(along: std.z) 2mm\n}}\n\
        post := Post()\norigin := std.origin at(along: std.z) 5mm\n\
        of_plane := std.top.origin at(along: std.x) 5mm\nof_line := up.p2 at(along: std.z) 5mm\n\
        again := of_line at(along: std.x) 1mm\nof_post := post.spine.p1 at(along: std.z) 5mm\n\
        given := Lift(std.origin)\nend := Lift(up.p1)\n\
        in std.front {{\n  seen := std.origin at(along: std.z) 4mm\n}}\n"));
    for (name, want) in [
        ("origin", [0.0, 0.0, 5.0]), ("of_plane", [5.0, 0.0, 0.0]), ("of_line", [2.0, 3.0, 8.0]),
        ("again", [3.0, 3.0, 8.0]), ("of_post", [1.0, 2.0, 8.0]), ("given.top", [0.0, 0.0, 5.0]),
        ("given.own", [0.0, 0.0, 2.0]), ("end.top", [1.0, 1.0, 6.0]), ("seen", [0.0, 0.0, 4.0]),
    ] {
        let p = e.sketch.world_point(at_path(&e, name).i());
        assert!((0..3).all(|k| (p[k] - want[k]).abs() < 1e-9), "`{name}`: {p:?}");
    }
}
