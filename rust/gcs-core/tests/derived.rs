//! **Views and sections, derived** (Solvent §6.11) — issue #48, item 9.
//!
//! The claim under test is the one the V-twin's cylinder makes the case for: a part is written
//! once, and every view of it is a *question*.  So the gate is not that a derived view matches
//! some pixels, it is that it matches **what a draughtsman would have drawn by hand in the same
//! plane** — which is a thing this document can state, because `project` already says where the
//! images of one point in two views must land.

use gcs_core::{drawing, hidden};
use gcs_core::program::{elaborate, Elaborated};
use crate::common::parse;
use crate::common::pictures::{section, view};

fn read(src: &str) -> Elaborated {
    let (prog, errs) = parse(src);
    assert!(errs.is_empty(), "does not parse: {errs:?}\n{src}");
    let e = elaborate(&prog);
    assert!(
        e.ok(),
        "does not elaborate: {:?}\n{src}",
        e.errors().map(|d| d.message.clone()).collect::<Vec<_>>()
    );
    e
}

/// A 60 × 40 rectangle grounded in the front plane, and its face `sec`.
const RECT: &str = "\
unit mm
use std
use std.place (horizontal, vertical)
use std.solids (cut)
in std.front {
a := point
b := point hint((60, 0))
c := point hint((60, 40))
d := point hint((0, 40))
(ab := line(a, b)) -> (bc := line(b, c)) -> (cd := line(c, d)) -> (da := line(d, a)) -> close
horizontal ab
vertical bc
a distance(60) b
a distance(40) d
fix((0, 0)) a
}
sec := face(ab, bc, cd, da)
";

const UNIT: f64 = 0.05;

#[test]
fn projection_inputs_exclude_unrelated_geometry_and_include_solid_extents() {
    let mut e = read(&format!("{RECT}in std.front {{\nstray := point hint((20, 20))\n}}\n\
        block := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n"));
    view(&mut e, "block", "std.side");
    let original = hidden::inputs(&e.sketch);
    let picture = gcs_core::report::derived_json(&e.sketch, UNIT);
    let stray = e.map.ent_named("stray").unwrap().i();
    let x = e.sketch.points[stray].x as usize;
    e.sketch.params[x].value += 1.0;
    assert_eq!(hidden::inputs(&e.sketch), original);
    assert_eq!(gcs_core::report::derived_json(&e.sketch, UNIT), picture);

    let gcs_core::model::SolidDef::Prism { to, .. } = &mut e.sketch.solids[0].def
        else { panic!("the section is a prism") };
    to.value += 5.0;
    assert_ne!(hidden::inputs(&e.sketch), original);
    assert_ne!(gcs_core::report::derived_json(&e.sketch, UNIT), picture);
}

#[test]
fn projection_inputs_follow_view_poses_and_cutting_planes() {
    let mut e = read(&format!("{RECT}block := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n\
        slice := plane\nfix(origin == (0, -10, 0)) slice\nfix(dir == (1, 0, 0)) slice.u\nfix(dir == (0, 0, 1)) slice.v\n"));
    view(&mut e, "block", "std.side");
    section(&mut e, "block", "slice", "std.front");
    let before = hidden::inputs(&e.sketch);
    let picture = gcs_core::report::derived_json(&e.sketch, UNIT);
    let side = e.map.ent_named("std.side").unwrap().i();
    // along the side plane's u: out along its normal the picture would not move
    let y = e.sketch.frames[side].o[1] as usize;
    e.sketch.params[y].value += 5.0;
    let moved = hidden::inputs(&e.sketch);
    assert_ne!(moved, before);
    assert_ne!(gcs_core::report::derived_json(&e.sketch, UNIT), picture);
    // This is a spatial offset, not a parameter of the 2D drawing.
    let slice = e.map.ent_named("slice").unwrap().i();
    let mut o = e.sketch.basis(slice).o;
    o[2] += 2.0;
    e.sketch.set_plane_origin(slice, o);
    assert_ne!(hidden::inputs(&e.sketch), moved);
}

fn strokes(e: &Elaborated) -> Vec<hidden::Drawn> {
    hidden::layout(&e.sketch, UNIT)
}

fn near(a: (f64, f64), b: (f64, f64), tol: f64) -> bool {
    (a.0 - b.0).hypot(a.1 - b.1) <= tol
}

/// Is the segment `(p, q)` covered by one of the drawn strokes, within `tol`?
fn covered(v: &[hidden::Drawn], p: (f64, f64), q: (f64, f64), tol: f64) -> bool {
    v.iter().any(|d| {
        d.pts.windows(2).any(|w| {
            (near(w[0], p, tol) && near(w[1], q, tol)) || (near(w[0], q, tol) && near(w[1], p, tol))
        })
    })
}

#[test]
fn a_view_in_the_plane_a_face_was_drawn_in_is_the_face_itself() {
    // **the strongest thing a derived view can be held to**: extrude a face along its own
    // normal and look at it square on, and the outline that comes back is the outline that was
    // drawn — the same four corners, at the same coordinates in the plane.  Nothing here compares one
    // kernel against another; it compares the kernel against the drawing it was written over.
    let mut e = read(&format!("{RECT}block := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n"));
    view(&mut e, "block", "std.front");
    let v = strokes(&e);
    let tol = 1e-6;
    for (p, q) in [
        ((0.0, 0.0), (60.0, 0.0)),
        ((60.0, 0.0), (60.0, 40.0)),
        ((60.0, 40.0), (0.0, 40.0)),
        ((0.0, 40.0), (0.0, 0.0)),
    ] {
        assert!(covered(&v, p, q, tol), "the drawn edge {p:?}–{q:?} is in the derived view");
    }
    let seen: Vec<&hidden::Drawn> = v.iter().filter(|d| !d.hidden).collect();
    assert_eq!(seen.len(), 4, "four edges and no more: {:#?}", seen.iter().map(|d| &d.pts));
    assert!(!v.iter().any(|d| d.hidden), "nothing is behind anything, seen square on");
}

#[test]
fn a_bore_along_the_eye_is_two_hidden_lines_in_the_view_beside_it() {
    let src = format!(
        "{RECT}in std.front {{\no := point hint((30, 20))\n\
         a distance(30, along: u) o\na distance(20, along: v) o\n\
         hole := circle(center: o) hint(r: 8)\nradius(8) hole\n}}\nhole_f := face(hole)\n\
         stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))\nbore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\n\
         body := solid(stock)\nbore cut body\n"
    );
    let mut e = read(&src);
    view(&mut e, "body", "std.side");
    let v = strokes(&e);
    assert!(v.iter().any(|d| d.hidden), "the bore's walls are behind the block's face");
    // the block's outline in the right view is 30 across (its depth) and 40 tall (its height),
    // in the side plane's own coordinates, and every hidden line stands inside it
    let hidden_y: Vec<f64> =
        v.iter().filter(|d| d.hidden).flat_map(|d| d.pts.iter().map(|p| p.1)).collect();
    assert!(!hidden_y.is_empty());
    let lo = hidden_y.iter().cloned().fold(f64::INFINITY, f64::min);
    let hi = hidden_y.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    assert!(lo > 0.0 && hi < 40.0, "the bore is inside the block: {lo}..{hi}");
    // and it is 16 across, which is the bore's own diameter — the number the sheet never wrote
    // in this view and would have had to keep in step by hand
    assert!((hi - lo - 16.0).abs() < 0.2, "the bore reads its own diameter: {}", hi - lo);
}

#[test]
fn a_cylinder_is_two_lines_at_every_zoom() {
    // the draughtsman's rule, and the reason `smooth` exists: a round surface is drawn by its
    // silhouette, never by the facets the kernel happens to have cut it into
    let src = format!(
        "{RECT}in std.front {{\no := point hint((30, 20))\n\
         a distance(30, along: u) o\na distance(20, along: v) o\n\
         rim := circle(center: o) hint(r: 10)\nradius(10) rim\n}}\nrf := face(rim)\n\
         cyl := solid(std.solids.Prism(rf, from: -25mm, to: 0))\n"
    );
    let mut e = read(&src);
    view(&mut e, "cyl", "std.side");
    for unit in [2.0, 0.5, 0.05] {
        let v = hidden::layout(&e.sketch, unit);
        let sil = v.iter().filter(|d| d.silhouette).count();
        assert_eq!(sil, 2, "two silhouettes at unit {unit}, and got {sil}");
        // its two rims are seen edge-on and are one line each; nothing else is drawn
        assert!(v.len() <= 6, "a cylinder from the side is a rectangle, at unit {unit}: {}", v.len());
    }
}

#[test]
fn a_section_shows_the_cut() {
    let src = format!(
        "{RECT}in std.front {{\no := point hint((30, 20))\n\
         a distance(30, along: u) o\na distance(20, along: v) o\n\
         hole := circle(center: o) hint(r: 8)\nradius(8) hole\n}}\nhole_f := face(hole)\n\
         stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))\nbore := solid(std.solids.Prism(hole_f, from: -30mm, to: 0))\n\
         body := solid(stock)\nbore cut body\n"
    );
    let mut e = read(&src);
    section(&mut e, "body", "std.front", "std.front");
    let v = strokes(&e);
    assert!(!v.is_empty(), "a section of a bored block draws something");
    // the cut is at the block's own near face, so what it shows is the outline and the bore
    let xs: Vec<f64> = v.iter().flat_map(|d| d.pts.iter().map(|p| p.0)).collect();
    let lo = xs.iter().cloned().fold(f64::INFINITY, f64::min);
    let hi = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    assert!(lo > -0.001 && hi < 60.001, "the cut is the size of the part: {lo}..{hi}");
}

#[test]
fn a_section_is_drawn_in_a_view_parallel_to_its_cut() {
    // the rule is the drawing's, which refuses a cut across the view it is drawn in: it shows no
    // true shape
    let e = read(&format!("{RECT}block := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n"));
    let models = std::collections::BTreeMap::from([(
        "m".into(), drawing::Model { sketch: &e.sketch, names: &e.map })]);
    let sheet = |dir: &str| drawing::render(&drawing::parse(&format!(
        "model m from \"part.sv\" sheet s {{ section v(m.block) from {dir} cut front \
         at (50, 50) }}")).unwrap(), &models, None);
    assert!(sheet("front").is_ok());
    let said = sheet("right").unwrap_err().message;
    assert!(said.contains("viewed parallel to its cutting plane"), "{said}");
}

#[test]
fn a_part_carries_no_views_and_a_sheet_asks_for_them() {
    // issue #48, item 9, as an accounting: the solid is the design, and each picture is one
    // question.  No `Int` draw flag, no second copy of the geometry, no `project` to keep in
    // step — which is the sixty lines `vtwin/cylinder.sv` spent on its two extra views
    let mut e = read(&format!("{RECT}block := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n"));
    view(&mut e, "block", "std.front");
    view(&mut e, "block", "std.side");
    assert_eq!(e.sketch.derived.len(), 2, "two pictures of one solid");
    assert_eq!(e.sketch.solids.len(), 1, "written once");
    // each in its own plane's coordinates: where the sheet puts them is the drawing's
    let v = strokes(&e);
    assert!(v.iter().any(|d| d.of == 0) && v.iter().any(|d| d.of == 1), "both drawn");
}
