//! **No fill stands in the air past the face it is on** (#1915): the round, or the chamfer's flat, of a
//! concave edge whose face ends lower than the fill meets it, anywhere along the run, is refused by
//! that face, the one across the edge it ends at, and how low it is at its lowest; and of one that is
//! built, the solid itself is measured.  A fill past its face's edge shows its back there: a face of the
//! solid on the face's own plane, looking the other way, where the material was to be.
use crate::common::rounds::{exported, refused};
use crate::common::text::solved;
use gcs_core::brep::{geom::V, props, topo::Brep};

const HEAD: &str = "unit mm\nuse std\nuse std.solids (union, cut)\nuse std.rounds (round, chamfer)\n";

/// The area of `b`'s faces on the plane through `o` that look against `n`, the way the face a fill
/// stands on looks: the bare back of whatever stands past that face.
fn bare_back(b: &Brep, o: V, n: V) -> f64 {
    let dot = |a: V, b: V| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let long = dot(n, n).sqrt();
    b.faces().iter().filter(|f| f.surface.kind() == "plane" && f.surface.implicit(o).abs() < 1e-6
        && dot(f.outward_gradient(o), n) < -(1.0 - 1e-9) * long).map(|f| props::area(b, f)).sum()
}

/// The issue's rib on a barrel of 40: its end from (`foot`, 0) up to (100, 40.5), 0.5 proud in its
/// middle and 0.7 at its corners, where the barrel falls away from it; then `rest`.
fn rib(foot: f64, rest: &str) -> String {
    format!("{HEAD}in std.front {{\n  \
          sec := step(v: 40mm) (n0 := line) -> step(u: 140mm) (side := line) ->\n    \
            step(v: 0mm) (n1 := line) -> step(u: 0mm) (ax := line) -> close\n  \
          web := step(u: 40mm, v: 0mm) (r0 := line) -> step(v: 80mm) (r1 := line) ->\n    \
            step(u: 100mm, v: 40.5mm) (top := line) -> step(u: {foot}mm, v: 0mm) (end := line) -> close\n}}\n\
        nose := solid(std.solids.Revolution(face(sec), about: ax))\n\
        rib := solid(std.solids.Prism(face(web), from: -4mm, to: 4mm))\n\
        body := solid(nose)\nrib union body\n{rest}\n")
}

/// A plate, a rib 8 thick on it of the section `web`, and the foot of its side by `word`.
fn on_a_plate(web: &str, extra: &str, word: &str) -> String {
    format!("{HEAD}in std.front {{\n  \
          sec := step(u: 0mm, v: -5mm) (b0 := line) -> step(u: 60mm) (b1 := line) ->\n    \
            step(v: 0mm) (b2 := line) -> step(u: 0mm) (floor := line) -> close\n{web}}}\n\
        base := solid(std.solids.Prism(face(sec), from: -20mm, to: 20mm))\n\
        rib := solid(std.solids.Prism(web, from: -4mm, to: 4mm))\n\
        body := solid(base)\nrib union body\n{extra}body.rib.near {word} body.base.floor\n")
}

/// The rib of `on_a_plate` under a top from 5 up at x = 10 down to 0.5 at x = 50.
const SLOPING: &str = "  w := step(u: 10mm, v: 0mm) (r0 := line) -> step(v: 5mm) (r1 := line) ->\n    \
    step(u: 50mm, v: 0.5mm) (top := line) -> step(v: 0mm) (end := line) -> close\n  web := face(w)\n";

/// `src`'s `body` built, with nothing of it standing past the plane through `o` looking along `n`;
/// its volume.
fn stands(src: &str, o: V, n: V) -> f64 {
    let b = exported(&solved(src), "body");
    let back = bare_back(&b, o, n);
    assert_eq!(back, 0.0, "{back} mm² bare on the plane through {o:?}\n{src}");
    props::volume(&b)
}

/// `src`'s `body` refused, `short` short of its fill at its edge with `across`, `reaches` off the
/// other face.
fn too_low(src: &str, short: &str, across: &str, reaches: &str) {
    let why = refused(&solved(src), "body");
    let said = format!("than `{short}` can hold: `{short}` ends at its edge with `{across}` {reaches}mm off ");
    assert!(why.contains(&said), "{said}: {why}");
}

/// **The measure sees what the refusal is for**: a wall of 1.5 × 2 stood by hand past the rib's end,
/// 0.6 thick, on it below its top and in the air above it, shows as much of its back as is in the air.
#[test]
fn a_wall_stood_past_a_ribs_end_shows_its_back() {
    let lip = "in std.side {\n  l := step(u: -1mm, v: 39mm) line -> step(u: 1mm) line -> step(v: 42mm) line -> step(u: -1mm) line -> close\n}\n\
        lip := solid(std.solids.Prism(face(l), from: 100mm, to: 100.6mm))\nlip union body";
    let b = exported(&solved(&rib(100.0, lip)), "body");
    let back = bare_back(&b, [100.0, 0.0, 40.5], [1.0, 0.0, 0.0]);
    assert!((back - 3.0).abs() < 1e-9, "{back}");
    assert_eq!(bare_back(&exported(&solved(&rib(100.0, "")), "body"), [100.0, 0.0, 40.5], [1.0, 0.0, 0.0]), 0.0);
}

/// **The issue's table**: a ball the rib's end holds in its middle is built, to the volume it had; one
/// touching it between its middle's height and its corners', which was built with its back bare up to
/// 40 and its radius, is refused by the end, 0.5 up at its lowest, as one over its corners is, which was
/// told of their height.
#[test]
fn a_foot_past_a_ribs_end_lower_in_its_middle_than_at_its_corners_is_refused() {
    let foot = |r: f64| rib(100.0, &format!("body.rib round(r: {r}mm) body.nose"));
    for (r, want) in [(0.45, 713473.544685), (0.49, 713474.418314), (0.5, 713474.648079)] {
        let got = stands(&foot(r), [100.0, 0.0, 40.5], [1.0, 0.0, 0.0]);
        assert!((got - want).abs() < 1e-5, "{r}: {got}, {want} before");
    }
    for r in [0.51, 0.55, 0.6, 0.65, 0.69, 0.7, 2.0] {
        let why = refused(&solved(&foot(r)), "body");
        assert!(why.contains(&format!("its ball, of radius {r}mm, is larger than `rib.end` can hold: `rib.end` ends at its edge \
            with `rib.top` 0.5mm off `nose.side` at [100mm, 0mm, 40.5mm]")), "{r}: {why}");
    }
}

/// The same end's chamfer: its flat stood in the air as the round did.
#[test]
fn a_chamfer_past_a_ribs_end_lower_in_its_middle_is_refused() {
    let foot = |r: f64| rib(100.0, &format!("body.rib chamfer({r}mm) body.nose"));
    stands(&foot(0.45), [100.0, 0.0, 40.5], [1.0, 0.0, 0.0]);
    for r in [0.6, 0.65, 0.7, 2.0] {
        too_low(&foot(r), "rib.end", "rib.top", "0.5");
        assert!(refused(&solved(&foot(r)), "body").contains("its flat is wider than"), "{r}");
    }
}

/// The end leaning, its crease with the barrel no line or circle: the round is rolled and the flat
/// fitted, by the kernel, which asks the same of both. (A round of 0.4 its own field misreads there, before
/// and after: `disagrees with the field`.)
#[test]
fn a_foot_past_a_leaning_ribs_end_is_refused_whichever_word_it_is() {
    let n = [40.5, 0.0, -20.0];
    for word in ["round(r: 0.3mm)", "chamfer(0.4mm)"] {
        stands(&rib(80.0, &format!("body.rib.end {word} body.nose")), [100.0, 0.0, 40.5], n);
    }
    for word in ["round(r: 0.6mm)", "chamfer(0.6mm)", "round(r: 2mm)", "chamfer(2mm)"] {
        let why = refused(&solved(&rib(80.0, &format!("body.rib.end {word} body.nose"))), "body");
        assert!(why.contains("rib.end") && (why.contains("can hold")), "{word}: {why}");
    }
}

/// A side's foot along a top that slopes down under the fill, and along one that is an arc, high in
/// the middle and low at both corners: refused where the side is lowest; and built under that.
#[test]
fn a_foot_along_a_side_whose_top_comes_down_under_it_is_refused() {
    let arc = "  p := point\n  fix((10, 0)) p\n  q := point\n  fix((50, 0)) q\n  p1 := point\n  fix((10, 0.5)) p1\n  \
        q1 := point\n  fix((50, 0.5)) q1\n  o := point\n  fix((30, -47.5)) o\n  k0 := line(p, q)\n  end := line(q, q1)\n  \
        top := arc(center: o, start: q1, end: p1)\n  r1 := line(p1, p)\n  web := face(k0, end, top, r1)\n";
    for web in [SLOPING, arc] {
        for (small, large) in [("round(r: 0.4mm)", "round(r: 1mm)"), ("chamfer(0.4mm)", "chamfer(1mm)")] {
            let small = on_a_plate(web, "", small);
            for y in [-4.0, 4.0] {
                stands(&small, [30.0, y, 0.2], [0.0, y, 0.0]);
            }
            too_low(&on_a_plate(web, "", large), "rib.near", "rib.top", "0.5");
        }
    }
}

/// The mouth of a hole in the side, its rim 0.5 over the floor and clear of the run's ends: the side
/// goes on beyond it, and the fill would hang across it.
#[test]
fn a_foot_across_a_holes_mouth_is_refused() {
    let tall = SLOPING.replace("v: 0.5mm", "v: 5mm");
    let hole = "in std.front {\n  c := point\n  fix((20, 1)) c\n  k := circle(center: c)\n  fix(r == 0.5mm) k\n}\n\
        bore := solid(std.solids.Prism(face(k), from: -10mm, to: 10mm))\nbore cut body\n";
    let at = |r: f64| on_a_plate(&tall, hole, &format!("round(r: {r}mm)"));
    for y in [-4.0, 4.0] {
        stands(&at(0.3), [30.0, y, 0.2], [0.0, y, 0.0]);
    }
    for r in [0.8, 2.0] {
        too_low(&at(r), "rib.near", "bore.k", "0.5");
    }
}

/// A rib in a bore of 40 ends 0.5 from the wall in its middle, and at its corners nearer, the bore
/// coming round to it: refused by what the end is there.
#[test]
fn a_foot_in_a_bore_is_refused_by_its_ribs_corners() {
    let at = |r: f64| format!("{HEAD}in std.front {{\n  \
          sec := step(u: 0mm, v: 40mm) (n0 := line) -> step(v: 60mm) (n1 := line) ->\n    \
            step(u: 140mm) (out := line) -> step(v: 40mm) (n2 := line) -> close\n  \
          web := step(u: 40mm, v: 50mm) (r0 := line) -> step(v: 20mm) (r1 := line) ->\n    \
            step(u: 100mm, v: 39.5mm) (top := line) -> step(v: 50mm) (end := line) -> close\n}}\n\
        body := solid(std.solids.Revolution(face(sec), about: std.x))\n\
        rib := solid(std.solids.Prism(face(web), from: -4mm, to: 4mm))\nrib union body\n\
        body.rib round(r: {r}mm) body.n0\n");
    stands(&at(0.25), [100.0, 0.0, 39.8], [1.0, 0.0, 0.0]);
    for r in [0.4, 0.6] {
        too_low(&at(r), "rib.end", "rib.top", "0.298");
    }
}

/// A convex edge's round and flat take material off, and past the face's edge there is none: a wedge's
/// top edge, its side 5 tall at one end and 0.5 at the other, is cut to a flat of 2 across the side's
/// edge — what is left of the side is what it leaves, by the section's area at each `x`.
#[test]
fn a_convex_edge_over_a_side_that_comes_up_under_it_is_let_off() {
    let wedge = |word: &str| format!("{HEAD}in std.front {{\n  \
          web := step(u: 0mm, v: 0mm) (r2 := line) -> step(u: 40mm, v: 4.5mm) (bot := line) ->\n    \
            step(v: 5mm) (r1 := line) -> step(u: 0mm) (top := line) -> close\n}}\n\
        body := solid(std.solids.Prism(face(web), from: -10mm, to: 10mm))\n{word}\n");
    let cut = |word: &str| props::volume(&exported(&solved(&wedge(word)), "body"));
    // the stock 40 × 20 under 5 and 0.5, less `2h − h²/2` of the section where it is `h` ≤ 2 tall, 2 past it
    let tall = |a: f64, b: f64| (a + b) / 2.0;
    let part = |h: f64| h * h - h * h * h / 6.0;
    let (rate, short) = (4.5 / 40.0, 0.5);
    let want = 40.0 * 20.0 * tall(5.0, short) - ((part(2.0) - part(short)) / rate + 2.0 * (5.0 - 2.0) / rate);
    let got = cut("body.top chamfer(2mm) body.near");
    assert!((got - want).abs() < 1e-6, "{got}, {want}");
    assert!(cut("body.top round(r: 2mm) body.near") > got);
}
