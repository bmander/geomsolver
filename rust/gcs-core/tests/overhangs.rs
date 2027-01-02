//! **No fill stands in the air past the face it is on** (#1915): the chamfer's flat of a concave edge whose
//! face ends lower than the fill meets it, anywhere along the run, is refused by that face, the one across
//! the edge it ends at, and how low it is at its lowest; so is a round no edge holds all its run, and one an
//! edge does hold is built to it (#1931); and of what is built, the solid itself is measured.  A fill past
//! its face's edge shows its back there: a face of the solid on the face's own plane, looking the other
//! way, where the material was to be.
use crate::common::rounds::{exported, refused};
use crate::common::text::solved;
use crate::edge_held::{held_under, hung};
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

/// What a ball of `r` leaves past a square end at x = 100 across the barrel of 40, 8 wide and 40.5 up: its
/// centre on the cylinder `r` off the barrel, and `r` off the end or, past it, its top edge (`hung`).
pub fn past_the_end(r: f64) -> f64 {
    let up = |y: f64, big: f64| (big * big - y * y).sqrt();
    let out = |y: f64| { let over = (up(y, 40.0 + r) - 40.5).max(0.0); (r * r - over * over).sqrt() };
    // (the ball over `y` of its centre touches the barrel at `y` less its share of the radius)
    hung(r, [-4.0, 4.0], &|y| out(y * (40.0 + r) / 40.0), &|y, _| up(y, 40.0), &|y| [y, out(y), up(y, 40.0 + r)])
}

/// **The issue's table**: a ball the rib's end holds in its middle is built, to the volume it had; one
/// touching it between its middle's height and its corners', which was built with its back bare up to
/// 40 and its radius and then refused (#1915), rests on the end's top edge in the middle and touches the
/// end beside it, as one over its corners rests on the edge all along (#1931).  One touching the end 5 µm
/// over its corners is held by the edge to just past them, and by the end from there until its own section
/// is past the rib's side (#1957).
#[test]
fn a_foot_past_a_ribs_end_lower_in_its_middle_than_at_its_corners_is_held_by_its_edge() {
    let foot = |on: &str, r: f64| rib(100.0, &format!("{on} round(r: {r}mm) body.nose"));
    for (r, want) in [(0.45, 713473.544685), (0.49, 713474.418314), (0.5, 713474.648079)] {
        let got = stands(&foot("body.rib", r), [100.0, 0.0, 40.5], [1.0, 0.0, 0.0]);
        assert!((got - want).abs() < 1e-5, "{r}: {got}, {want} before");
    }
    let bare = props::volume(&exported(&solved(&rib(100.0, "")), "body"));
    for r in [0.51, 0.55, 0.6, 0.65, 0.69, 0.7, 0.705, 0.75, 2.0] {
        let [all, near, far, high, end] = ["body.rib", "body.rib.near", "body.rib.far", "body.rib.r1", "body.rib.end"]
            .map(|on| stands(&foot(on, r), [100.0, 0.0, 40.5], [1.0, 0.0, 0.0]) - bare);
        let want = past_the_end(r);
        assert!((end - want).abs() < 3e-5, "{r}: {end}, {want} by its balls");
        assert!((all - near - far - high - end).abs() < 1e-5, "{r}: {all} all round, {near}, {far}, {high} and {end} by its runs");
    }
}

/// The longest leg a refused chamfer says `short` holds (#1969).
pub fn leg_said(why: &str, short: &str) -> f64 {
    let said = format!("a leg on `{short}` of no more than ");
    let at = why.find(&said).unwrap_or_else(|| panic!("no leg said: {why}")) + said.len();
    why[at..].split(' ').next().unwrap().trim_end_matches("mm").parse().unwrap_or_else(|e| panic!("{e}: {why}"))
}

/// The same end's chamfer: its flat stood in the air as the round did.  A chamfer states its legs, and the leg the
/// refusal says would fit is one that does (#1969).
#[test]
fn a_chamfer_past_a_ribs_end_lower_in_its_middle_is_refused() {
    let foot = |r: f64| rib(100.0, &format!("body.rib chamfer({r}mm) body.nose"));
    stands(&foot(0.45), [100.0, 0.0, 40.5], [1.0, 0.0, 0.0]);
    for r in [0.6, 0.65, 0.7, 2.0] {
        too_low(&foot(r), "rib.end", "rib.top", "0.5");
        let why = refused(&solved(&foot(r)), "body");
        assert!(why.contains("its flat is wider than") && why.contains("A chamfer states its legs"), "{r}: {why}");
        assert_eq!(leg_said(&why, "rib.end"), 0.5, "{why}");
    }
    stands(&foot(0.5), [100.0, 0.0, 40.5], [1.0, 0.0, 0.0]);
}

/// The end leaning, its crease with the barrel no line or circle: the round is rolled and the flat
/// fitted, by the kernel, which asks the same of both.  A round its edge holds, in its middle (0.4) or all
/// along, is what its balls leave (integrated apart, over columns square to the end, to 2e-4: #1931; by
/// rows along the rib to 1e-5, those of 0.6 and over: #1957), however much higher than its radius it would
/// touch the end; a flat its edge ends under is refused.
#[test]
fn a_foot_past_a_leaning_ribs_end_is_held_by_its_edge_and_a_flat_refused() {
    let n = [40.5, 0.0, -20.0];
    let end = |word: &str| rib(80.0, &format!("body.rib.end {word} body.nose"));
    let bare = props::volume(&exported(&solved(&rib(80.0, "")), "body"));
    stands(&end("chamfer(0.4mm)"), [100.0, 0.0, 40.5], n);
    for (r, want, within) in [(0.3, 0.42806, 2e-4), (0.4, 0.74755, 2e-4), (0.5, 1.03218, 2e-4), (0.6, 1.242986, 2e-5),
        (1.0, 1.797076, 2e-5), (2.0, 2.623232, 2e-5)] {
        let got = stands(&end(&format!("round(r: {r}mm)")), [100.0, 0.0, 40.5], n) - bare;
        assert!((got - want).abs() < within, "{r}: {got}, {want} by its balls");
    }
    for word in ["chamfer(0.6mm)", "chamfer(2mm)"] {
        let why = refused(&solved(&end(word)), "body");
        assert!(why.contains("rib.end") && (why.contains("can hold")), "{word}: {why}");
        let fits = leg_said(&why, "rib.end");
        assert!(fits > 0.4, "{word}: {why}");
        stands(&end(&format!("chamfer({fits}mm)")), [100.0, 0.0, 40.5], n);
    }
}

/// A side's foot along a top that slopes down under the fill, and along one that is an arc, high in
/// the middle and low at both corners: a flat is refused where the side is lowest, and built under that; a
/// ball goes from the side onto its edge, `over` past it at each `x`, and is built to what it leaves (#1931).
#[test]
fn a_foot_along_a_side_whose_top_comes_down_under_it_is_held_by_its_edge() {
    let arc = "  p := point\n  fix((10, 0)) p\n  q := point\n  fix((50, 0)) q\n  p1 := point\n  fix((10, 0.5)) p1\n  \
        q1 := point\n  fix((50, 0.5)) q1\n  o := point\n  fix((30, -47.5)) o\n  k0 := line(p, q)\n  end := line(q, q1)\n  \
        top := arc(center: o, start: q1, end: p1)\n  r1 := line(p1, p)\n  web := face(k0, end, top, r1)\n";
    let sloping = |x: f64| ((x - 10.0) * 4.5 + (1.0 - 5.0) * 40.0) / 4.5f64.hypot(40.0);
    let arched = |x: f64| (x - 30.0).hypot(48.5) - 20f64.hypot(48.0);
    let cases: [(&str, &dyn Fn(f64) -> f64); 2] = [(SLOPING, &sloping), (arc, &arched)];
    for (web, over) in cases {
        let side = |word: &str| [-4.0, 4.0].map(|y| stands(&on_a_plate(web, "", word), [30.0, y, 0.2], [0.0, y, 0.0]))[0];
        side("round(r: 0.4mm)");
        side("chamfer(0.4mm)");
        too_low(&on_a_plate(web, "", "chamfer(1mm)"), "rib.near", "rib.top", "0.5");
        let sharp = on_a_plate(web, "", "round(r: 1mm)").replace("body.rib.near round(r: 1mm) body.base.floor\n", "");
        let got = side("round(r: 1mm)") - props::volume(&exported(&solved(&sharp), "body"));
        let want = held_under(1.0, &|x| (1.0 - over(x).max(0.0).powi(2)).sqrt(), [10.0, 50.0]);
        assert!((got - want).abs() < 2e-5, "{got}, {want} by its balls");
    }
}

/// The mouth of a hole in the side, its rim from 0.5 over the floor to 1.5 and clear of the run's ends: a
/// ball lower than its middle rests on the rim under it, the side whole below (#1931); a higher one is
/// held, where it is, by the rim over the mouth, and its fill would hang across it: refused.
#[test]
fn a_foot_across_a_holes_mouth_is_held_by_the_rim_under_it_alone() {
    let tall = SLOPING.replace("v: 0.5mm", "v: 5mm");
    let hole = "in std.front {\n  c := point\n  fix((20, 1)) c\n  k := circle(center: c)\n  fix(r == 0.5mm) k\n}\n\
        bore := solid(std.solids.Prism(face(k), from: -10mm, to: 10mm))\nbore cut body\n";
    let at = |r: f64| on_a_plate(&tall, hole, &format!("round(r: {r}mm)"));
    for y in [-4.0, 4.0] {
        stands(&at(0.3), [30.0, y, 0.2], [0.0, y, 0.0]);
    }
    let sharp = at(1.0).replace("body.rib.near round(r: 1mm) body.base.floor\n", "");
    let bare = props::volume(&exported(&solved(&sharp), "body"));
    for r in [0.6, 0.8, 0.95] {
        let got = [-4.0, 4.0].map(|y| stands(&at(r), [30.0, y, 0.2], [0.0, y, 0.0]))[0] - bare;
        let depth = |x: f64| (r * r - (0.5 - (x - 20.0).hypot(1.0 - r)).max(0.0).powi(2)).sqrt();
        let want = held_under(r, &depth, [19.3, 20.7]) + (40.0 - 1.4) * (1.0 - std::f64::consts::FRAC_PI_4) * r * r;
        assert!((got - want).abs() < 5e-5, "{r}: {got}, {want} by its balls");
    }
    for r in [1.0, 1.2, 1.6, 2.0] {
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
