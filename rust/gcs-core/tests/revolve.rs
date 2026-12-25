//! **Revolve** (#162 F3): `about:` takes an axis lying in the face's plane as well as a line drawn
//! there (`std.z` on `std.front`); a click inside a region and the line or axis to turn it about
//! writes the face, the solid and — with a body selected — the body rule, as one splice
//! (`edit::revolve`); the turn is then sized in signed degrees, rewritten in place
//! (`edit::set_turn`), previewed before the source is written (`Sketch::set_turn`), by a handle
//! the eye sees on the arc the profile's middle turns through (`turn_handle`, `turn_at`).

use gcs_core::edit::{self, Kind};
use gcs_core::model::End;
use gcs_core::overview::workspace::{turn_at, turn_end_at, turn_handle, Projection};
use gcs_core::program;
use gcs_core::solid::ApproximationPolicy::Report;
use gcs_core::syntax::BodyWord;
use gcs_core::library;
use std::f64::consts::PI;
use crate::common::gestures::{build, names, near, seen, volume};

/// On the front (x, z): a 4 × 4 square `ab…da` with corners (10, 2) and (14, 6); a line `ax`
/// along z at x = 20; and on the top (x, y) a line `ty` — held, every one.
const DRAWN: &str = "unit mm\nuse std\nuse std.solids (cut, union)\nin std.front {\n\
    a := point hint((10, 2))\nb := point hint((14, 2))\nc := point hint((14, 6))\n\
    d := point hint((10, 6))\nab := line(a, b)\nbc := line(b, c)\ncd := line(c, d)\n\
    da := line(d, a)\nq0 := point hint((20, 0))\nq1 := point hint((20, 10))\nax := line(q0, q1)\n\
    fix((10, 2)) a\nfix((14, 2)) b\nfix((14, 6)) c\nfix((10, 6)) d\n\
    fix((20, 0)) q0\nfix((20, 10)) q1\n}\n\
    in std.top {\nt0 := point hint((0, 0))\nt1 := point hint((0, 10))\nty := line(t0, t1)\n\
    fix((0, 0)) t0\nfix((0, 10)) t1\n}\n";

/// The square's area and the distance of its middle from each axis it is turned about here.
const AREA: f64 = 16.0;

/// What elaborating `src` refuses, by code and message.
fn refusals(src: &str) -> Vec<(String, String)> {
    let (p, errors, _) = library::parse_linked(src);
    assert!(errors.is_empty(), "{errors:?}");
    program::elaborate(&p).errors().map(|d| (d.code.as_str().to_string(), d.message.clone())).collect()
}

fn square() -> Vec<String> {
    names(&["ab", "bc", "cd", "da"])
}

/// Pappus: the square turned `turn` radians about an axis its middle is `r` from.
fn pappus(r: f64, turn: f64) -> f64 {
    AREA * r * turn
}

#[test]
fn a_face_turns_about_an_axis_in_its_own_plane() {
    // `std.z` and `std.x` are the front's own axes; a held axis standing in it is read there
    let cases = [
        ("about: std.z", 12.0, 2.0 * PI),
        ("about: std.x", 4.0, 2.0 * PI),
        ("about: std.z, to: 90deg", 12.0, PI / 2.0),
        ("about: std.z, from: -90deg, to: 0deg", 12.0, PI / 2.0),
        ("about: up", 8.0, 2.0 * PI),
    ];
    for (how, r, turn) in cases {
        let src = format!("{DRAWN}up := axis\nfix(dir == (0, 0, 1), origin == (20, 0, 0)) up\n\
            ring := solid(std.solids.Revolution(face(ab, bc, cd, da), {how}))\n");
        let e = build(&src);
        // faceted about the axis: the volume is good to the report's sagitta
        assert!(near(volume(&e, "ring"), pappus(r, turn), 2e-3), "{how}: {}", volume(&e, "ring"));
    }
    // the axis drawn as a line is what it always was
    assert!(near(volume(&build(&format!("{DRAWN}ring := solid(std.solids.Revolution(face(ab, bc, cd, da), about: ax))\n")),
        "ring"), pappus(8.0, 2.0 * PI), 2e-3));
}

/// An axis beside the face's plane turns the face as its set says (#49 item 8, `turned_sets`);
/// one square to the plane, an axis or a line of another view, sweeps no volume; and a point is no
/// axis at all.
#[test]
fn an_axis_off_the_faces_plane_turns_it_or_sweeps_nothing() {
    let ring = |axis: &str| format!("{DRAWN}off := axis\nfix(dir == (0, 0, 1), origin == (20, 5, 0)) off\n\
        ring := solid(std.solids.Revolution(face(ab, bc, cd, da), about: {axis}))\n");
    let e = build(&ring("off"));
    let b = e.sketch.exact_solid(crate::common::ent(&e, "ring").i()).unwrap();
    assert!(near(gcs_core::brep::props::volume(&b.brep), pappus(8.0, 2.0 * PI), 1e-7));
    for axis in ["std.y", "ty"] {
        let got = refusals(&ring(axis));
        assert!(got.iter().any(|(c, m)| c == "E081" && m.contains("sweeps no volume")), "{axis}: {got:?}");
    }
    let got = refusals(&ring("a"));
    assert!(got.iter().any(|(c, m)| c == "E081" && m.contains("a line or an axis")), "{got:?}");
}

#[test]
fn an_axis_the_solve_places_is_read_where_it_is_evaluated() {
    // through a point of the front, parallel to z: in the plane once solved
    let placed = build(&format!("{DRAWN}up := axis hint(dir: (0.3, 0.2, 1))\nup parallel std.z\n\
        q0 coincident up\nring := solid(std.solids.Revolution(face(ab, bc, cd, da), about: up))\n"));
    assert!(near(volume(&placed, "ring"), pappus(8.0, 2.0 * PI), 2e-3));
    // free to turn anywhere, it is refused only where it is evaluated off the plane
    let free = build(&format!("{DRAWN}up := axis hint(dir: (0, 1, 0))\n\
        ring := solid(std.solids.Revolution(face(ab, bc, cd, da), about: up))\n"));
    let why = free.sketch.evaluated_solid(free.map.ent_named("ring").unwrap().i(), Report).unwrap_err();
    assert!(why.contains("does not lie in the profile's plane"), "{why}");
}

#[test]
fn a_click_and_an_axis_write_the_face_and_the_solid_as_one_splice() {
    let e = build(DRAWN);
    let out = edit::revolve(&e.program, &square(), &[], "std.z", None);
    assert_eq!((out.refused.as_deref(), out.kind), (None, Kind::Structural));
    assert_eq!(out.names, vec!["b0", "f0"]);
    assert!(out.text.ends_with("f0 := face(ab, bc, cd, da)\nb0 := solid(std.solids.Revolution(f0, about: std.z))\n"),
        "{}", out.text);
    assert!(near(volume(&build(&out.text), "b0"), pappus(12.0, 2.0 * PI), 2e-3));
    // about a drawn line too
    let out = edit::revolve(&e.program, &square(), &[], "ax", None);
    assert!(out.text.ends_with("b0 := solid(std.solids.Revolution(f0, about: ax))\n"), "{}", out.text);
}

#[test]
fn with_a_body_selected_it_joins_or_cuts() {
    let src = format!("{DRAWN}in std.front {{\ne := point hint((0, 0))\nf := point hint((30, 0))\n\
        g := point hint((30, 4))\nh := point hint((0, 4))\nef := line(e, f)\nfg := line(f, g)\n\
        gh := line(g, h)\nhe := line(h, e)\nfix((0, 0)) e\nfix((30, 0)) f\nfix((30, 4)) g\n\
        fix((0, 4)) h\n}}\ndisc := solid(std.solids.Revolution(face(ef, fg, gh, he), about: std.z))\n");
    let e = build(&src);
    let disc = PI * 900.0 * 4.0;
    // the square's ring stands on the disc (z 2..6 over 0..4): joined, it adds what is above
    let out = edit::revolve(&e.program, &square(), &[], "std.z", Some((BodyWord::Union, "disc")));
    assert!(out.text.ends_with("b0 union disc\n"), "{}", out.text);
    let above = PI * (196.0 - 100.0) * 2.0;
    assert!(near(volume(&build(&out.text), "disc"), disc + above, 2e-3));
    let out = edit::revolve(&e.program, &square(), &[], "std.z", Some((BodyWord::Cut, "disc")));
    assert!(out.text.ends_with("b0 cut disc\n"), "{}", out.text);
    assert!(near(volume(&build(&out.text), "disc"), disc - above, 2e-3));
}

#[test]
fn an_axis_off_the_plane_or_a_missing_one_refuses_the_gesture() {
    let e = build(DRAWN);
    for axis in ["std.y", "ty", "nowhere"] {
        let out = edit::revolve(&e.program, &square(), &[], axis, None);
        assert!(out.refused.is_some(), "{axis}: {}", out.text);
        assert_eq!(out.text, e.program.text());
    }
}

#[test]
fn a_turn_is_resized_in_place_keeping_its_axis() {
    let ring_in =
        |how: &str| build(&format!("{DRAWN}ring := solid(std.solids.Revolution(face(ab, bc, cd, \
                                    da), {how}))\n"));
    // a number is signed, a whole turn is written as none; an expression keeps the way it turns
    let cases = [
        ("about: std.z", "90", "about: std.z, to: 90", PI / 2.0),
        ("about: std.z", "-90", "about: std.z, from: -90, to: 0deg", PI / 2.0),
        ("about: std.z", "-360", "about: std.z, from: -360deg, to: 0deg", 2.0 * PI),
        ("about: std.z, from: -360deg, to: 0deg", "400", "about: std.z", 2.0 * PI),
        ("about: std.z, from: -360deg, to: 0deg", "45deg * 2",
            "about: std.z, from: -(45deg * 2), to: 0deg", PI / 2.0),
    ];
    for (was, angle, said, turn) in cases {
        let e = ring_in(was);
        let ring = e.map.ent_named("ring").unwrap().i();
        let out = edit::set_turn(&e, &e.program, ring, angle);
        assert_eq!(out.refused, None, "{said}");
        assert!(out.text.contains(&format!("ring := solid(std.solids.Revolution(face(ab, bc, cd, \
                                            da), {said}))\n")),
            "{}", out.text);
        assert!(near(volume(&build(&out.text), "ring"), pappus(12.0, turn), 2e-3), "{said}");
    }
    // a prism turns about nothing, and no turn is no sweep
    let block = build(&format!("{DRAWN}block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -2, to: 0))\n"));
    let i = block.map.ent_named("block").unwrap().i();
    assert!(edit::set_turn(&block, &block.program, i, "90").refused.is_some());
    let e = ring_in("about: std.z");
    let ring = e.map.ent_named("ring").unwrap().i();
    assert!(edit::set_turn(&e, &e.program, ring, "0").refused.is_some());
}

#[test]
fn a_revolution_previews_a_new_turn_before_the_source_says_it() {
    let mut e = build(&format!("{DRAWN}ring := solid(std.solids.Revolution(face(ab, bc, cd, da), about: std.z))\n\
        block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -2, to: 0))\n"));
    let ring = e.map.ent_named("ring").unwrap().i();
    let epoch = e.sketch.shape_epoch;
    assert!(e.sketch.set_turn(ring, -60.0));
    assert!(near(volume(&e, "ring"), pappus(12.0, PI / 3.0), 2e-3));
    assert_ne!(e.sketch.shape_epoch, epoch, "a binding caching a mesh is told");
    assert!(e.sketch.set_turn(ring, 360.0));
    assert!(near(volume(&e, "ring"), pappus(12.0, 2.0 * PI), 2e-3));
    // a prism is no revolution, and no turn is nothing
    let block = e.map.ent_named("block").unwrap().i();
    assert!(!e.sketch.set_turn(block, 60.0));
    assert!(!e.sketch.set_turn(ring, 0.0));
}

#[test]
fn the_handle_runs_round_the_arc_and_reads_a_drag_back() {
    let mut e = build(&format!("{DRAWN}ring := solid(std.solids.Revolution(face(ab, bc, cd, da), \
        about: std.z, to: 90deg))\n"));
    let ring = e.map.ent_named("ring").unwrap().i();
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(&e.sketch, az, el);
    let close = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) < 1e-9;
    // the square's middle (12, 0, 4) turns right-handed about z, toward +y
    let h = turn_handle(&e.sketch, &proj, ring).expect("seen from three quarters");
    assert!(close(h.base, seen([12.0, 0.0, 4.0], az, el)), "{h:?}");
    assert!(close(h.tip.unwrap(), seen([0.0, 12.0, 4.0], az, el)), "{h:?}");
    assert!(close(*h.arc.first().unwrap(), h.base) && close(*h.arc.last().unwrap(), h.tip.unwrap()));
    assert!((h.turn.unwrap() - 90.0).abs() < 1e-9);
    // read back: the whole turns round nearest where the drag was, so carried back past the
    // start it turns the other way, and past a whole turn it stops
    let at = |p: [f64; 3], near: f64| turn_at(&e.sketch, &proj, ring, seen(p, az, el), near).unwrap();
    assert!((at([0.0, 12.0, 4.0], 80.0) - 90.0).abs() < 1e-9);
    assert!((at([0.0, -12.0, 4.0], -80.0) + 90.0).abs() < 1e-9);
    assert!((at([0.0, -12.0, 4.0], 250.0) - 270.0).abs() < 1e-9);
    assert!((at([12.0, 0.0, 4.0], 700.0) - 360.0).abs() < 1e-9);
    // a turn below nothing, `from: -90deg, to: 0deg`, turns it the other way, and the handle
    // says so
    assert!(e.sketch.set_turn(ring, -90.0));
    let h = turn_handle(&e.sketch, &proj, ring).unwrap();
    assert!(close(h.tip.unwrap(), seen([0.0, -12.0, 4.0], az, el)) && (h.turn.unwrap() + 90.0).abs() < 1e-9);
    // square on to the front the turn is seen edge on: nothing to drag
    let front = Projection::new(&e.sketch, -std::f64::consts::FRAC_PI_2, 0.0);
    assert!(turn_handle(&e.sketch, &front, ring).unwrap().tip.is_none());
    assert_eq!(turn_at(&e.sketch, &front, ring, (12.0, 4.0), 90.0), None);
}

/// **A revolution's interval is read as numbers** (#747): `from:` and `to:` are carried as written
/// to the elaborator, which reads one end nothing and a whole turn by what they evaluate to — so
/// an end spelt otherwise builds exactly as the plain one, through the flattener (no probe is
/// made: it is the same sweep), the build and the resize gesture alike.
#[test]
fn an_interval_is_read_by_its_numbers_not_its_text() {
    let ring_in = |how: &str| build(&format!("{DRAWN}turns := 1
ring := solid(std.solids.Revolution(\
        face(ab, bc, cd, da), {how}))\n"));
    let def = |e: &gcs_core::program::Elaborated| {
        e.sketch.solids[e.map.ent_named("ring").unwrap().i()].def.clone()
    };
    let cases = [
        ("about: std.z, to: 2 * pi * 1rad", "about: std.z, to: 360deg", 2.0 * PI),
        ("about: std.z, from: -turns * 360deg, to: 0deg", "about: std.z, from: -360deg, to: 0deg",
            2.0 * PI),
        ("about: std.z, from: 0rad, to: 90deg", "about: std.z, to: 90deg", PI / 2.0),
        ("about: std.z, from: -pi / 2 * 1rad, to: 0 * turns * 1deg",
            "about: std.z, from: -90deg, to: 0deg", PI / 2.0),
    ];
    for (spelt, plain, turn) in cases {
        let (a, b) = (ring_in(spelt), ring_in(plain));
        let (gcs_core::model::SolidDef::Revolve { sweep: sa, sense: ea, .. },
             gcs_core::model::SolidDef::Revolve { sweep: sb, sense: eb, .. }) = (def(&a), def(&b))
        else { panic!("{spelt}: {:?}", def(&a)) };
        assert_eq!((sa.value, ea), (sb.value, eb), "{spelt}");
        assert!(near(sa.value, turn, 1e-12), "{spelt}");
        // the flattener wrote out the sweep, as for the plain spelling: no probe was made
        assert_eq!(a.sketch.points.len(), b.sketch.points.len(), "{spelt}");
        assert_eq!(volume(&a, "ring").to_bits(), volume(&b, "ring").to_bits(), "{spelt}");
        // and the gesture reads it as the plain one: a number signed, an expression the way it
        // already turns
        let ring = a.map.ent_named("ring").unwrap().i();
        for (angle, got) in [("90", PI / 2.0), ("45deg * 2", PI / 2.0)] {
            let out = edit::set_turn(&a, &a.program, ring, angle);
            assert_eq!(out.refused, None, "{spelt}: {angle}");
            assert!(near(volume(&build(&out.text), "ring"), pappus(12.0, got), 2e-3),
                "{spelt}: {angle}");
        }
        let out = edit::set_turn(&a, &a.program, ring, "45deg * 2");
        let way = match ea {
            gcs_core::model::Sense::Cw => "about: std.z, from: -(45deg * 2), to: 0deg",
            gcs_core::model::Sense::Ccw => "about: std.z, to: 45deg * 2",
        };
        assert!(out.text.contains(&format!("{way}))\n")), "{spelt}: {}", out.text);
    }
    // a turn off its face is no sweep of the evaluator's: it stays the set, read point by point;
    // a number turns it from its face anew, and an expression, which says no way, is sent to
    // where it is written
    let off = ring_in("about: std.z, from: 30deg, to: 90deg");
    assert!(matches!(def(&off), gcs_core::model::SolidDef::Region { .. }), "{:?}", def(&off));
    assert!(near(volume(&off, "ring"), pappus(12.0, PI / 3.0), 2e-3), "{}", volume(&off, "ring"));
    let ring = off.map.ent_named("ring").unwrap().i();
    let out = edit::set_turn(&off, &off.program, ring, "-90");
    assert_eq!(out.refused, None);
    assert!(out.text.contains("about: std.z, from: -90, to: 0deg))\n"), "{}", out.text);
    let out = edit::set_turn(&off, &off.program, ring, "45deg * 2");
    assert!(out.refused.as_deref().is_some_and(|m| m.contains("starts off its face")),
        "{:?}", out.refused);
    // the ABI hands the elaborated sketch to a handle of its own: the way it turns is read again
    let mut taken = ring_in("about: std.z, from: -turns * 360deg, to: 0deg");
    let ring = taken.map.ent_named("ring").unwrap().i();
    drop(std::mem::take(&mut taken.sketch));
    taken.taken = true;
    let out = edit::set_turn(&taken, &taken.program, ring, "45deg * 2");
    assert!(out.text.contains("about: std.z, from: -(45deg * 2), to: 0deg))\n"), "{}", out.text);
    // an interval runs from the lesser roll, and one of nothing is no solid
    let got = refusals(&format!("{DRAWN}ring := solid(std.solids.Revolution(face(ab, bc, cd, da), \
        about: std.z, to: -90deg))\n"));
    assert!(got.iter().any(|(c, m)| c == "E040" && m.contains("`from:` the lesser roll")),
        "{got:?}");
    let got = refusals(&format!("{DRAWN}ring := solid(std.solids.Revolution(face(ab, bc, cd, da), \
        about: std.z, to: 0rad))\n"));
    assert!(got.iter().any(|(c, m)| c == "E080" && m.contains("turned nowhere")), "{got:?}");
}

/// **A turn off its face runs forward too** ([0.353]): neither of its ends nothing, it is the region
/// it is and no sweep of the evaluator's, and it was built between its ends whichever stood first.
/// One written from the greater roll to the lesser is refused where one from its face is, in the
/// same words, as the word of `std.solids` or as the set it says, its ends numbers or a `param`'s;
/// and an end that reads an unknown of the drawing is refused before, so no solve turns one round.
#[test]
fn a_turn_off_its_face_written_backwards_is_refused() {
    let turn = |ends: &str| format!("{DRAWN}ring := solid(std.solids.Revolution(face(ab, bc, cd, \
        da), about: std.z, {ends}))\n");
    let set = |ends: &str| format!("{DRAWN}sec := face(ab, bc, cd, da)\n\
        ring := solid({{ p | some t in ({ends}): p in sec at(under: std.z) t }})\n");
    for (src, ends) in [
        (turn("from: 30deg, to: 10deg"), "at least `30deg` and at most `10deg`"),
        (turn("from: -10deg, to: -30deg"), "at least `-10deg` and at most `-30deg`"),
        (turn("from: 10deg, to: -30deg"), "at least `10deg` and at most `-30deg`"),
        (set("30deg, 10deg"), "at least `30deg` and at most `10deg`"),
        (set("30deg, 10deg").replace("ring :=", "lean := frame at std.origin\nlean turns \
            std.z\nring :=").replace("under: std.z", "under: lean")
            .replace("use std\n", "use std\nuse std.motion (turns)\n"), "at most `10deg`"),
        (turn("from: e, to: 10deg").replace("ring :=", "param e: Angle := 30deg\nring :="),
         "at most `10deg`"),
    ] {
        let got = refusals(&src);
        let [(code, m)] = &got[..] else { panic!("{src}: {got:?}") };
        assert!(code == "E040" && m.contains(ends) && m.contains("`from:` the lesser roll"),
            "{code} {m}");
    }
    // forward, each is the turn it says
    for src in [turn("from: 10deg, to: 30deg"), set("10deg, 30deg"), turn("from: -30deg, to: -10deg")] {
        assert!(near(volume(&build(&src), "ring"), pappus(12.0, PI / 9.0), 2e-3), "{src}");
    }
    let got = refusals(&turn("from: 10deg, to: e")
        .replace("ring :=", "param e: Angle hint(30deg)\nring :="));
    assert!(got.iter().any(|(c, _)| c == "E103"), "{got:?}");
}

/// **A turn that starts off its face is sized one end at a time** (#162 F6): no one number says
/// `from: 30deg, to: 90deg`, so its handle gives both ends and the arc between them, a press
/// chooses the nearer, the preview turns that end alone and the edit writes its text alone.
#[test]
fn a_turn_off_its_face_moves_one_end_and_keeps_the_other() {
    let src = format!("{DRAWN}ring := solid(std.solids.Revolution(face(ab, bc, cd, da), \
        about: std.z, from: 10deg * 3, to: 90deg))\n");
    let mut e = build(&src);
    let ring = e.map.ent_named("ring").unwrap().i();
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(&e.sketch, az, el);
    let h = turn_handle(&e.sketch, &proj, ring).expect("seen from three quarters");
    assert_eq!(h.turn, None);
    assert!((h.ends[0].0 - 30.0).abs() < 1e-9 && (h.ends[1].0 - 90.0).abs() < 1e-9, "{h:?}");
    // the middle (12, 0, 4) turned: its arc runs from the one end to the other
    let at = |deg: f64| {
        let a = deg.to_radians();
        [12.0 * a.cos(), 12.0 * a.sin(), 4.0]
    };
    let close = |p: (f64, f64), q: (f64, f64)| (p.0 - q.0).hypot(p.1 - q.1) < 1e-9;
    assert!(close(h.base, seen(at(30.0), az, el)) && close(h.tip.unwrap(), seen(at(90.0), az, el)));
    assert!(close(h.ends[0].1.unwrap(), seen(at(30.0), az, el)), "{h:?}");
    let read = |deg: f64| turn_at(&e.sketch, &proj, ring, seen(at(deg), az, el), 90.0).unwrap();
    assert!((read(120.0) - 120.0).abs() < 1e-9 && (read(200.0) - 200.0).abs() < 1e-9);
    for (deg, end) in [(30.0, End::From), (50.0, End::From), (70.0, End::To), (90.0, End::To),
                       (-20.0, End::From), (150.0, End::To)] {
        assert_eq!(turn_end_at(&e.sketch, ring, at(deg)), Some(end), "{deg}");
    }
    assert_eq!(turn_end_at(&e.sketch, ring, [0.0, 0.0, 9.0]), None, "on the axis");
    // the preview: one end moved, never past the other nor more than round
    assert!(e.sketch.set_turn_end(ring, End::To, 120.0));
    assert!(near(volume(&e, "ring"), pappus(12.0, PI / 2.0), 2e-3), "{}", volume(&e, "ring"));
    for (end, deg) in [(End::To, 30.0), (End::To, 10.0), (End::From, 121.0), (End::To, 391.0)] {
        assert!(!e.sketch.set_turn_end(ring, end, deg), "{end:?} {deg}");
    }
    assert!(e.sketch.set_turn_end(ring, End::To, 390.0), "a whole turn");
    // the edit: that end's text alone
    let e = build(&src);
    for (end, angle, wrote, turn) in [
        (End::To, "120", "from: 10deg * 3, to: 120)", PI / 2.0),
        (End::From, "-45deg", "from: -45deg, to: 90deg)", 0.75 * PI),
        (End::From, "0deg", "from: 0deg, to: 90deg)", PI / 2.0),
    ] {
        let out = edit::set_turn_end(&e, &e.program, ring, end, angle);
        assert_eq!(out.refused, None, "{angle}");
        assert!(out.text.contains(wrote), "{angle}: {}", out.text);
        assert!(near(volume(&build(&out.text), "ring"), pappus(12.0, turn), 2e-3), "{angle}");
    }
    let out = edit::set_turn_end(&e, &e.program, ring, End::To, "10deg");
    assert!(out.refused.as_deref().is_some_and(|m| m.contains("the lesser roll")), "{out:?}");
    // a turn from its face has the ends it says, and is previewed by its one number
    let mut whole = build(&src.replace("from: 10deg * 3", "from: -90deg").replace("to: 90deg", "to: 0deg"));
    let h = turn_handle(&whole.sketch, &proj, ring).unwrap();
    assert!((h.turn.unwrap() + 90.0).abs() < 1e-9 && (h.ends[0].0 + 90.0).abs() < 1e-9
        && h.ends[1].0 == 0.0, "{h:?}");
    assert!(!whole.sketch.set_turn_end(ring, End::From, -45.0));
}

/// **A turned profile closes at its arcs' ends however small a part it is of its drawing** (#63): a
/// post with a rounded shoulder, a few millimetres of a drawing of a hundred, its arc's radius left
/// off by what a solve of the whole drawing may leave it — from under the kernel's tolerance of the
/// post to a hundred times it — builds wherever it stands, its volume its closed form's to that much.
/// The kernel closes a corner to a billionth of the profile, so it was refused, "loop 0 does not
/// close", past the first. An arc that misses its ends by more than a solved drawing's may is refused.
#[test]
fn a_small_turned_part_of_a_large_drawing_closes_at_its_arcs() {
    let (r, h, round) = (3.5, 9.4, 0.3);
    // the post's shoulder rounded: the cylinder less what the round leaves outside it (Pappus)
    let corner = round * round * (1.0 - PI / 4.0);
    let middle = r - round * (5.0 / 6.0 - PI / 4.0) / (1.0 - PI / 4.0);
    let want = PI * r * r * h - 2.0 * PI * middle * corner;
    for (x, z) in [(0.0, 0.0), (-4.0, 38.6), (61.0, -7.0), (-90.0, 90.0)] {
        let at = |a: f64, b: f64| format!("({}, {})", x + a, z + b);
        let src = format!("unit mm\nuse std\nuse std.solids\nin std.front {{\n\
            far0 := fix((-100, -100)) point\nfar1 := fix((100, 100)) point\n\
            a := fix({}) point\nb := fix({}) point\nc := fix({}) point\n\
            o := fix({}) point\nd := fix({}) point\ne := fix({}) point\n\
            low := line(a, b)\nside := line(b, c)\nshoulder := arc(center: o, start: c, end: d)\n\
            top := line(d, e)\naxis_line := line(e, a)\n}}\n\
            post := solid(std.solids.Revolution(face(low, side, shoulder, top, axis_line), about: axis_line))\n",
            at(0.0, 0.0), at(r, 0.0), at(r, h - round), at(r - round, h - round), at(r - round, h), at(0.0, h));
        let e = build(&src);
        let post = crate::common::solid_named(&e, "post");
        for off in [0.0, 4e-9, 1.2e-8, 7e-8, -7e-8, 1e-6] {
            let mut sk = e.sketch.clone();
            let radius = sk.arcs[0].radius as usize;
            sk.params[radius].value += off;
            let s = sk.exact_solid(post).unwrap_or_else(|why| panic!("at ({x}, {z}), {off:e} off: {why}"));
            s.brep.check(1e-6).unwrap();
            let v = gcs_core::brep::props::volume(&s.brep) / s.mm.powi(3);
            assert!((v / want - 1.0).abs() < 1e-9 + off.abs(), "at ({x}, {z}), {off:e} off: {v} against {want}");
        }
        let mut sk = e.sketch.clone();
        let radius = sk.arcs[0].radius as usize;
        sk.params[radius].value += 1e-2;
        assert!(sk.exact_solid(post).is_err(), "an arc a hundredth off its ends closed");
    }
}
