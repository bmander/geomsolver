//! **Extrude** (#162 F2): a click inside a region writes the face, the solid and — with a body
//! selected — the body rule, as one splice; the solid is then sized by re-sweeping it in place
//! (`set_sweep`), previewed before the source is written (`set_prism`), by an arrow the eye sees
//! along its face's normal (`extrude_handle`, `extent_at`).

use gcs_core::edit::{self, Kind, SolidSweep};
use gcs_core::model::Way;
use gcs_core::overview::workspace::{extent_at, extrude_handle, offset_at, offset_handle, Projection};
use gcs_core::program::Elaborated;
use gcs_core::syntax::BodyWord;
use std::f64::consts::PI;
use crate::common::gestures::{build, names, near, seen, volume};

/// On the front: a 60 × 40 rectangle `ab…da` from the origin, swept 5 behind as `block`; a
/// circle `hole` of radius 5 inside it at (30, 20); and a 10 × 10 square `pq…sp` at (80, 0),
/// clear of it.
const DRAWN: &str = "unit mm\nuse std\nuse std.solids (cut, union)\nin std.front {\n\
    a := point hint((0, 0))\nb := point hint((60, 0))\nc := point hint((60, 40))\n\
    d := point hint((0, 40))\nab := line(a, b)\nbc := line(b, c)\ncd := line(c, d)\n\
    da := line(d, a)\no := point hint((30, 20))\nhole := circle(center: o) hint(r: 5)\n\
    p := point hint((80, 0))\nq := point hint((90, 0))\nr := point hint((90, 10))\n\
    s := point hint((80, 10))\npq := line(p, q)\nqr := line(q, r)\nrs := line(r, s)\n\
    sp := line(s, p)\n\
    fix((0, 0)) a\nfix((60, 0)) b\nfix((60, 40)) c\nfix((0, 40)) d\nfix((30, 20)) o\nfix(r == 5) hole\n\
    fix((80, 0)) p\nfix((90, 0)) q\nfix((90, 10)) r\nfix((80, 10)) s\n}\n\
    block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))\n";

/// `edit::extrude` over the document as it stands.
fn extrude(e: &Elaborated, outer: &[String], holes: &[Vec<String>],
           with: Option<(BodyWord, &str)>, through: bool) -> edit::Edit {
    edit::extrude(&e.program, &e.sketch, outer, holes, with, through)
}

/// The depth a fresh extrusion is written at, read back off its statement: the prism runs `from:`
/// that far behind its face `to: 0`.
fn depth_written(text: &str, solid: &str) -> f64 {
    let line = text.lines().find(|l| l.starts_with(&format!("{solid} := solid("))).unwrap();
    let from = line.split("from: -").nth(1).unwrap().split(',').next().unwrap();
    from.trim_start_matches('(').trim_end_matches(')').parse().unwrap()
}

#[test]
fn a_click_writes_the_face_and_the_solid_as_one_splice() {
    let e = build(DRAWN);
    let out = extrude(&e, &names(&["pq", "qr", "rs", "sp"]), &[], None, false);
    assert_eq!((out.refused.as_deref(), out.kind), (None, Kind::Structural));
    assert_eq!(out.names, vec!["b0", "f0"]);
    let d = depth_written(&out.text, "b0");
    assert!(d > 0.0, "{}", out.text);
    assert!(out.text.ends_with(&format!("f0 := face(pq, qr, rs, sp)\nb0 := solid(std.solids.Prism(f0, from: -{}, to: 0))\n",
        gcs_core::syntax::num(d))), "{}", out.text);
    assert!(near(volume(&build(&out.text), "b0"), 100.0 * d, 1e-9));
}

#[test]
fn a_region_with_a_hole_is_extruded_holed() {
    let e = build(DRAWN);
    let out = extrude(&e, &names(&["ab", "bc", "cd", "da"]), &[names(&["hole"])],
        None, false);
    assert!(out.text.contains("f0 := face(ab, bc, cd, da, holes: hole)\n"), "{}", out.text);
    let d = depth_written(&out.text, "b0");
    assert!(near(volume(&build(&out.text), "b0"), d * (2400.0 - 25.0 * PI), 2e-3));
}

#[test]
fn with_a_body_selected_it_joins_cuts_or_cuts_through() {
    let e = build(DRAWN);
    let block = 5.0 * 2400.0;
    // joined: the square beside it comes to the body
    let out = extrude(&e, &names(&["pq", "qr", "rs", "sp"]), &[],
        Some((BodyWord::Union, "block")), false);
    assert!(out.text.ends_with("b0 union block\n"), "{}", out.text);
    let d = depth_written(&out.text, "b0");
    assert!(near(volume(&build(&out.text), "block"), block + 100.0 * d, 1e-9));
    // cut: the circle's prism takes what it overlaps
    let out = extrude(&e, &names(&["hole"]), &[], Some((BodyWord::Cut, "block")), false);
    assert!(out.text.ends_with("b0 cut block\n"), "{}", out.text);
    let d = depth_written(&out.text, "b0");
    assert!(near(volume(&build(&out.text), "block"), block - d.min(5.0) * 25.0 * PI, 2e-3));
    // through all: no depth, through the body, and cut
    let out = extrude(&e, &names(&["hole"]), &[], Some((BodyWord::Cut, "block")), true);
    assert!(out.text.ends_with("b0 := solid(std.solids.Through(f0))\nb0 cut block\n"), "{}", out.text);
    assert!(near(volume(&build(&out.text), "block"), 5.0 * (2400.0 - 25.0 * PI), 2e-3));
    // through all with nothing to go through is refused
    let out = extrude(&e, &names(&["hole"]), &[], None, true);
    assert!(out.refused.is_some_and(|m| m.contains("select it first")));
}

#[test]
fn a_region_the_source_cannot_name_or_a_missing_body_is_refused() {
    let e = build(DRAWN);
    let out = extrude(&e, &names(&["ab", "nothing"]), &[], None, false);
    assert!(out.refused.is_some(), "{}", out.text);
    let out = extrude(&e, &names(&["pq", "qr", "rs", "sp"]), &[],
        Some((BodyWord::Union, "nowhere")), false);
    assert!(out.refused.is_some(), "{}", out.text);
    assert_eq!(out.text, e.program.text());
}

/// **A gesture reads a solid's set, not its word's name** (#744): a document's own family whose
/// set says a prism is resized as `std.solids.Prism` is, the call rewritten as the word that says
/// the new prism; one whose set reads its formal under arithmetic, or says no sweep, is refused.
#[test]
fn a_family_saying_a_prism_is_resized_by_its_set() {
    let own = "component Slab(section: face, t: Length) := { p |\n  p in section.side\n\
        p distance(<= t, along: n) section\n  p distance(>= 0mm, along: n) section\n}\n";
    let src = DRAWN.replace("block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))",
                            &format!("{own}block := solid(Slab(face(ab, bc, cd, da), t: 5))"));
    let e = build(&src);
    let block = e.map.ent_named("block").unwrap().i();
    let how = SolidSweep { from: Some("0".into()), to: Some("7".into()), ..Default::default() };
    let out = edit::set_sweep(&e, &e.program, block, &how);
    assert_eq!(out.refused, None);
    let line = "block := solid(std.solids.Prism(face(ab, bc, cd, da), from: 0, to: 7))";
    assert!(out.text.contains(&format!("{line}\n")), "{}", out.text);
    assert!(near(volume(&build(&out.text), "block"), 2400.0 * 7.0, 1e-9));
    // and so is one whose set says another's (#744)
    let over = src.replace("  p in section.side\np distance(<= t, along: n) section\n  \
                            p distance(>= 0mm, along: n) section\n",
                           "  p in std.solids.Prism(section, from: 0mm, to: t)\n");
    assert_ne!(over, src);
    let e = build(&over);
    let block = e.map.ent_named("block").unwrap().i();
    let out = edit::set_sweep(&e, &e.program, block, &how);
    assert_eq!(out.refused, None);
    assert!(out.text.contains(&format!("{line}\n")), "{}", out.text);
    // and a set written by hand, over a face with a name or over another set
    let word = "block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -5, to: 0))";
    for (before, set) in [
        ("", "{ p | some h: p in base at(along: n) h; p distance(in: (-5mm, 0mm), along: n) base }"),
        ("", "{ p | lo := -5mm; p in base.side; p distance(>= lo, along: n) base; \
              p distance(<= 0mm, along: n) base }"),
        ("", "{ p | p in std.solids.Prism(base, from: -5, to: 0) }"),
        ("w := std.solids.Prism(base, from: -5, to: 0)\n", "{ p | p in w }"),
    ] {
        let src = DRAWN.replace(word, &format!("base := face(ab, bc, cd, da)\n{before}\
                                                block := solid({set})"));
        assert_ne!(src, DRAWN);
        let e = build(&src);
        let block = e.map.ent_named("block").unwrap().i();
        let out = edit::set_sweep(&e, &e.program, block, &how);
        assert_eq!(out.refused, None, "{set}");
        let line = "block := solid(std.solids.Prism(base, from: 0, to: 7))";
        assert!(out.text.contains(&format!("{before}{line}\n")), "{}", out.text);
        assert!(near(volume(&build(&out.text), "block"), 2400.0 * 7.0, 1e-9), "{set}");
    }
    // a formal under arithmetic is read in the family's own scope, by the elaborator: no extent
    // of the call's a gesture can rewrite
    let negated = src.replace("p distance(<= t, along: n) section\n  p distance(>= 0mm",
                              "p distance(<= 0mm, along: n) section\n  p distance(>= -t");
    let e = build(&negated);
    assert!(near(volume(&e, "block"), 2400.0 * 5.0, 1e-9));
    let block = e.map.ent_named("block").unwrap().i();
    let out = edit::set_sweep(&e, &e.program, block, &how);
    assert!(out.refused.is_some_and(|m| m.contains("no sweep of a face says")), "{}", out.text);
}

#[test]
fn a_solid_is_resized_in_place_and_the_file_is_otherwise_untouched() {
    let e = build(DRAWN);
    let block = e.map.ent_named("block").unwrap().i();
    let rest = |t: &str| t.lines().filter(|l| !l.starts_with("block :=")).collect::<Vec<_>>().join("\n");
    let cases = [
        (SolidSweep { from: Some("0".into()), to: Some("7".into()), ..Default::default() },
            "block := solid(std.solids.Prism(face(ab, bc, cd, da), from: 0, to: 7))", 7.0),
        (SolidSweep { from: Some("-3".into()), to: Some("3".into()), ..Default::default() },
            "block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -3, to: 3))", 6.0),
        (SolidSweep { depth: Some("4".into()), ..Default::default() },
            "block := solid(std.solids.Prism(face(ab, bc, cd, da), from: -4, to: 0))", 4.0),
    ];
    for (how, line, thick) in cases {
        let out = edit::set_sweep(&e, &e.program, block, &how);
        assert_eq!(out.refused, None, "{line}");
        assert!(out.text.contains(&format!("{line}\n")), "{}", out.text);
        assert_eq!(rest(&out.text), rest(e.program.text()));
        assert!(near(volume(&build(&out.text), "block"), 2400.0 * thick, 1e-9), "{line}");
    }
    // a sweep the parser refuses is refused in its words
    let bad = SolidSweep { depth: Some("4".into()), about: Some("ab".into()), ..Default::default() };
    assert!(edit::set_sweep(&e, &e.program, block, &bad).refused.is_some_and(|m| m.contains("not both")));
}

/// **One end alone** (#162 F6): `to:` given by itself moves that end and leaves the other as it is
/// written, an expression and a draft included; the end a press asks for is the nearer one.
#[test]
fn one_end_of_a_prism_is_moved_and_the_other_keeps_its_text() {
    use gcs_core::model::End;
    use gcs_core::overview::workspace::prism_end_at;
    let src = DRAWN.replace("from: -5, to: 0", "from: -5 - 3, to: 2");
    let mut e = build(&src);
    let block = e.map.ent_named("block").unwrap().i();
    let one = |from: Option<&str>, to: Option<&str>| SolidSweep {
        from: from.map(String::from), to: to.map(String::from), ..Default::default()
    };
    for (how, said, thick) in [(one(None, Some("6")), "from: -5 - 3, to: 6", 14.0),
                               (one(Some("-1"), None), "from: -1, to: 2", 3.0)] {
        let out = edit::set_sweep(&e, &e.program, block, &how);
        assert_eq!(out.refused, None, "{said}");
        assert!(out.text.contains(&format!("{said}))")), "{}", out.text);
        assert!(near(volume(&build(&out.text), "block"), 2400.0 * thick, 1e-9), "{said}");
    }
    // an end past the other or on it is refused, never written: no solid is between them.  So is
    // a thickness of nothing, or of less
    for (how, why) in [(one(None, Some("-20")), "write the lesser ordinate"),
                       (one(None, Some("-8")), "swept nowhere"),
                       (SolidSweep::thick(Way::Front, "-3"), "write the lesser ordinate"),
                       (SolidSweep::thick(Way::Front, "0"), "swept nowhere")] {
        let out = edit::set_sweep(&e, &e.program, block, &how);
        assert!(out.refused.as_ref().is_some_and(|m| m.contains(why)), "{why}: {:?}", out.refused);
    }
    // the front's normal is −y
    let at = |y: f64| prism_end_at(&e.sketch, block, [30.0, y, 20.0]);
    assert_eq!((at(-2.0), at(8.0), at(-1.0), at(4.0)),
               (Some(End::To), Some(End::From), Some(End::To), Some(End::From)));
    let proj = Projection::new(&e.sketch, 0.6, 0.5);
    let ends = extrude_handle(&e.sketch, &proj, block).unwrap().ends;
    assert_eq!((ends[0].0, ends[1].0), (-8.0, 2.0));
    // previewed, never onto the other end or past it
    assert!(e.sketch.set_prism_end(block, End::To, 6.0));
    assert!(near(volume(&e, "block"), 2400.0 * 14.0, 1e-9));
    for at in [-8.0, -20.0, f64::NAN] {
        assert!(!e.sketch.set_prism_end(block, End::To, at), "{at}");
    }
    assert!(near(volume(&e, "block"), 2400.0 * 14.0, 1e-9));
}

#[test]
fn a_prism_previews_a_new_extent_before_the_source_says_it() {
    let mut e = build(DRAWN);
    let block = e.map.ent_named("block").unwrap().i();
    let epoch = e.sketch.shape_epoch;
    assert!(e.sketch.set_prism(block, Way::Front, 9.0));
    assert!(near(volume(&e, "block"), 2400.0 * 9.0, 1e-9));
    assert_ne!(e.sketch.shape_epoch, epoch, "a binding caching a mesh is told");
    // a body is no prism
    let joined = build(&format!("{DRAWN}stock := solid(std.solids.Prism(face(pq, qr, rs, sp), from: -2, to: 0))\nstock union block\n"));
    let body = joined.map.ent_named("block").unwrap().i();
    let mut sk = joined.sketch.clone();
    assert!(matches!(sk.solids[body].def, gcs_core::model::SolidDef::Body { .. }));
    assert!(!sk.set_prism(body, Way::Front, 1.0));
}

#[test]
fn the_arrow_runs_from_the_face_to_its_far_end_and_reads_a_drag_back() {
    let e = build(DRAWN);
    let block = e.map.ent_named("block").unwrap().i();
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(&e.sketch, az, el);
    let h = extrude_handle(&e.sketch, &proj, block).expect("seen from three quarters");
    // the front's normal is −y, toward its viewer; `depth: 5` is behind, at +y
    let close = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) < 1e-9;
    assert!(close(h.base, seen([30.0, 0.0, 20.0], az, el)), "{h:?}");
    assert!(close(h.tip.unwrap(), seen([30.0, 5.0, 20.0], az, el)), "{h:?}");
    assert_eq!((h.way, h.thick), (Some(Way::Behind), 5.0));
    for t in [7.0, -3.0] {
        let at = seen([30.0, -t, 20.0], az, el);
        let got = extent_at(&e.sketch, &proj, block, at).unwrap();
        assert!((got - t).abs() < 1e-9, "{got} {t}");
    }
    // from the front the normal is the line of sight: no arrow to drag, though it is as thick
    let front = Projection::new(&e.sketch, -std::f64::consts::FRAC_PI_2, 0.0);
    let h = extrude_handle(&e.sketch, &front, block).unwrap();
    assert!(h.tip.is_none() && (h.way, h.thick) == (Some(Way::Behind), 5.0));
    assert_eq!(extent_at(&e.sketch, &front, block, (30.0, 20.0)), None);
}

/// An offset plane's arrow (#162 F5): from the plane it is set off along that plane's normal by
/// the distance, and a drag on it read back as a distance, either side.
#[test]
fn an_offset_planes_arrow_runs_along_the_normal_it_is_set_off_by() {
    let e = build("unit mm\nuse std\nuse std.solids (cut, union)\n\
        v0 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0))) hint(origin: (0, 0, 12))\n\
        v0 parallel std.top\nstd.top distance(12) v0\n");
    let sk = &e.sketch;
    let id = sk.constraints.iter()
        .find(|c| c.kind == gcs_core::constraints::CKind::PlaneDistance).unwrap().id;
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(sk, az, el);
    let h = offset_handle(sk, &proj, id).expect("a plane distance");
    let close = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1) < 1e-9;
    assert!(close(h.base, seen([0.0, 0.0, 0.0], az, el)), "{h:?}");
    assert!(close(h.tip.unwrap(), seen([0.0, 0.0, 12.0], az, el)) && h.distance == 12.0, "{h:?}");
    for t in [7.0, -3.0] {
        let got = offset_at(sk, &proj, id, seen([0.0, 0.0, t], az, el)).unwrap();
        assert!((got - t).abs() < 1e-9, "{got} {t}");
    }
    // overhead, down the normal, there is nothing to drag
    let over = Projection::new(sk, az, std::f64::consts::FRAC_PI_2);
    assert!(offset_handle(sk, &over, id).unwrap().tip.is_none());
}

#[test]
fn a_thickness_is_written_the_way_it_runs() {
    let cases = [
        (Way::Behind, "12", "from: -12, to: 0", 12.0),
        (Way::Front, "12", "from: 0, to: 12", 12.0),
        (Way::Both, "12", "from: -6, to: 6", 12.0),
        (Way::Both, "2 * 3", "from: -(2 * 3) / 2, to: (2 * 3) / 2", 6.0),
    ];
    let e = build(DRAWN);
    let block = e.map.ent_named("block").unwrap().i();
    for (way, thick, said, d) in cases {
        let out = edit::set_sweep(&e, &e.program, block, &SolidSweep::thick(way, thick));
        assert_eq!(out.refused, None, "{said}");
        assert!(out.text.contains(&format!("block := solid(std.solids.Prism(face(ab, bc, cd, da), \
                                            {said}))\n")),
            "{}", out.text);
        assert!(near(volume(&build(&out.text), "block"), 2400.0 * d, 1e-9), "{said}");
    }
    assert_eq!(Way::of(-5.0, 0.0), Some((Way::Behind, 5.0)));
    assert_eq!(Way::of(0.0, 5.0), Some((Way::Front, 5.0)));
    assert_eq!(Way::of(-2.5, 2.5), Some((Way::Both, 5.0)));
    assert_eq!(Way::of(2.0, 7.0), None);
}
