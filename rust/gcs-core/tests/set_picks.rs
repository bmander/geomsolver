//! The sets of a drawing picked where the eye sees them, by the name the document has for them
//! (#106): what a press lands on, what it is called, and what is written with it.

use crate::common::read_solved;
use gcs_core::edit::{self, WordRequest};
use gcs_core::json::Json;
use gcs_core::model::Sketch;
use gcs_core::overview::workspace::{pick, pick_set, under, Projection, SetHit, Under};
use gcs_core::overview::set_name;
use gcs_core::program::Elaborated;
use gcs_core::report::sets_json;

/// Two instances of one component, a ball in each; a set used through its boundary; and one written
/// where it is used.
const NAMED: &str = "use std\nuse std.place (horizontal)\n\
    component Rig(o: point) \
        gives (ball: set, rim: set) {\n  ball := { p | p distance(10mm) o }\n  q := point in std.front hint((8, 0))\n  \
      h := line(o, q)\n  horizontal h\n  q in ball\n  \
      rim := { p | p distance(<= 4mm) o }\n  s := point in std.front hint((3, 0))\n  \
      s in h\n  s in boundary(rim)\n}\n\
    o := point in std.front\nfix((0, 0)) o\ne := point in std.front\nfix((60, 0)) e\n\
    u := Rig(o)\nv := Rig(e)\n\
    k := { p | p distance(<= 25mm) o }\na := point in std.front hint((0, 25))\na in boundary(k)\n\
    c := point in std.front hint((3, 4))\nc in { p | p distance(5mm) o }\n";

/// The eye square on to the front, where a place of it is seen where it is drawn.
fn front(sk: &Sketch) -> Projection {
    Projection::new(sk, -std::f64::consts::FRAC_PI_2, 0.0)
}

fn at(sk: &Sketch, p: (f64, f64)) -> Option<(String, bool)> {
    pick_set(sk, &front(sk), p, 0.3).map(|h| (sk.set_uses[h.of].set.clone(), h.surface))
}

fn write(e: &Elaborated, id: &str, args: &[(&str, &str)]) -> edit::Edit {
    let args = args.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect();
    edit::write_word(&e.program, &WordRequest { id: id.into(), args, plane: None })
}

#[test]
fn a_set_is_picked_on_its_curve_by_the_name_the_document_has_for_it() {
    let (e, sk) = read_solved(NAMED);
    let named = |p| at(&sk, p).map(|(s, _)| s);
    // each instance's ball is its own, and a boundary is said as one
    assert_eq!(named((-10.0, 0.0)).as_deref(), Some("u.ball"));
    assert_eq!(named((50.0, 0.0)).as_deref(), Some("v.ball"));
    assert_eq!(named((-4.0, 0.0)).as_deref(), Some("boundary(u.rim)"));
    assert_eq!(named((-25.0, 0.0)).as_deref(), Some("boundary(k)"));
    assert_eq!(named((-5.0, 0.0)).as_deref(), Some("{ p | p distance(5mm) o }"));
    assert_eq!(named((-15.0, 0.0)), None);
    // where each is made and used, in the document
    let said = sets_json(&e, &sk);
    let text = |j: &Json, key: &str| j.get(key).map(|s| {
        let s = s.arr();
        e.program.text()[s[0].as_i64() as usize..s[1].as_i64() as usize].to_string()
    });
    let of = |set: &str| said.arr().iter().find(|j| j.get("set").unwrap().as_str() == set).unwrap();
    assert_eq!(text(of("v.ball"), "made").as_deref(), Some("ball := { p | p distance(10mm) o }"));
    assert_eq!(text(of("boundary(k)"), "made").as_deref(), Some("k := { p | p distance(<= 25mm) o }"));
    assert_eq!(text(of("boundary(k)"), "at").as_deref(), Some("a in boundary(k)"));
    let written = of("{ p | p distance(5mm) o }");
    assert!(written.get("name").is_none() && written.get("made").is_none());
    assert_eq!(text(written, "at").as_deref(), Some("c in { p | p distance(5mm) o }"));
}

#[test]
fn what_is_picked_writes_as_it_is_named() {
    let src = format!("{NAMED}x := point in std.front hint((50, 5))\n\
                       y := point in std.front hint((-40, -30))\nl := line(x, y)\n");
    let (e, sk) = read_solved(&src);
    for set in sk.set_uses.iter().filter(|u| set_name(u).is_some()).map(|u| u.set.as_str()) {
        let on = write(&e, "in", &[("p", "x"), ("q", set)]);
        assert_eq!(on.refused, None, "{set}");
        assert!(on.text.ends_with(&format!("x in {set}\n")), "{}", on.text);
        let line = gcs_core::lexicon::entry(None, "tangent").unwrap();
        let ops = line.slots.iter().filter(|s| matches!(s.role.as_str(), "left" | "right"));
        let args: Vec<(&str, &str)> = ops.map(|s| s.key.as_str()).zip(["l", set]).collect();
        let touch = write(&e, "tangent", &args);
        assert_eq!(touch.refused, None, "{set}");
        assert!(touch.text.ends_with(&format!("l tangent {set}\n")), "{}", touch.text);
    }
}

/// A sphere drawn as a surface about a block: met before the block from outside it, and behind it
/// where the block stands in front.
#[test]
fn a_surface_is_picked_where_no_object_stands_in_front_of_it() {
    let block = |lo: f64, hi: f64| format!(
        "use std\nuse std.solids\nin std.top {{\nc1 := point\nc2 := point\nc3 := point\nc4 := point\n\
         fix((-5, -5)) c1\nfix((5, -5)) c2\nfix((5, 5)) c3\nfix((-5, 5)) c4\n\
         f := face(c1, c2, c3, c4, -> close)\n}}\n\
         body := solid(std.solids.Prism(f, from: {lo}mm, to: {hi}mm))\n\
         o := point\nfix((0, 0, 0)) o\nS := {{ p | p distance(30mm) o }}\n\
         q := point hint((10, 20, 15))\nq in S\n");
    for (lo, hi, seen) in [(-4.0, 4.0, true), (40.0, 50.0, false)] {
        let (_, sk) = read_solved(&block(lo, hi));
        // from above
        let proj = Projection::new(&sk, 0.0, std::f64::consts::FRAC_PI_2);
        let hit = pick_set(&sk, &proj, (0.7, 0.4), 0.3);
        assert_eq!(hit, seen.then_some(SetHit { of: 0, surface: true }), "{lo}..{hi}");
        let all = under(&sk, &proj, (0.7, 0.4), 0.3, 0.05);
        let (set, face) = (|u: &Under| matches!(u, Under::Set(_)), |u: &Under| matches!(u, Under::Face(_)));
        let first = |f: &dyn Fn(&Under) -> bool| all.iter().position(f).unwrap();
        assert_eq!(first(&set) < first(&face), seen, "{all:?}");
        // off the block, the sphere alone; off both, nothing
        assert!(pick_set(&sk, &proj, (15.0, 8.0), 0.3).is_some());
        assert_eq!(pick_set(&sk, &proj, (31.0, 12.0), 0.3), None);
    }
}

/// A section takes away what it takes of a surface, and what is hidden is not picked.
#[test]
fn a_set_not_drawn_is_not_picked() {
    let (e, mut sk) = read_solved("use std\no := point\nfix((0, 0, 0)) o\nS := { p | p distance(30mm) o }\n\
                                   q := point hint((10, 20, 15))\nq in S\n");
    let above = |sk: &Sketch| Projection::new(sk, 0.0, std::f64::consts::FRAC_PI_2);
    let near = pick_set(&sk, &above(&sk), (3.0, 4.0), 0.3);
    assert!(near.is_some());
    sk.set_hidden([crate::common::ent(&e, "q")], []);
    assert_eq!(pick_set(&sk, &above(&sk), (3.0, 4.0), 0.3), None);
    let (_, sk) = read_solved(NAMED);
    // a point drawn on a curve is picked before it
    let proj = front(&sk);
    let q = sk.set_uses.iter().find(|u| u.set == "u.ball").unwrap().point as usize;
    assert_eq!(pick(&sk, &proj, proj.point(&sk, q), 0.3, 0.05).map(|e| e.i()), Some(q));
}
