//! The workspace (`overview::workspace`): every view standing on its own plane, seen by one
//! orthographic eye, with what is under the pointer asked where the eye sees it — because views
//! that lie on top of one another on the page are nowhere near one another in space.
use gcs_core::model::{EntKind, EntRef, Sketch};
use gcs_core::overview::workspace::{
    apply, look_at, nearest_point, overlapping, panes_at, pick, space_points, unseen, Projection,
};
use gcs_core::{callout, program};
use std::f64::consts::{FRAC_PI_2, PI};
use crate::common::gestures::{build, seen};

fn close(a: (f64, f64), b: (f64, f64)) {
    assert!((a.0 - b.0).hypot(a.1 - b.1) < 1e-9, "{a:?} != {b:?}");
}

fn plane(e: &program::Elaborated, name: &str) -> usize {
    e.map.ent_named(name).unwrap().i()
}

/// A point in each standard plane, and one in space.
const VIEWS: &str = "unit mm\nuse std\nuse std.motion (spins)\n\
    f := point hint((10, 4)) in std.front\nfix((10, 4)) f\n\
    s := point hint((10, 4)) in std.side\nfix((10, 4)) s\n\
    t := point hint((10, 4)) in std.top\nfix((10, 4)) t\n\
    p := point hint((10, 4))\nfix((10, 4, 0)) p\n";

/// From the front, seen square on, the page is the picture: the map is the identity.
#[test]
fn the_page_seen_from_the_front_is_the_picture() {
    let e = build(VIEWS);
    let proj = Projection::new(&e.sketch, -FRAC_PI_2, 0.0);
    let m = proj.map(None);
    for (a, b) in m.iter().zip([1.0, 0.0, 0.0, 0.0, 1.0, 0.0]) {
        assert!((a - b).abs() < 1e-12, "{m:?}");
    }
}

/// Every view's map is its page placement, its lift and the eye, multiplied out: the same place
/// `Basis::lift` stands a point at, seen from anywhere.
#[test]
fn a_map_is_the_lift_seen_by_the_eye() {
    let e = build(VIEWS);
    let sk = &e.sketch;
    // side: page x runs along +y and page y up +z; top: page x along +x and page y along +y;
    // `p` stands in space where its three numbers say, in no view
    let space = [("f", [10.0, 0.0, 4.0]), ("s", [0.0, 10.0, 4.0]), ("t", [10.0, 4.0, 0.0]),
                 ("p", [10.0, 4.0, 0.0])];
    for (az, el) in [(-FRAC_PI_2, 0.0), (0.3, 0.4), (-2.0, -0.7), (1.0, 1.2)] {
        let proj = Projection::new(sk, az, el);
        for (name, x) in space {
            let i = e.map.ent_named(name).unwrap().i();
            close(proj.point(sk, i), seen(x, az, el));
            if name != "p" {
                close(apply(proj.map(proj.view_of(i)), sk.point_xy(i)), seen(x, az, el));
            }
        }
        let p = e.map.ent_named("p").unwrap().i();
        let (x, y) = gcs_core::overview::workspace::space_points(sk, az, el)[p].unwrap();
        close((x, y), seen([10.0, 4.0, 0.0], az, el));
    }
}

/// **Drawing in no plane** (the chooser's None): `unseen` stands the point where the eye saw the
/// click, at nought deep, and the source says it as a point in space — three numbers, no `in` —
/// which elaborates back to the same place.
#[test]
fn a_point_drawn_in_no_plane_stands_in_space_where_it_was_seen() {
    for (az, el) in [(-FRAC_PI_2, 0.0), (0.3, 0.4), (-2.0, -0.7), (1.0, 1.2)] {
        let at = unseen(az, el, (12.0, -5.0));
        close(seen(at, az, el), (12.0, -5.0));
        // nought deep: on the plane through the origin square to the eye's ray
        let toward = [az.cos() * el.cos(), az.sin() * el.cos(), el.sin()];
        assert!((0..3).map(|k| at[k] * toward[k]).sum::<f64>().abs() < 1e-12, "{at:?}");
    }
    let mut e = build("unit mm\nuse std\nuse std.motion (spins)\n");
    let (az, el) = (0.3, 0.4);
    let at = unseen(az, el, (12.0, -5.0));
    let p = e.sketch.point3(at, false, "");
    close(space_points(&e.sketch, az, el)[p].unwrap(), (12.0, -5.0));
    let sk = std::mem::take(&mut e.sketch);
    let out = gcs_core::edit::reconcile(&mut e, &sk);
    let line = out.text.lines().find(|l| l.starts_with("p0 := ")).unwrap_or_default();
    assert!(line.starts_with("p0 := point hint((") && !line.contains(" in "), "{}", out.text);
    let again = build(&out.text);
    let q = again.map.ent_named("p0").unwrap().i();
    assert!(again.sketch.plane_of(q).is_none() && again.sketch.points[q].z.is_some());
    let w = again.sketch.world_point(q);
    assert!((0..3).all(|k| (w[k] - at[k]).abs() < 1e-6), "{w:?} != {at:?}");
}

/// `look_at` turns the eye square on to a plane, with the plane's `u` to the right: its map is
/// then a rotation-free similarity of the page — the plane seen as it is drawn.
#[test]
fn the_eye_looks_square_on_to_each_standard_plane() {
    let e = build(VIEWS);
    let sk = &e.sketch;
    let (az, el) = look_at(&sk.basis(plane(&e, "std.front")));
    assert!((az + FRAC_PI_2).abs() < 1e-12 && el.abs() < 1e-12, "{az} {el}");
    let (az, el) = look_at(&sk.basis(plane(&e, "std.side")));
    assert!(az.abs() < 1e-12 && el.abs() < 1e-12, "{az} {el}");
    let (_, el) = look_at(&sk.basis(plane(&e, "std.top")));
    assert!((el - FRAC_PI_2).abs() < 1e-12, "{el}");
    for name in ["std.front", "std.side", "std.top"] {
        let i = plane(&e, name);
        let (az, el) = look_at(&sk.basis(i));
        let m = *Projection::new(sk, az, el).map(Some(i));
        // the page's x runs right and its y up, unturned and unstretched
        for (a, b) in m[..2].iter().chain(&m[3..5]).zip([1.0, 0.0, 0.0, 1.0]) {
            assert!((a - b).abs() < 1e-12, "{name}: {m:?}");
        }
    }
    // and the bearing is free only at the poles: anywhere else the normal decides it
    let tilted = gcs_core::plane::Basis::explicit([1.0, 0.0, 0.0], [0.0, (PI / 3.0).cos(), (PI / 3.0).sin()]);
    let (az, _) = look_at(&tilted.unwrap());
    assert!(az.is_finite());
}

/// Four points with the same page coordinates in four views: on the page they are one spot, and
/// in space three of them are not — so a pick is asked where the eye sees them.
#[test]
fn a_pick_tells_apart_views_that_overlap_on_the_page() {
    let e = build(VIEWS);
    let sk = &e.sketch;
    let named = |n: &str| e.map.ent_named(n).unwrap();
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(sk, az, el);
    for (name, x) in [("s", [0.0, 10.0, 4.0]), ("t", [10.0, 4.0, 0.0])] {
        let at = seen(x, az, el);
        assert_eq!(pick(sk, &proj, at, 0.5, 0.01), Some(named(name)), "{name}");
        assert_eq!(nearest_point(sk, &proj, at).0, Some(named(name).i()));
    }
    // the page and std.front are one place in space, so either is the answer there
    let got = pick(sk, &proj, seen([10.0, 0.0, 4.0], az, el), 0.5, 0.01).unwrap();
    assert!(got == named("f") || got == named("p"), "{got:?}");
    // a band round where the side's point is seen holds it and nothing of the other views
    let (cx, cy) = seen([0.0, 10.0, 4.0], az, el);
    let held = overlapping(sk, &proj, (cx - 0.5, cy - 0.5), (cx + 0.5, cy + 0.5), 0.01);
    assert_eq!(held, vec![named("s")]);
}

/// A band takes whatever it touches — "crossing" selection — and only what is drawn: a line
/// through it with both ends outside, a circle whose rim passes through it, never a circle round
/// it, nor a line beside it.
#[test]
fn a_band_takes_what_it_touches() {
    let e = build("unit mm\nuse std\nuse std.motion (spins)\nin std.front {\n\
        a := point hint((0, 0))\nfix((0, 0)) a\nb := point hint((20, 0))\nfix((20, 0)) b\n\
        across := line(a, b)\n\
        c := point hint((0, 10))\nfix((0, 10)) c\nd := point hint((20, 10))\nfix((20, 10)) d\n\
        beside := line(c, d)\n\
        o := point hint((50, 0))\nfix((50, 0)) o\nring := circle(center: o) hint(r: 10)\n\
        radius(10) ring\n}\n");
    let sk = &e.sketch;
    let named = |n: &str| e.map.ent_named(n).unwrap();
    let proj = Projection::new(sk, -FRAC_PI_2, 0.0);
    // over the middle of `across`, short of `beside` and either end
    assert_eq!(overlapping(sk, &proj, (8.0, -2.0), (12.0, 2.0), 0.01), vec![named("across")]);
    // the same box drawn from its other corner is the same box
    assert_eq!(overlapping(sk, &proj, (12.0, 2.0), (8.0, -2.0), 0.01), vec![named("across")]);
    // across the circle's rim, inside its centre's reach: the rim and the centre
    let mut held = overlapping(sk, &proj, (48.0, -2.0), (62.0, 2.0), 0.01);
    held.sort();
    let mut want = vec![named("o"), named("ring")];
    want.sort();
    assert_eq!(held, want);
    // wholly inside the rim, off the centre: nothing is drawn there
    assert!(overlapping(sk, &proj, (53.0, 3.0), (55.0, 5.0), 0.01).is_empty());
}

/// A pane answers over its whole face, the nearest the eye first: seen from above and in front,
/// a place on the top pane in front of the front pane is the top's, with the front's behind it.
#[test]
fn a_pane_is_found_where_the_eye_sees_it_nearest_first() {
    let e = build(VIEWS);
    let sk = &e.sketch;
    let (top, front, side) = (plane(&e, "std.top"), plane(&e, "std.front"), plane(&e, "std.side"));
    let (az, el) = (-FRAC_PI_2, 0.5);
    let proj = Projection::new(sk, az, el);
    // the top pane in front of the front: (5, -0.3) lies off the front plane's y = 0, toward the eye
    let hits = panes_at(sk, &proj, seen([5.0, -0.3, 0.0], az, el));
    assert_eq!(hits.first(), Some(&top), "{hits:?}");
    assert!(hits.contains(&front), "the front behind it: {hits:?}");
    // a place on the front above the top: the front's place first (std.up stands there too)
    let hits = panes_at(sk, &proj, seen([5.0, 0.0, 3.0], az, el));
    let place = |i: usize| proj.views.place(Some(i));
    assert_eq!(place(hits[0]), place(front), "{hits:?}");
    // the side is seen edge on from the front, and is no place to land
    assert!(!hits.contains(&side), "{hits:?}");
    // far off every pane
    assert!(panes_at(sk, &proj, (1e4, 1e4)).is_empty());
}

/// A line drawn on a plane is picked along its figure there, and a projector between two views
/// is drawn — and picked — between where its two ends stand.
#[test]
fn lines_are_picked_where_their_ends_stand() {
    let e = build(&format!("{VIEWS}l := line(s, t)\nm := line(hint((0, 0)), hint((0, 8))) in std.side\n\
        fix((0, 0)) m.p1\nfix((0, 8)) m.p2\n"));
    let sk = &e.sketch;
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(sk, az, el);
    let mid = |a: [f64; 3], b: [f64; 3]| [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, (a[2] + b[2]) / 2.0];
    let l = e.map.ent_named("l").unwrap();
    assert_eq!(pick(sk, &proj, seen(mid([0.0, 10.0, 4.0], [10.0, 4.0, 0.0]), az, el), 0.2, 0.01), Some(l));
    // `m` stands on the side plane from its origin up page y: world z from 0 to 8
    let m = e.map.ent_named("m").unwrap();
    assert_eq!(m.kind, EntKind::Line);
    assert_eq!(pick(sk, &proj, seen([0.0, 0.0, 4.0], az, el), 0.2, 0.01), Some(m));
}

/// A circle on a tilted plane is seen as an ellipse, and picked on its rim there, not where the
/// page would put it.
#[test]
fn a_circle_on_a_tilted_plane_is_picked_on_its_rim() {
    let e = build("unit mm\nuse std\nuse std.motion (spins)\nc := circle(center: o) hint(r: 5) in std.top\no := point in std.top\n\
        fix((0, 0)) o\nfix(r == 5) c\n");
    let sk = &e.sketch;
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(sk, az, el);
    let c = e.map.ent_named("c").unwrap();
    // on the rim in space: (5, 0, 0) on the top plane
    assert_eq!(pick(sk, &proj, seen([5.0, 0.0, 0.0], az, el), 0.1, 0.01), Some(c));
    // where the page alone would have put the rim, seen from here, is off it
    let off = seen([0.0, 0.0, 5.0], az, el);
    assert_ne!(pick(sk, &proj, off, 0.1, 0.01), Some(c));
}

/// A dimension's callout is laid out in its view and picked where the eye sees its number.
#[test]
fn a_callout_is_picked_where_the_eye_sees_it() {
    let e = build("unit mm\nuse std\nuse std.place (horizontal)\nuse std.motion (spins)\na := point in std.side\nb := point hint((30, 0)) in std.side\n\
        fix((0, 0)) a\na distance(30mm) b\nhorizontal line(a, b)\n");
    let sk = &e.sketch;
    let unit = 0.05;
    let k = &callout::layout(sk, unit)[0];
    let id = k.id;
    // the label's middle, in the side's page, then seen
    let mid = (
        k.label.iter().map(|p| p.0).sum::<f64>() / 4.0,
        k.label.iter().map(|p| p.1).sum::<f64>() / 4.0,
    );
    for (az, el) in [(0.0, 0.0), (0.6, 0.5)] {
        let proj = Projection::new(sk, az, el);
        let at = apply(proj.map(Some(plane(&e, "std.side"))), mid);
        let side = Some(plane(&e, "std.side"));
        assert_eq!(callout::pick_seen(sk, unit, &proj, at, 8.0), Some((id, side)), "({az}, {el})");
        // the page reading of the same spot, which is where the front plane would be, misses
        let wrong = apply(proj.map(None), mid);
        if (wrong.0 - at.0).hypot(wrong.1 - at.1) > 1.0 {
            assert_eq!(callout::pick_seen(sk, unit, &proj, wrong, 8.0), None);
        }
    }
}

/// The workspace report says each view's place and each entity's view by the wire's codes.
#[test]
fn the_report_says_each_view() {
    let e = build(&format!("{VIEWS}l := line(s, t)\n"));
    let sk: &Sketch = &e.sketch;
    let parsed = gcs_core::json::parse(&gcs_core::report::workspace_json(sk).dump(None)).unwrap();
    assert_eq!(parsed.get("places").unwrap().arr().len(), 1 + sk.frames.len());
    assert_eq!(parsed.get("looks").unwrap().arr().len(), 1 + sk.frames.len());
    let lines = parsed.get("views").unwrap().get("line").unwrap().arr();
    // the projector between the side and the top stands in no one view
    let l = e.map.ent_named("l").unwrap();
    assert_eq!(lines[l.i()].as_i64(), -2);
    let points = parsed.get("views").unwrap().get("point").unwrap().arr();
    let s = e.map.ent_named("s").unwrap();
    assert_eq!(points[s.i()].as_i64(), plane(&e, "std.side") as i64);
    // a point in space stands in no view: it is seen where it is (`space_points`)
    let p = e.map.ent_named("p").unwrap();
    assert_eq!(points[p.i()].as_i64(), -2);
    let _ = EntRef::point(0);
}

/// A view's place is the plane it stands on in space, judged there and not by any eye: `std.up`
/// is the page turned, so one place with it, and a plane stood off the front along its normal is
/// another place — though from straight in front the two look the same.
#[test]
fn a_place_is_a_plane_in_space() {
    // the front stood off along its normal, which is -y
    let e = build("unit mm\nuse std\nuse std.motion (spins)\nback := plane\nfix(origin == (0, -10, 0)) back\nfix(dir == (1, 0, 0)) back.u\nfix(dir == (0, 0, 1)) back.v\n");
    let views = gcs_core::overview::workspace::Views::new(&e.sketch);
    let (front, up, back) = (plane(&e, "std.front"), plane(&e, "std.up"), plane(&e, "back"));
    assert_eq!(views.place(None), None, "the page is its own first place");
    assert_eq!(views.place(Some(front)), None, "std.front is the page");
    assert_eq!(views.place(Some(up)), None, "std.up is the page turned");
    assert_eq!(views.place(Some(back)), Some(back), "stood off is elsewhere");
    let proj = Projection::new(&e.sketch, -FRAC_PI_2, 0.0);
    let (m, n) = (proj.map(Some(back)), proj.map(None));
    assert!(m.iter().zip(n).all(|(a, b)| (a - b).abs() < 1e-12), "though from in front it looks the same");
}

/// A fit frames what is shown, solids included: the flange's section draws only the half of it
/// right of the axis, and the turned part reaches as far the other way.
#[test]
fn the_bounds_reach_past_a_turned_section() {
    let e = build(gcs_core::examples::source("solid_flange").unwrap());
    let proj = Projection::new(&e.sketch, -FRAC_PI_2, 0.0);
    let (x0, _, x1, _) = gcs_core::overview::workspace::bounds(&e.sketch, &proj, 0.05).unwrap();
    assert!(x0 <= -31.9 && x1 >= 31.9, "{x0} {x1}");
}

/// A blank sheet opens on the workspace, about five inches across (`overview::WORKSPACE_MM`), and
/// not on its origin, a point: from the front the box is the front's pane, 125 mm square about
/// the origin, in the document's own lengths.  A drawing larger than that frames itself.
#[test]
fn a_blank_sheet_is_framed_on_the_workspace() {
    let bounds = gcs_core::overview::workspace::bounds;
    for (src, side) in [("use std\nuse std.motion (spins)\n", 125.0), ("unit in\nuse std\nuse std.motion (spins)\n", 125.0 / 25.4)] {
        let e = build(src);
        let proj = Projection::new(&e.sketch, -FRAC_PI_2, 0.0);
        let (x0, y0, x1, y1) = bounds(&e.sketch, &proj, 0.05).unwrap();
        for (lo, hi) in [(x0, x1), (y0, y1)] {
            assert!((lo + side / 2.0).abs() < 1e-9 && (hi - side / 2.0).abs() < 1e-9,
                "{src:?}: {x0} {y0} {x1} {y1}");
        }
        // the front's pane is under a press anywhere on it
        let front = plane(&e, "std.front");
        assert!(panes_at(&e.sketch, &proj, (0.45 * side, -0.45 * side)).contains(&front));
    }
    let e = build("use std\nuse std.motion (spins)\na := point hint((0, 0)) in std.front\nfix((0, 0)) a\n\
        b := point hint((400, 0)) in std.front\nfix((400, 0)) b\nl := line(a, b)\n");
    let proj = Projection::new(&e.sketch, -FRAC_PI_2, 0.0);
    let (x0, _, x1, _) = bounds(&e.sketch, &proj, 0.05).unwrap();
    assert!(x0.abs() < 1e-9 && (x1 - 400.0).abs() < 1e-9, "{x0} {x1}");
}

/// A curve owns no point, so the view it is drawn in is what it is written over's: an envelope of
/// a point drawn in `std.top`, and an envelope of that envelope, stand in `std.top` — drawn flat
/// in the plane at z = 0 — and not on the page the front stands for (the Wankel's bore and flank).
#[test]
fn a_curve_is_drawn_in_the_view_of_what_it_is_written_over() {
    let e = build("unit mm
use std
use std.motion (spins)
in std.top {
  centre := point
  fix((0, 0)) centre
  hub := point
  fix((15, 0)) hub
  apex := point
  fix((120, 0)) apex
}
counter := frame
counter spins(-1) centre
spin := frame
spin spins(-2 / 3) hub
bore := envelope(apex over t in (0deg, 1080deg), under: spin, seen_from: counter)
flank := envelope(bore over t in (10deg, 170deg), under: counter, seen_from: spin)
");
    let top = plane(&e, "std.top");
    let views = gcs_core::overview::workspace::Views::new(&e.sketch);
    let scene = gcs_core::overview::scene3d(&e.sketch, 0.1);
    for name in ["bore", "flank"] {
        let c = e.map.ent_named(name).unwrap();
        assert_eq!(views.entity_view(&e.sketch, c), Ok(Some(top)), "{name}");
        let drawn: Vec<_> = scene.iter().filter(|it| it.of == Some(c)).collect();
        assert!(!drawn.is_empty(), "{name} is drawn");
        for it in drawn {
            assert_eq!(it.in_plane, Some(EntRef::frame(top)), "{name}");
            assert!(it.pts.iter().all(|p| p[2].abs() < 1e-9), "{name} lies in the plane z = 0");
            assert!(it.pts.iter().any(|p| p[1].abs() > 1.0), "{name} reaches off the x axis");
        }
    }
}

/// A 20 × 10 block on `std.top`, 5 deep below it, and a second one under it — seen from above,
/// the upper hides the lower — and a third with a bore cut through it, at x = 40.
const BLOCKS: &str = "unit mm\nuse std\nuse std.solids (cut)\nuse std.motion (spins)\n\
    component Slab(x: Length) gives (sec: face) {\n\
      a := point hint((x, 0))\nb := point hint((x + 20mm, 0))\n\
      c := point hint((x + 20mm, 10))\nd := point hint((x, 10))\n\
      fix((x, 0)) a\nfix((x + 20mm, 0)) b\nfix((x + 20mm, 10)) c\nfix((x, 10)) d\n\
      ab := line(a, b)\nbc := line(b, c)\ncd := line(c, d)\nda := line(d, a)\n\
      sec := face(ab, bc, cd, da)\n\
    }\n\
    in std.top {\nupper := Slab(x: 0mm)\nlower := Slab(x: 0mm)\nholed := Slab(x: 40mm)\n\
    o := point hint((50, 5))\nhole := circle(center: o) hint(r: 3)\n}\n\
    top := solid(std.solids.Prism(upper.sec, from: -5, to: 0))\n\
    bottom := solid(std.solids.Prism(lower.sec, from: -30, to: -20))\n\
    stock := solid(std.solids.Prism(holed.sec, from: -5, to: 0))\nbody := solid(stock)\n\
    bore := solid(std.solids.Through(face(hole)))\nbore cut body\n";

/// **A pick passes by what a section took away** (`Sketch::cut`): the top block cut halfway down
/// its depth, the half above taken away, is met by a ray down onto the cut at the face the cut
/// leaves — the block whole, a face of `""`, which `under` lists as the object and not as a face.
/// Kept the other way, the block's upper face is met again; and from below, the lower block,
/// all of it taken away, lets the ray through to the top block's cut face.
#[test]
fn a_pick_passes_by_what_a_section_took_away() {
    use gcs_core::overview::workspace::{pick_solid, under, Under};
    use gcs_core::plane::Basis;
    let mut e = build(BLOCKS);
    let top = e.map.ent_named("top").unwrap().i();
    let (x, y) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let (az, el) = (0.6, 0.5);
    let middle = [10.0, 5.0, -2.5];
    e.sketch.cut = Some(Basis { u: x, v: y, o: [0.0, 0.0, -2.5] });
    let sk = &e.sketch;
    let proj = Projection::new(sk, az, el);
    let hit = pick_solid(sk, &proj, seen(middle, az, el)).expect("the cut face");
    assert_eq!((hit.solid, hit.face.as_str()), (top, ""));
    assert!(hit.at.iter().zip(middle).all(|(a, b)| (a - b).abs() < 1e-9), "{:?}", hit.at);
    let all = under(sk, &proj, seen(middle, az, el), 0.1, 0.01);
    assert!(!all.iter().any(|u| matches!(u, Under::Face(h) if h.face.is_empty())), "{all:?}");
    assert!(all.contains(&Under::Object(top)), "{all:?}");
    // the other side kept
    e.sketch.cut = Some(Basis { u: y, v: x, o: [0.0, 0.0, -2.5] });
    let sk = &e.sketch;
    let hit = pick_solid(sk, &proj, seen([10.0, 5.0, 0.0], az, el)).expect("the upper face");
    assert_eq!(hit.solid, top);
    assert!(hit.face.starts_with("top."), "{}", hit.face);
    // looking up all but square, the ray through the cut passes through the lower block first
    let below = Projection::new(sk, az, -1.5);
    let hit = pick_solid(sk, &below, seen(middle, az, -1.5)).expect("the cut face");
    assert_eq!((hit.solid, hit.face.as_str()), (top, ""), "the lower block is taken away");
    e.sketch.cut = None;
    let hit = pick_solid(&e.sketch, &below, seen(middle, az, -1.5)).expect("the lower block");
    assert_eq!(hit.solid, e.map.ent_named("bottom").unwrap().i(), "uncut, it is met first");
}

#[test]
fn a_click_on_a_solid_picks_the_face_nearest_the_eye() {
    use gcs_core::overview::workspace::pick_solid;
    let e = build(BLOCKS);
    let sk = &e.sketch;
    let solid = |n: &str| e.map.ent_named(n).unwrap().i();
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(sk, az, el);
    // the middle of the top block's upper face: the ray meets it there, before the lower block
    let hit = pick_solid(sk, &proj, seen([10.0, 5.0, 0.0], az, el)).expect("the top block");
    assert_eq!(hit.solid, solid("top"));
    let toward = [az.cos() * el.cos(), az.sin() * el.cos(), el.sin()];
    let expected = 10.0 * toward[0] + 5.0 * toward[1];
    assert!((hit.depth - expected).abs() < 1e-9, "{} {expected}", hit.depth);
    assert!(hit.face.starts_with("top."), "{}", hit.face);
    // and where in space it met it, for a sketch on the face to start at
    assert!(hit.at.iter().zip([10.0, 5.0, 0.0]).all(|(a, b)| (a - b).abs() < 1e-9), "{:?}", hit.at);
    // past every object, nothing
    assert_eq!(pick_solid(sk, &proj, seen([10.0, 80.0, 0.0], az, el)), None);
    // a face of a body is named where it was made — the stock's — and the object is the body
    let hit = pick_solid(sk, &proj, seen([43.0, 5.0, 0.0], az, el)).expect("the body");
    assert_eq!(hit.solid, solid("body"));
    assert!(hit.face.starts_with("stock."), "{}", hit.face);
    // and from overhead, down the bore, the ray passes through the hole
    let overhead = Projection::new(sk, az, 1.5);
    assert_eq!(pick_solid(sk, &overhead, seen([50.0, 5.0, 0.0], az, 1.5)), None);
    // the box beneath: the lower block alone, from below
    let under = Projection::new(sk, az, -0.5);
    let hit = pick_solid(sk, &under, seen([10.0, 5.0, -30.0], az, -0.5)).expect("the bottom block");
    assert_eq!(hit.solid, solid("bottom"));
}

/// Axes on a drawing that reaches 50 out: a line along part of `std.x`, and an axis parallel to
/// `std.y` through (10, 0, 10) — seen end on from the front.
const AXES: &str = "unit mm\nuse std\nuse std.motion (spins)\nin std.front {\n\
    a := point hint((5, 0))\nb := point hint((25, 0))\nfar := point hint((40, 30))\n\
    on_x := line(a, b)\nfix((5, 0)) a\nfix((25, 0)) b\nfix((40, 30)) far\n}\n\
    t := axis hint(dir: (0, 1, 0))\nfix(dir == (0, 1, 0), origin == (10, 0, 10)) t\n";

/// An axis is picked along the line the box draws it as, under anything drawn, never end on.
#[test]
fn an_axis_is_picked_where_it_is_drawn_and_the_drawing_outranks_it() {
    let e = build(AXES);
    let sk = &e.sketch;
    let axis = |n: &str| Some(e.map.ent_named(n).unwrap());
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(sk, az, el);
    // along std.x past the drawn line: the axis; on the line: the line
    assert_eq!(pick(sk, &proj, seen([35.0, 0.0, 0.0], az, el), 0.5, 0.01), axis("std.x"));
    assert_eq!(pick(sk, &proj, seen([15.0, 0.0, 0.0], az, el), 0.5, 0.01), axis("on_x"));
    // the drawn axis, from three quarters
    assert_eq!(pick(sk, &proj, seen([10.0, 20.0, 10.0], az, el), 0.5, 0.01), axis("t"));
    // from the front it is seen end on, a dot: not picked
    let front = Projection::new(sk, -FRAC_PI_2, 0.0);
    assert_eq!(pick(sk, &front, seen([10.0, 0.0, 10.0], -FRAC_PI_2, 0.0), 0.5, 0.01), None);
}

/// **A curve traced in space is picked where it is drawn** (#363): a spline over points in space
/// is a curve in space, in no view, drawn by the box as its polyline — and a click on that
/// polyline, as the eye sees it from any side, picks it, by the name the document gave the
/// spline; beside it, nothing.
#[test]
fn a_curve_traced_in_space_is_picked_where_it_is_drawn() {
    let e = build("use std\na := point hint((0, 0, 0))\nb := point hint((10, 20, 5))\n\
                   c := point hint((30, -10, 15))\nd := point hint((40, 10, 0))\n\
                   s := spline(a, b, c, d)\n");
    let sk = &e.sketch;
    let s = e.map.ent_named("s").unwrap();
    assert_eq!(s.kind, EntKind::Traced, "drawn as a curve in space");
    let poly = gcs_core::overview::traced_polyline(sk, s.i(), 0.01);
    let mid = poly[poly.len() / 2];
    for (az, el) in [(0.6, 0.5), (-FRAC_PI_2, 0.0), (2.0, -0.4)] {
        let proj = Projection::new(sk, az, el);
        assert_eq!(pick(sk, &proj, seen(mid, az, el), 0.5, 0.01), Some(s), "from ({az}, {el})");
    }
    let proj = Projection::new(sk, 0.6, 0.5);
    let off = seen([mid[0], mid[1], mid[2] + 30.0], 0.6, 0.5);
    assert_eq!(pick(sk, &proj, off, 0.5, 0.01), None, "beside it, nothing");
}

/// A blank sheet's axes are drawn one arrow each: `std.back`, which lies on `std.x` reversed, is
/// that line drawn once, the first declared's, and not a second head pointing left.  An axis
/// on a line of its own is drawn, whatever it is parallel to.
#[test]
fn an_axis_lying_on_one_already_drawn_is_not_drawn_again() {
    use gcs_core::overview::{scene3d, Part};
    let e = build(AXES);
    let sk = &e.sketch;
    let named = |n: &str| e.map.ent_named(n).unwrap();
    let scene = scene3d(sk, 0.0);
    let strokes = |n: &str| {
        scene.iter().filter(|it| it.what == Part::Drawn && it.of == Some(named(n))).collect::<Vec<_>>()
    };
    assert!(strokes("std.back").is_empty());
    for n in ["std.x", "std.y", "std.z", "t"] {
        assert_eq!(strokes(n).len(), 3, "{n}: its line and its head's two barbs");
    }
    // the x axis's head is at its +x end: both barbs start there
    let x = strokes("std.x");
    let tip = x[0].pts[1];
    assert!(tip[0] > 0.0 && x[1..].iter().all(|b| b.pts[0] == tip), "{tip:?}");
}

/// The box asks for the scene in layers: the datums every frame a drag moves them, the objects'
/// creases once the pose settles.  Each layer is its part of the whole scene and nothing else.
#[test]
fn the_scene_comes_in_a_datum_layer_and_an_object_layer() {
    use gcs_core::overview::{scene3d, scene3d_of, Layer};
    let e = build(BLOCKS);
    let sk = &e.sketch;
    let part = |it: &gcs_core::overview::Item3| format!("{:?}", it.what);
    let all = scene3d(sk, 0.0);
    let datums = scene3d_of(sk, 0.0, Layer::Datums);
    let objects = scene3d_of(sk, 0.0, Layer::Objects);
    assert!(datums.iter().any(|it| part(it) == "Face") && datums.iter().any(|it| part(it) == "Axis"));
    // the axes in space are datums; the sheet's own drawing and the creases are not
    assert!(datums.iter().all(|it| part(it) != "Solid"));
    assert!(datums.iter().filter(|it| part(it) == "Drawn").all(|it| it.of.unwrap().kind == EntKind::Axis));
    assert!(!objects.is_empty() && objects.iter().all(|it| part(it) == "Solid"));
    let creases = |s: &[gcs_core::overview::Item3]| s.iter().filter(|it| part(it) == "Solid").count();
    assert_eq!(creases(&objects), creases(&all));
}

/// A plane is picked by its pane's frame, where the box draws it — beneath the drawing and the
/// axes, and not inside the pane, where a press lands on what is drawn there or starts a band.
/// A place is one pane, its first plane's, and one seen edge on is not picked.
#[test]
fn a_plane_is_picked_by_its_panes_frame() {
    let e = build(AXES);
    let sk = &e.sketch;
    let named = |n: &str| Some(e.map.ent_named(n).unwrap());
    let (az, el) = (-FRAC_PI_2, 0.0);
    let proj = Projection::new(sk, az, el);
    // the front's pane, from the front: its frame's corners, and the middle of each side
    let front = proj.views.place(Some(plane(&e, "std.front")));
    assert_eq!(front, proj.views.place(Some(plane(&e, "std.up"))), "one place");
    let frame: Vec<(f64, f64)> = gcs_core::overview::scene3d(sk, 0.0)
        .iter()
        .find(|i| i.of == named("std.front") && matches!(i.what, gcs_core::overview::Part::Face))
        .expect("the front's pane")
        .pts
        .iter()
        .map(|&x| seen(x, az, el))
        .collect();
    let span = |k: fn(&(f64, f64)) -> f64| {
        let (lo, hi) = (f64::INFINITY, f64::NEG_INFINITY);
        frame.iter().map(k).fold((lo, hi), |m, v| (m.0.min(v), m.1.max(v)))
    };
    let ((x0, x1), (y0, y1)) = (span(|p| p.0), span(|p| p.1));
    let mid = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    for at in [(mid.0, y1), (x1, mid.1), (mid.0, y1 + 0.3), (x0 - 0.3, mid.1 + 7.0)] {
        assert_eq!(pick(sk, &proj, at, 0.5, 0.01), named("std.front"), "{at:?} on {frame:?}");
    }
    // inside the pane, off everything drawn: nothing — and well off the frame, nothing
    assert_eq!(pick(sk, &proj, (mid.0, mid.1 + 7.0), 0.5, 0.01), None);
    assert_eq!(pick(sk, &proj, (x1 + 5.0, mid.1), 0.5, 0.01), None);
    // the side and the top are seen edge on from the front: their frames are lines, not picked
    // even where the line falls; std.x, drawn along the top's, outranks it
    let picked = pick(sk, &proj, (x0 + 1.0, 0.0), 0.5, 0.01);
    assert!(picked != named("std.top") && picked != named("std.side"), "{picked:?}");
    // from three quarters, the top's pane is a pane, picked by its frame
    let (az, el) = (0.6, 0.5);
    let proj = Projection::new(sk, az, el);
    let top = gcs_core::overview::scene3d(sk, 0.0)
        .into_iter()
        .find(|i| i.of == named("std.top") && matches!(i.what, gcs_core::overview::Part::Face))
        .expect("the top's pane");
    // the far corner, off every axis
    let on = seen(top.pts[2], az, el);
    assert_eq!(pick(sk, &proj, on, 0.5, 0.01), named("std.top"));
}

/// A line and a circle on the front, a fixed point and a free one, a dimension, an axis standing
/// up beside them and a disc made of the circle (#678).
const KINDS: &str = "unit mm\nuse std\nuse std.place (horizontal)\nuse std.solids (cut)\nuse std.motion (spins)\nin std.front {\n\
    a := point hint((0, 0))\nfix((0, 0)) a\nb := point hint((40, 0))\nab := line(a, b)\n\
    horizontal ab\na distance(40) b\n\
    o := point hint((20, 30))\nfix((20, 30)) o\nrim := circle(center: o) hint(r: 10)\n}\n\
    t := axis hint(dir: (0, 0, 1))\nfix(dir == (0, 0, 1), origin == (80, 0, 0)) t\n\
    disc := solid(std.solids.Prism(face(rim), from: -5, to: 0))\n";

/// **A kind turned off is not drawn, not lit and not picked** (#678), as a hidden row is not: each
/// of objects, planes, axes, sketches and points, off on its own, is passed by every pick,
/// `under`, a band and the bounds, and the scene the box draws; dimensions go from the callouts
/// unless asked for; and a plane shown whatever its kind is shown with the planes off.
#[test]
fn a_kind_turned_off_is_not_picked_under_or_framed() {
    use gcs_core::model::Kinds;
    use gcs_core::overview::workspace::{bounds, pick_solid, under, Under};
    use gcs_core::overview::{scene3d_of, Layer, Part};
    let mut e = build(KINDS);
    let named = |n: &str| e.map.ent_named(n).unwrap();
    let (a, ab, rim, t) = (named("a"), named("ab"), named("rim"), named("t"));
    let front = named("std.front");
    let disc = named("disc").i();
    let (az, el) = (-FRAC_PI_2, 0.0);
    let (tol, unit) = (0.5, 0.05);
    // the line's middle, the rim's top, the disc's face, the axis beside it, and empty pane
    let (on_line, on_rim, on_disc, on_axis, on_pane) =
        ((20.0, 0.0), (20.0, 40.0), (24.0, 33.0), (80.0, 20.0), (-30.0, -40.0));
    let sk = &mut e.sketch;
    let everything = |sk: &Sketch| {
        let proj = Projection::new(sk, az, el);
        let under_all: Vec<Under> = [on_line, on_rim, on_disc, on_axis]
            .into_iter().flat_map(|at| under(sk, &proj, at, tol, unit)).collect();
        let band = overlapping(sk, &proj, (-60.0, -60.0), (100.0, 60.0), unit);
        let scene = scene3d_of(sk, 0.0, Layer::All);
        (proj, under_all, band, scene)
    };
    let drawn = |under_all: &[Under], e: EntRef| under_all.contains(&Under::Drawn(e));
    let object = |under_all: &[Under]| under_all.iter()
        .any(|u| matches!(u, Under::Object(_) | Under::Face(_) | Under::Edge { .. }));

    // everything shown, all of it found
    let (proj, under_all, band, scene) = everything(sk);
    assert_eq!(pick(sk, &proj, (0.0, 0.0), tol, unit), Some(a));
    assert_eq!(pick(sk, &proj, on_line, tol, unit), Some(ab));
    assert_eq!(pick(sk, &proj, on_rim, tol, unit), Some(rim));
    assert_eq!(pick(sk, &proj, on_axis, tol, unit), Some(t));
    assert_eq!(pick_solid(sk, &proj, on_disc).map(|h| h.solid), Some(disc));
    assert!(panes_at(sk, &proj, on_pane).contains(&front.i()));
    assert!(drawn(&under_all, ab) && drawn(&under_all, rim) && drawn(&under_all, t));
    assert!(object(&under_all));
    assert!(band.contains(&a) && band.contains(&ab) && band.contains(&rim));
    assert!(scene.iter().any(|it| it.what == Part::Face && it.of == Some(front)));
    assert!(scene.iter().any(|it| it.what == Part::Solid));
    assert!(scene.iter().any(|it| it.of == Some(t)));
    let whole = bounds(sk, &proj, unit).unwrap();
    assert!(!callout::layout(sk, unit).is_empty());

    // objects off: the disc is neither met nor drawn, and the box no longer reaches its depth
    sk.set_kinds(Kinds::ALL.without(Kinds::OBJECTS), []);
    let (proj, under_all, _, scene) = everything(sk);
    assert_eq!(pick_solid(sk, &proj, on_disc), None);
    assert!(!object(&under_all));
    assert!(!scene.iter().any(|it| it.what == Part::Solid));
    assert!(gcs_core::overview::shown_objects(sk).is_empty());
    assert_eq!(pick(sk, &proj, on_rim, tol, unit), Some(rim), "the rest is still picked");

    // planes off: no pane, none landed on, none framed
    sk.set_kinds(Kinds::ALL.without(Kinds::PLANES), []);
    let (proj, under_all, band, scene) = everything(sk);
    assert!(!panes_at(sk, &proj, on_pane).contains(&front.i()));
    assert!(!scene.iter().any(|it| it.what == Part::Face || it.what == Part::Axis));
    assert!(!under_all.iter().any(|u| matches!(u, Under::Drawn(r) if r.kind == EntKind::Frame)));
    assert!(!band.iter().any(|r| r.kind == EntKind::Frame));
    // a plane shown whatever its kind — the one drawn on — has its pane
    sk.set_kinds(Kinds::ALL.without(Kinds::PLANES), [front]);
    let (proj, _, _, scene) = everything(sk);
    assert!(panes_at(sk, &proj, on_pane).contains(&front.i()));
    assert!(scene.iter().any(|it| it.what == Part::Face && it.of == Some(front)));

    // axes off
    sk.set_kinds(Kinds::ALL.without(Kinds::AXES), []);
    let (proj, under_all, band, scene) = everything(sk);
    assert_ne!(pick(sk, &proj, on_axis, tol, unit), Some(t));
    assert!(!drawn(&under_all, t) && !band.contains(&t));
    assert!(!scene.iter().any(|it| it.of.is_some_and(|r| r.kind == EntKind::Axis)));

    // sketches off: the figures and their points go, the objects and datums stay
    sk.set_kinds(Kinds::ALL.without(Kinds::SKETCHES), []);
    let (proj, under_all, band, scene) = everything(sk);
    let sketched = |r: EntRef| matches!(r.kind, EntKind::Point | EntKind::Line | EntKind::Circle);
    for at in [(0.0, 0.0), on_line, on_rim] {
        assert!(!pick(sk, &proj, at, tol, unit).is_some_and(sketched), "{at:?}");
    }
    assert!(!drawn(&under_all, ab) && !drawn(&under_all, rim));
    assert!(!band.iter().any(|&r| sketched(r)));
    assert!(!scene.iter().any(|it| it.of.is_some_and(sketched)));
    assert!(object(&under_all) && drawn(&under_all, t));
    // and the callouts on them with them
    assert!(callout::layout(sk, unit).is_empty());
    let b = bounds(sk, &proj, unit).unwrap();
    assert!(b.1 > whole.1 + 1e-6 || b.0 > whole.0 + 1e-6, "the line not framed: {b:?} {whole:?}");

    // points off: the points go, their line stays
    sk.set_kinds(Kinds::ALL.without(Kinds::POINTS), []);
    let (proj, under_all, band, _) = everything(sk);
    assert_eq!(pick(sk, &proj, (0.0, 0.0), tol, unit), Some(ab));
    assert_eq!(nearest_point(sk, &proj, (0.0, 0.0)).0, None);
    assert!(!under_all.iter().any(|u| matches!(u, Under::Drawn(r) if r.kind == EntKind::Point)));
    assert!(!band.contains(&a) && band.contains(&ab));
    assert!(sk.unseen().contains(&a) && !sk.unseen().contains(&ab));

    // dimensions off: none laid out for the workspace unless asked for, and nothing else gone
    sk.set_kinds(Kinds::ALL.without(Kinds::DIMENSIONS), []);
    let laid = |sk: &Sketch, ids: Option<&[u32]>| {
        gcs_core::report::selected_callouts_json(sk, unit, ids).get("items").unwrap().arr().len()
    };
    assert_eq!(laid(sk, None), 0);
    let id = sk.constraints.iter().find(|c| c.kind.name() == "Distance").unwrap().id;
    assert_eq!(laid(sk, Some(&[id])), 1, "the one being edited still is");
    assert!(sk.unseen().is_empty());

    // and turned on again, everything is back
    sk.set_kinds(Kinds::ALL, []);
    let (proj, _, _, _) = everything(sk);
    assert_eq!(bounds(sk, &proj, unit), Some(whole));
    assert!(laid(sk, None) > 0);
    assert_eq!(Kinds::from_bits(Kinds::ALL.bits() | 1 << 20), Kinds::ALL);
}

/// **The kinds' bits are the core's, published** (#678): the registry says each kind a front end
/// may turn off, every one of `Kinds::ALL` once and by one bit, so a binding's table can be held
/// to it (`shown.test.ts`) and a kind added here is missed there by a test and not by a reader.
#[test]
fn the_registry_publishes_every_kind_and_its_bit() {
    use gcs_core::model::Kinds;
    let mut all = Kinds::NONE;
    for (name, k) in Kinds::NAMED {
        assert_eq!(k.bits().count_ones(), 1, "{name}");
        assert!(!all.contains(k), "{name} shares its bit");
        all = all.with(k);
    }
    assert_eq!(all, Kinds::ALL);
    let reg = gcs_core::report::registry_json();
    let shown: Vec<(String, u32)> = reg.get("shown").unwrap().arr().iter()
        .map(|k| (k.get("name").unwrap().as_str().to_string(), k.get("bit").unwrap().as_f64() as u32))
        .collect();
    assert_eq!(shown, Kinds::NAMED.map(|(n, k)| (n.to_string(), k.bits())));
}

/// **An assembly shown on its parts draws its datums the size of its objects** (#679): with
/// `on_parts`, a pane is the box of what is shown standing on it and no narrower than half the
/// objects' largest side — not the workspace's 125 mm, nor what a closed part's hidden sketch
/// reaches — and an axis reaches as far; without it, as it always was.
#[test]
fn an_assembly_on_its_parts_draws_its_datums_the_size_of_its_objects() {
    use gcs_core::overview::{scene3d_of, Layer, Part};
    let mut e = build(KINDS);
    let named = |n: &str| e.map.ent_named(n).unwrap();
    let front = named("std.front");
    let x = named("std.x");
    let hidden = ["a", "b", "o", "ab", "rim"].map(named);
    let sizes = |sk: &Sketch| {
        let scene = scene3d_of(sk, 0.0, Layer::Datums);
        let pane = scene.iter().find(|it| it.what == Part::Face && it.of == Some(front)).unwrap();
        let xs: Vec<f64> = pane.pts.iter().map(|p| p[0]).collect();
        let width = xs.iter().cloned().fold(f64::MIN, f64::max)
            - xs.iter().cloned().fold(f64::MAX, f64::min);
        let axis = scene.iter().find(|it| it.of == Some(x)).unwrap();
        (width, (axis.pts[1][0] - axis.pts[0][0]).abs())
    };
    let sk = &mut e.sketch;
    let (width, axis) = sizes(sk);
    assert!(width >= 125.0 - 1e-9 && axis >= 125.0 - 1e-9, "{width} {axis}");
    // the disc is 20 across: a datum half that, round what is shown on the front
    sk.on_parts = true;
    let (width, axis) = sizes(sk);
    assert!((width - 52.0).abs() < 1e-6, "the drawing on the front, and a margin: {width}");
    assert!((axis - 10.0).abs() < 1e-9, "{axis}");
    // what a closed part draws is hidden, and sizes nothing
    sk.set_hidden(hidden, []);
    let (width, _) = sizes(sk);
    assert!((width - 13.0).abs() < 1e-6, "{width}");
    // with no object shown, the workspace again
    sk.set_kinds(gcs_core::model::Kinds::ALL.without(gcs_core::model::Kinds::OBJECTS), []);
    let (width, _) = sizes(sk);
    assert!(width >= 125.0 - 1e-9, "{width}");
    // before a host has built the disc (#668), sized off the drawing it is made from, 40 across
    let mut fresh = build(KINDS);
    let sk = &mut fresh.sketch;
    sk.supply_objects(true);
    assert_eq!(sk.object_jobs().len(), 1);
    sk.on_parts = true;
    let (_, axis) = sizes(sk);
    assert!((axis - 20.0).abs() < 1e-9, "{axis}");
}
