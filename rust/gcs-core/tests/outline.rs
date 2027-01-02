//! **The model outline** (#435, `overview::outline`): every instance the document makes and its
//! members, as a tree in source order — and what hiding a row takes out of the workspace: not
//! drawn, not picked and not framed, while it still solves.
use gcs_core::model::{EntKind, EntRef};
use gcs_core::overview::outline::{outline, Node, NodeKind};
use gcs_core::overview::workspace::{
    bounds, bounds_of, overlapping, pick, pick_solid, under, Projection, Under,
};
use gcs_core::overview::{scene3d_of, Layer, Part};
use std::f64::consts::FRAC_PI_2;
use crate::common::gestures::build;

/// A component instance, a ring, an object made of two features and `use std`.
const DOC: &str = "unit mm\nuse std\nuse std.place (horizontal)\nuse std.solids (cut)\n\
component Pin(c: point) \
    gives (c: point) {\n  q := point hint((3, 0))\n  c distance(3) q\n  arm := line(c, q)\n  horizontal arm\n}\n\
in std.front {\n  hub := point\n  fix((0, 0)) hub\n\
  ring 3 about hub {\n    tip := point hint((10, 1))\n    hub distance(10) tip\n\
    chord := line(tip, next.tip)\n  }\n\
  pin := Pin(hub)\n  o := point hint((40, 0))\n  fix((40, 0)) o\n\
  rim := circle(center: o) hint(r: 20)\n  h := circle(center: o) hint(r: 5)\n  line(o, hub)\n\
  seg := line(hint((0, -30)), hint((10, -30)))\n}\n\
stock := solid(std.solids.Prism(face(rim), from: -8, to: 0))\nbore := solid(std.solids.Prism(face(h), from: -8, to: 0))\nbore cut stock\n";

fn labels(rows: &[Node]) -> Vec<&str> {
    rows.iter().map(|n| n.label.as_str()).collect()
}

fn paths(rows: &[Node]) -> Vec<&str> {
    rows.iter().map(|n| n.path.as_str()).collect()
}

/// The root body's statements in source order, an instance with its members, a ring with a row
/// per copy, a line's ends under it, an object with its features under it, `std`'s datums last.
#[test]
fn the_outline_is_the_documents_structure() {
    let e = build(DOC);
    let rows = outline(&e);
    assert_eq!(labels(&rows), ["hub", "{tip, chord}[0‥2]", "pin : Pin", "o", "rim", "h", "line",
                               "seg", "stock", "std"]);
    let text = |n: &Node| n.span.map(|s| &e.text()[s.lo as usize..s.hi as usize]);
    assert_eq!(text(&rows[0]), Some("hub := point"));

    // a ring: one child per copy, carried by `public_path`
    let ring = &rows[1];
    assert_eq!(ring.kind, NodeKind::Block);
    assert_eq!(labels(&ring.children), ["{tip, chord}[0]", "{tip, chord}[1]", "{tip, chord}[2]"]);
    assert!(ring.children.iter().all(|c| c.kind == NodeKind::Copy));
    assert_eq!(paths(&ring.children[2].children), ["tip[2]", "chord[2]"]);
    assert!(text(ring).is_some_and(|t| t.starts_with("ring 3 about hub")));

    // an instance, its members under it by their names in it
    let pin = &rows[2];
    assert_eq!((pin.kind, pin.component.as_deref(), pin.path.as_str()),
               (NodeKind::Instance, Some("Pin"), "pin"));
    assert_eq!(text(pin), Some("pin := Pin(hub)"));
    assert_eq!(labels(&pin.children), ["q", "arm"]);
    assert_eq!(paths(&pin.children), ["pin.q", "pin.arm"]);
    // the member's span is its statement in the definition, which the document wrote
    assert_eq!(text(&pin.children[1]), Some("arm := line(c, q)"));

    // an anonymous row is listed, by its kind, and carried by nothing
    assert_eq!((rows[6].label.as_str(), rows[6].path.as_str()), ("line", ""));
    // a line's implicit ends nest under it
    assert_eq!(paths(&rows[7].children), ["seg.p1", "seg.p2"]);

    // the object, its face, its stock and its cutter under it — the cutter taken from where it
    // was written, listed for navigation only
    let stock = &rows[8];
    assert_eq!((stock.kind, stock.solid, stock.operand), (NodeKind::Solid, Some(0), false));
    assert_eq!(labels(&stock.children), ["face in stock", "solid in stock", "bore"]);
    assert!(!stock.children[0].operand && stock.children[1].operand && stock.children[2].operand);
    assert_eq!(stock.children[2].solid, e.map.ent_named("bore").map(|r| r.i()));
    assert_eq!(text(&stock.children[2]), Some("bore := solid(std.solids.Prism(face(h), from: -8, to: 0))"));
    assert!(rows.iter().all(|n| n.path != "bore"), "the cutter is not listed twice");

    // std's datums: one group, last, with no span in the document
    let std = &rows[9];
    assert_eq!((std.kind, std.path.as_str(), std.span), (NodeKind::Datums, "std", None));
    let front = std.find("std.front").expect("the front plane");
    assert_eq!(front.label, "front");
    assert_eq!(paths(&front.children), ["std.front.origin"]);
    assert!(std.children.iter().all(|c| c.span.is_none()));
}

/// The entities and solids a row and the rows under it stand for.
fn part(n: &Node) -> (Vec<EntRef>, Vec<usize>) {
    let (mut ents, mut solids) = (Vec::new(), Vec::new());
    n.subtree(&mut ents, &mut solids);
    (ents, solids)
}

/// **Hidden means not drawn, not lit and not picked**: what a hidden row made is passed by
/// every question the workspace asks, and a point declared at the root that a hidden instance's
/// line reads stays.  It still solves.
#[test]
fn what_is_hidden_is_not_picked_drawn_or_framed() {
    let mut e = build(DOC);
    let rows = outline(&e);
    let row = |p: &str| rows.iter().find_map(|n| n.find(p)).unwrap_or_else(|| panic!("{p}"));
    let ent = |n: &str| e.map.ent_named(n).unwrap();
    let (q, arm, seg, hub) = (ent("pin.q"), ent("pin.arm"), ent("seg"), ent("hub"));
    let stock = ent("stock").i();
    let (az, el) = (-FRAC_PI_2, 0.0);
    let (tol, unit) = (0.5, 0.05);
    let at_q = {
        let proj = Projection::new(&e.sketch, az, el);
        proj.point(&e.sketch, q.i())
    };
    let disc = (50.0, 0.0);

    let before = |sk: &gcs_core::model::Sketch| {
        let proj = Projection::new(sk, az, el);
        (pick(sk, &proj, at_q, tol, unit), pick_solid(sk, &proj, disc).map(|h| h.solid),
         under(sk, &proj, disc, tol, unit),
         overlapping(sk, &proj, (at_q.0 - 0.2, at_q.1 - 0.2), (at_q.0 + 0.2, at_q.1 + 0.2), unit),
         bounds(sk, &proj, unit).unwrap())
    };
    let (picked, solid, beneath, band, b) = before(&e.sketch);
    assert_eq!(picked, Some(q));
    assert_eq!(solid, Some(stock));
    assert!(beneath.contains(&Under::Object(stock)));
    assert!(band.contains(&q) && band.contains(&arm));
    assert!(b.1 <= -30.0 + 1e-9, "{b:?}");

    // the instance, the line at the bottom and the object
    let (mut ents, mut solids) = part(row("pin"));
    for p in ["seg", "stock"] {
        let (e2, s2) = part(row(p));
        ents.extend(e2);
        solids.extend(s2);
    }
    assert!(ents.contains(&q) && ents.contains(&arm) && ents.contains(&seg));
    assert!(!ents.contains(&hub), "what the instance reads is not what it made");
    e.sketch.set_hidden(ents, solids);

    let (picked, solid, beneath, band, b) = before(&e.sketch);
    assert_ne!(picked, Some(q));
    assert_ne!(picked, Some(arm));
    assert_eq!(solid, None, "an object hidden is not picked");
    assert!(!beneath.iter()
        .any(|u| matches!(u, Under::Object(_) | Under::Face(_) | Under::Edge { .. })));
    assert!(!band.contains(&q) && !band.contains(&arm), "{band:?}");
    assert!(b.1 > -30.0 + 1e-6, "the hidden line is not framed: {b:?}");
    // the point declared at the root still is
    let proj = Projection::new(&e.sketch, az, el);
    assert_eq!(pick(&e.sketch, &proj, (0.0, 0.0), tol, unit), Some(hub));

    // and the scene the box draws has none of it
    let scene = scene3d_of(&e.sketch, 0.0, Layer::All);
    for gone in [arm, seg] {
        assert!(!scene.iter().any(|it| it.of == Some(gone)), "{gone:?}");
    }
    assert!(!scene.iter().any(|it| it.what == Part::Solid), "the hidden object's creases");
    assert!(scene.iter().any(|it| it.of.is_some_and(|r| r.kind == EntKind::Line)),
            "the rest is still drawn");

    // a plane hidden takes its pane with it
    let front = ent("std.front");
    let panes = |sk: &gcs_core::model::Sketch| scene3d_of(sk, 0.0, Layer::Datums).iter()
        .filter(|it| it.what == Part::Face && it.of == Some(front)).count();
    assert!(panes(&e.sketch) > 0);
    e.sketch.set_hidden([front], []);
    assert_eq!(panes(&e.sketch), 0);
    // set whole: what was hidden before is shown again
    let proj = Projection::new(&e.sketch, az, el);
    assert_eq!(pick(&e.sketch, &proj, at_q, tol, unit), Some(q));

    // hidden geometry still solves and holds its constraints
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
}

/// Framing a row frames its subtree and nothing else: the instance's box is round the pin, the
/// object's round the disc — hidden or not, since a row is framed to be found.
#[test]
fn a_row_is_framed_alone() {
    let mut e = build(DOC);
    let rows = outline(&e);
    let row = |p: &str| rows.iter().find_map(|n| n.find(p)).unwrap_or_else(|| panic!("{p}"));
    let (az, el) = (-FRAC_PI_2, 0.0);
    let (ents, solids) = part(row("pin"));
    let proj = Projection::new(&e.sketch, az, el);
    let b = bounds_of(&e.sketch, &proj, &ents, &solids, 0.05).expect("the pin");
    assert!(b.0 >= -3.0 - 1e-6 && b.2 <= 3.0 + 1e-6 && b.1 >= -3.0 - 1e-6 && b.3 <= 3.0 + 1e-6,
            "{b:?}");
    let all = bounds(&e.sketch, &proj, 0.05).unwrap();
    assert!(all.2 - all.0 > b.2 - b.0);

    let (ents, solids) = part(row("stock"));
    e.sketch.set_hidden(ents.clone(), solids.clone());
    let proj = Projection::new(&e.sketch, az, el);
    let b = bounds_of(&e.sketch, &proj, &ents, &solids, 0.05).expect("the object, hidden");
    for (got, want) in [(b.0, 20.0), (b.2, 60.0), (b.1, -20.0), (b.3, 20.0)] {
        assert!((got - want).abs() < 0.5, "{b:?}");
    }
    assert_eq!(bounds_of(&e.sketch, &proj, &[], &[], 0.05), None);
}

/// **A part is an instance that makes an object**, at any depth (#679): `left` and `right` make
/// their blocks and are parts, `pin` makes none and is not, and nothing else is — an object, a
/// member, an operand nor the module's datums.
#[test]
fn an_instance_that_makes_an_object_is_a_part() {
    let src = format!("{DOC}component Block(x: Length) \
        gives (a: point, b: point, body: solid) {{\n  a := point hint((x, 0))\n\
        b := point hint((x + 20mm, 0))\n  c := point hint((x + 20mm, 10))\n\
        d := point hint((x, 10))\n  fix((x, 0)) a\n  fix((x + 20mm, 0)) b\n\
        fix((x + 20mm, 10)) c\n  fix((x, 10)) d\n\
        ab := line(a, b)\n  bc := line(b, c)\n  cd := line(c, d)\n  da := line(d, a)\n\
        sec := face(ab, bc, cd, da)\n\
        body := solid(std.solids.Prism(sec, from: -5, to: 0))\n}}\n\
        in std.top {{\n  left := Block(x: 100mm)\n  right := Block(x: 140mm)\n}}\n");
    let e = build(&src);
    let rows = outline(&e);
    let mut parts = Vec::new();
    fn walk(rows: &[Node], parts: &mut Vec<String>) {
        for n in rows {
            if n.part {
                parts.push(n.path.clone());
            }
            walk(&n.children, parts);
        }
    }
    walk(&rows, &mut parts);
    assert_eq!(parts, ["left", "right"]);
    let left = rows.iter().find_map(|n| n.find("left")).unwrap();
    assert!(left.children.iter().any(|c| c.kind == NodeKind::Solid && !c.operand));
    // and the JSON says so
    let json = gcs_core::report::outline_json(&e, &e.sketch).dump(None);
    assert_eq!(json.matches("\"part\":true").count(), 2, "{json}");
}

/// The path of every row marked a part, a row before those under it.
fn parts(rows: &[Node]) -> Vec<String> {
    let mut all = Vec::new();
    for n in rows {
        if n.part {
            all.push(n.path.clone());
        }
        all.extend(parts(&n.children));
    }
    all
}

/// **An instance is a part too where an object made outside it is made of what it makes** (#668):
/// a set (`rod`, read through another helper's set by `sleeve`), a face, or a solid (an operand).
/// One that gives an object only a line stays drawn, and so does one whose set only a point is
/// put on, or one nothing reads.
#[test]
fn an_instance_an_object_outside_is_made_of_is_a_part() {
    let src = "unit mm\nuse std\nuse std.sets\nuse std.solids (cut)\n\
component Rod(ax: line, r: Length) \
    gives (body: set) {\n  a := point hint((60, 0))\n  b := point hint((70, 0))\n\
  fix((60, 0)) a\n  fix((70, 0)) b\n  mark := line(a, b)\n\
  body := { q | q in std.sets.Cylinder(ax, r: r)\n\
    std.origin distance(in: (-5, 5), along: ax) q }\n}\n\
component Sleeve(ax: line) \
    gives (wall: set) {\n  inner := Rod(ax, r: 4mm)\n  outer := Rod(ax, r: 6mm)\n\
  wall := { q | q in outer.body\n    q not in inner.body }\n}\n\
component Disc(x: Length) gives (sec: face) {\n  c := point hint((x, 0))\n  fix((x, 0)) c\n\
  rim := circle(center: c) hint(r: 5)\n  radius(5) rim\n  sec := face(rim)\n}\n\
component Slug(x: Length) gives (tool: solid) {\n  d := Disc(x: x)\n\
  tool := solid(std.solids.Prism(d.sec, from: -9, to: 9))\n}\n\
component Layout \
    gives (ax: line) {\n  p := point hint((0, 0))\n  q := point hint((10, 0))\n  fix((0, 0)) p\n\
  fix((10, 0)) q\n  ax := line(p, q)\n}\n\
in std.top {\n  lay := Layout()\n  rod := Rod(lay.ax, r: 5mm)\n  sleeve := Sleeve(lay.ax)\n\
  spare := Rod(lay.ax, r: 7mm)\n  touched := Rod(lay.ax, r: 8mm)\n  disc := Disc(x: 100mm)\n\
  slug := Slug(x: 100mm)\n  probe := point hint((0, 8))\n}\n\
probe in boundary(touched.body)\n\n\
bar := solid(rod.body)\ntube := solid(sleeve.wall)\n\
plate := solid(std.solids.Prism(disc.sec, from: -5, to: 0))\nslug.tool cut plate\n";
    let e = build(src);
    let rows = outline(&e);
    let all = parts(&rows);
    assert_eq!(all, ["rod", "sleeve", "sleeve.inner", "sleeve.outer", "disc", "slug", "slug.d"]);
}

/// The twist drill's grinding wheels and the cone its point is ground on make no object — the
/// root makes the drill of their sets — and are closed.
#[test]
fn a_wheel_the_root_grinds_a_drill_with_is_a_part() {
    let e = fixtures::example("twist_drill/drill.sv").expect("a shipped document");
    let all = parts(&outline(&e));
    for p in ["flute_wheel", "clearance_wheel", "flank"] {
        assert!(all.iter().any(|q| q == p), "{p}: {all:?}");
    }
}

/// A plate square to its frame, drawn in its own `std.top`, and one end of the frames below held
/// off the world's.
const PLATE: &str = "unit mm\nuse std\nuse std.solids\nuse std.place (seats)\n\
component Plate(w: Length) \
    gives (c: point, body: solid) {\n  in std.top {\n    a := point hint((0, 0))\n    b := point hint((w, 0))\n\
    c := point hint((w, 10))\n    d := point hint((0, 10))\n    fix((0, 0)) a\n    fix((w, 0)) b\n\
    fix((w, 10)) c\n    fix((0, 10)) d\n    ab := line(a, b)\n    bc := line(b, c)\n\
    cd := line(c, d)\n    da := line(d, a)\n  }\n\
  body := solid(std.solids.Prism(face(ab, bc, cd, da), from: 0, to: 4))\n}\n\
component Mark gives (m: point) {\n  m := point hint((3, 3)) in std.top\n  fix((3, 3)) m\n}\n\
f := frame\nfix(origin == (30, 0, 0)) f\nfix(dir == (0, 1, 0)) f.u\nfix(dir == (0, 0, 1)) f.v\n";

/// Each row of a frame that only places parts, to the frame's row, by path; and each part, to the
/// frames it stands in.  An anonymous row is its label.
fn placing(e: &gcs_core::program::Elaborated) -> (Vec<String>, Vec<(String, usize)>) {
    fn walk(rows: &[Node], places: &mut Vec<String>, stands: &mut Vec<(String, usize)>) {
        for n in rows {
            if n.places.is_some() {
                places.push(if n.path.is_empty() { n.label.clone() } else { n.path.clone() });
            }
            if !n.stands.is_empty() {
                assert!(n.part, "{}", n.label);
                stands.push((n.path.clone(), n.stands.len()));
            }
            walk(&n.children, places, stands);
        }
    }
    let (mut places, mut stands) = (Vec::new(), Vec::new());
    walk(&outline(e), &mut places, &mut stands);
    (places, stands)
}

/// **A frame that only places parts is theirs** (#668): the rows of what it makes to say where it
/// stands — itself, its axes, its origin and the standard planes the parts draw in — name it, and
/// the parts standing in it do, so a front end shows it with them.  A relation measured along it
/// is no matter; a point drawn in it, a line made of its origin, an instance that is no part, or
/// one of those in a frame it carries, and it is the assembly's own layout, as `std`'s planes and
/// a frame nothing stands in are.
#[test]
fn a_frame_that_only_places_parts_is_marked() {
    let two = format!("{PLATE}one := Plate(w: 20mm) in f\ntwo := Plate(w: 5mm) in f\n");
    let along = format!("{two}q := point in std.top hint((9, 9))\nfix((9, 9)) q\n\
        std.origin distance(9, along: f.u) q\n");
    for src in [&two, &along] {
        let e = build(src);
        let (places, stands) = placing(&e);
        for p in ["f", "f.origin", "f.u", "f.v"] {
            assert!(places.iter().any(|q| q == p), "{p}: {places:?}");
        }
        let planes = places.iter().filter(|p| p.starts_with("plane in")).count();
        assert_eq!(planes, 5, "its own standard planes: {places:?}");
        assert!(!places.iter().any(|p| p.starts_with("std.")), "{places:?}");
        assert_eq!(stands, [("one".to_string(), 1), ("two".to_string(), 1)]);
    }
    for layout in [
        "q := point in f hint((1, 2, 3))\nfix((1, 2, 3)) q\n",
        "q := point hint((9, 9, 9))\nfix((9, 9, 9)) q\nl := line(f.origin, q)\n",
        "mark := Mark() in f\n",
        "in f {\n  g := frame\n  fix(origin == (0, 0, 9)) g\n  fix(dir == (0, 1, 0)) g.u\n\
         \x20 fix(dir == (0, 0, 1)) g.v\n}\nq := point in g hint((1, 2, 3))\nfix((1, 2, 3)) q\n",
    ] {
        let (places, stands) = placing(&build(&format!("{two}{layout}")));
        assert!(places.is_empty() && stands.is_empty(), "{layout}: {places:?}");
    }
    let (places, stands) = placing(&build(PLATE));
    assert!(places.is_empty() && stands.is_empty(), "nothing stands in it: {places:?}");
}

/// The frame a part seated on a point has of its own, which the root lists beside the part, is the
/// part's; and a frame carrying the part's frame places the part too.
#[test]
fn a_seated_parts_own_frame_is_the_parts() {
    let e = build(&format!("{PLATE}at := point hint((0, 50, 0))\nfix((0, 50, 0)) at\n\
        seated := Plate(w: 20mm)\nseated seats(turn: 0deg, up: std.z, east: std.x) at\n"));
    let (places, stands) = placing(&e);
    assert_eq!(stands, [("seated".to_string(), 1)], "{places:?}");
    assert!(!places.iter().any(|p| p == "f" || p == "at"), "{places:?}");
    // the document's JSON says both
    let json = gcs_core::report::outline_json(&e, &e.sketch).dump(None);
    assert_eq!(json.matches("\"places\":").count(), places.len(), "{json}");
    assert_eq!(json.matches("\"stands\":").count(), 1, "{json}");
}

/// **A face family's station is out of the way as a part's insides are** (#243): every word of
/// `std.stations` written in place for a loft is a part of its own, named by its component, and what
/// it makes — rails, points, the section's plane — is not drawn, where what it is made of is; a
/// front end that opens it draws it.
#[test]
fn a_lofts_station_is_a_part_not_drawn_till_opened() {
    let square = |n: &str, side: i32| format!("  {n}0 := point\n  {n}1 := point\n  {n}2 := point\n  \
        {n}3 := point\n  fix((-{side}, -{side})) {n}0\n  fix(({side}, -{side})) {n}1\n  \
        fix(({side}, {side})) {n}2\n  fix((-{side}, {side})) {n}3\n");
    let faces = format!("unit mm\nuse std\nuse std.stations\nfar := plane\n\
        fix(origin == (0mm, 40mm, 0mm)) far\nfix(dir == (1, 0, 0)) far.u\n\
        fix(dir == (0, 0, 1)) far.v\nin std.front {{\n{}}}\nin far {{\n{}}}\n\
        inlet := face(a0, a1, a2, a3, -> close)\noutlet := face(b0, b1, b2, b3, -> close)\n\
        tip := point\nfix((0mm, 60mm, 0mm)) tip\nfoot := point\n\
        fix((0mm, 0mm, 0mm)) foot\nspine := line(foot, tip)\n\
        param s: Scalar over (0, 1)\n", square("a", 10), square("b", 6));
    for (word, body) in [
        ("Ruled", "some s: p in std.stations.Ruled(inlet, outlet).f at s"),
        ("Apex", "some s: p in std.stations.Apex(inlet, tip).f at s"),
    ] {
        let mut e = build(&format!("{faces}body := solid({{ p | {body} }})\n"));
        let rows = outline(&e);
        let label = format!("std.stations.{word}");
        let row = rows.iter().find(|r| r.station).unwrap_or_else(|| panic!("{word}: no station"));
        assert!(row.part && row.component.as_deref().is_some_and(|c| label.ends_with(c)),
                "{word}: {row:?}");
        let (mut made, mut solids) = (Vec::new(), Vec::new());
        row.subtree(&mut made, &mut solids);
        // its face is evaluated and not drawn, and the edges of the faces it joins are theirs
        let ours = e.sketch.families_own();
        made.retain(|m| ours.contains(m));
        assert!(made.iter().any(|m| m.kind == EntKind::Line), "{word}: its rails");
        let unseen = e.sketch.unseen();
        assert!(made.iter().all(|m| unseen.contains(m)), "{word}: {made:?} but {unseen:?}");
        // what the station is made of is the drawing's
        for n in ["a0", "tip", "spine"] {
            let r = e.map.entity_path(&e.sketch, n).unwrap_or_else(|| panic!("{n}"));
            assert!(!unseen.contains(&r) && e.sketch.drawn().contains(&r), "{word}: {n}");
        }
        let strokes = |sk: &gcs_core::model::Sketch| scene3d_of(sk, 0.0, Layer::All).into_iter()
            .filter(|i| i.of.is_some_and(|o| made.contains(&o))).count();
        assert_eq!(strokes(&e.sketch), 0, "{word}");
        // opened, it is drawn
        e.sketch.open_stations(made.iter().copied());
        assert!(strokes(&e.sketch) > 0 && e.sketch.unseen().iter().all(|u| !made.contains(u)), "{word}");
    }
}

/// **A library's frame along a path is a part of the solid it carries** (#243): the points and the
/// line `std.stations.Along` draws to say how its frame stands are closed with it, and the path and
/// the section are the drawing's.
#[test]
fn a_frame_along_a_path_is_a_part_of_what_it_carries() {
    let e = build("unit mm\nuse std\nuse std.stations\nin std.front {\n  a := point\n  b := point\n\
        fix((0, 0)) a\n  fix((30, 0)) b\n  way := line(a, b)\n}\nin std.side {\n  c := point\n  \
        fix((0, 0)) c\n  rim := circle(center: c) hint(r: 3)\n  radius(3) rim\n}\nsec := face(rim)\n\
        along := std.stations.Along(way, up: std.z)\nspare := std.stations.Along(way, up: std.z, home: 1)\n\
        param s: Scalar over (0, 1)\nrod := solid({ p | some s: p in sec at(under: along.f) s })\n");
    let rows = outline(&e);
    let row = |n: &str| rows.iter().find(|r| r.path == n).unwrap_or_else(|| panic!("{n}"));
    assert!(row("along").part && row("along").station);
    assert!(!row("spare").part, "one that carries nothing is the drawing's");
    assert!(e.sketch.stations().is_empty(), "the section is the drawing's own");
}
