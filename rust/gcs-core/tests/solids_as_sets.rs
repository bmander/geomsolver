//! **Solids as sets** (#737): `solid(S)` is the one constructor, the points inside a set, and a
//! prism, a drafted prism, a revolution, a prism through everything and a Boolean of solids are
//! sets — words of `std.solids` over the language's own words, or the same set written by hand.
//! The evaluator recognises a set by what its terms say (`solid::defined`), never by a word's
//! name, so each word and its set written by hand build the same solid: the same definition, so
//! the same exactness, face names, volume and export bytes.  A set no entry recognises is still
//! read point by point.  The retired spellings are refused naming the set they say.
use gcs_core::brep::{export, props, sweep::Say};
use gcs_core::model::{RegionShape, Sense, SolidDef};
use gcs_core::program::Elaborated;
use gcs_core::solid::faces::{face_paths, FacePath};
use gcs_core::solid::MaterialField;
use std::f64::consts::{PI, TAU};

use crate::common::{ent, text::solved};

/// A 60 × 40 rectangle `sec` in the front plane, its corner `a` at the origin.
const RECT: &str = "unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.sets\nuse std.solids (cut)\nin std.front {\n\
    a := point\n  b := point hint((60, 0))\n  c := point hint((60, 40))\n  d := point hint((0, 40))\n\
    horizontal (ab := line(a, b)) ->\n  vertical (bc := line(b, c)) ->\n\
    horizontal (cd := line(c, d)) ->\n  vertical (da := line(d, a)) -> close\n\
    a distance(60) b\n  b distance(40) c\n  fix((0, 0)) a\n  sec := face(ab, bc, cd, da)\n\
    o := point hint((30, 20))\n  a distance(30, along: u) o\n  a distance(20, along: v) o\n\
    hole := circle(center: o) hint(r: 5)\n  radius(5) hole\n  hole_f := face(hole)\n}\n";

/// A 4 × 6 rectangle `sec` in the front plane, 10 from the vertical line `ax` it turns about.
const RING: &str = "unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.motion (turns)\n\
    use std.solids (cut)\nin std.front {\n  p0 := point hint((10, 0))\n  p1 := point hint((14, 0))\n\
    p2 := point hint((14, 6))\n  p3 := point hint((10, 6))\n  horizontal (e0 := line(p0, p1)) ->\n\
    vertical (e1 := line(p1, p2)) ->\n  horizontal (e2 := line(p2, p3)) ->\n\
    vertical (e3 := line(p3, p0)) -> close\n  q0 := point\n  q1 := point hint((0, 10))\n\
    ax := vertical line(q0, q1)\n  fix((0, 0)) q0\n  q0 distance(10) q1\n\
    q0 distance(10, along: u) p0\n  q0 horizontal p0\n  p0 distance(4) p1\n  p1 distance(6) p2\n\
    sec := face(e0, e1, e2, e3)\n}\nturn := frame\nturn turns(1) ax\n";

/// What the solid `name` is defined as.
fn def<'a>(e: &'a Elaborated, name: &str) -> &'a SolidDef {
    &e.sketch.solids[ent(e, name).i()].def
}

/// Its faces' names, sorted.
fn faces(e: &Elaborated, name: &str) -> Vec<String> {
    let mut v: Vec<String> = face_paths(&e.sketch, ent(e, name).i()).iter().map(FacePath::text)
        .collect();
    v.sort();
    v
}

/// Its exact volume.
fn volume(e: &Elaborated, name: &str) -> f64 {
    let x = e.sketch.exact_solid(ent(e, name).i()).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    props::volume(&x.brep)
}

/// Its exact export as this kernel writes it, STEP and STL, written under one name.
fn exported(e: &Elaborated, name: &str) -> (String, Vec<u8>) {
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let i = ent(e, name).i();
    let x = export::exact(&e.sketch, i, None, None, &say).unwrap_or_else(|m| panic!("{m:?}"));
    let step = export::step(&x, "part", None, &say).unwrap();
    let stl = export::stl(&e.sketch, i, &x, None, &say).unwrap();
    (step, stl)
}

/// `a` and `b` built alike: one definition's kind and numbers, one set of face names, one
/// volume, one STEP and one STL to the byte.
fn alike(e: &Elaborated, a: &str, b: &str) {
    // the numbers, not the text they were written as
    let numbers = |d: &SolidDef| {
        let s = format!("{d:?}");
        let mut out = String::new();
        for (k, part) in s.split("text: \"").enumerate() {
            out.push_str(if k == 0 { part } else { part.split_once('"').map_or(part, |(_, r)| r) });
        }
        out
    };
    assert_eq!(numbers(def(e, a)), numbers(def(e, b)), "{a} and {b}");
    assert_eq!(faces(e, a), faces(e, b), "{a} and {b}'s faces");
    assert_eq!(volume(e, a).to_bits(), volume(e, b).to_bits(), "{a} and {b}'s volumes");
    // a binary STL's 80-byte header is free text; what follows it is the solid
    let ((sa, la), (sb, lb)) = (exported(e, a), exported(e, b));
    assert!(sa == sb, "{a} and {b}'s STEP alike");
    assert!(la.get(80..) == lb.get(80..), "{a} and {b}'s STL alike");
}

/// **A prism** is the points whose foot on its section's plane is within it, between two
/// ordinates along its normal: `std.solids.Prism` and the same set by hand are one prism, its
/// caps `near` (the greater ordinate) and `far`, each side named by its edge.
#[test]
fn a_prism_by_hand_is_the_words() {
    let e = solved(&format!("{RECT}word := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n\
        hand := solid({{ p | p distance(<= 0mm, along: n) sec; some h: p in sec at(along: n) h\n\
                          p distance(>= -30mm, along: n) sec }})\n"));
    let SolidDef::Prism { from, to, draft: None, .. } = def(&e, "word") else {
        panic!("a prism: {:?}", def(&e, "word"))
    };
    assert_eq!((from.value, to.value), (-30.0, 0.0));
    alike(&e, "word", "hand");
    assert_eq!(faces(&e, "hand"), ["ab", "bc", "cd", "da", "far", "near"]);
    assert!((volume(&e, "hand") - 72_000.0).abs() < 1e-9 * 72_000.0);
}

/// **A prism's extent along an axis** (#310, [0.246]).  The front plane's normal runs against y,
/// so the material at y in (10, 30) is the prism at ordinates (-30, -10) of its face:
/// `std.solids.Between` states the first and is that prism, to the byte, as is the set by hand —
/// from the world's origin or a point held elsewhere, along an axis or a held line square to the
/// plane, the point on either side of the word.
#[test]
fn an_extent_along_an_axis_is_the_prism_along_the_normal() {
    let e = solved(&format!("{RECT}p5 := point\nfix((1, 5, 2)) p5\n\
        q5 := point\nfix((1, 2, 2)) q5\nback := line(p5, q5)\n\
        word := solid(std.solids.Prism(sec, from: -30mm, to: -10mm))\n\
        y := solid(std.solids.Between(sec, along: std.y, from: 10mm, to: 30mm))\n\
        there := solid({{ p | some h: p in sec at(along: n) h\n\
                           p5 distance(in: (5mm, 25mm), along: std.y) p }})\n\
        swapped := solid({{ p | some h: p in sec at(along: n) h\n\
                           p distance(>= -30mm, along: std.y) std.origin\n\
                           p distance(<= -10mm, along: std.y) std.origin }})\n\
        lined := solid({{ p | some h: p in sec at(along: n) h\n\
                           p5 distance(>= -25mm, along: back) p\n\
                           p5 distance(<= -5mm, along: back) p }})\n"));
    for s in ["y", "there", "swapped", "lined"] {
        alike(&e, "word", s);
    }
    assert_eq!(faces(&e, "y"), ["ab", "bc", "cd", "da", "far", "near"]);
}

/// **Along an axis that leans to the section's plane** the ends are cut square to the axis, and
/// the set is no prism: it stays the region it says.
#[test]
fn an_extent_along_a_leaning_direction_stays_a_region() {
    let e = solved(&format!("{RECT}l0 := point\nfix((0, 0, 0)) l0\nl1 := point\nfix((0, 1, 1)) l1\n\
        lean := line(l0, l1)\n\
        s := solid({{ p | some h: p in sec at(along: n) h\n\
                       l0 distance(>= 10mm, along: lean) p\n\
                       l0 distance(<= 30mm, along: lean) p }})\n"));
    assert!(matches!(def(&e, "s"), SolidDef::Region { .. }), "{:?}", def(&e, "s"));
}

/// **A drafted prism**: its section at each ordinate its own moved into the material by the
/// ordinate's size times the draft's tangent — the word and the set by hand one drafted prism,
/// its angle read as the draughtsman states it.
#[test]
fn a_drafted_prism_by_hand_is_the_words() {
    let e = solved(&format!("{RECT}word := solid(std.solids.Drafted(sec, from: -5mm, to: 5mm, \
        draft: 3deg))\n\
        hand := solid({{ p | p distance(>= -5mm, along: n) sec; p distance(<= 5mm, along: n) sec\n\
            out := {{ q | not some h: q in sec at(along: n) h }}\n  into := {{ q | some h: q in sec at(along: n) h }}\n\
            distance(p, out) - distance(p, into) >= tan(3deg) * distance(p, sec) }})\n"));
    let SolidDef::Prism { draft: Some(d), .. } = def(&e, "word") else {
        panic!("a drafted prism: {:?}", def(&e, "word"))
    };
    assert_eq!(d.value.to_bits(), 3f64.to_radians().to_bits());
    alike(&e, "word", "hand");
}

/// **A revolution** is a face's patch swept by a turn about a line in its plane: a whole turn,
/// a quarter, and a quarter the other way (an interval below nothing, `Sense::Cw`), each the
/// word's and the hand's alike, Pappus's volume, and a turn short of a whole one capped `start`
/// and `end`.
#[test]
fn a_revolution_by_hand_is_the_words() {
    let e = solved(&format!("{RING}whole := solid(std.solids.Revolution(sec, about: ax))\n\
        quarter := solid(std.solids.Revolution(sec, about: ax, to: 90deg))\n\
        back := solid(std.solids.Revolution(sec, about: ax, from: -90deg, to: 0deg))\n\
        whole_hand := solid({{ p | some t in (0deg, 360deg): p in sec at(under: turn) t }})\n\
        quarter_hand := solid({{ p | some t in (0deg, 90deg): p in sec at(under: turn) t }})\n\
        back_hand := solid({{ p | some t in (-90deg, 0deg): p in sec at(under: turn) t }})\n"));
    for (name, sweep, sense) in [("whole", TAU, Sense::Ccw), ("quarter", TAU / 4.0, Sense::Ccw),
                                 ("back", TAU / 4.0, Sense::Cw)] {
        let SolidDef::Revolve { sweep: s, sense: k, .. } = def(&e, name) else {
            panic!("{name}: a revolution: {:?}", def(&e, name))
        };
        assert!((s.value - sweep).abs() < 1e-15 && *k == sense, "{name}: {s:?} {k:?}");
        alike(&e, name, &format!("{name}_hand"));
    }
    let pappus = 2.0 * PI * 12.0 * 24.0;
    assert!((volume(&e, "whole") - pappus).abs() < 1e-9 * pappus);
    assert!(faces(&e, "quarter").iter().any(|f| f == "start"));
    assert!(faces(&e, "quarter").iter().any(|f| f == "end"));
}

/// **A prism through everything**: a section unbounded along its normal, cut from a body, is the
/// prism through that body's material — `std.solids.Through` and the set by hand alike, each
/// naming no body (#746) — and the plate less the bore its closed form.
#[test]
fn a_prism_through_everything_is_bounded_by_what_it_cuts() {
    let e = solved(&format!("{RECT}plate := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n\
        drill := solid(std.solids.Through(face(hole)))\n\
        bore := solid({{ p | some h: p in hole_f at(along: n) h }})\n\
        body := solid(plate)\ndrill cut body\nother := solid(plate)\nbore cut other\n"));
    for (tool, body) in [("drill", "body"), ("bore", "other")] {
        assert!(matches!(def(&e, tool), SolidDef::Through { .. }), "{tool}: {:?}", def(&e, tool));
        assert_eq!(gcs_core::solid::applied_to(&e.sketch, ent(&e, tool).i()),
                   [ent(&e, body).i() as u32], "{tool}");
    }
    let want = 72_000.0 - PI * 25.0 * 30.0;
    for b in ["body", "other"] {
        assert!((volume(&e, b) - want).abs() < 1e-9 * want, "{b}: {}", volume(&e, b));
    }
}

/// Two plates of radius 20 on the top plane's axis, `low` from -5 to 0 and `high` from 40 to 50,
/// a third `far` from 100 to 110, a pin of radius 2 through everything on the same axis, and
/// `feed` sliding 100 a turn up it.
const STACK: &str = "unit mm\nuse std\nuse std.solids (cut)\nuse std.motion (slides)\n\
    in std.front {\n  construction shaft := line(std.origin, hint((0, 1)))\n\
    fix((0, 1)) shaft.p2\n}\nfeed := frame\nfeed slides(100mm) shaft\nin std.top {\n\
    rim := radius(20mm) circle(center: std.top.origin)\n\
    hole := radius(2mm) circle(center: std.top.origin)\n\
    low := solid(std.solids.Prism(face(rim), from: -5mm, to: 0))\n\
    high := solid(std.solids.Prism(face(rim), from: 40mm, to: 50mm))\n\
    far := solid(std.solids.Prism(face(rim), from: 100mm, to: 110mm))\n\
    construction pin := solid(std.solids.Through(face(hole)))\n}\n";

/// A plate of radius 20 and `depth` less the pin's bore of radius 2.
fn bored(depth: f64) -> f64 { PI * (400.0 - 4.0) * depth }

/// Whether the material field of body `name` holds no material at `p`.
fn hollow_at(e: &Elaborated, name: &str, p: [f64; 3]) -> bool {
    use gcs_core::interval::{minimum::Options, Interval as I};
    let field = MaterialField::read(&e.sketch, ent(e, name).i(), 1e-10).unwrap();
    let answer = field.evaluator(256).bounds(p.map(|x| I::point(x).unwrap()),
        Options { value_tolerance: 1e-6, max_evaluations: 50000 }).unwrap();
    answer.value.bounds()[0] > 0.0
}

/// **One tool through any number of bodies** (#746): a prism through everything names no body,
/// so cut from two plates at different heights it reaches through each — exactly, faceted and as
/// a field — where once the first body it was cut from bounded it alone and the second kept its
/// material above the first.
#[test]
fn a_prism_through_everything_cut_from_two_bodies_goes_through_each() {
    let e = solved(&format!("{STACK}a := solid(low)\nb := solid(high)\npin cut a\npin cut b\n"));
    let pin = ent(&e, "pin").i();
    assert_eq!(gcs_core::solid::applied_to(&e.sketch, pin),
               [ent(&e, "a").i() as u32, ent(&e, "b").i() as u32]);
    for (body, depth, z) in [("a", 5.0, -2.5), ("b", 10.0, 45.0)] {
        let exact = volume(&e, body);
        assert!((exact - bored(depth)).abs() < 1e-9 * bored(depth), "{body}: {exact}");
        // the faceted body is the plate's facets less the bore's: the plate cut by a prism
        // bounded by hand past both is the same solid
        let faceted = |e: &Elaborated, name: &str| e.sketch.evaluated_solid(ent(e, name).i(),
            gcs_core::solid::ApproximationPolicy::Report).unwrap().volume();
        let unpinned = STACK.replace("construction pin := solid(std.solids.Through(face(hole)))\n", "");
        let by_hand = solved(&format!("{unpinned}x := solid(std.solids.Prism(face(hole), from: -10mm, \
            to: 60mm))\n{body} := solid({})\nx cut {body}\n", if body == "a" { "low" } else { "high" }));
        let (ours, theirs) = (faceted(&e, body), faceted(&by_hand, body));
        assert!((ours - theirs).abs() < 1e-9 * theirs, "{body}: {ours} against {theirs}");
        assert!(hollow_at(&e, body, [0.0, 0.0, z]), "{body}: the bore at {z}");
        assert!(!hollow_at(&e, body, [10.0, 0.0, z]), "{body}: the plate at {z}");
    }
}

/// **A copy is bounded by its own body** (#746): a pin cut from one plate, and a copy of it slid a
/// hundred up the axis cut from another there, each go through their own — the pin's span is read
/// from where each copy puts its section, so it reaches no further than the two need.
#[test]
fn a_placed_copy_of_a_prism_through_everything_goes_through_its_own_body() {
    let e = solved(&format!("{STACK}a := solid(low)\nc := solid(far)\n\
        lifted := pin at(under: feed) 360deg\npin cut a\nlifted cut c\n"));
    for (body, depth, z) in [("a", 5.0, -2.5), ("c", 10.0, 105.0)] {
        let exact = volume(&e, body);
        assert!((exact - bored(depth)).abs() < 1e-9 * bored(depth), "{body}: {exact}");
        assert!(hollow_at(&e, body, [0.0, 0.0, z]), "{body}: the bore at {z}");
    }
    // the pin spans the low plate and, read from the copy's section, the far one: -5 to 10
    let csg = gcs_core::solid::resolve(&e.sketch, ent(&e, "pin").i(), gcs_core::solid::REPORT_UNIT);
    let b = csg.bbox();
    assert!((b.lo[2] + 5.0).abs() < 1e-2 && (b.hi[2] - 10.0).abs() < 1e-2, "{b:?}");
}

/// **Booleans as sets**: the points in a solid and not in another are the body term over
/// them — the same solid `bore cut body` makes — and what is in one solid or the other (`or`, the
/// outside of what is in neither) is their union, exactly.
#[test]
fn a_boolean_of_solids_is_the_body_term() {
    let e = solved(&format!("{RECT}stock := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n\
        bore := solid(std.solids.Prism(face(hole), from: -40mm, to: 10mm))\n\
        cut_by_word := solid(stock)\nbore cut cut_by_word\n\
        cut_as_set := solid({{ p | p in stock; p not in bore }})\n\
        joined := solid({{ p | p in stock or p in bore }})\n"));
    let SolidDef::Body { stock, through, .. } = def(&e, "cut_as_set") else {
        panic!("a body: {:?}", def(&e, "cut_as_set"))
    };
    assert_eq!((*stock as usize, through.len()), (ent(&e, "stock").i(), 1));
    assert_eq!(volume(&e, "cut_by_word").to_bits(), volume(&e, "cut_as_set").to_bits());
    let SolidDef::Body { on, .. } = def(&e, "joined") else { panic!("a union") };
    assert_eq!(on.len(), 1);
    let want = 72_000.0 + PI * 25.0 * 20.0;
    assert!((volume(&e, "joined") - want).abs() < 1e-9 * want, "{}", volume(&e, "joined"));
}

/// **The outside of a set of several statements** is where any of them fails: the union of two
/// balls as what is in one or the other (`or`, the outside of what is in neither), read point by
/// point — in either ball and in neither.
#[test]
fn outside_a_conjunction_is_a_union() {
    let e = solved("unit mm\nuse std\nuse std.sets\nc2 := point\nfix((4, 0, 0)) c2\n\
        one := std.sets.Ball(std.origin, r: 5)\nother := std.sets.Ball(c2, r: 5)\n\
        both := solid({ p | p in one or p in other })\n");
    let s = ent(&e, "both").i();
    let SolidDef::Region { terms, .. } = &e.sketch.solids[s].def else { panic!("a region") };
    assert!(matches!(terms[0].shape, RegionShape::Outside { .. }), "{terms:?}");
    let field = MaterialField::read(&e.sketch, s, 1e-10).unwrap();
    for (p, inside) in [([-4.0, 0.0, 0.0], true), ([8.0, 0.0, 0.0], true), ([2.0, 4.0, 0.0], true),
                        ([2.0, 0.0, 6.0], false), ([10.0, 0.0, 0.0], false)] {
        assert_eq!(field.side(p) < 0.0, inside, "{p:?}");
    }
}

/// **A drawn face read as a set** where no sweep says it: within the face's loops at the
/// point's foot and within a ball — a quarter ball, read point by point.
#[test]
fn a_face_is_a_set_where_no_sweep_says_it() {
    let e = solved(&format!("{RECT}r := solid({{ p | some h: p in sec at(along: n) h; p in std.sets.Ball(a, \
        r: 20mm) }})\n"));
    let s = ent(&e, "r").i();
    assert!(matches!(def(&e, "r"), SolidDef::Region { .. }));
    let field = MaterialField::read(&e.sketch, s, 1e-10).unwrap();
    // the front plane's `u` is the world's x and its `v` the world's z
    for (p, inside) in [([5.0, -5.0, 5.0], true), ([5.0, 5.0, 5.0], true), ([-5.0, 0.0, 5.0], false),
                        ([5.0, 0.0, -5.0], false), ([15.0, 0.0, 15.0], false)] {
        assert_eq!(field.side(p) < 0.0, inside, "{p:?}");
    }
}

/// **A prism ends where the set says** (#1056): a face slid along its normal and stopped by planes
/// through drawn points, square to a drawn line that leans to the face — no length stated and no
/// longer prism named to be cut — is built exactly, its sides named by the face's edges and its
/// ends by their sets.
#[test]
fn a_prism_ends_at_planes_that_lean_to_its_section() {
    // `l` runs back from the front plane and down, two for one
    let src = format!("{RECT}use std.sets (HalfSpace)\nin std.side {{\n  r := point\n  \
        q := point hint((-40, -20))\n  fix((0, 0)) r\n  fix((-40, -20)) q\n  l := line(r, q)\n}}\n\
        holed := face(ab, bc, cd, da, holes: hole)\ntop := std.sets.HalfSpace(q, l, d: 0mm)\n\
        under := std.sets.HalfSpace(r, l, d: 0mm)\n\
        both := solid({{ p | some h: p in holed at(along: n) h; p in top; p not in under }})\n\
        one := solid({{ p | some h: p in holed at(along: n) h; p in top; \
        p distance(>= 0mm, along: n) holed }})\n\
        called := solid({{ p | p in std.solids.Prism(holed, from: 0mm, to: 200mm); p in top }})\n\
        use std.rounds (round)\n\
        eased := solid({{ p | some h: p in holed at(along: n) h; p in top; p not in under }})\n\
        eased.ab round(r: 2mm) eased.bc\n");
    let e = solved(&src);
    let area = 2400.0 - 25.0 * PI;
    // the ends 100 apart along (2, 1), so 50 along the normal wherever it is measured; from the
    // face itself, 50 and half the height, whose mean is 20
    for (name, want) in [("both", 50.0 * area), ("one", 60.0 * area), ("called", 60.0 * area)] {
        let v = volume(&e, name);
        assert!((v - want).abs() < 1e-9 * want, "{name}: {v} for {want}");
    }
    // rounded by the sides' names: the corner less its quarter disc, the length of the edge
    let want = 50.0 * (area - (4.0 - PI));
    assert!((volume(&e, "eased") - want).abs() < 1e-6 * want, "{} for {want}", volume(&e, "eased"));
    assert_eq!(faces(&e, "both"), ["ab", "bc", "cd", "da", "hole", "top", "under"]);
}

/// A face taken away is the prism over it, and one within a ball is a common of the two: the same
/// construction, held to its closed form.
#[test]
fn a_face_is_a_primitive_of_a_region() {
    let e = solved(&format!("{RECT}bored := solid({{ p | some h: p in sec at(along: n) h; \
        p not in {{ q | some h: q in hole_f at(along: n) h }}; p distance(>= 0mm, along: n) sec; \
        std.origin distance(<= 30mm, along: std.x) p; p distance(<= 7mm, along: n) sec }})\n\
        eighth := solid({{ p | some h: p in sec at(along: n) h; p in std.sets.Ball(a, r: 20mm); \
        p distance(>= 0mm, along: n) sec }})\n"));
    // kept short of the hole's middle, so half of it is taken
    let want = 7.0 * (1200.0 - 12.5 * PI);
    assert!((volume(&e, "bored") - want).abs() < 1e-9 * want, "{}", volume(&e, "bored"));
    let want = 4.0 / 3.0 * PI * 8000.0 / 8.0;
    assert!((volume(&e, "eighth") - want).abs() < 1e-6 * want, "{}", volume(&e, "eighth"));
}

/// **The retired spellings** are refused where they are read, naming the set they say from the
/// document's own arguments.
#[test]
fn the_sweep_labels_are_retired_naming_the_set() {
    let says = |src: String, needle: &str| {
        let (_, errs, _) = gcs_core::library::parse_linked(&src);
        assert!(errs.iter().any(|e| e.message.contains(needle)), "`{needle}` among {errs:?}");
    };
    says(format!("{RECT}block := solid(sec, depth: 30mm)\n"),
         "write `solid(std.solids.Prism(sec, from: -30mm, to: 0))`");
    says(format!("{RING}r := solid(sec, about: ax, sweep: 90deg, sense: cw)\n"),
         "`solid(std.solids.Revolution(sec, about: ax, from: -90deg, to: 0deg))`");
    says(format!("{RECT}d := solid(hole_f, through: sec)\n"),
         "`solid(std.solids.Through(hole_f))`, cut from the body it goes through");
    says(format!("{RING}s := sweep(sec over t in (0deg, 90deg), under: turn)\n"),
         "`solid({ p | some t in (0deg, 90deg): p in sec at(under: turn) t })`");
}

/// **What a statement holds in place is read where it is written** (#745): the family's call in
/// `solid(…)`, the face given to the call and a set on a relation's right are each a statement of
/// their own, and each names the statement whose text holds it — no token is rewritten, so each
/// one's span is its own text.  Printed flat, each is written where its host reads it, and the
/// program keeps them, their spans where they landed.
#[test]
fn what_is_written_in_place_names_its_host() {
    use gcs_core::syntax::{parse, render_flat, Chained, Program, StmtKind};
    let call = "std.solids.Prism(face(ab, bc, cd, da), from: 0mm, to: 5mm)";
    let src = format!("{RECT}block := solid({call})\n");
    // the solid, the call it holds and the face the call holds, as each is read
    let held = |p: &Program| {
        let body = &p.root().body;
        let solid = body.iter().find(|st| matches!(&st.kind,
            StmtKind::Decl(d) if d.name.shown().is_some_and(|n| n.text == "block"))).unwrap();
        let inst = body.iter().find(|st| matches!(st.kind, StmtKind::Instance(_))).unwrap();
        let face = body.iter().find(|st| st.chained == Chained::InPlace(inst.id)).unwrap();
        assert_eq!(solid.chained, Chained::No);
        assert_eq!(inst.chained, Chained::InPlace(solid.id));
        let (StmtKind::Decl(d), StmtKind::Instance(i)) = (&solid.kind, &inst.kind) else {
            unreachable!()
        };
        assert_eq!(d.children[0][0].as_ref().unwrap().root.text, i.name.text);
        let text = |st: &gcs_core::syntax::Stmt| st.span.slice(p.text()).to_string();
        (text(inst), text(face))
    };
    let (mut p, errs) = parse(&src);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(held(&p), (call.to_string(), "face(ab, bc, cd, da)".to_string()));
    let printed = render_flat(&mut p).unwrap().to_string();
    assert!(printed.contains(&format!("block := solid({call})")), "{printed}");
    assert_eq!(held(&p), (call.to_string(), "face(ab, bc, cd, da)".to_string()));
    let (again, errs) = parse(&printed);
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(held(&again), (call.to_string(), "face(ab, bc, cd, da)".to_string()));

    // two faces alike in one call are two statements, each printed where its key was read
    let (mut p, errs) = parse(&format!("{RECT}twin := solid(Pair(face(ab, bc), face(ab, bc)))\n"));
    assert!(errs.is_empty(), "{errs:?}");
    let printed = render_flat(&mut p).unwrap().to_string();
    assert!(printed.contains("twin := solid(Pair(face(ab, bc), face(ab, bc)))"), "{printed}");
    let faces: Vec<_> = p.root().body.iter()
        .filter(|st| matches!(st.chained, Chained::InPlace(_))
            && matches!(st.kind, StmtKind::Decl(_)))
        .map(|st| st.span).collect();
    assert_eq!(faces.len(), 2);
    assert_ne!(faces[0], faces[1]);
    assert!(faces.iter().all(|f| f.slice(p.text()) == "face(ab, bc)"));

    // a set on a relation's right is held by the relation
    let (p, errs) = parse("a := point\nq := point\nq in { p | p distance(<= 3mm) a }\n");
    assert!(errs.is_empty(), "{errs:?}");
    let body = &p.root().body;
    let rel = body.iter().find(|st| matches!(st.kind, StmtKind::Relation(_))).unwrap();
    let set = body.iter().find(|st| matches!(st.kind, StmtKind::Set(_))).unwrap();
    assert_eq!(set.chained, Chained::InPlace(rel.id));
    assert_eq!(set.span.slice(p.text()), "{ p | p distance(<= 3mm) a }");

    // a face sealed by `-> close` in the call is the face's, not a chain of the statement's
    let (_, errs) = parse(&format!("{RECT}block := solid(std.solids.Prism(face(a, b, c, d, -> \
        close), from: 0mm, to: 5mm))\n"));
    assert!(errs.is_empty(), "{errs:?}");
}

/// **A set is printed as it is written** (#744): named or in place, one statement of its body or
/// several, a set or a call within it, and the sets that say a sweep and a face family among them.
/// What is printed reads back to the same text.
#[test]
fn a_set_prints_as_it_is_written() {
    use gcs_core::syntax::{parse, render_flat};
    let head = "param s: Scalar over (0, 1)\na := point\nq := point\nm := frame\n";
    for set in [
        "ball := { p | p distance(<= 3) a }",
        "lens := { p |\n  p distance(<= 3) a\n  p distance(<= 3) q\n}",
        "q in { p | p distance(<= 3) a }",
        "body := solid({ p | p in std.sets.Ball(a, r: 3) })",
        "swept := solid({ p | some t in (0deg, 90deg): p in tool at(under: m) t })",
        "swept := solid({ p | some t: p in tool at(under: m, seen_from: m) t })",
        "duct := solid({ p | some s: p in Station(g, s: 1).f at s })",
    ] {
        let (mut p, errs) = parse(&format!("{head}{set}\n"));
        assert!(errs.is_empty(), "{set}: {errs:?}");
        let printed = render_flat(&mut p).unwrap_or_else(|e| panic!("{set}: {e}")).to_string();
        assert!(printed.contains(set), "{set}: {printed}");
        let (mut again, errs) = parse(&printed);
        assert!(errs.is_empty(), "{set}: {errs:?}");
        assert_eq!(render_flat(&mut again).unwrap(), printed);
    }
    // a body the flat form has no text for refuses the set, and by what it holds
    let (mut p, errs) = parse(&format!("{head}both := {{ p |\n  repeat 2 {{ p distance(<= 3) a }}\n}}\n"));
    assert!(errs.is_empty(), "{errs:?}");
    assert_eq!(render_flat(&mut p).unwrap_err().construct, "repeat and cycle blocks");
}

/// **A set that says a sweep is a set to the parser** (#744), which hoists it as it does any and
/// says nothing of what it sweeps: the flattener reads that off its statements.  What is refused is
/// said of the set, never of the retired `sweep(…)` it once was rewritten into (#745).
#[test]
fn a_swept_set_is_read_where_it_is_written() {
    use gcs_core::syntax::{parse, Sweep};
    let (p, errs) = parse(&format!("{RING}s := solid({{ p | some t in (0deg, 90deg): p in tool \
        at(under: turn) t }})\n"));
    assert!(errs.is_empty(), "{errs:?}");
    let swept = p.root().body.iter().find_map(|st| match &st.kind {
        gcs_core::syntax::StmtKind::Decl(d) if d.name.shown().is_some_and(|n| n.text == "s") => {
            d.sweep.clone()
        }
        _ => None,
    });
    assert!(matches!(swept, Some(Sweep::Body)), "{swept:?}");
    assert!(p.root().body.iter().any(|st| matches!(st.kind, gcs_core::syntax::StmtKind::Set(_))));
    let (_, errs) = parse(&format!("{RING}s := solid({{ p | some t: p in tool at(under: turn, \
        under: turn) t }})\n"));
    assert!(errs.iter().any(|e| e.message.contains("`under` is given twice")), "{errs:?}");
    assert!(errs.iter().all(|e| !e.message.contains("sweep(")), "{errs:?}");
}

/// **A set written by hand is read before it is built as the word is** (#744): the flattener
/// reads its statements, not a word's name, so a prism by hand adds nothing to the solve — no
/// point its set is applied to — and is the word's to every reader of a solid before it is built.
#[test]
fn a_set_by_hand_adds_nothing_to_the_solve() {
    let word = solved(&format!("{RECT}s := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n"));
    let hand = solved(&format!("{RECT}s := solid({{ p | some h: p in sec at(along: n) h\n\
        p distance(>= -30mm, along: n) sec; p distance(<= 0mm, along: n) sec }})\n"));
    assert_eq!(word.sketch.points.len(), hand.sketch.points.len());
    assert_eq!(word.sketch.params.len(), hand.sketch.params.len());
    alike(&hand, "s", "s");
    assert!(matches!(def(&hand, "s"), SolidDef::Prism { draft: None, .. }));
}

/// **Sketching on the faces of a prism by hand**, as on the word's: a point on a cap stands at
/// its ordinate, and a plane touching a straight side at its origin lies on it.
#[test]
fn a_prism_by_hand_is_sketched_on() {
    let e = solved(&format!("{RECT}hand := solid({{ p | some h: p in sec at(along: n) h\n\
        p distance(>= -30mm, along: n) sec; p distance(<= 0mm, along: n) sec }})\n\
        m := point hint((5, 10, 5))\nm in boundary(hand.far.side)\n\
        v1 := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0))) hint(origin: (10, 8, 1))\n\
        v1.origin in boundary(hand.ab.side)\nv1 tangent(at: v1.origin) boundary(hand.ab.side)\n"));
    // the front plane's normal is the world's −y: the far cap 30 behind it
    let m = e.sketch.world_point(ent(&e, "m").i());
    assert!((m[1] - 30.0).abs() < 1e-9, "{m:?}");
    let n = e.sketch.basis(ent(&e, "v1").i()).normal();
    assert!(n[0].abs() < 1e-9 && n[1].abs() < 1e-9, "{n:?}");
}

/// **A revolution by hand has named sides** the solve reads before it is built: `surface(S, e)`
/// over the set turned about a line is the edge turned about it, as over the word.
#[test]
fn a_revolution_by_hand_has_named_sides() {
    use gcs_core::model::Held;
    let held = |solid: &str| {
        let e = solved(&format!("{RING}rev := solid({solid})\nside := surface(rev, e1)\n\
            gear := frame\nf := envelope(side over t in (-60deg, 60deg), under: turn, \
            seen_from: gear)\n"));
        let f = e.sketch.envelopes.iter().find(|x| x.name == "f").expect("an envelope");
        let Held::Revolution { axis, edge } = f.held.clone() else {
            panic!("`{solid}`: {:?}", f.held)
        };
        assert_eq!((axis, edge), (ent(&e, "ax"), ent(&e, "e1")));
    };
    held("std.solids.Revolution(sec, about: ax, to: 90deg)");
    held("{ p | some t in (0deg, 90deg): p in sec at(under: ax) t }");
}

/// **Every way of writing a prism's set is sketched on as the word is** (#744): a set that says
/// another set, an interval of ordinates, a number the set names itself and an ordinate along a
/// world axis the section is square to each say the word's points, and each has the word's faces
/// before it is built — its far cap 30 behind the front plane, its side along `ab` at z = 0.
#[test]
fn a_prism_however_it_is_written_is_sketched_on() {
    let slab = "p distance(>= -30mm, along: n) sec; p distance(<= 0mm, along: n) sec";
    let foot = "some h: p in sec at(along: n) h";
    for (before, set) in [
        ("", "std.solids.Prism(sec, from: -30mm, to: 0mm)".into()),
        ("", format!("{{ p | {foot}; p distance(in: (-30mm, 0mm), along: n) sec }}")),
        ("", "{ p | p in std.solids.Prism(sec, from: -30mm, to: 0mm) }".into()),
        ("w := std.solids.Prism(sec, from: -30mm, to: 0mm)\n", "{ p | p in w }".into()),
        (&format!("w := {{ p | {foot}; {slab} }}\n"), "{ p | p in w }".into()),
        (&format!("slab := {{ p | {slab} }}\n"),
         "{ p | p in std.solids.Through(sec); p in slab }".into()),
        ("component Slab(f: face, t: Length) := { p | p in std.solids.Prism(f, from: -t, to: 0mm) }\n",
         "Slab(sec, t: 30mm)".into()),
        ("component Slab(f: face, t: Length) := { p |\n  lo := -t\n  p in f.side\n  \
          p distance(>= lo, along: n) f\n  p distance(<= 0mm, along: n) f\n}\n",
         "Slab(sec, t: 30mm)".into()),
        ("", format!("{{ p | lo := -30mm; {foot}; p distance(>= lo, along: n) sec; \
                      p distance(<= 0mm, along: n) sec }}")),
        ("", "std.solids.Between(sec, along: std.y, from: 0mm, to: 30mm)".into()),
        ("", format!("{{ p | {foot}; p distance(in: (-30mm, 0mm), along: std.y) std.origin }}")),
    ] {
        let e = solved(&format!("{RECT}{before}word := solid(std.solids.Prism(sec, from: -30mm, \
            to: 0mm))\ns := solid({set})\nm := point hint((5, 10, 5))\n\
            m in boundary(s.far.side)\nk := point hint((5, 8, 1))\nk in boundary(s.ab.side)\n"));
        alike(&e, "word", "s");
        let at = |n: &str| e.sketch.world_point(ent(&e, n).i());
        assert!((at("m")[1] - 30.0).abs() < 1e-9, "`{set}`: {:?}", at("m"));
        assert!(at("k")[2].abs() < 1e-9, "`{set}`: {:?}", at("k"));
    }
}

/// **Every way of writing a revolution's set has its sides and its end** (#744): a set that says
/// another, one about a component's line, and one turned under a frame that turns about a line —
/// the frame's joint written before the set or after it, at any ratio — are read before they are
/// built as the word is: `surface(S, e)` is the edge turned about the line, and the end is drawn
/// on, a quarter turn round.
#[test]
fn a_revolution_however_it_is_written_is_read_as_one() {
    use gcs_core::model::Held;
    let base = RING.strip_suffix("turn := frame\nturn turns(1) ax\n").expect("the frame last");
    let turned = |b: &str, m: &str| format!("{{ p | some t in (0deg, {b}): p in sec at(under: {m}) t }}");
    let one = "turn := frame\nturn turns(1) ax\n";
    let family = "component Rv(f: face, m: frame, a: Angle) := { p | some t in (0deg, a): \
                  p in f at(under: m) t }\n";
    let lined = "component Ax(a: point, b: point) \
        gives (l: line) {\n  l := line(a, b)\n}\nk := Ax(q0, q1)\n";
    let word = "std.solids.Revolution(sec, about: ax, to: 90deg)";
    // what stands before the solid, its set, what stands after, and the line it turns about
    for (before, set, after, about) in [
        (one.to_string(), word.to_string(), "", "ax"),
        (one.into(), format!("{{ p | p in {word} }}"), "", "ax"),
        (format!("{one}w := {word}\n"), "{ p | p in w }".into(), "", "ax"),
        (format!("{one}{lined}"), turned("90deg", "k.l"), "", "k.l"),
        // the angle whatever it is called
        (one.into(), "{ p | some v in (0deg, 90deg): p in sec at(under: ax) v }".into(), "", "ax"),
        (one.into(), turned("90deg", "turn"), "", "ax"),
        (String::new(), turned("90deg", "turn"), one, "ax"),
        (format!("{one}half := frame\nhalf turns(2) ax\n"), turned("45deg", "half"), "", "ax"),
        (format!("{one}hand := frame\nax coincident(sense: same) hand.axis\n\
                  fix(ratio == 1, advance == 0mm) hand\n"), turned("90deg", "hand"), "", "ax"),
        (format!("{one}{family}"), "Rv(sec, m: turn, a: 90deg)".into(), "", "ax"),
        (family.into(), "Rv(sec, m: turn, a: 90deg)".into(), one, "ax"),
    ] {
        let e = solved(&format!("{base}{before}rev := solid({set})\nm := point hint((1, 11, 2))\n\
            m in boundary(rev.end.side)\nside := surface(rev, e1)\n{after}gear := frame\n\
            f := envelope(side over t in (-60deg, 60deg), under: turn, seen_from: gear)\n"));
        assert!((volume(&e, "rev") - PI / 4.0 * (14.0 * 14.0 - 100.0) * 6.0).abs() < 1e-6, "`{set}`");
        let f = e.sketch.envelopes.iter().find(|x| x.name == "f").expect("an envelope");
        let Held::Revolution { axis, edge } = f.held.clone() else { panic!("`{set}`: {:?}", f.held) };
        assert_eq!((axis, edge), (ent(&e, about), ent(&e, "e1")), "`{set}`");
        let m = e.sketch.world_point(ent(&e, "m").i());
        assert!(m[0].abs() < 1e-9, "`{set}`: {m:?}");
    }
    // a face a component draws, by the path that names it
    let part = "component Prof() \
        gives (f: face) {\n  in std.front {\n    a := fix((10, 0)) point\n    \
        b := fix((14, 0)) point\n    c := fix((14, 6)) point\n    d := fix((10, 6)) point\n    \
        ab := line(a, b)\n    bc := line(b, c)\n    cd := line(c, d)\n    da := line(d, a)\n    \
        f := face(ab, bc, cd, da)\n  }\n}\nk := Prof()\n";
    let e = solved(&format!("{base}{part}rev := solid({{ p | some t in (0deg, 90deg): \
        p in k.f at(under: ax) t }})\nword := solid(std.solids.Revolution(k.f, about: ax, \
        to: 90deg))\n"));
    alike(&e, "word", "rev");
    // the other way about its line, from the far end round to the face
    let e = solved(&format!("{base}{one}back := frame\nback turns(-1) ax\n\
        rev := solid({})\nword := solid(std.solids.Revolution(sec, about: ax, from: -90deg, \
        to: 0deg))\n", turned("90deg", "back")));
    alike(&e, "word", "rev");
}

/// **What says no one sweep is none** (#744): a call the walk refuses is refused still, a set over
/// itself ends, an axis the section is not square to leaves a region, and a frame that screws is
/// no turn.
#[test]
fn a_set_over_what_is_no_sweep_is_not_read_as_one() {
    let refused = |s: &str, code: &str, needle: &str, at: &str| {
        crate::common::refused(&format!("{RECT}{s}"), code, needle, at);
    };
    refused("s := solid({ p | p in std.solids.Prism(sec, from: -30mm, to: 0mm, deep: 3mm) })\n",
            "E103", "no such parameter", "deep: 3mm");
    refused("w := { p | p in w }\ns := solid(w)\n", "E041", "in terms of itself",
            "{ p | p in w }");
    // one no sweep is said by until the solve is refused a sketch in those words
    refused("l0 := point\nfix((0, 0, 0)) l0\nl1 := point\nfix((0, 1, 1)) l1\nlean := line(l0, l1)\n\
             s := solid({ p | some h: p in sec at(along: n) h\n\
             l0 distance(in: (10mm, 30mm), along: lean) p })\n\
             m := point hint((5, 10, 5))\nm in boundary(s.far.side)\n",
            "E040", "before the drawing is solved", "boundary(s.far.side)");
    let e = solved(&format!("{RECT}s := solid({{ p | some h: p in sec at(along: n) h\n\
        std.origin distance(>= 5mm, along: std.x) p; std.origin distance(<= 9mm, along: std.x) p\n\
        p distance(in: (-30mm, 0mm), along: n) sec }})\n"));
    assert!(matches!(def(&e, "s"), SolidDef::Region { .. }), "{:?}", def(&e, "s"));
}

/// A document of one module, `plates`, whose family reads its file's `wall`.
fn with_plates(src: &str) -> Elaborated {
    use gcs_core::syntax::parse;
    let plates = "unit mm\nuse std\nwall := 7mm\ncomponent Plate(section: face, t: Length = 7mm) \
        := { p |\n  p in section.side\n  p distance(<= t, along: n) section\n  \
        p distance(>= -wall, along: n) section\n}\n";
    let (mut prog, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let linked = gcs_core::modules::link(&mut prog, &mut |name| match name {
        "plates" => Some(plates.to_string()),
        _ => gcs_core::library::resolve(name),
    });
    assert!(linked.is_empty(), "{linked:?}");
    let mut e = gcs_core::program::elaborate(&prog);
    let errs: Vec<_> = e.diags.iter()
        .filter(|d| d.severity() == gcs_core::program::Severity::Error).collect();
    assert!(errs.is_empty(), "{errs:?}");
    let r = gcs_core::solve::solve(&mut e.sketch, gcs_core::solve::SolveOpts::default());
    assert!(r.success, "{}", r.message);
    e
}

/// **A family's own numbers are read where the family is** (#744): a constant of its file is the
/// file's, whether the document calls nothing by that name or something else.
#[test]
fn a_familys_numbers_are_read_where_the_family_is() {
    let doc = RECT.replace("use std.solids (cut)\n", "use std.solids (cut)\nuse plates\n");
    for own in ["", "wall := 50mm\n"] {
        let e = with_plates(&format!("{doc}{own}s := solid(plates.Plate(sec))\n\
            g := solid(plates.Plate(sec, t: 0mm))\n"));
        assert!(matches!(def(&e, "s"), SolidDef::Prism { .. }), "{:?}", def(&e, "s"));
        for (name, thick) in [("s", 14.0), ("g", 7.0)] {
            let v = volume(&e, name);
            assert!((v - 2400.0 * thick).abs() < 1e-6, "`{own}` {name}: {v}");
        }
    }
}

/// **A set made elsewhere keeps what it was given** (#744): a solid outside the component that
/// made its set is of that component's section, axis and numbers, whatever the solid's own scope
/// calls by those names — or calls nothing — and is sketched on as one made beside it.
#[test]
fn a_set_made_elsewhere_keeps_what_it_was_given() {
    let part = |x: u32| format!("in std.front {{\n  a := fix((10, 0)) point\n  \
        b := fix(({x}, 0)) point\n  c := fix(({x}, 40)) point\n  d := fix((10, 40)) point\n  \
        ab := line(a, b)\n  bc := line(b, c)\n  cd := line(c, d)\n  da := line(d, a)\n  \
        o := fix((0, 0)) point\n  t := fix((0, 50)) point\n  ax := line(o, t)\n  \
        sec := face(ab, bc, cd, da)\n}}\n");
    let head = "unit mm\nuse std\nuse std.solids\nuse std.motion (turns)\n";
    let made = format!("component Part() \
        gives (w: group, r: group) {{\n  T := 7mm\n  A := 90deg\n{}  \
        w := std.solids.Prism(sec, from: -T, to: 0mm)\n  \
        r := std.solids.Revolution(sec, about: ax, to: A)\n}}\nq := Part()\n", part(20));
    let solids = "s := solid(q.w)\nturned := solid(q.r)\n";
    for own in [String::new(), format!("{}T := 50mm\nA := 180deg\n", part(15))] {
        let e = solved(&format!("{head}{made}{own}{solids}m := point hint((15, 7, 5))\n\
            m in boundary(s.far.side)\n"));
        assert!((volume(&e, "s") - 2800.0).abs() < 1e-6, "{}", volume(&e, "s"));
        let turned = volume(&e, "turned");
        assert!((turned - PI * 300.0 * 40.0 / 4.0).abs() < 1e-6, "{turned}");
        let m = e.sketch.world_point(ent(&e, "m").i());
        assert!((m[1] - 7.0).abs() < 1e-9, "{m:?}");
    }
    // so is one written by hand in there, and one that says only that its point is in one of them
    let hand = made.replace("gives (w: group, r: group)", "gives (w: group, r: group, hw: set, hr: set)")
        .replace("\n}\nq :=", "\n  hw := { p | some h: p in sec at(along: n) h; \
        p distance(in: (-T, 0mm), along: n) sec }\n  turn := frame\n  turn turns(2) ax\n  \
        hr := { p | some v in (0deg, A / 2): p in sec at(under: turn) v }\n}\nq :=");
    assert_ne!(hand, made);
    for own in [String::new(), format!("{}T := 50mm\nA := 180deg\nturn := frame\nturn turns(1) ab\n",
                                       part(15))] {
        for (prism, turned) in [("q.hw", "q.hr"), ("{ p | p in q.w }", "{ p | p in q.r }"),
                                ("{ p | p in q.hw }", "{ p | p in q.hr }"), ("same", "round")] {
            let e = solved(&format!("{head}{hand}{own}same := {{ p | p in q.hw }}\n\
                round := {{ p | p in q.hr }}\nword := solid(q.w)\ns := solid({prism})\n\
                rword := solid(q.r)\nr := solid({turned})\nm := point hint((15, 7, 5))\n\
                m in boundary(s.far.side)\nk := point hint((1, 5, 15))\nk in boundary(r.end.side)\n"));
            alike(&e, "word", "s");
            assert!((volume(&e, "rword") - volume(&e, "r")).abs() < 1e-6, "{turned}");
            let at = |n: &str| e.sketch.world_point(ent(&e, n).i());
            assert!((at("m")[1] - 7.0).abs() < 1e-9, "{prism}: {:?}", at("m"));
            assert!(at("k")[0].abs() < 1e-9, "{turned}: {:?}", at("k"));
        }
    }
    // and a set handed to a component, which knows none of what it names
    let e = solved(&format!("{head}component Of(S: set) {{\n  T := 9mm\n  s := solid(S)\n}}\n{}\
        T := 4mm\nw := std.solids.Prism(sec, from: -T, to: 0mm)\nq := Of(w)\n", part(20)));
    assert!((volume(&e, "q.s") - 1600.0).abs() < 1e-6, "{}", volume(&e, "q.s"));
}

/// **A family under arithmetic is the word's to every reader** (#744): one whose numbers are worked
/// from its formals adds nothing to the solve, and its cap and its straight side are sketched on.
#[test]
fn a_family_under_arithmetic_is_sketched_on() {
    let own = "component Slab(section: face, t: Length) := { p |\n  p in section.side\n  \
        p distance(<= 0mm, along: n) section\n  p distance(>= -(2 * t), along: n) section\n}\n";
    let points = |s: &str| solved(&format!("{RECT}{own}{s}")).sketch.points.len();
    let (word, slab) = ("s := solid(std.solids.Prism(sec, from: -30mm, to: 0mm))\n",
                        "s := solid(Slab(sec, t: 15mm))\n");
    assert_eq!(points(word), points(slab));
    let e = solved(&format!("{RECT}{own}{slab}m := point hint((5, 30, 5))\n\
        m in boundary(s.far.side)\nk := point hint((5, 8, 0))\nk in boundary(s.ab.side)\n"));
    let at = |n: &str| e.sketch.world_point(ent(&e, n).i());
    assert!((at("m")[1] - 30.0).abs() < 1e-9, "{:?}", at("m"));
    assert!(at("k")[2].abs() < 1e-9, "{:?}", at("k"));
}

/// **A draft is read off the bound's tree**, not its printed text: the lean written with its
/// product the other way round and its spacing changed is the word's drafted prism, and the
/// same bound over another face's plane is no draft of this one's.
#[test]
fn a_draft_is_read_off_its_tree() {
    let word = "word := solid(std.solids.Drafted(sec, from: -5mm, to: 5mm, draft: 3deg))\n";
    let hand = "hand := solid({ p | p distance(<= 5mm, along: n) sec\n\
        p distance(>= -5mm, along: n) sec\n  into := { q | some h: q in sec at(along: n) h }\n\
        out := { q | not some h: q in sec at(along: n) h }\n\
        distance(p,out)-distance( p, into ) >= distance(p, sec) * tan( 3deg ) })\n";
    // read before it is built, as the word is: nothing added to the solve
    let points = |s: &str| solved(&format!("{RECT}{s}")).sketch.points.len();
    assert_eq!(points(word), points(hand));
    let e = solved(&format!("{RECT}{word}{hand}"));
    let SolidDef::Prism { draft: Some(d), .. } = def(&e, "hand") else {
        panic!("a drafted prism: {:?}", def(&e, "hand"))
    };
    assert_eq!(d.value.to_bits(), 3f64.to_radians().to_bits());
    alike(&e, "word", "hand");
}

/// **One membership of a whole solid is that solid's body** (#993's review, R3): `{ p | p in
/// plate }` is the points of `plate` and nothing more, so `solid` of it is the body whose stock is
/// `plate` — what `solid(plate)` is: one definition, one set of face names, one volume, one STEP
/// and one STL to the byte.  A face of it named by a path (`p in plate.near`) is another set, and
/// stays the region it was.
#[test]
fn one_membership_of_a_solid_is_its_body() {
    let e = solved(&format!("{RECT}plate := solid(std.solids.Prism(sec, from: -30mm, to: 0))\n\
        whole := solid(plate)\nset := solid({{ p | p in plate }})\n\
        cut_whole := solid(plate)\ncut_set := solid({{ p | p in plate }})\n\
        x := solid(std.solids.Prism(hole_f, from: -40mm, to: 10mm))\n\
        x cut cut_whole\nx cut cut_set\n"));
    assert!(matches!(def(&e, "set"), SolidDef::Body { on, through, bound, .. }
                     if on.is_empty() && through.is_empty() && bound.is_empty()), "{:?}", def(&e, "set"));
    alike(&e, "whole", "set");
    // and a body made of it, a bore cut from each spelling: one set of face names, one volume,
    // one STEP and one STL
    assert_eq!(faces(&e, "cut_whole"), faces(&e, "cut_set"));
    assert_eq!(volume(&e, "cut_whole").to_bits(), volume(&e, "cut_set").to_bits());
    let ((sa, la), (sb, lb)) = (exported(&e, "cut_whole"), exported(&e, "cut_set"));
    assert!(sa == sb && la.get(80..) == lb.get(80..), "the bored spellings' exports alike");
    assert!((volume(&e, "cut_set") - (72_000.0 - PI * 25.0 * 30.0)).abs() < 1e-6 * 72_000.0);
}

/// **A tube is one word** (#904 C6): `std.solids.Tube` is the points between two radii of a line,
/// cut square at two ordinates along it from a point anywhere on it — the solid its four rows
/// written by hand make, on a line lying along no axis — and with no bore said it is a bar.
#[test]
fn a_tube_is_its_four_rows() {
    let e = solved("unit mm\nuse std\nuse std.solids\nuse std.sets\nin std.front {\n  o := point\n\
        o coincident std.front.origin\n  e := point hint((30, 40))\n  fix((30mm, 40mm)) e\n\
        construction ax := line(o, e)\n}\n\
        hub := solid(std.solids.Tube(ax, at: e, r: 14mm, bore: 6mm, from: -80mm, to: -5mm))\n\
        hand := solid({ q | q in std.sets.Cylinder(ax, r: 14mm)\n\
        q not in std.sets.Cylinder(ax, r: 6mm)\n  e distance(>= -80mm, along: ax) q\n\
        e distance(<= -5mm, along: ax) q })\n\
        bar := solid(std.solids.Tube(ax, at: o, r: 5mm, from: 0mm, to: 20mm))\n");
    let near = |name: &str, want: f64| {
        let v = volume(&e, name);
        assert!((v - want).abs() < 1e-9 * want, "{name}: {v} against {want}");
    };
    near("hub", PI * (14.0 * 14.0 - 6.0 * 6.0) * 75.0);
    near("hand", PI * (14.0 * 14.0 - 6.0 * 6.0) * 75.0);
    near("bar", PI * 25.0 * 20.0);
    // where it stands: from 30 mm behind `o`, the line's start, to 45 mm along it
    let at = |s: f64, off: f64| [0.6 * s, off, 0.8 * s];
    for (s, off, want) in [(-29.0, 10.0, true), (44.0, 10.0, true), (-31.0, 10.0, false),
                           (46.0, 10.0, false), (0.0, 5.0, false), (0.0, 15.0, false)] {
        assert_eq!(!hollow_at(&e, "hub", at(s, off)), want, "{s} along, {off} off");
    }
}

/// **What a body occupies under a motion is one solid however its set comes** (#744): written in
/// place in `solid(…)`, under a name of its own, on lines of its own, or as a family's body given
/// the solid and the frame — over an interval, over a declared parameter, over the whole roll, and
/// seen from another frame.  Under a name it was refused, its statement read as a region's (E080).
#[test]
fn a_swept_set_is_the_same_solid_named() {
    let body = format!("{RING}still := frame\nparam s: Angle over (0deg, 40deg)\n\
        tool := solid(std.solids.Prism(sec, from: -2mm, to: 0mm))\n");
    // (cut from a body: what bounds a whole roll)
    let swept = |doc: &str| {
        let e = solved(&format!("{body}blank := solid(std.solids.Revolution(sec, about: ax))\n{doc}\
            swung cut blank\n"));
        match def(&e, "swung") {
            x @ SolidDef::Swept { source, .. } if *source as usize == ent(&e, "tool").i() => format!("{x:?}"),
            other => panic!("{doc}: {other:?}"),
        }
    };
    let turned = |binder: &str, at: &str| {
        let t = &binder[..1];
        let set = |of: &str, at: &str| format!("some {binder}: p in {of} at({at}) {t}");
        let in_place = swept(&format!("swung := solid({{ p | {} }})\n", set("tool", at)));
        let of_tool = set("tool", at);
        assert_eq!(in_place, swept(&format!("w := {{ p | {of_tool} }}\nswung := solid(w)\n")), "{of_tool}");
        assert_eq!(in_place, swept(&format!("w := {{ p |\n  {of_tool}\n}}\nswung := solid(w)\n")), "{of_tool}");
        in_place
    };
    let quarter = turned("t in (0deg, 90deg)", "under: turn");
    turned("t in (-30deg, 2 * 20deg)", "under: turn, seen_from: still");
    turned("t", "under: turn");
    turned("s", "under: turn");
    let family = "component Swing(b: solid, m: frame, to: Angle) := { p |\n  \
        some t in (0deg, to): p in b at(under: m) t\n}\n";
    for call in ["swung := solid(Swing(tool, turn, to: 90deg))\n",
                 "w := Swing(tool, turn, to: 90deg)\nswung := solid(w)\n"] {
        assert_eq!(quarter, swept(&format!("{family}{call}")), "{call}");
    }
}

/// **A face family is one solid however its set comes** (#744): written in place, on a line of its
/// own, or under a name, where it did not parse — its station drawn once a solid, under a key of
/// its own.  An interval beside the parameter's, a family among a set's other statements and one
/// inside a component are refused in words that name no hidden key.
#[test]
fn a_face_familys_set_is_the_same_solid_named() {
    let body = "unit mm\nuse std\nuse std.stations\nuse std.sets\nparam s: Scalar over (0, 1)\n\
        in std.front {\n  b := point\n  top := point hint((0, 40))\n  fix((0, 0)) b\n\
        fix((0, 40)) top\n  spine := line(b, top)\n}\n\
        component Disc(g: path, r: Length, s: Scalar) gives (f: face) {\n\
        st := std.stations.On(g, up: std.x, s: s)\n  in st.n {\n\
        k := circle(center: st.n.origin)\n    radius(r) k\n  }\n  f := face(k)\n}\n";
    let doc = |rest: &str| format!("{body}{rest}");
    let family = |rest: &str| {
        let e = solved(&doc(rest));
        assert!(matches!(def(&e, "w"), SolidDef::Family { .. }), "{rest}: {:?}", def(&e, "w"));
        let v = volume(&e, "w");
        assert!((v - PI * 25.0 * 40.0).abs() < 1e-6 * v, "{rest}: {v}");
        (format!("{:?}", def(&e, "w")), e)
    };
    let set = "some s: p in Disc(spine, r: 5mm, s: s).f at s";
    let (in_place, _) = family(&format!("w := solid({{ p | {set} }})\n"));
    assert_eq!(in_place, family(&format!("q := {{ p | {set} }}\nw := solid(q)\n")).0);
    assert_eq!(in_place, family(&format!("q := {{ p |\n  {set}\n}}\nw := solid(q)\n")).0);
    // two of them, a station each
    let (_, e) = family(&format!("w := solid({{ p | {set} }})\nv := solid({{ p | {set} }})\n"));
    assert_eq!(volume(&e, "w").to_bits(), volume(&e, "v").to_bits());
    let refused = |rest: &str, want: &str| {
        let e = gcs_core::program::elaborate(&gcs_core::library::parse_linked(&doc(rest)).0);
        assert!(e.diags.iter().any(|d| d.message.contains(want)), "{rest}: {:?}", e.diags);
        assert!(e.diags.iter().all(|d| !d.message.contains("#i")), "{rest}: {:?}", e.diags);
    };
    refused("w := solid({ p | some s in (0, 1): p in Disc(spine, r: 5mm, s: s).f at s })\n",
            "with no interval of its own");
    refused(&format!("w := solid({{ p | {set}; p in std.sets.Ball(top, r: 9mm) }})\n"),
            "is a solid of its own here: name it");
    refused("w := solid({ p | some s: p in Disc(spine, r: 5mm, s: s).f at(under: std.world) s })\n",
            "what `Component(…).f` occupies");
}

/// The same of the library's documents (#744), each naming what an inline body does not: a tool
/// placed at a roll, a frame that is an instance's member, a whole roll seen from a frame and
/// under none.
#[test]
fn a_documents_swept_set_is_the_same_solid_named() {
    for (name, solid, text) in [
        ("next_tooth", "space", include_str!("../../examples/solid_sweeps/next_tooth.sv")),
        ("path", "groove", include_str!("../../examples/solid_sweeps/path.sv")),
        ("rack_cut_gear", "space", include_str!("../../examples/generation/rack_cut_gear.sv")),
    ] {
        let at = format!("construction {solid} := solid(");
        let (before, rest) = text.split_once(&at).expect(name);
        let (set, after) = rest.split_once(")\n").expect(name);
        let (head, indent) = before.rsplit_once('\n').expect(name);
        let named = format!("{head}\n{indent}w := {set}\n{indent}{at}w)\n{after}");
        assert_eq!(format!("{:?}", def(&solved(text), solid)),
                   format!("{:?}", def(&solved(&named), solid)), "{name}");
    }
}
