//! **What a motion makes in a moving frame's block is read as that frame sees it** (#398 E), as a
//! point drawn there is: an envelope, a meshing, a solid placed, swept or rolled, a face swept in a
//! region.  Each is held to the same reading written with `seen_from:`, whose own gates hold it to
//! closed forms (`frames.rs`, `generation.rs`): the same motion at every roll, riding on the same
//! frames, and the drawing the same.
use gcs_core::model::{EntKind, RegionShape, Sketch, SolidDef};
use gcs_core::motion::Family;
use gcs_core::program::{elaborate, Code, Elaborated, Severity};

/// A blank turning about `o`, a cutter about `c` the other way, a line and a square the cutter
/// carries, and a bar that rides on nothing.
const HEAD: &str = "\
unit mm
use std
use std.solids (cut)
use std.motion (spins, turns)
use std.shapes
in std.top {
  o := point
  fix((0, 0)) o
  c := point
  fix((40, 0)) c
  k := point
  fix((32, 0)) k
  r := circle(center: k) hint(r: 5)
  radius(5) r
  sq := std.shapes.CenteredRectangle(k, w: 8mm, h: 4mm)
  sec := face(sq.loop)
  rim := circle(center: o) hint(r: 30)
  radius(30) rim
}
tool := solid(std.solids.Prism(sec, from: -6mm, to: 6mm))
stock := solid(std.solids.Prism(face(rim), from: -5mm, to: 5mm))
blank := frame
blank spins(1) o
cutter := frame
cutter spins(-2) c
";

fn read(src: &str) -> Elaborated {
    let (prog, errs) = crate::common::parse(src);
    assert!(errs.is_empty(), "{:?}", errs.iter().map(|e| &e.message).collect::<Vec<_>>());
    elaborate(&prog)
}

fn solved(src: &str) -> Elaborated {
    let mut e = crate::common::build(src);
    let r = gcs_core::solve::solve(&mut e.sketch, Default::default());
    assert!(r.success, "{}", r.message);
    e
}

/// `made` in the blank's block, and the same reading outside it, seen from the blank.
fn pair(made: &str, written: &str) -> [Elaborated; 2] {
    [solved(&format!("{HEAD}in blank {{\n  {made}\n}}\n")), solved(&format!("{HEAD}{written}\n"))]
}

/// Motion `m` of `sk` at a few rolls: where it carries three points.
fn poses(sk: &Sketch, m: u32) -> Vec<[f64; 3]> {
    let f = Family::read(sk, m as usize).expect("the motion reads");
    [-1.1, 0.0, 0.4, 2.0].iter().flat_map(|&t| {
        let at = f.pose_at(t).unwrap();
        [[0.0; 3], [7.0, 0.0, 0.0], [0.0, 5.0, 3.0]].map(|x| at.point(x))
    }).collect()
}

/// The motion the solid `name` reads: placed, swept or rolled.
fn motion_of(e: &Elaborated, name: &str) -> u32 {
    match &e.sketch.solids[e.map.ent_named(name).unwrap().i()].def {
        SolidDef::Placed { motion, .. } | SolidDef::Swept { motion, .. } => *motion,
        _ => panic!("`{name}` reads no motion"),
    }
}

/// The motion a face is swept under in the drawing's one region.
fn swept_face(e: &Elaborated) -> u32 {
    e.sketch.solids.iter().find_map(|s| match &s.def {
        SolidDef::Region { terms, .. } => terms.iter().find_map(|t| match t.shape {
            RegionShape::Swept { motion, .. } => Some(motion),
            _ => None,
        }),
        _ => None,
    }).expect("a face swept")
}

fn rides(e: &Elaborated, name: &str) -> Vec<String> {
    let path = e.sketch.carriers(e.map.ent_named(name).unwrap()).unwrap();
    path.iter().map(|&f| e.map.name_of(gcs_core::model::EntRef::frame(f as usize)).unwrap().clone())
        .collect()
}

#[test]
fn a_profile_generated_in_a_block_is_the_one_seen_from_its_frame() {
    let reading = |seen: &str| format!("p := envelope(r over t in (-20deg, 20deg), \
                                        under: cutter{seen})");
    let [a, b] = pair(&reading(""), &reading(", seen_from: blank"));
    let curve = |e: &Elaborated| {
        let p = e.map.ent_named("p").unwrap();
        assert_eq!(p.kind, EntKind::Curve);
        (0..=20).map(|k| e.sketch.curve_point(p.i(), -1.0 + 0.1 * k as f64)).collect::<Vec<_>>()
    };
    assert_eq!(curve(&a), curve(&b));
    assert_eq!(rides(&a, "p"), ["blank"]);
    // from the world it is another profile: what a block's reading drew through 0.335
    let world = solved(&format!("{HEAD}{}\n", reading("")));
    assert_ne!(curve(&a), curve(&world));
    // the plane it is drawn in says nothing of who sees it
    let inner = solved(&format!("{HEAD}in blank {{\n  in std.top {{\n    {}\n  }}\n}}\n", reading("")));
    assert_eq!(curve(&inner), curve(&b));
}

#[test]
fn a_solid_made_in_a_block_is_the_one_seen_from_its_frame() {
    let made = [
        ("placed", "s := tool at(FRAMES) 25deg"),
        ("swept", "s := solid({ p | some t in (-20deg, 20deg): p in tool at(FRAMES) t })"),
        ("rolled", "s := solid({ p | some t: p in tool at(FRAMES) t })\ns cut stock"),
    ];
    for (what, text) in made {
        let [a, b] = pair(&text.replace("FRAMES", "under: cutter"),
                          &text.replace("FRAMES", "under: cutter, seen_from: blank"));
        assert_eq!(poses(&a.sketch, motion_of(&a, "s")), poses(&b.sketch, motion_of(&b, "s")),
                   "{what}");
        assert_eq!(rides(&a, "s"), ["blank"], "{what}");
    }
}

/// A face swept among a set's other statements: each term reads the block's frame.  The cutter
/// turns about the blank's axis, the two one turn, the one motion a face swept there is read
/// under.
#[test]
fn a_face_swept_in_a_region_made_in_a_block_is_seen_from_its_frame() {
    let text = "s := solid({ p | p in stock; some t in (-20deg, 20deg): p in sec at(FRAMES) t })";
    let lathe = "lathe := frame\nlathe spins(3) o\n";
    let [a, b] = [format!("{HEAD}{lathe}in blank {{\n  {}\n}}\n", text.replace("FRAMES", "under: lathe")),
                  format!("{HEAD}{lathe}{}\n", text.replace("FRAMES", "under: lathe, seen_from: blank"))]
        .map(|src| solved(&src));
    assert_eq!(poses(&a.sketch, swept_face(&a)), poses(&b.sketch, swept_face(&b)));
    assert_eq!(rides(&a, "s"), ["blank"]);
}

/// A tool at rest moves past a blank that turns: seen from the blank it goes the other way round.
#[test]
fn what_stands_in_the_world_moves_past_a_block() {
    let e = solved(&format!("{HEAD}in blank {{\n  s := tool at 90deg\n}}\n"));
    let f = Family::read(&e.sketch, motion_of(&e, "s") as usize).unwrap();
    let p = f.pose_at(90f64.to_radians()).unwrap().point([32.0, 0.0, 0.0]);
    let want = [0.0, -32.0, 0.0];
    assert!(gcs_core::space::distance(p, want) < 1e-9, "{p:?}");
}

/// A definition with a cut of its own, its rack and its blank frames of its body: standing in a
/// frame that turns, it cuts what it cuts at rest, and what it made turns with the frame.
#[test]
fn a_definitions_own_cut_is_the_same_standing_in_a_moving_frame() {
    let part = "component Part(c: point, k: circle, q: point) \
        gives (q: point, c: point) {\n  wheel := frame\n  wheel spins(1) c\n\
                  mill := frame\n  mill spins(-3) q\n\
                  own := envelope(k over t in (-15deg, 15deg), under: mill, seen_from: wheel)\n\
                  bare := envelope(k over t in (-15deg, 15deg), under: mill)\n}\n";
    let at = |made: &str| solved(&format!("{}{part}{}{made}", &HEAD[..HEAD.find("in std.top").unwrap()],
                                          &HEAD[HEAD.find("in std.top").unwrap()..]));
    let curve = |e: &Elaborated, n: &str| {
        let p = e.map.ent_named(n).unwrap();
        (0..=10).map(|k| e.sketch.curve_point(p.i(), -1.0 + 0.2 * k as f64)).collect::<Vec<_>>()
    };
    let still = at("w := Part(o, r, c)\n");
    let turning = at("in blank {\n  w := Part(o, r, c)\n}\n");
    for n in ["w.own", "w.bare"] {
        for (p, q) in curve(&still, n).iter().zip(curve(&turning, n)) {
            assert!((p.0 - q.0).hypot(p.1 - q.1) < 1e-9, "{n}: {p:?} {q:?}");
        }
    }
    assert_eq!(rides(&turning, "w.own"), ["blank", "w.wheel"]);
    assert_eq!(rides(&turning, "w.bare"), ["blank"]);
}

#[test]
fn a_block_refuses_what_contradicts_it_or_stands_still() {
    let refused = |made: &str, says: &str| {
        let e = read(&format!("{HEAD}{made}\n"));
        let said: Vec<_> = e.diags.iter().filter(|d| d.code == Code::E080).collect();
        assert!(said.iter().any(|d| d.message.contains(says)), "{made}: {:?}", e.diags);
    };
    let cut = |frames: &str| format!("p := envelope(r over t in (-20deg, 20deg), {frames})");
    // the same frame named again is the one thing
    let twice = read(&format!("{HEAD}in blank {{\n  {}\n}}\n", cut("under: cutter, seen_from: blank")));
    assert!(twice.diags.iter().all(|d| d.severity() != Severity::Error), "{:?}", twice.diags);
    let other = cut("under: cutter, seen_from: std.z");
    refused(&format!("in blank {{ {other} }}"), "`seen_from:` names `std.z`");
    refused(&format!("in cutter {{ {} }}", cut("under: cutter")), "stands still");
    refused("in blank { a := tool at(under: blank) 10deg }", "stands still");
    refused(&format!("in blank {{ {} }}\nfix(value == 5deg) blank", cut("under: cutter")),
            "which has a value");
}

/// In space: the pinion's flank generated and the two meshed in the pinion's block are what they
/// are seen from it, the point the contact holds standing where it stood.
#[test]
fn an_envelope_in_space_and_a_meshing_in_a_block_are_seen_from_its_frame() {
    let flank = "pinion_flank := envelope(boundary(flank) over t in (-40deg, 40deg), FRAMES)\n";
    let mesh = "contact := meshing(pinion_flank, boundary(flank) over t in (-20deg, 20deg), FRAMES)\n";
    let held = "Q := point hint((0, 48, 0))\nQ in(t == 0deg) contact\n";
    let (under, seen) = ("under: gear_turn", "under: gear_turn, seen_from: pinion_turn");
    let written = format!("{}{}{}{held}", crate::meshing::MESH, flank.replace("FRAMES", seen),
                          mesh.replace("FRAMES", seen));
    let block = format!("{}in pinion_turn {{\n{}{}}}\n{held}", crate::meshing::MESH,
                        flank.replace("FRAMES", under), mesh.replace("FRAMES", under));
    let [a, b] = [solved(&block), solved(&written)];
    assert_eq!(poses(&a.sketch, a.sketch.envelopes[0].motion),
               poses(&b.sketch, b.sketch.envelopes[0].motion));
    assert_eq!(poses(&a.sketch, a.sketch.meshings[0].motion),
               poses(&b.sketch, b.sketch.meshings[0].motion));
    let q = |e: &Elaborated| e.sketch.world_point(e.map.ent_named("Q").unwrap().i());
    assert!(gcs_core::space::distance(q(&a), q(&b)) < 1e-9);
    assert_eq!(rides(&a, "pinion_flank"), ["pinion_turn"]);
}

/// A point read `under:` a frame is no part of the rule: in a block it is where the world sees it,
/// and where the block's frame does when that is written.
#[test]
fn a_point_read_under_a_frame_in_a_block_is_the_worlds() {
    let at = |made: &str| {
        let e = solved(&format!("{HEAD}{made}\n"));
        e.sketch.world_point(e.map.ent_named("y").unwrap().i())
    };
    let world = at("y := k at(under: cutter) 30deg");
    let block = at("in blank { y := k at(under: cutter) 30deg }");
    let seen = at("in blank { y := k at(under: cutter, seen_from: blank) 30deg }");
    let apart = |a, b| gcs_core::space::distance(a, b);
    assert!(apart(world, block) < 1e-9, "{world:?} {block:?}");
    // `k` 8 inside `c` = (40, 0), turned −60°; the blank, turned 30°, sees that turned back 30°
    let (x, z) = (40.0 - 8.0 * 60f64.to_radians().cos(), 8.0 * 60f64.to_radians().sin());
    let (s, c) = 30f64.to_radians().sin_cos();
    assert!(apart(world, [x, z, 0.0]) < 1e-9, "{world:?}");
    assert!(apart(seen, [x * c + z * s, z * c - x * s, 0.0]) < 1e-9, "{seen:?}");
}

/// A solid slid a length along a line, and one stood at a frame's value, are at no roll the block's
/// frame could be at: they stand where they do outside it.
#[test]
fn what_is_at_no_roll_reads_no_block() {
    let set = "arm := frame\narm turns(1) std.y\nfix(value == 90deg) arm\n";
    for made in ["s := tool at(along: std.y) 5mm", "s := tool at arm"] {
        let [a, b] = [format!("{HEAD}{set}in blank {{\n  {made}\n}}\n"), format!("{HEAD}{set}{made}\n")]
            .map(|src| solved(&src));
        let bounds = |e: &Elaborated| {
            let i = e.map.ent_named("s").unwrap().i();
            let s = e.sketch.evaluated_solid(i, gcs_core::solid::ApproximationPolicy::Report).unwrap();
            let b = s.world_bounds();
            (b.lo, b.hi)
        };
        assert_eq!(bounds(&a), bounds(&b), "{made}");
        assert_eq!(rides(&a, "s"), rides(&b, "s"), "{made}");
    }
}

/// The block's frame has moved by its own value, and by nothing a value of another's says: `arm`
/// turned 90° stands the pin at (0, 10) in the block of `blank`, which states none and so stands at
/// rest, where at 90° of the roll both share it is seen where it is drawn.  In the block of a frame
/// with a value of its own, which would carry it on, it is refused, slid or stood, as a point is.
#[test]
fn a_block_that_has_a_value_refuses_a_solid_at_no_roll() {
    let doc = |rest: &str| format!("unit mm\nuse std\nuse std.solids\nuse std.motion (spins)\n\
        in std.top {{\n  o := point\n  fix((0, 0)) o\n  p := point\n  fix((10, 0)) p\n  \
        c := radius(1mm) circle(center: p)\n}}\n\
        pin := solid(std.solids.Prism(face(c), from: 0mm, to: 2mm))\n\
        arm := frame\narm spins(1) o\nfix(value == 90deg) arm\nblank := frame\n\
        blank spins(1) o\n{rest}");
    let centre = |rest: &str| {
        let e = solved(&doc(rest));
        let i = e.map.ent_named("s").unwrap().i();
        let b = e.sketch.evaluated_solid(i, gcs_core::solid::ApproximationPolicy::Report).unwrap()
            .world_bounds();
        [(b.lo[0] + b.hi[0]) / 2.0, (b.lo[1] + b.hi[1]) / 2.0]
    };
    let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9;
    let stood = centre("in blank { s := pin at arm }\n");
    assert!(near(stood, [0.0, 10.0]), "{stood:?}");
    let seen = centre("s := pin at(under: arm, seen_from: blank) 90deg\n");
    assert!(near(seen, [10.0, 0.0]), "{seen:?}");

    for made in ["pin at arm", "pin at(along: std.y) 5mm"] {
        let e = read(&doc(&format!("fix(value == 30deg) blank\nin blank {{ s := {made} }}\n")));
        let said: Vec<&str> = e.errors().map(|d| d.message.as_str()).collect();
        assert_eq!(e.errors().map(|d| d.code).collect::<Vec<_>>(), [Code::E080], "{made}: {said:?}");
        assert!(said[0].contains("in the block of `blank`, which has a value"), "{said:?}");
    }
}
