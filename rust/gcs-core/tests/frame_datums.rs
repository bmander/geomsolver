//! A definition's standard datums are those of the frame it stands in (#524, #542): `std.front`
//! in a body names the datum of the frame its instance stands in — the world's at the root, and
//! the frame's own under a frame: its axes, the planes over them, and its origin, standing where
//! the frame does.  A body is then drawn once and placed by its frame: what it makes in a frame
//! moved by a rigid motion is what it makes at the root, moved by that motion.  And from outside
//! (#548), `b.std.D` names the same datums of instance `b`, which then stands in a square frame of
//! its own that relations on them place.
use gcs_core::diagnose::{diagnose, view_freedoms, DiagnoseOptions};
use gcs_core::program::{elaborate, Code, Elaborated};
use gcs_core::syntax::parse;
use gcs_core::modules::link;
use crate::common::at;
use crate::common::linked::{build, solved, solving};

/// A post standing on the front's origin, `len` up and 3 out: drawn in its view by its own
/// `std` reads, or handed the view and the origin.
const READS: &str = "\
unit mm
use std
component Post(len: Length) {
  in std.front {
    a := point
    a coincident std.origin
    b := point hint((3, len))
    b distance(3mm, along: u) std.front
    a distance(len) b
  }
}
";
const HANDED: &str = "\
unit mm
use std
component Post(view: plane, o: point, len: Length) {
  in view {
    a := point
    a coincident o
    b := point hint((3, len))
    b distance(3mm, along: u) view
    a distance(len) b
  }
}
";

/// A body reading every standard datum: a point in each plane, placed by ordinates in it, and
/// one beside each along an axis.  The points, by name.
const PROBE: &str = "\
unit mm
use std
component Probe(len: Length) {
  in std.front {
    a := point
    a coincident std.origin
    b := point hint((3, len))
    b distance(3mm, along: u) std.front
    a distance(len) b
  }
  in std.top {
    c := point hint((5, 7))
    c distance(5mm, along: u) std.top
    c distance(7mm, along: v) std.top
    j := point hint((5, 20))
    c distance(13mm, along: std.y) j
    c level(std.x) j
    g := point hint((-6, 7))
    c distance(11mm, along: std.back) g
    c level(std.y) g
  }
  in std.side {
    d := point hint((2, 9))
    d distance(2mm, along: u) std.side
    d distance(9mm, along: v) std.side
    h := point hint((2, 20))
    d distance(11mm, along: std.z) h
    d level(std.y) h
  }
  in std.up {
    e := point hint((4, 6))
    e distance(4mm, along: u) std.up
    e distance(6mm, along: v) std.up
    m := point hint((4, -5))
    e distance(11mm, along: std.x) m
    e level(std.z) m
  }
}
";
const POINTS: [&str; 9] = ["a", "b", "c", "j", "g", "d", "h", "e", "m"];

/// A frame's pose, by its axes and origin: `fix` statements placing `f` there.
struct Pose {
    u: [f64; 3],
    v: [f64; 3],
    o: [f64; 3],
}

impl Pose {
    const WORLD: Pose = Pose { u: [1.0, 0.0, 0.0], v: [0.0, 1.0, 0.0], o: [0.0, 0.0, 0.0] };
    /// Turned off every axis and moved.
    const MOVED: Pose = Pose { u: [0.6, 0.8, 0.0], v: [-0.48, 0.36, 0.8], o: [10.0, -20.0, 5.0] };

    /// Turned `deg` about z, standing at `o`.
    fn turned(deg: f64, o: [f64; 3]) -> Pose {
        let (c, s) = (deg.to_radians().cos(), deg.to_radians().sin());
        Pose { u: [c, s, 0.0], v: [-s, c, 0.0], o }
    }

    fn place(&self, f: &str) -> String {
        let t = |x: [f64; 3]| format!("({}, {}, {})", x[0], x[1], x[2]);
        format!("fix(dir == {}) {f}.u\nfix(dir == {}) {f}.v\nfix(origin == {}) {f}\n",
                t(self.u), t(self.v), t(self.o))
    }

    /// `p` at the root, where this pose takes it: `o + x·u + y·v + z·(u × v)`.
    fn image(&self, p: [f64; 3]) -> [f64; 3] {
        let (u, v) = (self.u, self.v);
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        [0, 1, 2].map(|k| self.o[k] + p[0] * u[k] + p[1] * v[k] + p[2] * n[k])
    }
}

/// Two places alike to 1e-8.
fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|k| crate::common::near(a[k], b[k]))
}

/// Every probe point of `framed`'s instance `inst` where `pose` takes the root's `p`.
fn moved(root: &Elaborated, framed: &Elaborated, inst: &str, pose: &Pose) {
    for name in POINTS {
        let (want, got) = (pose.image(at(root, &format!("p.{name}"))),
                           at(framed, &format!("{inst}.{name}")));
        assert!(near(got, want), "{inst}.{name}: {got:?} against {want:?}");
    }
}

/// The frame's own `std.origin`, and a point of one of its planes, are slid as the world's are.
#[test]
fn a_frames_own_origin_is_slid_as_the_worlds_is() {
    let body = "unit mm\nuse std\ncomponent Up() {\n  a := std.origin at(along: std.z) 5mm\n  \
                b := std.side.origin at(along: std.x) 3mm\n}\n";
    let e = solved(&format!("{body}f := frame\np := Up() in f\n{}r := Up()\n",
                            Pose::MOVED.place("f")));
    for (name, stands) in [("a", [0.0, 0.0, 5.0]), ("b", [3.0, 0.0, 0.0])] {
        assert!(near(at(&e, &format!("r.{name}")), stands), "r.{name}");
        assert!(near(at(&e, &format!("p.{name}")), Pose::MOVED.image(stands)), "p.{name}");
    }
}

#[test]
fn a_body_reading_its_datums_at_the_root_stands_where_one_handed_them_does() {
    let read = solved(&format!("{READS}p := Post(len: 40mm)\n"));
    let handed = solved(&format!("{HANDED}p := Post(std.front, std.origin, len: 40mm)\n"));
    for name in ["p.a", "p.b"] {
        let (r, h) = (at(&read, name), at(&handed, name));
        assert!(near(r, h), "{name}: {r:?} against {h:?}");
    }
    // the same entities, and nothing of the world made twice
    assert_eq!(read.sketch.points.len(), handed.sketch.points.len());
}

#[test]
fn a_frame_at_the_worlds_pose_gives_the_roots_solve() {
    let root = solved(&format!("{PROBE}p := Probe(len: 40mm)\n"));
    let framed = solved(&format!("{PROBE}in (f := frame) {{\n  p := Probe(len: 40mm)\n}}\n{}",
                                 Pose::WORLD.place("f")));
    for name in POINTS {
        let name = format!("p.{name}");
        assert!(near(at(&framed, &name), at(&root, &name)), "{name}: {:?} against {:?}",
                at(&framed, &name), at(&root, &name));
    }
    // the frame's datums are the world's
    for (datum, world) in [("front", "std.front"), ("top", "std.top"), ("side", "std.side"),
                           ("up", "std.up")] {
        let (f, w) = (crate::common::ent(&framed, &format!("f#std.{datum}")),
                      crate::common::ent(&framed, world));
        let (bf, bw) = (framed.sketch.basis(f.i()), framed.sketch.basis(w.i()));
        assert!(near(bf.u, bw.u) && near(bf.v, bw.v) && near(bf.o, bw.o), "{datum}");
    }
}

#[test]
fn a_frame_turned_and_moved_moves_the_body_with_it() {
    let root = solved(&format!("{PROBE}p := Probe(len: 40mm)\n"));
    let framed = solved(&format!("{PROBE}in (f := frame) {{\n  p := Probe(len: 40mm)\n}}\n{}",
                                 Pose::MOVED.place("f")));
    moved(&root, &framed, "p", &Pose::MOVED);
    // the frame's own datums, made once, and drawn in without a word (W115 says nothing)
    assert!(framed.diags.iter().all(|d| d.code != Code::W115), "{:?}", framed.diags);
    // and the same instance placed by a trailer, `in f`, rather than a block
    let trailer = solved(&format!("{PROBE}f := frame\np := Probe(len: 40mm) in f\n{}",
                                  Pose::MOVED.place("f")));
    moved(&root, &trailer, "p", &Pose::MOVED);
}

#[test]
fn two_instances_of_one_definition_stand_in_two_frames() {
    let other = Pose { u: [0.0, 0.0, 1.0], v: [1.0, 0.0, 0.0], o: [-3.0, 4.0, 12.0] };
    let root = solved(&format!("{PROBE}p := Probe(len: 40mm)\n"));
    let src = format!("{PROBE}in (f := frame) {{\n  p := Probe(len: 40mm)\n}}\n\
                       in (g := frame) {{\n  q := Probe(len: 40mm)\n  r := Probe(len: 40mm)\n}}\n\
                       {}{}", Pose::MOVED.place("f"), other.place("g"));
    let e = solved(&src);
    moved(&root, &e, "p", &Pose::MOVED);
    moved(&root, &e, "q", &other);
    moved(&root, &e, "r", &other);
    // each frame's datums are made once, however many instances read them: the frames of the
    // root's, and of each frame its own and its five planes
    let frames = |e: &Elaborated| e.sketch.frames.len();
    assert_eq!(frames(&e), frames(&root) + 2 * 6);
}

#[test]
fn a_bare_frame_placed_by_relations_on_its_datums_is_fully_held() {
    // a seat in space, a bore's axis through it, and a datum across: the frame stands at the
    // seat, its u along the bore and its v up, and nothing is free
    let src = format!("{READS}\
seat := point
fix((10, 20, 30)) seat
bore := axis
fix(dir == (0, 1, 0), origin == (10, 0, 30)) bore
in (f := frame) {{
  p := Post(len: 40mm)
}}
f.origin coincident seat
f.u parallel bore
f.v parallel std.z
");
    let mut e = solved(&src);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    let pose = Pose { u: [0.0, 1.0, 0.0], v: [0.0, 0.0, 1.0], o: [10.0, 20.0, 30.0] };
    let root = solved(&format!("{READS}p := Post(len: 40mm)\n"));
    for name in ["p.a", "p.b"] {
        let (want, got) = (pose.image(at(&root, name)), at(&e, name));
        assert!(near(got, want), "{name}: {got:?} against {want:?}");
    }
}

#[test]
fn a_frame_left_unplaced_reports_its_freedoms() {
    let mut e = build(&format!("{READS}in (f := frame) {{\n  p := Post(len: 40mm)\n}}\n"));
    assert!(e.ok(), "{:?}", e.diags);
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    // the frame's own seven numbers — two axes' turns and where it stands — and nothing of its
    // datums', which stand where it does
    assert_eq!(d.dof, 7);
    assert_eq!(view_freedoms(&e.sketch, &d), vec!["f.attitude", "f.origin"]);
}

#[test]
fn a_definition_in_a_frame_with_a_joint_rides_it_at_a_roll() {
    // the arm turns about z, and the post drawn in it is carried at a roll with no `under:`
    let src = format!("{READS}\
in std.top {{
  o := point
  fix((0, 0)) o
}}
in (arm := frame) {{
  p := Post(len: 40mm)
}}
{}arm spins(1) o
X := point hint((0, 3, 40))
X coincident(t == 90deg) p.b
", Pose::WORLD.place("arm")).replace("use std\n", "use std\nuse std.motion (spins)\n");
    let e = solved(&src);
    // at rest the post stands as drawn, and at a quarter turn it has turned about z
    let b = at(&e, "p.b");
    assert!(near(at(&e, "X"), [-b[1], b[0], b[2]]), "{:?} against {b:?}", at(&e, "X"));
    let arm = crate::common::ent(&e, "arm").i() as u32;
    assert_eq!(e.sketch.carriers(crate::common::ent(&e, "p.b")).unwrap(), vec![arm]);
}

#[test]
fn an_instance_stands_in_the_innermost_frame_which_rides_those_outside_it() {
    // the inner frame is turned and moved in the world at rest; the outer one turns about z
    let inner = Pose { u: [0.0, 1.0, 0.0], v: [-1.0, 0.0, 0.0], o: [20.0, 0.0, 0.0] };
    let src = format!("{READS}\
in std.top {{
  o := point
  fix((0, 0)) o
}}
in (g := frame) {{
  in (h := frame) {{
    p := Post(len: 40mm)
  }}
}}
{}{}g spins(1) o
X := point hint((0, 20, 40))
X coincident(t == 90deg) p.b
", Pose::WORLD.place("g"), inner.place("h")).replace("use std\n", "use std\nuse std.motion (spins)\n");
    let e = solved(&src);
    assert!(e.diags.iter().all(|d| d.code != Code::W115), "{:?}", e.diags);
    // the post reads the inner frame's datums
    let root = solved(&format!("{READS}p := Post(len: 40mm)\n"));
    let b = inner.image(at(&root, "p.b"));
    assert!(near(at(&e, "p.b"), b), "{:?} against {b:?}", at(&e, "p.b"));
    // and rides the inner frame on the outer: a quarter turn of the outer carries it
    assert!(near(at(&e, "X"), [-b[1], b[0], b[2]]), "{:?} against {b:?}", at(&e, "X"));
}

#[test]
fn nested_instances_read_the_same_datums() {
    let src = format!("{READS}\
component Pair() {{
  one := Post(len: 40mm)
  in std.side {{
    two := Post(len: 25mm)
  }}
}}
pair := Pair()
");
    let e = solved(&src);
    // a nested call stands where its parent does, and a view is no frame: both posts read the
    // world's front
    let flat = solved(&format!("{READS}one := Post(len: 40mm)\ntwo := Post(len: 25mm)\n"));
    for (nested, top) in [("pair.one.b", "one.b"), ("pair.two.b", "two.b")] {
        assert!(near(at(&e, nested), at(&flat, top)), "{nested}: {:?} against {:?}",
                at(&e, nested), at(&flat, top));
    }
}

/// A module whose definitions read the standard datums, and one whose file says no `use std`.
fn read_with_module(src: &str) -> Elaborated {
    let (mut prog, errs) = parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let bare = "component Bare() {\n  in std.front {\n    a := point\n  }\n}\n";
    let linked = link(&mut prog, &mut |name| match name {
        "lib.posts" => Some(READS.to_string()),
        "lib.bare" => Some(bare.to_string()),
        _ => gcs_core::library::resolve(name),
    });
    assert!(linked.is_empty(), "{linked:?}");
    elaborate(&prog)
}

/// The E101 said at the first place `what` is written.
fn refused<'a>(e: &'a Elaborated, src: &str, what: &str) -> &'a gcs_core::program::Diag {
    let at = src.find(what).unwrap_or_else(|| panic!("`{what}` is not in the text"));
    e.diags.iter().find(|d| d.code == Code::E101 && d.span.lo as usize == at)
        .unwrap_or_else(|| panic!("`{what}` is not refused: {:?}", e.diags))
}

#[test]
fn a_modules_definition_reads_its_datums_by_the_modules_own_use() {
    // the document says no `use std`: the module does, and that is what its body reads by
    let mut e = read_with_module("unit mm\nuse lib.posts\np := lib.posts.Post(len: 40mm)\n");
    assert!(e.ok(), "{:?}", e.diags);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let handed = solved(&format!("{HANDED}p := Post(std.front, std.origin, len: 40mm)\n"));
    for name in ["p.a", "p.b"] {
        assert!(near(at(&e, name), at(&handed, name)), "{name}");
    }
    // and in a frame, the frame's own, by the module's `use` still
    let src = format!("unit mm\nuse lib.posts\nin (f := frame) {{\n  p := lib.posts.Post(len: \
                       40mm)\n}}\n{}", Pose::MOVED.place("f"));
    let mut e = read_with_module(&src);
    assert!(e.ok(), "{:?}", e.diags);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    for name in ["p.a", "p.b"] {
        let want = Pose::MOVED.image(at(&handed, name));
        assert!(near(at(&e, name), want), "{name}: {:?} against {want:?}", at(&e, name));
    }
    // and the document reads none by it: `std` is a name of the files that say `use std`
    let src = "unit mm\nuse lib.posts\nq := point in std.front\n";
    let e = read_with_module(src);
    refused(&e, src, "std.front");
    // a module that says none reads none, whatever the document says
    let src = "unit mm\nuse std\nuse lib.bare\nb := lib.bare.Bare()\n";
    let e = read_with_module(src);
    assert!(e.diags.iter().any(|d| d.code == Code::E101 && d.message.contains("std.front")),
            "{:?}", e.diags);
}

#[test]
fn a_body_reads_the_datums_of_the_frame_around_its_call_wherever_that_is_written() {
    let root = solved(&format!("{READS}p := Post(len: 40mm)\n"));
    let want = |name: &str| Pose::MOVED.image(at(&root, &format!("p.{name}")));
    // a frame around a call further out, and a frame declared in a body around its call
    for (src, post) in [
        (format!("{READS}component Arm() {{\n  p := Post(len: 40mm)\n}}\n\
                  in (arm := frame) {{\n  a := Arm()\n}}\n{}", Pose::MOVED.place("arm")), "a.p"),
        (format!("{READS}component Arm() {{\n  in (g := frame) {{\n    p := Post(len: 40mm)\n  \
                  }}\n  {}}}\na := Arm()\n", Pose::MOVED.place("g").replace('\n', "\n  ")),
         "a.p"),
    ] {
        let e = solved(&src);
        for name in ["a", "b"] {
            let got = at(&e, &format!("{post}.{name}"));
            assert!(near(got, want(name)), "{post}.{name}: {got:?} against {:?}", want(name));
        }
    }
}

#[test]
fn a_frames_datum_is_handed_on_as_any_name_is() {
    // handed to a call as its view and origin, and to a relation word as its operand: what the
    // frame's own are, made once a body reads one, is read through the alias as any name is
    let src = format!("{}\
component Outer() {{
  p := Post(std.front, std.origin, len: 40mm)
  in std.front {{
    c := point hint((5, 0))
    c on_u(d: 5mm) std.front
  }}
}}
in (f := frame) {{
  o := Outer()
}}
{}", HANDED.replace("use std\n", "use std\nuse std.place (on_u)\n"), Pose::MOVED.place("f"));
    let e = solved(&src);
    let root = solved(&format!("{READS}p := Post(len: 40mm)\n"));
    for name in ["a", "b"] {
        let want = Pose::MOVED.image(at(&root, &format!("p.{name}")));
        let got = at(&e, &format!("o.p.{name}"));
        assert!(near(got, want), "o.p.{name}: {got:?} against {want:?}");
    }
    assert!(near(at(&e, "o.c"), Pose::MOVED.image([5.0, 0.0, 0.0])), "{:?}", at(&e, "o.c"));
}

#[test]
fn a_frames_own_datums_are_read_by_no_name_outside_a_body() {
    // made under a key no source can spell: outside a body standing in the frame, `std` is the
    // world's, and the frame's are no name at all
    let src = format!("{READS}in (f := frame) {{\n  p := Post(len: 40mm)\n}}\n\
                       q := point in std.front\n");
    let e = build(&src);
    assert!(e.ok(), "{:?}", e.diags);
    let q = crate::common::ent(&e, "q");
    assert_eq!(e.sketch.points[q.i()].plane, Some(crate::common::ent(&e, "std.front").idx));
}

#[test]
fn a_plane_is_no_frame() {
    // drawn on a view, an instance's `std` still names the world's
    let src = "\
unit mm
use std
component Tick() {
  a := point hint((4, 1))
  b := point
  a distance(5mm, along: u) std.top
  a distance(2mm, along: v) std.top
  b coincident std.top.origin
}
t := Tick() in std.top
";
    let e = solved(src);
    assert!(near(at(&e, "t.a"), [5.0, 2.0, 0.0]), "{:?}", at(&e, "t.a"));
    assert!(near(at(&e, "t.b"), [0.0, 0.0, 0.0]), "{:?}", at(&e, "t.b"));
}

#[test]
fn a_relation_word_still_reads_only_its_operands() {
    let src = "\
unit mm
use std
a lifted(d) b := a distance(d, along: v) std.front
in std.front {
  p := point
  q := point
  p lifted(5) q
}
";
    let e = build(src);
    assert!(e.diags.iter().any(|d| d.code == Code::E101 && d.message.contains("std.front")),
            "{:?}", e.diags);
}

// ---- an instance is a frame (#548): its datums read from outside, `b.std.z` ----

/// A seat in space, a bore's axis through it, and a datum across: what `READS`'s post is mated
/// to, its x along the bore and its y up, by relations on the datums written `x`, `y` and `o` —
/// each way said, since the frame starts with its x a right angle from the bore either way round,
/// and no seed may choose between them (#764: a mate placed before the solve took the other).
fn mated(x: &str, y: &str, o: &str) -> String {
    format!("{SEAT}{o} coincident seat\n{x} parallel(sense: same) bore\n\
             {y} parallel(sense: same) std.z\n")
}

/// The seat and the bore `mated` places the post on.
const SEAT: &str = "\
seat := point
fix((10, 20, 30)) seat
bore := axis
fix(dir == (0, 1, 0), origin == (10, 0, 30)) bore
";

/// Where `mated` puts the post.
const SEATED: Pose = Pose { u: [0.0, 1.0, 0.0], v: [0.0, 0.0, 1.0], o: [10.0, 20.0, 30.0] };

#[test]
fn an_instance_whose_std_nothing_outside_reads_stands_as_before() {
    // no frame of its own: the same entities as before, at the root and in a frame
    for src in [format!("{READS}p := Post(len: 40mm)\n"),
                format!("{READS}in (f := frame) {{\n  p := Post(len: 40mm)\n}}\n{}",
                        Pose::MOVED.place("f"))] {
        let e = solved(&src);
        assert!(e.map.ent_named("p#frame").is_none());
        assert!(e.sketch.plane_names.values().all(|n| n != "p"), "{:?}", e.sketch.plane_names);
    }
    // and a body's own `std` read inside it is no read from outside
    let e = solved(&format!("{READS}component Pair() {{\n  one := Post(len: 40mm)\n  \
                             q := point in std.front\n  q coincident one.a\n}}\npair := Pair()\n"));
    assert!(e.map.ent_named("pair.one#frame").is_none() && e.map.ent_named("pair#frame").is_none());
}

#[test]
fn an_instances_datums_place_it_as_a_frame_written_around_it_does() {
    let by_hand = solved(&format!("{READS}in (f := frame) {{\n  p := Post(len: 40mm)\n}}\n\
                                   f.u perpendicular f.v\n{}", mated("f.u", "f.v", "f.origin")));
    let read = solved(&format!("{READS}p := Post(len: 40mm)\n{}",
                               mated("p.std.x", "p.std.y", "p.std.origin")));
    let root = solved(&format!("{READS}p := Post(len: 40mm)\n"));
    for name in ["p.a", "p.b"] {
        let (h, r) = (at(&by_hand, name), at(&read, name));
        assert!(near(h, r), "{name}: {r:?} against {h:?}");
        assert!(near(r, SEATED.image(at(&root, name))), "{name}: {r:?}");
    }
    // the same unknowns, and one row fewer: the instance owns its squareness
    let unknowns = |e: &Elaborated| e.sketch.params.iter().filter(|p| !p.fixed).count();
    assert_eq!(unknowns(&read), unknowns(&by_hand));
    assert_eq!(read.sketch.user_constraints().len() + 1, by_hand.sketch.user_constraints().len());
    // and its datums are the frame's own, read by the body as its `std`
    let p = crate::common::ent(&read, "p.a");
    let front = crate::common::ent(&read, "p#frame#std.front");
    assert_eq!(read.sketch.points[p.i()].plane, Some(front.idx));
}

#[test]
fn a_mate_on_an_instances_datums_holds_it_wholly() {
    let mut e = solved(&format!("{READS}p := Post(len: 40mm)\n{}",
                                mated("p.std.x", "p.std.y", "p.std.origin")));
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    // the other datums agree: `std.z` is the post's x × y, its front the plane over x and z
    let mut e = solved(&format!("{READS}p := Post(len: 40mm)\n{}\
                                 n := axis\nfix(dir == (1, 0, 0), origin == (0, 0, 0)) n\n\
                                 claim p.std.z parallel n\nclaim p.std.back parallel bore\n",
                                mated("p.std.x", "p.std.y", "p.std.origin")));
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    let front = e.sketch.basis(crate::common::ent(&e, "p#frame#std.front").i());
    assert!(near(front.u, [0.0, 1.0, 0.0]) && near(front.v, [1.0, 0.0, 0.0]), "{front:?}");
}

#[test]
fn an_instance_half_placed_reports_its_freedoms_under_its_own_name() {
    // its origin read by a seed alone, which places nothing: it stands (#1983)
    let read = format!("{READS}p := Post(len: 40mm)\nq := point hint(at: p.std.origin)\n\
                        fix((1, 2, 3)) q\n");
    for (said, dof, free) in [("", 0, &[][..]),
        ("p.std.origin coincident q\n", 3, &["p.attitude"]),
        ("p.std.x parallel(sense: same) std.z\n", 4, &["p.attitude", "p.origin"])] {
        let mut e = build(&format!("{read}{said}"));
        assert!(e.ok(), "{:?}", e.diags);
        let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
        assert_eq!(d.dof, dof, "{said}");
        assert_eq!(view_freedoms(&e.sketch, &d), free, "{said}");
    }
}

#[test]
fn two_instances_of_one_definition_are_placed_by_two_mates() {
    let src = format!("{READS}p := Post(len: 40mm)\nq := Post(len: 25mm)\n{}\
                       other := point\nfix((10, -20, 5)) other\n\
                       d1 := axis\nfix(dir == (0.6, 0.8, 0), origin == (0, 0, 0)) d1\n\
                       d2 := axis\nfix(dir == (-0.48, 0.36, 0.8), origin == (0, 0, 0)) d2\n\
                       q.std.origin coincident other\nq.std.x parallel d1\nq.std.y parallel d2\n",
                      mated("p.std.x", "p.std.y", "p.std.origin"));
    let mut e = solved(&src);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    let (r40, r25) = (solved(&format!("{READS}p := Post(len: 40mm)\n")),
                      solved(&format!("{READS}p := Post(len: 25mm)\n")));
    for (inst, root, pose) in [("p", &r40, &SEATED), ("q", &r25, &Pose::MOVED)] {
        for name in ["a", "b"] {
            let (got, want) = (at(&e, &format!("{inst}.{name}")),
                               pose.image(at(root, &format!("p.{name}"))));
            assert!(near(got, want), "{inst}.{name}: {got:?} against {want:?}");
        }
    }
}

#[test]
fn an_instance_in_a_frame_with_a_joint_rides_it() {
    // the post's own frame is mated at rest, and rides the arm around its call, which turns
    // about z: a quarter turn carries the post whole
    let src = format!("{READS}\
in std.top {{
  o := point
  fix((0, 0)) o
}}
in (arm := frame) {{
  p := Post(len: 40mm)
}}
{}arm spins(1) o
{}X := point hint((-20, 10, 70))
X coincident(t == 90deg) p.b
", Pose::WORLD.place("arm"), mated("p.std.x", "p.std.y", "p.std.origin"))
        .replace("use std\n", "use std\nuse std.motion (spins)\n");
    let e = solved(&src);
    let b = at(&e, "p.b");
    let root = solved(&format!("{READS}p := Post(len: 40mm)\n"));
    assert!(near(b, SEATED.image(at(&root, "p.b"))), "{b:?}");
    assert!(near(at(&e, "X"), [-b[1], b[0], b[2]]), "{:?} against {b:?}", at(&e, "X"));
    let arm = crate::common::ent(&e, "arm").i() as u32;
    assert_eq!(e.sketch.carriers(crate::common::ent(&e, "p.b")).unwrap(), vec![arm]);
}

#[test]
fn an_instances_frame_starts_where_the_frame_around_its_call_stands() {
    // read by a seed alone, it is placed by nothing and stands there (#1983); said to run one way
    // it has a frame of its own, which starts there
    for said in ["", "p.std.x parallel(sense: same) g.u\n"] {
        let src = format!("{READS}in (g := frame) {{\n  p := Post(len: 40mm)\n}}\n{}\
                           q := point hint(at: p.std.origin)\n{said}", Pose::MOVED.place("g"));
        let e = build(&src);
        assert!(e.ok(), "{:?}", e.diags);
        let own = crate::common::ent(&e, if said.is_empty() { "g" } else { "p#frame" });
        assert_eq!(e.map.ent_named("p#frame").is_some(), !said.is_empty());
        let f = e.sketch.basis(own.i());
        assert!(near(f.u, Pose::MOVED.u) && near(f.v, Pose::MOVED.v) && near(f.o, Pose::MOVED.o),
                "{f:?}");
        assert!(near(at(&e, "q"), Pose::MOVED.o), "{:?}", at(&e, "q"));
    }
}

#[test]
fn an_instance_nested_in_a_body_is_read_as_a_frame_by_its_path() {
    // the root reads a datum of an instance inside another, by the path through it: placing what
    // `Pair` makes from outside it, which `Pair` is refused for leaving free (#562, E108) — and
    // which places it all the same
    let src = format!("{READS}component Pair() {{\n  one := Post(len: 40mm)\n}}\n\
                       pair := Pair()\n{}",
                      mated("pair.one.std.x", "pair.one.std.y", "pair.one.std.origin"));
    let mut e = build(&src);
    let codes: Vec<&str> = e.errors().map(|d| d.code.as_str()).collect();
    assert_eq!(codes, ["E108"], "{:?}", e.diags);
    assert!(gcs_core::solve::solve(&mut e.sketch, Default::default()).success);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    let root = solved(&format!("{READS}p := Post(len: 40mm)\n"));
    let want = SEATED.image(at(&root, "p.b"));
    assert!(near(at(&e, "pair.one.b"), want), "{:?} against {want:?}", at(&e, "pair.one.b"));
}

#[test]
fn an_instance_whose_body_reads_no_datum_is_refused_its_frame() {
    // placed by what it is given: a mate on its frame would place nothing
    let src = format!("{HANDED}p := Post(std.front, std.origin, len: 40mm)\nq := point\n\
                       p.std.origin coincident q\n");
    let e = build(&src);
    let at = src.find("p.std.origin coincident").unwrap();
    let d = e.diags.iter().find(|d| d.code == Code::E111 && d.span.lo as usize == at)
        .unwrap_or_else(|| panic!("not refused: {:?}", e.diags));
    assert!(d.message.contains("`Post`'s body reads no standard datum"), "{}", d.message);
    // and a member that is no datum is no frame's, refused as it was
    let e = build(&format!("{READS}p := Post(len: 40mm)\nq := point\np.std.zork coincident q\n"));
    assert!(!e.ok() && e.diags.iter().all(|d| d.code != Code::E111), "{:?}", e.diags);
}

/// A mate said by a relation word the document defines, over the instance as its operand (#595).
const SEATS: &str = "\
g seats_at(up, east) p := {
  g.std.origin coincident p
  g.std.x parallel east
  g.std.y parallel up
}
";

/// That `e`'s `inst`, a `Post(len: 40mm)`, stands where `pose` takes the root's.
fn post_at(e: &Elaborated, inst: &str, pose: &Pose) {
    let root = solved(&format!("{READS}p := Post(len: 40mm)\n"));
    for name in ["a", "b"] {
        let got = at(e, &format!("{inst}.{name}"));
        let want = pose.image(at(&root, &format!("p.{name}")));
        assert!(near(got, want), "{inst}.{name}: {got:?} against {want:?}");
    }
}

#[test]
fn a_relation_word_over_an_instance_reads_its_frame_and_places_it() {
    // the mate's three statements said once: the instance stands in a frame of its own though no
    // statement of the document writes `p.std`
    let src = format!("{READS}{SEATS}{SEAT}p := Post(len: 40mm)\n\
                       p seats_at(up: std.z, east: bore) seat\n");
    let mut e = solved(&src);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    post_at(&e, "p", &SEATED);
    // and a word whose body uses that word, its operand passed on, reads the frame through it;
    // the culprit reads as the word written
    let src = format!("{READS}{SEATS}{SEAT}\
                       g upright(up, east) p := g seats_at(up: up, east: east) p\n\
                       g upright_twice(up, east) p := g upright(up: up, east: east) p\n\
                       p := Post(len: 40mm)\n\
                       p upright_twice(up: std.z, east: bore) seat\n");
    let mut e = solved(&src);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    post_at(&e, "p", &SEATED);
    let said = crate::common::said(&e);
    assert!(said.iter().any(|s| s == "p upright_twice(up: std.z, east: bore) seat"), "{said:?}");
}

#[test]
fn a_relation_word_given_an_instance_as_a_parameter_reads_its_frame() {
    // the instance named in the parentheses rather than as an operand
    let src = format!("{READS}{SEAT}x seat_of(part, up) p := {{\n  part.std.origin coincident p\n  \
                       part.std.x parallel x\n  part.std.y parallel up\n}}\n\
                       p := Post(len: 40mm)\n\
                       bore seat_of(part: p, up: std.z) seat\n");
    let mut e = solved(&src);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    post_at(&e, "p", &SEATED);
}

#[test]
fn std_seats_a_part_on_a_station_raised_from_a_point_in_one_line_each() {
    // the radiator's placement (#595): a station 25 up from a point drawn in the top, and the
    // post seated on it, its x turned 30° from the world's about z
    let src = format!("{READS}\
in std.top {{
  base := point
  fix((10, 20)) base
}}
st := point
st raised(d: 25mm, along: std.z) base
p := Post(len: 40mm)
p seats(turn: 30deg, up: std.z, east: std.x) st
").replace("use std\n", "use std\nuse std.place (seats, raised)\n");
    let mut e = solved(&src);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    assert!(near(at(&e, "st"), [10.0, 20.0, 25.0]), "{:?}", at(&e, "st"));
    post_at(&e, "p", &Pose::turned(30.0, [10.0, 20.0, 25.0]));
    // a station below, along an axis of the drawing's own: the axis's way, not the seed's
    let src = format!("{READS}\
in std.top {{
  base := point
  fix((10, 20)) base
}}
tilt := axis
fix(dir == (0.6, 0, 0.8), origin == (0, 0, 0)) tilt
st := point hint((0, 0, 0))
st raised(d: -10mm, along: tilt) base
").replace("use std\n", "use std\nuse std.place (raised)\n");
    let mut e = solved(&src);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    assert!(near(at(&e, "st"), [4.0, 20.0, -8.0]), "{:?}", at(&e, "st"));
}

#[test]
fn a_part_rebuilt_around_a_seated_instance_keeps_its_frame_square() {
    // the rebuild mints a frame's own rows afresh: an instance's frame comes square, as it was
    // drawn (#548), or a station's part that reaches the seat leaves it a shear to turn (#817)
    let src = format!("{READS}\
in std.top {{
  base := point
  fix((10, 20)) base
}}
st := point
st raised(d: 25mm, along: std.z) base
p := Post(len: 40mm)
p seats(turn: 30deg, up: std.z, east: std.x) st
").replace("use std\n", "use std\nuse std.place (seats, raised)\n");
    let e = solved(&src);
    let frame = crate::common::ent(&e, "p#frame");
    assert!(e.sketch.frames[frame.i()].square);
    // the part a walk from the station makes, reaching the seat through the point it is on
    let mut part = gcs_core::graft::Part::around_all(&e.sketch, &[crate::common::ent(&e, "st")]);
    let pf = part.entity_in(frame).expect("the seat brings the frame along");
    assert!(part.sketch.frames[pf.i()].square);
    let d = diagnose(&mut part.sketch, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "{:?}", view_freedoms(&part.sketch, &d));
}

/// A disc of radius 1 about (3, 1) in its part's top, and a station 75 above a point drawn in the
/// world's (#629).
const DISC: &str = "\
unit mm
use std
use std.solids
use std.place (seats, raised, coords)
component Part() {
  in std.top {
    c := point hint((3, 1))
    c coords(du: 3mm, dv: 1mm) std.top
    rim := radius(1mm) circle(center: c)
  }
  b := solid(std.solids.Prism(face(rim), from: 1mm, to: 2mm))
}
in std.top {
  c := point hint((-100, 20))
  c coords(du: -100mm, dv: 20mm) std.top
}
at := point
at raised(d: 75mm, along: std.z) c
";

#[test]
fn a_part_seated_a_half_turn_round_on_a_raised_station_stands_upright() {
    // near a half turn the frame's normal could come out along `up` with its `v` left where it
    // was seeded: a mirrored frame, every row holding, and the part upside down (#629)
    for turn in [176.0, 179.0, 180.0, -179.0, 90.0, 0.0] {
        let src = format!("{DISC}p := Part()\n\
                           p seats(turn: {turn}deg, up: std.z, east: std.x) at\n");
        let mut e = solved(&src);
        assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
        let t = f64::to_radians(turn);
        let pose = Pose { u: [t.cos(), t.sin(), 0.0], v: [-t.sin(), t.cos(), 0.0],
                          o: [-100.0, 20.0, 75.0] };
        let (got, want) = (at(&e, "p.c"), pose.image([3.0, 1.0, 0.0]));
        assert!(near(got, want), "at {turn}°: {got:?} against {want:?}");
        // and the frame is right handed, so the solid placed by it stands up off the seat
        let f = crate::common::ent(&e, "p#frame").i();
        let pl = &e.sketch.frames[f];
        let d = |r: u32| crate::common::dir(&e.sketch, r as usize);
        let up = gcs_core::space::cross(d(pl.u), d(pl.v));
        assert!(near(up, [0.0, 0.0, 1.0]), "at {turn}°: u × v is {up:?}");
    }
}

/// That `inst`, a `Part` of `DISC`, stands in `pose`: its axes, right handed, and its disc's place.
fn part_at(e: &Elaborated, inst: &str, pose: &Pose, what: &str) {
    let pl = &e.sketch.frames[crate::common::ent(e, &format!("{inst}#frame")).i()];
    let (u, v) = (crate::common::dir(&e.sketch, pl.u as usize),
                  crate::common::dir(&e.sketch, pl.v as usize));
    assert!(near(u, pose.u) && near(v, pose.v), "{what}: x {u:?}, y {v:?}");
    let (got, want) = (at(e, &format!("{inst}.c")), pose.image([3.0, 1.0, 0.0]));
    assert!(near(got, want), "{what}: {got:?} against {want:?}");
}

/// `src` solved with nothing left free and nothing said twice.
fn placed_once(src: &str) -> Elaborated {
    let mut e = solved(src);
    let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "{src}");
    assert_eq!(d.n_redundant, 0, "{src}");
    e
}

#[test]
fn a_part_stands_by_where_its_z_and_its_y_lie() {
    // (#1370) every way round the world's axes, z and y each named: the half turns, where a part
    // could land reversed or mirrored with every row holding, among them
    let axes = [("std.x", [1.0, 0.0, 0.0]), ("std.y", [0.0, 1.0, 0.0]), ("std.z", [0.0, 0.0, 1.0]),
                ("std.back", [-1.0, 0.0, 0.0]), ("west", [0.0, -1.0, 0.0]),
                ("down", [0.0, 0.0, -1.0])];
    let doc = DISC.replace("(seats, raised, coords)", "(stands, raised, coords)");
    let mut stood = 0;
    for (z, zd) in axes {
        for (y, yd) in axes {
            if gcs_core::space::dot(zd, yd) != 0.0 { continue; }
            let e = placed_once(&format!("{doc}\
west := axis
fix(dir == (0, -1, 0), origin == (0, 0, 0)) west
down := axis
fix(dir == (0, 0, -1), origin == (0, 0, 0)) down
p := Part()
p stands(z: {z}, y: {y}) at
"));
            let pose = Pose { u: gcs_core::space::cross(yd, zd), v: yd, o: [-100.0, 20.0, 75.0] };
            part_at(&e, "p", &pose, &format!("z along {z}, y along {y}"));
            stood += 1;
        }
    }
    assert_eq!(stood, 24);
}

#[test]
fn a_crank_stands_with_its_bore_along_the_shaft_and_no_turn_written() {
    // (#1370) its length along a line of the drawing, its bore, the part's y, along the shaft: the
    // pose `seats` gives at a turn of -90°, and a quarter turn about its length from that at 0°
    let doc = |mate: &str| format!("{}\
in std.front {{
  hub := point
  hub coincident std.origin
  pin := point hint((3, -4))
  pin coords(du: 3mm, dv: -4mm) std.front
  throw := line(hub, pin)
}}
p := Part()
p {mate} at
", DISC.replace("(seats, raised, coords)", "(seats, stands, raised, coords)"));
    let o = [-100.0, 20.0, 75.0];
    // x is y × z, z the line's way
    let pose = Pose { u: [-0.8, 0.0, -0.6], v: [0.0, 1.0, 0.0], o };
    part_at(&placed_once(&doc("stands(z: throw, y: std.y)")), "p", &pose, "stands");
    part_at(&placed_once(&doc("seats(turn: -90deg, up: throw, east: std.y)")), "p", &pose, "seats");
    let round = Pose { u: [0.0, 1.0, 0.0], v: [0.8, 0.0, 0.6], o };
    part_at(&placed_once(&doc("seats(turn: 0deg, up: throw, east: std.y)")), "p", &round, "0deg");
}

#[test]
fn a_part_stood_by_a_y_not_square_to_its_z_keeps_its_z() {
    // what the word says of it: the part's y is the direction's part square to z
    let e = placed_once(&format!("{}\
lean := axis
fix(dir == (0, 0.8, 0.6), origin == (0, 0, 0)) lean
p := Part()
p stands(z: std.z, y: lean) at
", DISC.replace("(seats, raised, coords)", "(stands, raised, coords)")));
    let pose = Pose { u: [1.0, 0.0, 0.0], v: [0.0, 1.0, 0.0], o: [-100.0, 20.0, 75.0] };
    part_at(&e, "p", &pose, "lean");
}

#[test]
fn a_relation_word_over_an_instance_whose_body_reads_no_datum_is_refused_at_the_use() {
    let src = format!("{HANDED}{SEATS}p := Post(std.front, std.origin, len: 40mm)\nq := point\n\
                       p seats_at(up: std.z, east: std.x) q\n");
    let e = build(&src);
    let at = src.rfind("seats_at(up").unwrap();
    let d = e.diags.iter().find(|d| d.code == Code::E111)
        .unwrap_or_else(|| panic!("not refused: {:?}", e.diags));
    assert!(d.message.contains("`Post`'s body reads no standard datum"), "{}", d.message);
    assert_eq!(d.span.lo as usize, at, "{d:?}");
}

/// A peg whose cone about its spindle passes through a point drawn in its front (#624).
const PEG: &str = "\
unit mm
use std
use std.place (vertical, coords, raised, seats)
use std.motion (spins)
use std
use std.sets
component Peg() {
  in std.front {
    spindle := vertical line(std.origin, hint((0, 10)))
    length(10mm) spindle
    q := point hint((5, 3))
    q coords(du: 5mm, dv: 3mm) std.front
  }
  cone := std.sets.ConeThrough(spindle, q, lean: -45deg)
}
";

#[test]
fn a_seated_parts_cone_reads_a_point_drawn_in_its_front() {
    // the cone's lines stand in the part's own frame and read `q` where its front draws it
    // (#624): the seated part is the unseated one carried whole
    let seat = "at := point\nat raised(d: 20mm, along: std.x) std.origin\n";
    let mut e = solved(&format!("{PEG}placed := Peg()\n{seat}\
                                 placed seats(turn: 30deg, up: std.z, east: std.x) at\n"));
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    let root = solved(&format!("{PEG}placed := Peg()\n"));
    let (c, s) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
    let pose = Pose { u: [c, s, 0.0], v: [-s, c, 0.0], o: [20.0, 0.0, 0.0] };
    for name in ["placed.q", "placed.cone.apex", "placed.cone.foot"] {
        let (got, want) = (at(&e, name), pose.image(at(&root, name)));
        assert!(near(got, want), "{name}: {got:?} against {want:?}");
    }
    // and riding a frame with a joint, the line through `q` rides it as the point does
    let e = solved(&format!("{PEG}in std.top {{\n  o := point\n  fix((0, 0)) o\n}}\n\
                             in (arm := frame) {{\n  placed := Peg()\n}}\n{}arm spins(1) o\n{seat}\
                             placed seats(turn: 0deg, up: std.z, east: std.x) at\n",
                            Pose::WORLD.place("arm")));
    let arm = crate::common::ent(&e, "arm").i() as u32;
    for name in ["placed.q", "placed.cone.spine"] {
        let carried = e.sketch.carriers(crate::common::ent(&e, name)).unwrap();
        assert_eq!(carried, vec![arm], "{name}");
    }
}

/// `src` elaborated and solved, every frame with axes having started where the solve leaves it:
/// its axes and its place.
fn starts_where_it_solves(src: &str) -> Elaborated {
    let mut e = build(src);
    assert!(e.ok(), "{:?}", e.diags);
    let seeded = e.sketch.clone();
    let r = gcs_core::solve::solve(&mut e.sketch, Default::default());
    assert!(r.success, "{}", r.message);
    for f in seeded.charted() {
        let (from, to) = (seeded.basis(f), e.sketch.basis(f));
        assert!(near(from.u, to.u) && near(from.v, to.v) && near(from.o, to.o),
                "frame {f} is seeded {from:?}, and solves to {to:?}");
    }
    e
}

/// A frame of the drawing's own, `bot`, held a quarter turn about z and 100 along x — the
/// drawing it stands in turned, as a gearbox's base is (#764).
const BOT: &str = "\
bot := frame
fix(dir == (0, 1, 0)) bot.u
fix(dir == (-1, 0, 0)) bot.v
fix(origin == (100, 0, 0)) bot
in bot {
  st := point
  fix((10, 20, 0)) st
}
";

#[test]
fn a_part_seated_in_another_frame_starts_where_its_seat_puts_it() {
    // a part placed by a point and a heading in another frame (#764): its origin on a point held
    // in `bot`, its z along `bot`'s and its x 30° on from `bot`'s about it — seeded there, its
    // place as well as its turn, and not at the world origin for the solve to carry it across
    let words = |src: String| src.replace("use std\n", "use std\nuse std.place (seats)\n");
    let pose = Pose::turned(120.0, [80.0, 10.0, 0.0]);
    for src in [
        format!("{READS}{BOT}p := Post(len: 40mm)\n\
                 p seats(turn: 30deg, up: bot.normal, east: bot.u) st\n"),
        // declared in `bot`, so riding it too
        format!("{READS}{BOT}in bot {{\n  p := Post(len: 40mm)\n}}\n\
                 p seats(turn: 30deg, up: bot.normal, east: bot.u) st\n"),
    ] {
        let mut e = starts_where_it_solves(&words(src));
        assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
        let f = e.sketch.basis(crate::common::ent(&e, "p#frame").i());
        assert!(near(f.u, pose.u) && near(f.v, pose.v) && near(f.o, pose.o), "{f:?}");
        post_at(&e, "p", &pose);
    }
}

/// **A part mated a quarter turn from where it is seeded starts turned**: `parallel` is at rest
/// at a right angle, and nothing else in the document moves the part off it.
#[test]
fn a_part_mated_a_quarter_turn_from_its_seed_starts_turned() {
    for (x, z, want) in [("std.y", "std.z", [0.0, 1.0, 0.0]), ("std.z", "std.y", [0.0, 0.0, 1.0])] {
        let src = format!("{READS}p := Post(len: 40mm)\np.std.origin coincident std.origin\n\
                           p.std.z parallel {z}\np.std.x parallel {x}\n");
        let mut e = starts_where_it_solves(&src);
        assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
        let f = e.sketch.basis(crate::common::ent(&e, "p#frame").i());
        assert!(near(f.u, want), "{f:?}");
    }
}

#[test]
fn parts_seated_in_a_seated_part_start_where_they_stand() {
    // the gearbox's rails (#764): each at a point and a heading a table gives in its base's own
    // top, the base itself seated a quarter turn round — every frame composed by the mates and
    // seeded where it stands, round by round, the rails once the base stands
    let src = format!("{READS}\
rails := [{{x: 10mm, y: 20mm, a: 30deg}}, {{x: -15mm, y: 5mm, a: 200deg}}]
component Base() {{
  repeat r in rails {{
    in std.top {{
      st := point
      fix((r.x, r.y)) st
    }}
    rail := Post(len: 40mm)
    rail seats(turn: r.a, up: std.z, east: std.x) st
  }}
}}
in std.top {{
  o := point
  fix((100, 0)) o
}}
base := Base()
base seats(turn: 90deg, up: std.z, east: std.x) o
").replace("use std\n", "use std\nuse std.place (seats)\n");
    let mut e = starts_where_it_solves(&src);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0);
    // the copies' rails, in copy order; the second at (−15, 5) in the base's top and turned 200°
    // on from its x, the base's x along the world's y — so turned 290°, standing at (95, −15)
    let mut rails: Vec<&str> = e.map.names.values().flatten()
        .filter_map(|n| n.strip_suffix(".rail.b").filter(|_| n.starts_with("base.#"))).collect();
    rails.sort();
    assert_eq!(rails.len(), 2, "{rails:?}");
    post_at(&e, &format!("{}.rail", rails[1]), &Pose::turned(290.0, [95.0, -15.0, 0.0]));
}

/// A part holding `q` at (30, 40) in its front and a frame of its own turned to it, seated.
const TURNED: &str = "\
unit mm
use std
use std.place (seats)
component Part() {
  in std.front {
    q := fix((30mm, 40mm)) point
    axes := std.Turned(std.origin, q)
  }
}
";

/// The world's axes and their opposites, as a document names them once it holds `OPPOSITES`.
const WAYS: [(&str, [f64; 3]); 6] = [
    ("std.x", [1.0, 0.0, 0.0]), ("std.y", [0.0, 1.0, 0.0]), ("std.z", [0.0, 0.0, 1.0]),
    ("west", [-1.0, 0.0, 0.0]), ("south", [0.0, -1.0, 0.0]), ("down", [0.0, 0.0, -1.0]),
];
const OPPOSITES: &str = "\
west := axis
fix(dir == (-1, 0, 0), origin == (0, 0, 0)) west
south := axis
fix(dir == (0, -1, 0), origin == (0, 0, 0)) south
down := axis
fix(dir == (0, 0, -1), origin == (0, 0, 0)) down
";

/// Where `src` puts `names`, which start where they are solved to, nothing left to move.
fn stands(src: &str, names: &[&str]) -> Vec<[f64; 3]> {
    let mut e = starts_where_it_solves(src);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0, "{src}");
    names.iter().map(|n| at(&e, n)).collect()
}

#[test]
fn a_part_holding_a_turned_frame_starts_where_its_seat_puts_it() {
    // (#1910) every way round the world's axes, by its z and its x and by its x and its y: the
    // frame the part holds along its own line follows the part, and never holds the line where it
    // stood before the part was seated
    let mut stood = 0;
    for (a, ad) in WAYS {
        for (b, bd) in WAYS {
            if gcs_core::space::dot(ad, bd) != 0.0 { continue; }
            let z = gcs_core::space::cross(ad, bd);
            for (mate, x, z) in [
                (format!("p seats(turn: 0deg, up: {a}, east: {b}) std.origin\n"), bd, ad),
                (format!("p.std.origin coincident std.origin\n\
                          p.std.x parallel(sense: same) {a}\n\
                          p.std.y parallel(sense: same) {b}\n"), ad, z),
            ] {
                let src = format!("{TURNED}{OPPOSITES}p := Part()\n{mate}");
                let q = stands(&src, &["p.q"])[0];
                let want = std::array::from_fn(|k| 30.0 * x[k] + 40.0 * z[k]);
                assert!(near(q, want), "{mate}: {q:?} against {want:?}");
                stood += 1;
            }
        }
    }
    assert_eq!(stood, 48);
}

/// Every order of `0..n`.
fn orders(n: usize) -> Vec<Vec<usize>> {
    let Some(last) = n.checked_sub(1) else { return vec![Vec::new()] };
    orders(last).into_iter().flat_map(|o| (0..n).map(move |at| {
        let mut o = o.clone();
        o.insert(at, last);
        o
    })).collect()
}

/// A part's statements, a plane of its own held along its line: `free` leaves the plane's turn
/// about the line to the document.
fn body(order: &[usize], free: bool) -> String {
    let runs = if free { "  n.v perpendicular g\n  std.y angle(a, about: g) n.v\n" }
               else { "  n.v parallel(sense: same) std.y\n" };
    let said = ["  n := plane(u: hint(dir: g), v: hint(dir: std.y))\n",
                "  in std.front {\n    q := fix((30mm, 40mm)) point\n    \
                 g := line(std.origin, q)\n  }\n",
                "  n.u parallel(sense: same) g\n", runs, "  n.origin coincident std.origin\n"];
    let given = if free { "a: Angle" } else { "" };
    format!("unit mm\nuse std\nuse std.place (seats)\ncomponent Part({given}) {{\n{}}}\n",
            order.iter().map(|&k| said[k]).collect::<String>())
}

/// That `src` starts with `q` where a part seated up `std.x` and east `std.z` puts it.
fn starts_seated(src: &str) {
    let e = build(src);
    assert!(e.ok(), "{:?}\n{src}", e.diags);
    assert!(near(at(&e, "p.q"), [40.0, 0.0, 30.0]), "{:?}\n{src}", at(&e, "p.q"));
    assert!(near(at(&solving(e), "p.q"), [40.0, 0.0, 30.0]), "{src}");
}

#[test]
fn a_seated_part_starts_alike_whatever_the_order_of_its_statements() {
    // (#1910) of these 240, 40 started as if the part were not seated: its seat and what holds its
    // plane along its line were one search, which came out by the order of its rows
    let seat = ["p := Part()\n", "p seats(turn: 0deg, up: std.x, east: std.z) std.origin\n"];
    let mut sources = Vec::new();
    for order in orders(5) {
        for (a, b) in [(0, 1), (1, 0)] {
            sources.push(format!("{}{}{}", body(&order, false), seat[a], seat[b]));
        }
        // the part's plane left free to turn about its line, which moves nothing else
        sources.push(format!("{}{}{}", body(&order, true), seat[0], seat[1]));
    }
    assert_eq!(sources.len(), 360);
    gcs_core::par::map(&sources, |src| starts_seated(src));
}

#[test]
fn a_part_mated_with_a_freedom_left_starts_alike_whatever_the_order_of_its_statements() {
    // (#1910) its turn about its z left free, the part and the plane its body holds along its line
    // are tied together and neither is placed: the plane follows the part, whatever the order
    let sources: Vec<String> = orders(5).iter().map(|order| {
        format!("{}p := Part()\np.std.origin coincident std.origin\n\
                 p.std.z parallel(sense: same) std.x\n", body(order, false))
    }).collect();
    let found = gcs_core::par::map(&sources, |src| {
        let e = build(src);
        assert!(e.ok(), "{:?}\n{src}", e.diags);
        let from = at(&e, "p.q");
        let e = solving(e);
        [from, at(&e, "p.q")]
    });
    for (src, [from, to]) in sources.iter().zip(&found) {
        assert!(near(*from, found[0][0]) && near(*to, found[0][1]),
                "{from:?} to {to:?} against {:?}\n{src}", found[0]);
    }
}

#[test]
fn parts_holding_turned_frames_start_where_they_stand_in_and_on_one_another() {
    let seat = |g: &str, up: &str, east: &str, on: &str| {
        format!("{g} seats(turn: 0deg, up: {up}, east: {east}) {on}\n")
    };
    let first = seat("p", "std.x", "std.z", "std.origin");
    // one on another, and on the frame the other holds: its u runs toward its q
    let two = format!("{TURNED}p := Part()\nr := Part()\n");
    let on = |up: &str, east: &str| {
        let r = seat("r", up, east, "p.q");
        let at = stands(&format!("{two}{first}{r}"), &["p.q", "r.q"]);
        let other = stands(&format!("{two}{r}{first}"), &["p.q", "r.q"]);
        assert!(near(at[0], other[0]) && near(at[1], other[1]), "{at:?} against {other:?}");
        assert!(near(at[0], [40.0, 0.0, 30.0]), "{:?}", at[0]);
        at[1]
    };
    let r = on("p.std.x", "p.std.z");
    assert!(near(r, [70.0, 0.0, 70.0]), "{r:?}");
    let r = on("p.axes.axes.u", "p.axes.axes.v");
    assert!(near(r, [90.0, 0.0, 30.0]), "{r:?}");
    // a part within a part, each seated
    let whole = format!("{TURNED}component Whole() {{\n  m := Part()\n  {}}}\np := Whole()\n{}",
                        seat("m", "std.x", "std.z", "std.origin"),
                        seat("p", "std.y", "std.z", "std.origin"));
    let m = stands(&whole, &["p.m.q"])[0];
    assert!(near(m, [0.0, 30.0, 40.0]), "{m:?}");
    // and one holding a mirrored instance beside its frame, whose body is solved unmirrored
    let half = format!("{TURNED}component Plain() {{\n  in std.front {{\n    \
                        c := fix((30mm, 40mm)) point\n  }}\n}}\n\
                        component Half() {{\n  k := Plain() mirrored(side)\n  in std.front {{\n    \
                        q := fix((30mm, 40mm)) point\n    axes := std.Turned(std.origin, q)\n  \
                        }}\n}}\np := Half()\n{first}");
    let got = stands(&half, &["p.q", "p.k.c"]);
    assert!(near(got[0], [40.0, 0.0, 30.0]) && near(got[1], [40.0, 0.0, 30.0]), "{got:?}");
}

#[test]
fn a_plane_a_seated_body_declares_and_draws_in_says_nothing_of_its_frame() {
    // a body that declares a plane of its own and draws in it (#820): seated, its instance stands
    // in a frame of its own, around the plane's `in`; the plane was declared standing in that
    // frame, and rides it, so the frame said where — no W115, seated directly or a part's part
    let leaned = "\
unit mm
use std
use std.solids
use std.place (coords, raised, seats, on_v)
component Leaned() {
  in std.front {
    lean_at := point hint((9, 4))
    lean_at coords(du: 10mm * cos(25deg), dv: 10mm * sin(25deg)) std.front
    construction lean := line(std.origin, lean_at)
  }
  in std.top {
    radial_at := point hint((0, 10))
    radial_at on_v(d: 10mm) std.top
    construction radial := line(std.top.origin, radial_at)
  }
  normal := plane(u: hint(dir: lean), v: hint(dir: radial))
  lean parallel(sense: same) normal.u
  radial parallel(sense: same) normal.v
  std.origin coincident normal.origin
  in normal {
    a := point hint((0, 5))
    a coords(du: 0mm, dv: 5mm) normal
    b := point hint((2, 5))
    b coords(du: 2mm, dv: 5mm) normal
    c := point hint((2, 7))
    c coords(du: 2mm, dv: 7mm) normal
  }
  body := solid(std.solids.Prism(face(a, b, c, -> close), from: -1mm, to: 1mm))
}
";
    for tail in [
        "at := point\nat raised(d: 5mm, along: std.z) std.origin\n\
         g := Leaned()\ng seats(turn: 30deg, up: std.z, east: std.x) at\n",
        "component Seated(c: point) {\n  at := point\n  at raised(d: 5mm, along: std.z) c\n  \
         g := Leaned()\n  g seats(turn: 30deg, up: std.z, east: std.x) at\n}\n\
         s := Seated(std.origin)\n",
    ] {
        let mut e = solved(&format!("{leaned}{tail}"));
        assert!(e.diags.iter().all(|d| d.code != Code::W115), "{tail}: {:?}", e.diags);
        assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof, 0, "{tail}");
    }
    // a plane of the world's inside the frame is no plane of the frame's: drawn in it, the
    // frame around says nothing of where, which is said
    let e = build(&format!("{leaned}\
w := plane(u: std.x, v: std.z)
std.origin coincident w.origin
in (f := frame) {{
  in w {{
    p := point hint((1, 1))
  }}
}}
f.origin coincident std.origin
"));
    assert!(e.diags.iter().any(|d| d.code == Code::W115 && d.message.contains("`w`")),
            "{:?}", e.diags);
}

/// That each of `names` starts where it solves to, and `sources`, one document in several orders,
/// all start alike and solve alike, with `dof` freedoms: where each stands.
fn stand_alike(sources: &[String], names: &[&str], dof: i64) -> Vec<[f64; 3]> {
    let found = solve_alike(sources, names, dof);
    for (src, (from, to)) in sources.iter().zip(&found) {
        for (k, n) in names.iter().enumerate() {
            assert!(near(from[k], to[k]), "{n} starts at {:?} and solves to {:?}\n{src}",
                    from[k], to[k]);
            assert!(near(from[k], found[0].0[k]), "{n} starts at {:?} and not {:?}\n{src}",
                    from[k], found[0].0[k]);
        }
    }
    found.into_iter().next().unwrap().0
}

/// That each of `names` solves alike in `sources`, one document in several orders, with `dof`
/// freedoms: where each starts and where it comes to, in each.
fn solve_alike(
    sources: &[String],
    names: &[&str],
    dof: i64,
) -> Vec<(Vec<[f64; 3]>, Vec<[f64; 3]>)> {
    let found = gcs_core::par::map(sources, |src| {
        let e = build(src);
        assert!(e.ok(), "{:?}\n{src}", e.diags);
        let from: Vec<[f64; 3]> = names.iter().map(|n| at(&e, n)).collect();
        let mut e = solving(e);
        let to: Vec<[f64; 3]> = names.iter().map(|n| at(&e, n)).collect();
        assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).dof as i64, dof, "{src}");
        (from, to)
    });
    for (src, (_, to)) in sources.iter().zip(&found) {
        for (k, n) in names.iter().enumerate() {
            assert!(near(to[k], found[0].1[k]), "{n} solves to {:?} and not {:?}\n{src}",
                    to[k], found[0].1[k]);
        }
    }
    found
}

/// `parts` of `body`'s part called `p`, `q`, `r` and `s`, and `mates`, in every order of the two
/// together where there are five or fewer, else some of them; the body's statements two ways round.
fn mated_in_orders(parts: usize, mates: &[&str]) -> Vec<String> {
    let made: Vec<String> = ["p", "q", "r", "s"][..parts].iter()
        .map(|n| format!("{n} := Part()\n")).collect();
    let said: Vec<&str> = made.iter().map(String::as_str).chain(mates.iter().copied()).collect();
    let all = orders(said.len());
    let step = all.len().div_ceil(120);
    let bodies = [body(&[0, 1, 2, 3, 4], false), body(&[4, 3, 2, 1, 0], false)];
    all.iter().step_by(step).flat_map(|order| {
        let tail: String = order.iter().map(|&k| said[k]).collect();
        bodies.iter().map(move |b| format!("{b}{tail}")).collect::<Vec<_>>()
    }).collect()
}

#[test]
fn two_parts_mated_only_to_each_other_start_alike_whatever_the_order_of_their_statements() {
    // (#1937) nothing held, the seat shared out the move between the two by the order of its rows:
    // `p`, put on nothing, stands where it is drawn, and `r` is put on it
    let said = ["p := Part()\n", "r := Part()\n",
                "r seats(turn: 0deg, up: std.x, east: std.z) p.std.origin\n"];
    let sources: Vec<String> = orders(5).iter().flat_map(|inner| {
        orders(3).into_iter().map(|outer| {
            let tail: String = outer.iter().map(|&k| said[k]).collect();
            format!("{}{tail}", body(inner, false))
        })
    }).collect();
    assert_eq!(sources.len(), 720);
    let at = stand_alike(&sources, &["p.q", "r.q"], 0);
    assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], [40.0, 0.0, 30.0]), "{at:?}");
}

#[test]
fn a_part_is_put_on_what_its_mate_puts_it_on_and_that_one_stands() {
    // `p` stands where it is drawn, whichever way the mate is written out, and wherever on it the
    // other is put: (30, 0, 40) is `p.q`, and the other's z runs along `p`'s x, its x along its z
    let on = "up: p.std.x, east: p.std.z";
    for (mates, q, dof) in [
        (vec![format!("q seats(turn: 0deg, {on}) p.std.origin\n")], [40.0, 0.0, 30.0], 0),
        (vec![format!("q seats(turn: 0deg, {on}) p.q\n")], [70.0, 0.0, 70.0], 0),
        (vec!["q.std.origin coincident p.q\n".into(),
              "q.std.z parallel(sense: same) p.std.x\n".into(),
              "q.std.x parallel(sense: same) p.std.z\n".into()], [70.0, 0.0, 70.0], 0),
        // where `p` is said to run along `q` too, `q` is put on `p` still, by its place; and `p` is
        // placed by something, so the two keep their six freedoms (#1983)
        (vec!["q.std.origin coincident p.q\n".into(),
              "p.std.x parallel(sense: same) q.std.z\n".into(),
              "q.std.x parallel(sense: same) p.std.z\n".into()], [70.0, 0.0, 70.0], 6),
    ] {
        let mates: Vec<&str> = mates.iter().map(String::as_str).collect();
        let at = stand_alike(&mated_in_orders(2, &mates), &["p.q", "q.q"], dof);
        assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], q), "{mates:?}: {at:?}");
    }
    // the sides the other way round, it is `q` that stands
    let turned = ["p seats(turn: 0deg, up: q.std.x, east: q.std.z) q.q\n"];
    let at = stand_alike(&mated_in_orders(2, &turned), &["q.q", "p.q"], 0);
    assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], [70.0, 0.0, 70.0]), "{at:?}");
}

#[test]
fn parts_mated_in_a_tree_start_alike_from_the_one_that_stands() {
    let seat = |a: &str, b: &str, turn: u32, at: &str| {
        format!("{a} seats(turn: {turn}deg, up: {b}.std.x, east: {b}.std.z) {b}.{at}\n")
    };
    let chain = [seat("q", "p", 20, "q"), seat("r", "q", 30, "q")];
    let star = [seat("q", "p", 20, "q"), seat("r", "p", 30, "std.origin")];
    // put on two that cannot both stand, `r` stands, and they come to it
    let fork = [seat("r", "p", 20, "q"), seat("r", "q", 35, "q")];
    let deep = [seat("p", "q", 20, "q"), seat("r", "q", 35, "std.origin"), seat("r", "s", 35, "q")];
    for (parts, mates, stands, dof) in [
        (3, &chain[..], "p.q", 0), (3, &star[..], "p.q", 0), (3, &fork[..], "r.q", 6),
        (4, &deep[..], "r.q", 6),
    ] {
        let mates: Vec<&str> = mates.iter().map(String::as_str).collect();
        let at = stand_alike(&mated_in_orders(parts, &mates), &[stands, "p.q", "q.q", "r.q"], dof);
        assert!(near(at[0], [30.0, 0.0, 40.0]), "{mates:?}: {at:?}");
    }
}

/// What `e` warns of a ring of mates with none held: the words, and the source each is said at.
fn rings_said(e: &Elaborated, src: &str) -> Vec<(String, String)> {
    e.diags.iter().filter(|d| d.code == Code::W126)
        .map(|d| (d.message.clone(), src[d.span.lo as usize..d.span.hi as usize].to_string()))
        .collect()
}

/// `a` put on `b` by its place.
fn put_on(a: &str, b: &str) -> String {
    format!("{a}.std.origin coincident {b}.std.origin\n")
}

/// What is said of rings in each of `parts` parts so mated, in some forty orders.
fn rings_in_orders(parts: usize, mates: &str) -> Vec<(String, Vec<(String, String)>)> {
    let mates: Vec<&str> = mates.split_inclusive('\n').collect();
    let all = mated_in_orders(parts, &mates);
    let some: Vec<String> = all.iter().step_by(all.len().div_ceil(40) | 1).cloned().collect();
    gcs_core::par::map(&some, |src| {
        let e = build(src);
        assert!(e.ok(), "{:?}\n{src}", e.diags);
        (src.clone(), rings_said(&e, src))
    })
}

#[test]
fn parts_mated_round_a_ring_with_none_held_are_said_once_whatever_the_order() {
    // (#1937) each put on the next by its place, none says it stands still: a warning, and solved
    // all the same.  A part seated on one of them is none of the ring
    let ring = [put_on("p", "q"), put_on("q", "r"), put_on("r", "p")];
    let tail = put_on("s", "p");
    let words = "`p`, `q` and `r` are held only by one another, so nothing says which of them \
                 stands still: hold one of them, as by seating it on `std.origin`";
    for (parts, mates) in [(3, ring.concat()), (4, ring.concat() + &tail)] {
        for (src, said) in rings_in_orders(parts, &mates) {
            assert_eq!(said, [(words.to_string(), "p := Part()".to_string())], "{src}");
        }
    }
    // and a pair, each put on the other by its place
    for (src, said) in rings_in_orders(2, &(put_on("p", "q") + &put_on("q", "p"))) {
        assert!(said.len() == 1 && said[0].0.starts_with("`p` and `q` are held only"), "{said:?}\n{src}");
        assert_eq!(said[0].1, "p := Part()", "{src}");
    }
}

#[test]
fn a_ring_of_mates_is_said_of_each_instance_and_where_the_document_holds_it() {
    let ring = [put_on("p", "q"), put_on("q", "r"), put_on("r", "p")].concat();
    let sub = format!("component Sub() {{\np := Part()\nq := Part()\nr := Part()\n{ring}}}\n");
    let head = body(&[0, 1, 2, 3, 4], false);
    // two instances, two rings
    let src = format!("{head}{sub}s := Sub()\nt := Sub()\n");
    let said = rings_said(&build(&src), &src);
    assert_eq!(said.len(), 2, "{said:?}");
    for ((words, at), of) in said.iter().zip(["s", "t"]) {
        assert!(words.starts_with(&format!("`{of}.p`, `{of}.q` and `{of}.r` are held only")), "{words}");
        assert_eq!(at, "p := Part()");
    }
    // and one a module's component makes, at the document's own statement
    let src = "use std\nuse inner\nw := inner.Sub()\n";
    let inner = format!("{head}{sub}");
    let (prog, missing) =
        crate::common::linked::linked_with(src, &|m| (m == "inner").then(|| inner.clone()));
    assert!(missing.is_empty(), "{missing:?}");
    let said = rings_said(&elaborate(&prog), src);
    assert!(said.len() == 1 && said[0].0.starts_with("inner:")
            && said[0].0.contains("`w.p`, `w.q` and `w.r` are held only"), "{said:?}");
    assert_eq!(said[0].1, "w := inner.Sub()");
}

#[test]
fn mates_that_say_which_part_stands_are_no_ring() {
    let ring = [put_on("p", "q"), put_on("q", "r"), put_on("r", "p")].concat();
    let pair = [put_on("p", "q"), put_on("q", "p")].concat();
    for (parts, mates) in [(3, &ring), (2, &pair)] {
        assert!(rings_in_orders(parts, mates).iter().all(|(_, said)| said.len() == 1), "{mates}");
    }
    for (parts, mates) in [
        // one of the ring held: whole, by which way it runs, or through a part seated on it
        (3, format!("{ring}p seats(turn: 0deg, up: std.z, east: std.x) std.origin\n")),
        (3, format!("{ring}q.std.z parallel(sense: same) std.x\n")),
        (3, format!("{ring}q.std.origin coincident std.origin\n")),
        (4, format!("{ring}{}s seats(turn: 0deg, up: std.z, east: std.x) std.origin\n",
                    put_on("s", "p"))),
        // put on a part that is put on nothing
        (4, format!("{ring}{}", put_on("p", "s"))),
        (3, format!("{pair}{}", put_on("p", "r"))),
        // a pair, a chain, a star, a part on two, and two each put on the other once by its place
        (2, put_on("q", "p")),
        (3, [put_on("q", "p"), put_on("r", "q")].concat()),
        (3, [put_on("q", "p"), put_on("r", "p")].concat()),
        (3, [put_on("r", "p"), put_on("r", "q")].concat()),
        (2, "q.std.origin coincident p.q\np.std.x parallel(sense: same) q.std.z\n\
             q.std.x parallel(sense: same) p.std.z\n".into()),
    ] {
        for (src, said) in rings_in_orders(parts, &mates) {
            assert_eq!(said, [], "{src}");
        }
    }
}

#[test]
fn a_part_said_to_run_one_way_alone_is_turned_the_least_it_takes() {
    // (#1937) a normal or an axis placed before the rest of its frame had them put back where they
    // were seeded, the part starting unmated; and turned a quarter onto one of them, which way that
    // one left it was the rounding's.  The part is carried round whole
    for (said, q) in [
        ("p.std.z parallel(sense: same) std.x\n", [40.0, 0.0, -30.0]),
        ("p.std.y parallel(sense: same) std.x\n", [0.0, -30.0, 40.0]),
        ("p.std.x parallel(sense: same) std.y\n", [0.0, 30.0, 40.0]),
    ] {
        let at = stand_alike(&mated_in_orders(1, &[said]), &["p.q"], 4);
        assert!(near(at[0], q), "{said}: {at:?}");
        let held = ["p.std.origin coincident std.origin\n", said];
        let at = stand_alike(&mated_in_orders(1, &held), &["p.q"], 1);
        assert!(near(at[0], q), "{said}: {at:?}");
        // and one part against another, neither held
        let mate = said.replace(" std.", " r.std.").replace("p.", "q.").replace("r.", "p.");
        let pair = ["q.std.origin coincident p.std.origin\n", &mate];
        let at = stand_alike(&mated_in_orders(2, &pair), &["p.q", "q.q"], 1);
        assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], q), "{mate}: {at:?}");
    }
}

/// `mated_in_orders`, its documents reading the words a point is placed from a part by.
fn stationed(parts: usize, mates: &[&str]) -> Vec<String> {
    mated_in_orders(parts, mates).into_iter().map(|src| {
        src.replace("(seats)", "(seats, raised, offset, coords, above, right_of, on_v)")
    }).collect()
}

/// `q` put on the point `st`, its z along `p`'s x and its x along `p`'s z.
const ON_ST: &str = "q seats(turn: 0deg, up: p.std.x, east: p.std.z) st\n";

#[test]
fn a_part_mated_through_a_point_placed_from_another_starts_alike_whatever_the_order() {
    // (#1955) `p` is put on nothing and stands where it is drawn, its z the world's z; the point is
    // put on it, and `q` on the point, by what each statement says and whatever word says it
    for (point, said, st) in [
        ("st := point\n", "st raised(d: 25mm, along: p.std.z) p.std.origin\n", [0.0, 0.0, 25.0]),
        ("st := point hint((1, 2, 3))\n", "st raised(d: 25mm, along: p.std.z) p.std.origin\n",
         [0.0, 0.0, 25.0]),
        // off its origin, and along a direction of the world's
        ("st := point\n", "st raised(d: 25mm, along: std.x) p.q\n", [55.0, 0.0, 40.0]),
        ("st := point\n", "st coincident p.q\n", [30.0, 0.0, 40.0]),
    ] {
        let at = stand_alike(&stationed(2, &[point, said, ON_ST]), &["p.q", "st", "q.q"], 0);
        let q = [st[0] + 40.0, st[1], st[2] + 30.0];
        assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], st) && near(at[2], q),
                "{point}{said}: {at:?}");
    }
    // drawn in the part, seeded and not: the part stands (#1983), so it is a point of a plane that
    // stands and starts where it is seeded, `q` put on it there
    for (point, said, st) in [
        ("in p.std.front {\n  st := point\n}\n",
         "in p.std.front {\n  st offset(dx: 20mm, dy: 5mm) p.q\n}\n", [50.0, 0.0, 45.0]),
        ("in p.std.front {\n  st := point hint((3, 4))\n}\n",
         "in p.std.front {\n  st offset(dx: 20mm, dy: 5mm) p.q\n}\n", [50.0, 0.0, 45.0]),
        ("in p.std.front {\n  st := point hint((3, 4))\n}\n",
         "in p.std.front {\n  st above(d: 20mm) p.q\n}\n", [30.0, 0.0, 60.0]),
        ("in p.std.front {\n  st := point hint((3, 4))\n}\n",
         "in p.std.front {\n  st right_of(d: 20mm) p.q\n}\n", [50.0, 0.0, 40.0]),
        ("in p.std.front {\n  st := point hint((3, 4))\n}\n",
         "st coords(du: 20mm, dv: 5mm) p.std.front\n", [20.0, 0.0, 5.0]),
        ("in p.std.front {\n  st := point hint((3, 4))\n}\n", "st on_v(d: 20mm) p.std.front\n",
         [0.0, 0.0, 20.0]),
    ] {
        let sources = stationed(2, &[point, said, ON_ST]);
        let found = solve_alike(&sources, &["p.q", "st", "q.q"], 0);
        let (at, q) = (&found[0].1, [st[0] + 40.0, st[1], st[2] + 30.0]);
        assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], st) && near(at[2], q),
                "{point}{said}: {at:?}");
        for (src, (from, _)) in sources.iter().zip(&found) {
            let q = [from[1][0] + 40.0, from[1][1], from[1][2] + 30.0];
            assert!(near(from[0], [30.0, 0.0, 40.0]) && near(from[2], q), "{from:?}\n{src}");
        }
    }
}

#[test]
fn a_point_placed_by_plain_relations_is_put_on_the_part_they_read() {
    // (#1955) by its steps along the part's axes, each a statement, and by the line to it
    let steps = ["st := point hint((1, 2, 30))\n",
                 "p.std.origin distance(25mm, along: p.std.x) st\n\
                  p.std.origin distance(15mm, along: p.std.y) st\n\
                  p.std.origin distance(5mm, along: p.std.z) st\n", ON_ST];
    let line = ["st := point hint((1, 2, 30))\nl := line(p.std.origin, st)\n",
                "l parallel(sense: same) p.std.z\np.std.origin distance(25mm) st\n", ON_ST];
    // (the second says where `p` is from `st` too, so they keep their six freedoms, #1983)
    for (mates, st, dof) in [(steps, [25.0, 15.0, 5.0], 0), (line, [0.0, 0.0, 25.0], 6)] {
        let at = stand_alike(&stationed(2, &mates), &["p.q", "st"], dof);
        assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], st), "{mates:?}: {at:?}");
    }
}

#[test]
fn parts_mated_through_a_chain_of_points_start_alike_from_the_first() {
    // (#1955) a point placed from a point placed from `p`; and a part on a point placed from a part
    // on a point placed from it
    let two = ["st := point\ntt := point hint((4, 5, 6))\n",
               "st raised(d: 25mm, along: p.std.z) p.std.origin\n",
               "tt raised(d: 10mm, along: p.std.x) st\n",
               "q seats(turn: 0deg, up: p.std.x, east: p.std.z) tt\n"];
    let at = stand_alike(&stationed(2, &two), &["p.q", "st", "tt", "q.q"], 0);
    assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], [0.0, 0.0, 25.0])
            && near(at[2], [10.0, 0.0, 25.0]) && near(at[3], [50.0, 0.0, 55.0]), "{at:?}");
    let parts = ["st := point\ntt := point\n",
                 "st raised(d: 25mm, along: p.std.z) p.std.origin\n", ON_ST,
                 "tt raised(d: 10mm, along: q.std.x) q.q\n\
                  r seats(turn: 0deg, up: q.std.x, east: q.std.z) tt\n"];
    let at = stand_alike(&stationed(3, &parts), &["p.q", "q.q", "tt"], 0);
    assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], [40.0, 0.0, 55.0])
            && near(at[2], [40.0, 0.0, 65.0]), "{at:?}");
}

#[test]
fn parts_put_on_a_point_placed_from_neither_come_to_it_where_it_is_seeded() {
    // (#1955) a point put on nothing stands where the document seeds it, and the parts come; where
    // it seeds none, it is the parts that say where it is, and `p`, put on no other, stands
    let on = ["p.std.origin coincident st\n",
              "q.std.origin coincident st\nq.std.z parallel(sense: same) p.std.x\n\
               q.std.x parallel(sense: same) p.std.z\n"];
    for (point, at) in [("st := point hint((1, 2, 3))\n", [1.0, 2.0, 3.0]),
                        ("st := point\n", [0.0, 0.0, 0.0])] {
        let found = stand_alike(&stationed(2, &[point, on[0], on[1]]), &["st", "p.q", "q.q"], 6);
        let off = |by: [f64; 3]| [at[0] + by[0], at[1] + by[1], at[2] + by[2]];
        assert!(near(found[0], at) && near(found[1], off([30.0, 0.0, 40.0]))
                && near(found[2], off([40.0, 0.0, 30.0])), "{point}: {found:?}");
    }
}

#[test]
fn a_part_on_a_point_placed_from_a_held_part_starts_on_it() {
    // (#1955) the held part starts where its seat puts it; `q` is put on the point, its turn about
    // its z left free; and where the part's own turn is left free, it stands by what is said of it
    let st = ["st := point\n", "st raised(d: 25mm, along: p.std.z) p.std.origin\n",
              "q.std.origin coincident st\nq.std.z parallel(sense: same) p.std.x\n"];
    let held = "p seats(turn: 0deg, up: std.x, east: std.z) std.origin\n";
    let at = stand_alike(&stationed(2, &[held, st[0], st[1], st[2]]), &["p.q", "st"], 1);
    assert!(near(at[0], [40.0, 0.0, 30.0]) && near(at[1], [25.0, 0.0, 0.0]), "{at:?}");
    let free = "p.std.origin coincident std.origin\np.std.x parallel(sense: same) std.y\n";
    let at = stand_alike(&stationed(2, &[free, st[0], st[1], st[2]]), &["p.q", "st", "q.q"], 2);
    assert!(near(at[0], [0.0, 30.0, 40.0]) && near(at[1], [0.0, 0.0, 25.0]), "{at:?}");
}

#[test]
fn what_is_drawn_in_a_part_does_not_keep_its_mates_from_placing_it() {
    // (#1955) a bore whose radius the solve finds says nothing of where its part stands: the mates
    // were given up for it, and the parts shared out the move by the order of their rows
    let bored = |src: &String| src.replace("    g := line(std.origin, q)\n",
        "    g := line(std.origin, q)\n    bore := circle(center: std.origin)\n    \
         radius(5mm) bore\n");
    let straight = ["q seats(turn: 0deg, up: p.std.x, east: p.std.z) p.std.origin\n"];
    let through = ["st := point\n", "st raised(d: 25mm, along: p.std.z) p.std.origin\n", ON_ST];
    for (mates, q) in [(&straight[..], [40.0, 0.0, 30.0]), (&through[..], [40.0, 0.0, 55.0])] {
        let sources: Vec<String> = stationed(2, mates).iter().map(bored).collect();
        let at = stand_alike(&sources, &["p.q", "q.q"], 0);
        assert!(near(at[0], [30.0, 0.0, 40.0]) && near(at[1], q), "{mates:?}: {at:?}");
    }
}

#[test]
fn a_ring_of_mates_through_points_placed_from_the_parts_is_said() {
    // (#1955) each put on a point placed from the other: neither says it stands, as where each is
    // put on the other itself, and the parts are named and not the points
    let st = "st := point\nst raised(d: 25mm, along: p.std.z) p.std.origin\n\
              q.std.origin coincident st\n";
    let ring = format!("{st}tt := point\ntt raised(d: 25mm, along: q.std.z) q.std.origin\n\
                        p.std.origin coincident tt\n");
    let held = format!("{ring}p.std.z parallel(sense: same) std.x\n");
    let fixed = ring.replace("st := point\n", "st := point\nfix((1mm, 2mm, 3mm)) st\n");
    for (mates, rings) in [(ring.as_str(), 1), (st, 0), (held.as_str(), 0), (fixed.as_str(), 0)] {
        let mates: Vec<&str> = mates.split_inclusive('\n').collect();
        let all = stationed(2, &mates);
        let said = gcs_core::par::map(&all.iter().step_by(13).collect::<Vec<_>>(), |src| {
            let e = build(src);
            assert!(e.ok(), "{:?}\n{src}", e.diags);
            rings_said(&e, src)
        });
        for said in said {
            assert!(said.len() == rings && said.iter().all(|(words, at)| {
                words.starts_with("`p` and `q` are held only") && at == "p := Part()"
            }), "{mates:?}: {said:?}");
        }
    }
}

/// `head` and then `said`, which are a document's declarations and its mates, in every order.
fn in_every_order(head: &str, said: &[&str]) -> Vec<String> {
    orders(said.len()).into_iter()
        .map(|o| format!("{head}{}", o.iter().map(|&k| said[k]).collect::<String>())).collect()
}

/// What W126 says of the turns of `src`'s parts.
fn turned_said(src: &str) -> Vec<String> {
    build(src).diags.iter().filter(|d| d.code == Code::W126).map(|d| d.message.clone()).collect()
}

/// That every one of `sources` says that `part` may be turned more than one way, and no more.
fn said_of(sources: &[String], part: &str) {
    for (src, said) in sources.iter().zip(gcs_core::par::map(sources, |src| turned_said(src))) {
        assert!(matches!(&said[..], [m] if m.starts_with(&format!("`{part}` may be turned"))),
                "{said:?}\n{src}");
    }
}

/// A line from the origin toward (3, 0, 4), drawn in the front.
const LEANING: &str = "in std.front {\n  b := fix((3mm, 4mm)) point\n  \
                       t := line(std.origin, b)\n}\n";

#[test]
fn a_part_square_to_what_it_runs_along_is_turned_one_way_whatever_the_order() {
    // (#1976) a z that leans with an x square to an axis: carried along the line its x stands in
    // the plane of both, as far from square one way as the other, and rounding took a side: four
    // starts in these 24, 53 mm apart
    let part = body(&[0, 1, 2, 3, 4], false);
    let leans = |z: &str, x: &str| in_every_order(&part, &["p := Part()\n", z, x, LEANING]);
    for (z, x) in [
        ("p.std.z parallel(sense: same) t\n", "p.std.x perpendicular std.z\n"),
        ("p.std.z parallel(sense: same) t\n", "p.std.x perpendicular std.x\n"),
    ] {
        let sources = leans(z, x);
        let at = stand_alike(&sources, &["p.q"], 3)[0];
        assert!(near(at, [24.0, 30.0, 32.0]), "{at:?}");
        said_of(&sources, "p");
    }
    // one such direction alone, toward the first axis of space the other runs least along
    for (x, to) in [("p.std.x perpendicular std.x\n", [0.0, 30.0, 40.0]),
                    ("p.std.z perpendicular std.z\n", [40.0, 0.0, -30.0])] {
        let sources = in_every_order(&part, &["p := Part()\n", x]);
        let at = stand_alike(&sources, &["p.q"], 5)[0];
        assert!(near(at, to), "{at:?}");
        said_of(&sources, "p");
    }
    // one said to run along another with no sense runs the same way as it, as an axis no part's does,
    // which the document says: it runs that one's way
    for (x, to) in [("p.std.z parallel std.y\n", [30.0, 40.0, 0.0]),
                    ("p.std.z parallel std.x\n", [40.0, 0.0, -30.0])] {
        let sources = in_every_order(&part, &["p := Part()\n", x]);
        let at = stand_alike(&sources, &["p.q"], 4)[0];
        assert!(near(at, to), "{at:?}");
        for src in &sources {
            assert_eq!(turned_said(src), Vec::<String>::new(), "{src}");
        }
    }
    // and by no name: another for the part, before and after the line's in the alphabet
    for n in ["a", "zz"] {
        let named = |s: &str| s.replace("p.", &format!("{n}.")).replace("p :=", &format!("{n} :="));
        let said = ["p := Part()\n", "p.std.z parallel(sense: same) t\n",
                    "p.std.x perpendicular std.z\n"].map(named);
        let sources = in_every_order(&part, &[&said[0], &said[1], &said[2], LEANING]);
        let at = stand_alike(&sources, &[&format!("{n}.q")], 3)[0];
        assert!(near(at, [24.0, 30.0, 32.0]), "{n}: {at:?}");
    }
}

#[test]
fn a_part_turned_one_of_two_ways_as_near_is_said_unless_the_document_says_which() {
    let part = body(&[0, 1, 2, 3, 4], false);
    let square = ["p := Part()\n", "p.std.x perpendicular std.x\n"];
    // another direction that both ways meet alike says nothing of which
    let more = |s: &'static str| in_every_order(&part, &[square[0], square[1], s]);
    let sources = more("p.std.z perpendicular std.z\n");
    stand_alike(&sources, &["p.q"], 4);
    said_of(&sources, "p");
    // and one that they do not says which
    for (says, to) in [("p.std.y parallel(sense: same) std.x\n", [0.0, 30.0, -40.0]),
                       ("p.std.y parallel(sense: opposite) std.x\n", [0.0, 30.0, 40.0]),
                       ("p.std.x parallel(sense: same) std.y\n", [0.0, 30.0, 40.0])] {
        let sources = more(says);
        let at = stand_alike(&sources, &["p.q"], 4)[0];
        assert!(near(at, to), "{says}{at:?}");
        for src in &sources {
            assert_eq!(turned_said(src), Vec::<String>::new(), "{src}");
        }
    }
}

#[test]
fn a_part_drawn_to_a_distance_from_a_point_starts_alike_whatever_the_order() {
    // (#1976) how the part shares its way out between turning and moving went by how much had been
    // drawn when its axes were made: two starts in these six, 0.0575 mm apart
    let sources = in_every_order(&body(&[0, 1, 2, 3, 4], false), &[
        "p := Part()\n", "a := fix((24mm, 0mm, 32mm)) point\n",
        "p.std.origin distance(25mm) a\n"]);
    stand_alike(&sources, &["p.q"], 5);
    for src in &sources {
        assert_eq!(turned_said(src), Vec::<String>::new(), "{src}");
    }
}

#[test]
fn a_point_placed_from_two_parts_starts_alike_whatever_the_order() {
    let part = body(&[0, 1, 2, 3, 4], false).replace("(seats)", "(seats, raised)");
    let raised = ["st raised(d: 25mm, along: p.std.z) p.q\n",
                  "st raised(d: 10mm, along: q.std.x) q.q\n"];
    // (#1976) in these 120 orders two or three starts, up to 2.9 mm apart; the last is of parts
    // too far apart for the point, which started 33 mm from any answer and had three, 14.7 mm apart,
    // and of which `p`, put on nothing where `q` is put on it, stands (#1983)
    for (st, by, dof) in [
        ("st := point\n", raised, 9),
        ("st := point hint((1, 2, 3))\n", raised, 9),
        ("st := point\n",
         ["st distance(25mm) p.std.origin\n", "st distance(10mm) q.q\n"], 7),
        ("st := point\n",
         ["st distance(25mm) p.q\n", "st distance(10mm) q.q\nq.std.z perpendicular p.std.z\n"],
         6),
    ] {
        let sources = in_every_order(&part,
                                     &["p := Part()\n", "q := Part()\n", st, by[0], by[1]]);
        assert_eq!(sources.len(), 120);
        stand_alike(&sources, &["p.q", "q.q", "st"], dof);
    }
}

#[test]
fn a_part_in_a_part_a_mirrored_one_and_a_rings_start_alike_whatever_the_order() {
    let part = body(&[0, 1, 2, 3, 4], false);
    let leans = ["p.std.z parallel(sense: same) t\n", "p.std.x perpendicular std.z\n"];
    // (#1976) a part in a part, each left a freedom it bends: eight answers, 73 mm apart
    let outer = format!("{part}component Outer() {{\n  k := Part()\n  \
                         k.std.z parallel(sense: same) std.x\n  k.std.x perpendicular std.z\n  \
                         k.std.origin coincident std.origin\n  in std.front {{\n    \
                         w := fix((5mm, 7mm)) point\n  }}\n}}\n");
    let sources = in_every_order(&outer, &["p := Outer()\n", leans[0], leans[1], LEANING]);
    stand_alike(&sources, &["p.w", "p.k.q"], 3);
    // a part that holds a mirrored instance, which goes round with it
    let half = format!("{part}component Plain() {{\n  in std.front {{\n    \
                        c := fix((30mm, 40mm)) point\n  }}\n}}\ncomponent Half() {{\n  \
                        k := Plain() mirrored(side)\n  in std.front {{\n    \
                        q := fix((30mm, 40mm)) point\n  }}\n}}\n");
    let sources = in_every_order(&half, &["p := Half()\n", leans[0], leans[1], LEANING]);
    let at = stand_alike(&sources, &["p.q", "p.k.c"], 3);
    assert!(near(at[0], [24.0, 30.0, 32.0]) && near(at[1], at[0]), "{at:?}");
    said_of(&sources, "p");
    // one that draws a ring, which goes round with it and says nothing of which way,
    // and a point raised from one a `ring` makes in one part and from another part
    let ringed = format!("{}component Ringed() {{\n  in std.front {{\n    \
                          q := fix((30mm, 40mm)) point\n    ring 3 about std.origin {{\n      \
                          tip := point hint((10, 1))\n      std.origin distance(10mm) tip\n    \
                          }}\n    std.origin horizontal tip[0]\n  }}\n}}\n",
                         part.replace("(seats)", "(seats, raised, horizontal)"));
    let sources = in_every_order(&ringed, &["p := Ringed()\n", leans[0], leans[1], LEANING]);
    let at = stand_alike(&sources, &["p.q"], 3)[0];
    assert!(near(at, [24.0, 30.0, 32.0]), "{at:?}");
    said_of(&sources, "p");
    let sources = in_every_order(&ringed, &[
        "p := Ringed()\n", "q := Part()\n", "st := point\n",
        "st raised(d: 25mm, along: p.std.z) p.tip[0]\n",
        "st raised(d: 10mm, along: q.std.x) q.q\n"]);
    stand_alike(&sources, &["p.q", "q.q", "st"], 9);
}
