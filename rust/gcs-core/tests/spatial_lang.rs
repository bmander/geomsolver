//! Planes over axes, in the language (§6.7; `docs/planes-plan.md`): a plane whose axis or place
//! is solved for, its seeds, its refusals, and `project` between a stated and a solved plane;
//! the words across planes and in space; the library's spheres; and the hypoid's pitch cones
//! laid out by construction.
use gcs_core::constraints::{Arg, CKind, Constraint, OrdinateForm};
use gcs_core::diagnose::{diagnose, view_freedoms, DiagnoseOptions};
use gcs_core::edit;
use gcs_core::io;
use gcs_core::model::Sketch;
use gcs_core::program::{solid_diagnostics, Elaborated};
use gcs_core::solve::{solve, SolveOpts};
use gcs_core::space::{cross, dot, norm, sub};
use gcs_core::syntax::write_stmt_to;

use crate::common::{ends, ent, off_line, read, refused, unit};

/// The gear and pinion axes of a hypoid layout: the gear's drawn on the front plane, up the page;
/// the pinion's level in a plane through the origin over the page's `y` and an axis `t` the
/// document solves for, square to `y`.
const AXES: &str = "\
unit mm
use std
use std.place (horizontal)
in std.front {
  gax := line
  fix((0, 0)) gax.p1
  fix((0, 50)) gax.p2
}
t := axis hint(dir: (0.87, 0, 0.5))
t perpendicular std.y
side := plane(u: t, v: std.y)
side.origin coincident std.front
in side {
  pax := line(hint((0, 10)), hint((60, 12)))
  pax.p1 level(u) side
  pax.p2 distance(60, along: u) side
  pax.p1 horizontal pax.p2
}
";

/// The axis `t` of a drawing over `AXES`, as a direction.
fn axis_t(e: &Elaborated, sk: &Sketch) -> [f64; 3] {
    let r = ent(e, "t").i();
    sk.axes[r].d.map(|k| sk.params[k as usize].value)
}

#[test]
fn the_shaft_angle_and_the_offset_solve_the_axis() {
    let e = read(AXES);
    assert!(e.diags.is_empty(), "{:?}", e.diags.iter().map(|d| &d.message).collect::<Vec<_>>());
    let mut sk = e.sketch.clone();
    let mut d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.dof, 2, "the axis's turn about y and the pinion axis's height");
    let (gax, pax) = (ent(&e, "gax"), ent(&e, "pax"));
    let offset = 17.5;
    let angle = Constraint::in_space(&sk, CKind::Angle3, &[gax, pax], Some(90f64.to_radians()))
        .unwrap();
    sk.add(angle);
    let skew = Constraint::in_space(&sk, CKind::LineLine3, &[gax, pax], Some(offset)).unwrap();
    sk.add(skew);
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "{}", gcs_core::diagnose::summary(&d));
    assert!(d.over.is_empty() && d.conflicts.as_deref().unwrap_or(&[]).is_empty());
    // an independent reading: the two axes' ends in space
    let ((a, b), (c, dd)) = (ends(&sk, gax), ends(&sk, pax));
    let (e1, e2) = (sub(b, a), sub(dd, c));
    let cosang = dot(e1, e2) / (norm(e1) * norm(e2));
    assert!(cosang.abs() < 1e-9, "the shaft angle is 90°: cos = {cosang}");
    let m = cross(e1, e2);
    let gap = dot(m, sub(c, a)).abs() / norm(m);
    assert!((gap - offset).abs() < 1e-9, "the offset is {offset}: {gap}");
    // and the axis came round level, from a seed 30° up
    let t = axis_t(&e, &sk);
    assert!(t[2].abs() < 1e-9 && (t[0] - 1.0).abs() < 1e-9, "t = {t:?}");
}

/// The gate fixture's statements in space, stated through the Rust API rather than in words.
fn gate() -> (Elaborated, Sketch) {
    let e = read(AXES);
    let mut sk = e.sketch.clone();
    let (gax, pax) = (ent(&e, "gax"), ent(&e, "pax"));
    let angle = Constraint::in_space(&sk, CKind::Angle3, &[gax, pax], Some(90f64.to_radians()));
    sk.add(angle.unwrap());
    sk.add(Constraint::in_space(&sk, CKind::LineLine3, &[gax, pax], Some(17.5)).unwrap());
    (e, sk)
}

#[test]
fn the_gate_round_trips_through_json() {
    let (_, mut sk) = gate();
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let text = io::dumps(&sk, None);
    let mut back = io::loads(&text).expect("loads");
    // the same unknowns and the same statements, the intrinsic rows minted again
    assert_eq!(back.params.len(), sk.params.len());
    assert_eq!(back.constraints.len(), sk.constraints.len());
    assert_eq!(back.axes.len(), sk.axes.len());
    // already solved: nothing moves, and the diagnosis reads the same
    let before: Vec<f64> = back.params.iter().map(|p| p.value).collect();
    assert!(solve(&mut back, SolveOpts::default()).success);
    for (a, p) in before.iter().zip(&back.params) {
        assert!((a - p.value).abs() < 1e-9, "{} moved", p.name);
    }
    assert_eq!(diagnose(&mut back, DiagnoseOptions::default()).dof, 0);
    // and written again, byte for byte
    assert_eq!(io::dumps(&back, None), text);
}

/// Each declaration prints back as it was written, and what it prints parses to the same print.
#[test]
fn the_declarations_print_back() {
    let src = "\
use std
t := axis hint(dir: (1, 2, 0))
r := axis
side := plane(u: t, v: std.z)
top := plane(u: std.x, v: r) hint(origin: (0, 0, 12))
s := point hint((1, 2, 3))
m := point hint((5, 7)) in side
";
    let print = |text: &str| -> String {
        let (prog, errs, _) = gcs_core::library::parse_linked(text);
        assert!(errs.is_empty(), "{errs:?}\n{text}");
        prog.root().body.iter().map(|st| {
            let mut out = String::new();
            write_stmt_to(&mut out, &st.kind).unwrap();
            out
        }).collect::<Vec<_>>().join("\n")
    };
    let once = print(src);
    for decl in ["t := axis hint(dir: (1, 2, 0))", "r := axis", "side := plane(u: t, v: std.z)",
                 "top := plane(u: std.x, v: r) hint(origin: (0, 0, 12))",
                 "s := point hint((1, 2, 3))", "m := point hint((5, 7)) in side"] {
        assert!(once.contains(decl), "`{decl}` is not in\n{once}");
    }
    assert_eq!(print(&once), once);
    read(src);
}

/// A plane over a drawn line holds the line's direction — a hidden axis kept parallel to it — so
/// it follows the line when the line moves; it adds no freedom of its own beyond where it stands.
/// Its other axis is minted (`side.v`) and held square to the front.
#[test]
fn a_plane_over_a_drawn_line_follows_the_line() {
    let doc = |deg: f64| format!("\
unit mm
use std
in std.front {{
  base := line
  fix((0, 0)) base.p1
  fix((50, 0)) base.p2
  l := line(p2: hint((40, 20)))
  fix((10, 5)) l.p1
  l.p1 distance(40) l.p2
  base angle({deg}deg) l
}}
side := plane(u: l)
fix(dir == (0, 1, 0)) side.v
side.origin coincident l.p1
");
    for deg in [30.0, 55.0] {
        let e = read(&doc(deg));
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).success);
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert_eq!(d.dof, 0, "{}", gcs_core::diagnose::summary(&d));
        let side = ent(&e, "side").i();
        let b = sk.basis(side);
        let (p1, p2) = ends(&sk, ent(&e, "l"));
        let dir = sub(p2, p1);
        // the plane contains the line: its direction and its first end
        assert!(dot(b.normal(), dir).abs() < 1e-9 * norm(dir), "{b:?}");
        assert!(dot(b.normal(), sub(p1, b.o)).abs() < 1e-9);
        // square to the front, and the line at the stated bearing in space
        assert!(b.normal()[1].abs() < 1e-12);
        let bearing = dir[2].atan2(dir[0]).to_degrees();
        assert!((bearing - deg).abs() < 1e-7, "{bearing}");
        assert!(view_freedoms(&sk, &d).is_empty());
    }
}

/// `P coincident m` stands the plane through `m` and follows it; its origin still slides in it,
/// two freedoms the ledger names.
#[test]
fn a_plane_through_a_point_follows_it() {
    let doc = |h: f64| format!("\
unit mm
use std
in std.front {{
  m := point hint((12, 3))
  std.origin distance(12, along: u) m
  std.origin distance({h}, along: v) m
}}
top := plane hint(origin: (0, 0, 30))
fix(dir == (1, 0, 0)) top.u
fix(dir == (0, 1, 0)) top.v
top coincident m
");
    for h in [8.0, -3.5] {
        let e = read(&doc(h));
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).success);
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert_eq!(d.dof, 2, "{}", gcs_core::diagnose::summary(&d));
        assert_eq!(view_freedoms(&sk, &d), vec!["top.origin".to_string()]);
        let b = sk.basis(ent(&e, "top").i());
        // the top plane's normal is +z, and the front plane's z is its drawn y
        assert!((b.normal()[2] - 1.0).abs() < 1e-12);
        assert!((b.along_normal() - h).abs() < 1e-9, "{} against {h}", b.along_normal());
    }
}

/// `P perpendicular l` of a line drawn in a view turns the plane square to the line in space,
/// whichever way round it is written; through the line's end, the plane is the section there.
#[test]
fn a_plane_square_to_a_drawn_line_turns_with_it() {
    let doc = |held: &str, plane_first: bool| format!("\
use std
p0 := point hint((42.55, -0.36)) in std.front
c0 := circle(center: p0) hint(r: 17.3) in std.front
p1 := point hint((42.55, 16.95)) in std.front
p1 coincident c0
{held}
v0 := plane(u: hint(dir: (1, -0.1, -0.1)), v: hint(dir: (-0.1, -1, -0.1))) hint(origin: (5, -5, 21))
l1 := line(p0, p1) in std.front
p1 coincident v0
{}
", if plane_first { "v0 perpendicular l1" } else { "l1 perpendicular v0" });
    for (held, plane_first) in [("p1 level(right) p0", true), ("fix((48, 15)) p1", false)] {
        let e = read(&doc(held, plane_first));
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).success, "{held}");
        let b = sk.basis(ent(&e, "v0").i());
        let (p0, p1) = ends(&sk, ent(&e, "l1"));
        let dir = sub(p1, p0);
        // the plane's normal along the line, and its end on the plane
        assert!(norm(cross(b.normal(), dir)) < 1e-9 * norm(dir), "{b:?} against {dir:?}");
        assert!(dot(b.normal(), sub(p1, b.o)).abs() < 1e-9);
    }
}

/// A plane's axes are any two directions, so a word turning one of them may leave the other the
/// lean, and the report names the row that is missing (#1056): `f.v` square to `std.x` about
/// `std.x` is held in that turn and not out of it.  A plane free to turn whose axes a row holds
/// square leans nowhere, and neither does one held whole.
#[test]
fn a_plane_whose_axes_nothing_holds_square_is_said_to_lean() {
    use gcs_core::diagnose::leaning_views;
    let doc = |rows: &str| format!("\
use std
f := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 0, 1))) hint(origin: (0, 0, 0))
f.origin coincident std.origin
{rows}
");
    let turned = "f.u parallel(sense: same) std.x\nstd.y angle(90deg, about: std.x) f.v";
    for (rows, dof, leans) in [
        (turned.to_string(), 1, true),
        (format!("{turned}\nf.v perpendicular f.u"), 0, false),
        ("f.u parallel(sense: same) std.x\nf.v perpendicular f.u".to_string(), 1, false),
        ("f.v perpendicular f.u".to_string(), 3, false),
        ("f.v angle(80deg) f.u".to_string(), 3, false),
        (String::new(), 4, true),
    ] {
        let e = read(&doc(&rows));
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).success, "{rows}");
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        assert_eq!(d.dof, dof, "{rows}: {}", gcs_core::diagnose::summary(&d));
        let want: Vec<String> = leans.then(|| "f".to_string()).into_iter().collect();
        assert_eq!(leaning_views(&sk, &d), want, "{rows}");
    }
}

/// A plane over free axes starts where their seeds say, and stands where its own seed says.
#[test]
fn a_free_plane_starts_at_its_seeds() {
    let e = read("\
unit mm
a := axis hint(dir: (0, 1, 0))
b := axis hint(dir: (0, 0, 2))
q := plane(u: a, v: b) hint(origin: (5, 0, 0))
");
    let mut sk = e.sketch.clone();
    let q = ent(&e, "q").i();
    let b = sk.basis(q);
    assert_eq!((b.u, b.v, b.o), ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [5.0, 0.0, 0.0]));
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.dof, 2 + 2 + 3, "{}", gcs_core::diagnose::summary(&d));
    assert_eq!(view_freedoms(&sk, &d), vec!["q.attitude".to_string(), "q.origin".to_string()]);
    // and `--where q` reports where it stands in space
    let at = gcs_core::report::positions(&sk, &e.map);
    for k in ["q.u.x", "q.v.z", "q.n.y", "q.x"] {
        assert!(at.iter().any(|(n, _)| n == k), "no `{k}`: {at:?}");
    }
}

/// `project` between a stated plane and a solved one is the projector rule in space: the fold
/// line two planes share is where their images agree, and it turns with the solved plane.  The
/// side plane holds the page's `y` and an axis square to it at β above `x`, so the fold line is
/// that axis, at `(cos β, sin β)` on the front plane: `b` on it 50 along means
/// `cos β·30 + sin β·40 = 50`, so β = atan2(40, 30).
#[test]
fn a_projection_between_a_stated_and_a_solved_plane() {
    let e = read("\
unit mm
use std
t := axis hint(dir: (0.94, 0, 0.34))
t perpendicular std.y
side := plane(u: t, v: std.y)
side.origin coincident std.front
in std.front {
  a := point hint((30, 40))
  fix((30, 40)) a
}
in side {
  b := point hint((50, 0))
  fix((50, 0)) b
}
a project b
");
    let mut sk = e.sketch.clone();
    assert!(sk.constraints.iter().any(|c| c.kind == CKind::ProjectSolved));
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "{}", gcs_core::diagnose::summary(&d));
    let t = axis_t(&e, &sk);
    let beta = t[2].atan2(t[0]);
    assert!((beta - 40f64.atan2(30.0)).abs() < 1e-6, "beta := {}", beta.to_degrees());
    assert!(solid_diagnostics(&sk, &e.map, &e.program).is_empty());
}

/// Two solved planes a `project` relates that come out parallel are refused after the solve, and
/// two planes that come out lying on one another are a lint.
#[test]
fn planes_that_come_out_parallel_are_said() {
    let e = read("\
use std
r1 := axis hint(dir: (1, 0, 0))
r2 := axis hint(dir: (0, 0, 1))
q := plane(u: r1, v: r2)
a := point hint((3, 4)) in std.front
b := point hint((3, 4)) in q
a project b
");
    let diags = solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(diags.iter().any(|d| d.code.as_str() == "E065" && d.message.contains("parallel")),
            "{diags:?}");
    let e = read("\
use std
q := plane(u: std.x, v: std.z)
q.origin coincident std.origin
a := point hint((3, 4)) in std.front
b := point hint((7, 1)) in q
a distance(5) b
");
    let diags = solid_diagnostics(&e.sketch, &e.map, &e.program);
    assert!(diags.iter().any(|d| d.code.as_str() == "W113"), "{diags:?}");
}

/// **W113 is said where the document holds it** (#904 A13): a point drawn in the front and
/// dimensioned from one drawn in the front of a part seated on it reads the part's own
/// `std.front` — a datum `std`'s `FrameDatums` declares — which is said at the instance's line,
/// naming the datum as the document reads it, and never at a line of `std` about an anonymous
/// plane.
#[test]
fn a_part_seated_on_the_front_is_said_at_its_instance() {
    let src = "\
unit mm
use std
use std.place (seats, right_of)
component Plate() {
  in std.front {
    c := point hint((20mm, 0mm))
    c right_of(d: 20mm) std.origin
  }
}
down := axis
down parallel(sense: opposite) std.z
std.origin coincident down
plate := Plate()
plate seats(turn: 180deg, up: down, east: std.x) std.origin
in std.front { q := point hint((-20mm, 30mm)) }
q distance(30mm) plate.c
";
    let mut e = read(src);
    assert!(solve(&mut e.sketch, SolveOpts::default()).success);
    let diags = solid_diagnostics(&e.sketch, &e.map, &e.program);
    let w: Vec<_> = diags.iter().filter(|d| d.code.as_str() == "W113").collect();
    assert_eq!(w.len(), 1, "{diags:?}");
    let line = src.lines().position(|l| l.starts_with("plate := Plate()")).unwrap() as u32 + 1;
    assert_eq!(w[0].at(e.text()).0, line, "{:?}", w[0]);
    assert!(w[0].message.starts_with("`plate.std.front` lies on `std.front`"), "{:?}", w[0]);
}

/// The W113s of `mates` said of two parts, `bar` and `other`, whose fronts come out on the world's,
/// where a pin and an arm are drawn.
fn coplanar_said(mates: &str) -> Vec<String> {
    let e = read(&format!("\
unit mm
use std
use std.place (seats, right_of)
component Bar() {{
  in std.front {{
    c := radius(5mm) circle(center: std.origin)
    k := point hint((20mm, 0mm))
    k right_of(d: 20mm) std.origin
  }}
}}
in std.front {{
  o := point
  fix((0, 0)) o
  pin := point hint((0, 30))
  fix((0, 30)) pin
  arm := line(o, pin)
  q := point hint((50, 30))
}}
bar := Bar()
other := Bar()
{mates}"));
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).success, "{mates}");
    solid_diagnostics(&sk, &e.map, &e.program).iter()
        .filter(|d| d.code.as_str() == "W113").map(|d| d.message.clone()).collect()
}

/// **A relation that places an instance is no W113** (#1374): the mate's `std.origin` on a point
/// drawn in the plane the part's front comes out on has no form in the plane to write instead.
/// Told by what it reads, so the mate is quiet through `seats`, written out, onto the world's
/// origin, onto another part's origin or a point drawn in it, and with its headings read off
/// lines of two such planes.
#[test]
fn a_mate_on_a_plane_the_part_lies_on_is_quiet() {
    let other = "other seats(turn: 0deg, up: std.z, east: std.x) o\n";
    for mates in [
        "bar seats(turn: -90deg, up: arm, east: std.y) pin\n".to_string(),
        "bar.std.origin coincident pin\nbar.std.z parallel(sense: same) arm\n\
         std.y angle(-90deg, about: arm) bar.std.x\n".to_string(),
        "pin coincident bar.std.origin\nbar.std.z parallel(sense: same) arm\n\
         bar.std.x parallel(sense: same) std.x\n".to_string(),
        "bar seats(turn: 0deg, up: std.z, east: std.x) std.origin\n".to_string(),
        format!("{other}bar seats(turn: 0deg, up: std.z, east: std.x) other.std.origin\n"),
        format!("{other}bar seats(turn: 0deg, up: std.z, east: std.x) other.k\n"),
        format!("{other}other_arm := line(other.std.origin, other.k)\n\
                 bar seats(turn: 0deg, up: arm, east: other_arm) pin\n"),
    ] {
        assert_eq!(coplanar_said(&mates), Vec::<String>::new(), "{mates}");
    }
}

/// **A point carried by a turn is no W113** (#1552), a turn of nothing among them, where the plane it
/// is carried to lies on the one it came from; a point held to it with no turn is said.
#[test]
fn a_point_carried_by_no_turn_is_quiet() {
    for (held, said) in [("a coincident p at(under: g) 0deg", 0), ("a coincident p", 1)] {
        let e = read(&format!("\
unit mm
use std
in std.top {{
  o := point
  p := point
  q := point
  fix((0, 0)) o
  fix((20, 0)) p
  fix((0, 30)) q
  g := line(o, q)
}}
f := std.top at(under: g) 0deg
in f {{ a := point hint((20, 0)) }}
{held}
"));
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).success, "{held}");
        let diags = solid_diagnostics(&sk, &e.map, &e.program);
        assert_eq!(diags.iter().filter(|d| d.code.as_str() == "W113").count(), said, "{held}: {diags:?}");
    }
}

/// **And what is drawn in a seated part is still said** (#1374): a point of the world's front held
/// to one drawn in the part's, or to a circle drawn there about its `std.origin`, and two parts'
/// drawings held to one another — the plane would do for each — whatever placed the part.
#[test]
fn a_relation_to_what_a_seated_part_draws_is_still_said() {
    let seat = "bar seats(turn: 0deg, up: std.z, east: std.x) pin\n";
    for (mates, what) in [
        ("q distance(40mm) pin\nq distance(30mm) bar.k\n", "`bar.std.front` lies on `std.front`"),
        ("q coincident bar.c\n", "`bar.std.front` lies on `std.front`"),
        ("other.std.z parallel(sense: same) std.z\nother.std.x parallel(sense: same) std.x\n\
          other.k coincident bar.k\n", "`other.std.front` lies on `bar.std.front`"),
    ] {
        let mates = format!("{seat}{mates}");
        let said = coplanar_said(&mates);
        assert!(said.len() == 1 && said[0].starts_with(what), "{mates}: {said:?}");
    }
}

/// **A part's own origin, read inside the part, places nothing** (#1374): a point in a plane the
/// part declares on its front, held to its `std.origin`, is said in a seated part as it is in one
/// drawn where it stands.
#[test]
fn a_parts_origin_read_within_it_is_still_said() {
    for seat in ["", "bar seats(turn: 0deg, up: std.z, east: std.x) pin\n"] {
        let e = read(&format!("\
unit mm
use std
use std.place (seats)
component Bar() {{
  own := plane(u: hint(dir: std.x), v: hint(dir: std.z))
  own.u parallel(sense: same) std.x
  own.v parallel(sense: same) std.z
  std.origin coincident own.origin
  k := point hint((20mm, 0mm)) in own
  k distance(20mm) std.origin
  k level(v) own
}}
pin := point in std.front
fix((0, 30)) pin
bar := Bar()
{seat}"));
        let mut sk = e.sketch.clone();
        assert!(solve(&mut sk, SolveOpts::default()).success, "{seat}");
        let diags = solid_diagnostics(&sk, &e.map, &e.program);
        assert_eq!(diags.iter().filter(|d| d.code.as_str() == "W113").count(), 1, "{diags:?}");
    }
}

/// A plane is two axes and a place: what is not an axis or a line is refused at the slot, and a
/// plane's origin is its own and not written.  A point drawn in a plane takes no height.
#[test]
fn a_plane_is_refused_what_it_cannot_stand_on() {
    refused("use std\np := point hint((1, 2, 3))\nq := plane(u: std.x, v: p)\n",
            "E103", "an axis or a line", "p");
    refused("use std\nq := plane(u: std.x, v: std.y, origin: std.origin)\n",
            "E103", "origin is its own", "q := plane(u: std.x, v: std.y, origin: std.origin)");
    refused("use std\nm := point hint((1, 2, 3)) in std.front\n", "E040", "no `z`", "3");
}

/// A solve's axis goes back into the source as its seed, where the seed was written.
#[test]
fn the_solved_axis_is_written_back_to_its_seed() {
    let (e, mut sk) = gate();
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let ed = edit::commit_seeds(&e, &sk, &e.program);
    let line = ed.text.lines().find(|l| l.starts_with("t := axis hint(")).expect("the axis's seed");
    assert!(line.contains(", 0))") || line.contains(", -0))") || line.contains("e-"), "{line}");
    // and the text it wrote elaborates to the same drawing
    read(&ed.text);
}

/// A skew distance is a magnitude (#217): nothing reads a side off the geometry, so a document
/// that leaves it out, or writes 0, states the length alone and both sides of the first line are
/// roots — the drawing stays on the side it stands on, and a bound would choose — while a side
/// written ±1 is a pin, kept through a round trip.
#[test]
fn a_skew_distance_is_a_magnitude_unless_its_side_is_pinned() {
    let mut sides = Vec::new();
    // the pinion's axis drawn on one side of the gear's, and on the other
    let below = AXES.replace("hint((0, 10)), hint((60, 12))", "hint((0, -10)), hint((60, -12))");
    for doc in [AXES.to_string(), below] {
        let e = read(&doc);
        let mut sk = e.sketch.clone();
        let ls = [ent(&e, "gax"), ent(&e, "pax")];
        let c = Constraint::in_space(&sk, CKind::LineLine3, &ls, Some(5.0)).unwrap();
        assert_eq!(c.args[3].num(), 0.0, "no side read off the geometry");
        sk.add(c);
        let text = io::dumps(&sk, None);
        assert!(text.contains("5.0,0]}"), "{text}");
        for (written, pinned) in [("5.0]}", 0.0), ("5.0,-1]}", -1.0), ("5.0,1]}", 1.0)] {
            let back = io::loads(&text.replace("5.0,0]}", written)).expect("loads");
            let c = back.constraints.iter().find(|c| c.kind == CKind::LineLine3).unwrap();
            assert_eq!(c.args[3].num(), pinned, "{written}");
        }
        // solved as a magnitude, each stays on the side it was drawn on
        assert!(solve(&mut sk, SolveOpts::default()).success);
        let ((a, b), (c, d)) = (ends(&sk, ls[0]), ends(&sk, ls[1]));
        let m = cross(sub(b, a), sub(d, c));
        let s = dot(m, sub(c, a)) / norm(m);
        assert!((s.abs() - 5.0).abs() < 1e-9, "{s}");
        sides.push(s.signum());
    }
    // the two stand on opposite sides: a side read off nothing but the seed
    assert_eq!(sides[0], -sides[1]);
}

/// A plane over a deleted axis or line is defined from nothing, and goes with it.
#[test]
fn deleting_what_a_plane_stands_on_deletes_the_plane() {
    let src = "use std\nl := line(hint((0, 0)), hint((5, 5))) in std.front\n\
               r := axis\n\
               s := plane(u: l, v: std.y)\n\
               u := plane(u: r, v: std.z)\n";
    let e = read(src);
    let out = edit::remove(&e, &e.program, &e.sketch, &[ent(&e, "l")], &[]);
    assert!(!out.text.contains("s := plane(") && out.text.contains("u := plane("), "{}", out.text);
    read(&out.text);
    let out = edit::remove(&e, &e.program, &e.sketch, &[ent(&e, "r")], &[]);
    assert!(out.text.contains("s := plane(") && !out.text.contains("u := plane("), "{}", out.text);
    read(&out.text);
}

/// An axis inside a component is that instance's own: two instances turn independently.
#[test]
fn an_axis_in_a_component_is_the_instances_own() {
    let e = read("\
use std
component Wing(f: plane) {
  r := axis hint(dir: (1, 1, 0))
  r perpendicular f.v
  r angle(45deg) f.u
  w := plane(u: r, v: f.v)
  w.origin level(r) f.origin
}
one := Wing(std.front)
two := Wing(std.top)
");
    assert_eq!(e.sketch.axes.len(), 4 + 2, "the standard four and one each");
    let (a, b) = (ent(&e, "one.r").i(), ent(&e, "two.r").i());
    assert_ne!(a, b);
    for r in [a, b] {
        assert!(e.sketch.axes[r].d.iter().all(|&k| !e.sketch.params[k as usize].fixed));
    }
}

/* -- the words across planes ------------------------------------------------------------- */

/// The gate, written in words: the shaft angle and the offset are `angle` and `distance` between
/// two axes drawn in different planes, and so are relations in space.
const AXES_IN_WORDS: &str = "\
gax angle(90deg) pax
gax distance(17.5) pax
";

#[test]
fn the_gate_in_words_solves_the_axis() {
    let e = read(&format!("{AXES}{AXES_IN_WORDS}"));
    let mut sk = e.sketch.clone();
    let kinds: Vec<CKind> = sk.user_constraints().iter().map(|c| c.kind).collect();
    assert!(kinds.contains(&CKind::Angle3) && kinds.contains(&CKind::LineLine3), "{kinds:?}");
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "{}", gcs_core::diagnose::summary(&d));
    assert_eq!(d.n_equations, d.structural_rank, "{}", gcs_core::diagnose::summary(&d));
    let ((a, b), (c, dd)) = (ends(&sk, ent(&e, "gax")), ends(&sk, ent(&e, "pax")));
    let (e1, e2) = (sub(b, a), sub(dd, c));
    assert!((dot(e1, e2) / (norm(e1) * norm(e2))).abs() < 1e-9);
    let m = cross(e1, e2);
    assert!((dot(m, sub(c, a)).abs() / norm(m) - 17.5).abs() < 1e-9);
    // the same solve the Rust API's statements (`gate`) come to, point for point in space
    let (ge, mut gk) = gate();
    assert!(solve(&mut gk, SolveOpts::default()).success);
    let (gc, gd) = ends(&gk, ent(&ge, "pax"));
    for (x, y) in [(c, gc), (dd, gd)] {
        assert!(norm(sub(x, y)) < 1e-9, "{x:?} against {y:?}");
    }
    // and the statements round-trip through JSON as the kinds they settled to
    let back = io::loads(&io::dumps(&sk, None)).expect("loads");
    let kinds: Vec<CKind> = back.user_constraints().iter().map(|c| c.kind).collect();
    assert!(kinds.contains(&CKind::Angle3) && kinds.contains(&CKind::LineLine3), "{kinds:?}");
    assert_eq!(io::dumps(&back, None), io::dumps(&sk, None));
}

/// The front and side planes, square to each other, with a point, a line and a circle drawn in
/// each, and a point in space.
const TWO_VIEWS: &str = "\
unit mm
use std
use std.place (horizontal)
use std.sets
in std.front {
  a := point hint((10, 20))
  la := line(hint((0, 0)), hint((30, 10)))
}
in std.side {
  b := point hint((10, 5))
  lb := line(hint((5, 3)), hint((30, 20)))
  cb := circle(hint((20, 10))) hint(r: 8)
}
s := point hint((4, -6, 9))
r := axis hint(dir: (1, 1, 1))
q := plane(u: std.x, v: std.y) hint(origin: (0, 0, 20))
";

/// The kind one statement over `TWO_VIEWS` settles to.
fn settles(stmt: &str) -> CKind {
    settles_as(stmt).0
}

/// The same, with the form an ordinate takes (`docs/ordinate-plan.md`).
fn settles_as(stmt: &str) -> (CKind, Option<OrdinateForm>) {
    let e = read(&format!("{TWO_VIEWS}{stmt}\n"));
    let cs = e.sketch.user_constraints();
    assert_eq!(cs.len(), 1, "{stmt}: {:?}", cs.iter().map(|c| c.kind).collect::<Vec<_>>());
    (cs[0].kind, cs[0].form())
}

/// Every word that has a meaning in space means it across planes, and the same word within one
/// plane is the 2D relation it always was.
#[test]
fn each_word_across_planes_is_the_relation_in_space() {
    for (stmt, kind) in [
        ("a coincident b", CKind::Coincident3),
        ("a distance(30) b", CKind::Distance3),
        ("a distance(30) s", CKind::Distance3),
        ("s coincident a", CKind::Coincident3),
        ("a distance(5) lb", CKind::PointLine3),
        ("s distance(5) la", CKind::PointLine3),
        ("la distance(5) lb", CKind::LineLine3),
        ("la angle(60deg) lb", CKind::Angle3),
        ("la perpendicular lb", CKind::Perpendicular3),
        ("la parallel lb", CKind::Parallel3),
        ("la equal lb", CKind::EqualLength3),
        ("a coincident lb", CKind::PointOnLine3),
        ("la coincident lb", CKind::LineOnLine3),
        ("a midpoint lb", CKind::Midpoint3),
        ("a symmetry(lb) la.p1", CKind::Symmetric3),
        ("a coincident cb", CKind::PointOnCircle3),
        // a line touching a round drawn in another plane: in the round's plane, a radius off it
        ("la tangent cb", CKind::TangentLineCircle3),
        // a plane is a place in space whatever plane the point is drawn in
        ("s coincident std.side", CKind::PointOnPlane),
        ("la coincident std.side", CKind::LineOnPlane),
        // an axis and a plane
        ("s coincident r", CKind::PointOnAxis),
        ("r coincident q", CKind::AxisOnPlane),
        ("r parallel q", CKind::AxisParallelPlane),
        ("r perpendicular q", CKind::AxisPerpendicularPlane),
        // a drawn line square to a plane, written either way round
        ("la perpendicular q", CKind::LinePerpendicularPlane),
        ("q perpendicular la", CKind::LinePerpendicularPlane),
        ("r perpendicular std.z", CKind::Perpendicular3),
        ("la parallel r", CKind::Parallel3),
        ("q distance(5) std.top", CKind::PlaneDistance),
        // within one plane, the plane's words
        ("a distance(30) la.p1", CKind::Distance),
        ("b coincident lb", CKind::PointOnLine),
        ("la angle(60deg) la", CKind::Angle),
    ] {
        assert_eq!(settles(stmt), kind, "{stmt}");
    }
    // a point drawn in one plane said on another is drawn there too, a twin and no row (§6.7)
    let e = read(&format!("{TWO_VIEWS}a coincident std.side\n"));
    assert!(e.sketch.user_constraints().is_empty());
    assert_eq!(e.sketch.twins.get(&ent(&e, "a").i()).map(Vec::len), Some(1));
    // an ordinate is one kind in or out of a plane: a coordinate in its own plane, how far along
    // the axis in another, along the normal in space
    use OrdinateForm as F;
    for (stmt, form) in [
        ("a distance(5, along: n) std.side", F::FrameN),
        ("b distance(5, along: u) std.side", F::CoordU),
        ("a distance(5, along: u) std.side", F::FrameU),
        ("s distance(5, along: v) std.side", F::FrameV),
        // an axis written outright is read along itself
        ("a distance(5, along: std.y) b", F::Space),
    ] {
        assert_eq!(settles_as(stmt), (CKind::Ordinate, Some(form)), "{stmt}");
    }
}

/// A statement in space reads back as the word it was written with.
#[test]
fn a_relation_in_space_is_described_by_its_word() {
    let e = read(&format!("{TWO_VIEWS}la distance(5) lb\na distance(3, along: n) std.side\n"));
    let said: Vec<String> = e.sketch.user_constraints().iter()
        .map(|c| io::describe_with(c, e.map.word_of(c.id),
                                   &|r| e.map.name_of(r).cloned())).collect();
    assert_eq!(said, vec!["la distance(5) lb".to_string(),
                          "a distance(3, along: n) std.side".to_string()]);
}

/// A plane's origin is a point drawn in it: beside that plane's points it is a 2D relation, and
/// beside another's one in space.
#[test]
fn a_planes_origin_is_drawn_in_it() {
    assert_eq!(settles("std.side.origin distance(15) b"), CKind::Distance);
    assert_eq!(settles("std.front.origin distance(15) b"), CKind::Distance3);
    assert_eq!(
        settles_as("std.origin distance(10, along: u) a"),
        (CKind::Ordinate, Some(OrdinateForm::PageU))
    );
}

fn refused_as(stmt: &str, code: &str, needle: &str, at: &str) {
    refused(&format!("{TWO_VIEWS}{stmt}\n"), code, needle, at);
}

/// A word with no meaning in space, used across planes, is refused and says so; a selector that
/// names a page direction says nothing in space and is refused at its key.
#[test]
fn a_word_with_no_meaning_in_space_is_refused_across_planes() {
    refused_as("a horizontal b", "E062", "no meaning in space", "a horizontal b");
    refused_as("a distance(5, along: u) b", "E062", "no meaning in space", "a distance(5, along: u) b");
    refused_as("a distance(5, along: u) s", "E062", "no meaning in space", "a distance(5, along: u) s");
    // an angle stated as another is a relation of the plane's turns, and has none in space
    refused_as("la angle(la, lb) lb", "E062", "no meaning in space", "la angle(la, lb) lb");
    refused_as("la angle(60deg, sense: cw) lb", "E040", "unsigned", "sense");
    refused_as("a distance(5, side: left) lb", "E040", "magnitude", "side");
    // an unsigned angle cannot say which way two lines run alike
    refused_as("la angle(0deg) lb", "E040", "parallel", "0deg");
    // a point on its own plane
    refused_as("b coincident std.side", "E061", "every point of a view is on it", "b coincident std.side");
}

/// A sphere is the library's (`std.sets.Sphere`): a centre and a radius read by the instance's
/// name, and what stands on it is said by distances from the centre — a point of another plane on
/// it, a line touching it and two spheres touching, each read in space.
#[test]
fn a_sphere_is_said_by_distances_from_its_centre() {
    let with = |stmt: &str| format!(
        "{TWO_VIEWS}in std.side {{\n  sc := point hint((20, 10))\n}}\n\
         in std.front {{\n  sc2 := point hint((10, 40))\n}}\n\
         sp := std.sets.Sphere(sc, r: 12)\ns2 := std.sets.Sphere(sc2, r: 5)\n{stmt}\n");
    // the one statement's kind and number: an instance of the sphere states nothing itself
    let kind = |stmt: &str| {
        let e = read(&with(stmt));
        let cs = e.sketch.user_constraints();
        assert_eq!(cs.len(), 1, "{stmt}");
        (cs[0].kind, cs[0].args.iter().find(|a| matches!(a, Arg::Num(_) | Arg::Expr(_))).map(Arg::num))
    };
    assert_eq!(kind("a distance(sp.r) sp.center"), (CKind::Distance3, Some(12.0)));
    assert_eq!(kind("sp.center distance(sp.r) la"), (CKind::PointLine3, Some(12.0)));
    assert_eq!(kind("sp.center distance(sp.r + s2.r) s2.center"), (CKind::Distance3, Some(17.0)));
    // the word is gone: `sphere` is a name like any other
    refused(&format!("{TWO_VIEWS}sp := sphere(center: a)\n"), "E103", "no component named `sphere`", "sphere");
    // and solved, the radius left to the drawing: the centre held, a point of the other plane on
    // it, and a line tangent to it, which sizes it
    let free = |stmt: &str| with(stmt).replace("r: 12)", "r: hint(12))");
    let e = read(&free("fix((20, 10)) sc\na distance(sp.r) sp.center\nfix((0, 0)) la.p1\n\
                        fix((30, 10)) la.p2\nsp.center distance(sp.r) la"));
    let mut sk = e.sketch.clone();
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let c = sk.world_point(ent(&e, "sc").i());
    let rad = sk.params[sk.free_vars["sp.r"] as usize].value;
    let pa = sk.world_point(ent(&e, "a").i());
    assert!((norm(sub(pa, c)) - rad).abs() < 1e-9, "{} against {rad}", norm(sub(pa, c)));
    let (l1, l2) = ends(&sk, ent(&e, "la"));
    let dl = sub(l2, l1);
    let gap = norm(cross(sub(c, l1), dl)) / norm(dl);
    assert!((gap - rad).abs() < 1e-9, "the line touches the sphere: {gap} against {rad}");
    // on the sphere is one equation: a point of the other plane keeps one of its two freedoms
    let dof = |src: String| {
        let mut sk = read(&src).sketch;
        assert!(solve(&mut sk, SolveOpts::default()).success);
        diagnose(&mut sk, DiagnoseOptions::default()).dof
    };
    let tied = "fix((20, 10)) sc\nfix((0, 0)) la.p1\nfix((30, 10)) la.p2\n\
                sp.center distance(sp.r) la";
    assert_eq!(dof(free(tied)) - dof(free(&format!("{tied}\na distance(sp.r) sp.center"))), 1);
}

/// **A sphere's radius left unbound is an unknown of the drawing**, shared by every distance that
/// reads it: three points of another plane on one sphere about a held centre take one equation
/// each, and the radius is the fourth unknown they answer for.
#[test]
fn a_spheres_unbound_radius_is_shared() {
    let src = |n: usize| {
        let on: String = ["a", "b", "q"][..n].iter()
            .map(|p| format!("{p} distance(ball.r) ball.center\n")).collect();
        format!("unit mm\nuse std\nuse std.sets\nin std.front {{\n  c := point\n  fix((-8, 38)) c\n}}\n\
                 ball := std.sets.Sphere(c, r: hint(10mm))\n\
                 in std.side {{\n  a := point hint((5, 45))\n  b := point hint((5, 30))\n\
                 q := point hint((-5, 30))\n}}\n{on}")
    };
    let e = read(&src(3));
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let c = sk.world_point(ent(&e, "c").i());
    let r = sk.params[sk.free_vars["ball.r"] as usize].value;
    for p in ["a", "b", "q"] {
        let d = norm(sub(sk.world_point(ent(&e, p).i()), c));
        assert!((d - r).abs() < 1e-9, "{p}: {d} against the radius {r}");
    }
    let dof = |n: usize| {
        let mut sk = read(&src(n)).sketch;
        assert!(solve(&mut sk, SolveOpts::default()).success);
        diagnose(&mut sk, DiagnoseOptions::default()).dof
    };
    assert_eq!(dof(1) - dof(3), 2, "one equation for each point past the first");
}

/// A sphere's centre may stand in space: nothing of the sphere is drawn in a view.
#[test]
fn a_sphere_may_be_centred_in_space() {
    let e = read("unit mm\nuse std\nuse std.sets\nc := point hint((1, 2, 3))\nfix((1, 2, 3)) c\n\
                  ball := std.sets.Sphere(c, r: 12)\np := point hint((5, 45)) in std.side\n\
                  p distance(ball.r) ball.center\n");
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let d = norm(sub(sk.world_point(ent(&e, "p").i()), [1.0, 2.0, 3.0]));
    assert!((d - 12.0).abs() < 1e-9, "{d}");
}

/// An instance handed on as a group carries its numbers: a component reading `s.r` of the
/// sphere it was given reads the radius the call bound.
#[test]
fn an_instance_passed_as_a_group_carries_its_numbers() {
    let doc = "unit mm\nuse std\nuse std.sets\n\
component OnSphere(s: group) {\n  p := point hint((5, 45)) in std.side\n  fix(y == 45) p\n  \
p distance(s.r) s.center\n}\n\
in std.front {\n  c := point\n  fix((-8, 38)) c\n}\n\
ball := std.sets.Sphere(c, r: 12)\n\
on := OnSphere(ball)\n";
    let e = read(doc);
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let d = norm(sub(sk.world_point(ent(&e, "on.p").i()), sk.world_point(ent(&e, "c").i())));
    assert!((d - 12.0).abs() < 1e-9, "{d}");
}

/* -- the hypoid's pitch cones, and the rest of the words in space -------------------------- */

/// The hypoid by construction (the plan's P3 gate): a hypoid's pitch cones laid out through the
/// mean point in Solvent words — the pitch plane stated, the gear and pinion axial planes stood
/// square to it over the two pitch generators, the axes drawn in them from the apexes, and the
/// pitch radii, the gear's pitch angle, the shaft angle and the offset stated.
const HYPOID: &str = include_str!("fixtures/hypoid_pitch_cones.sv");

#[test]
fn the_hypoid_pitch_cones_touch_at_the_mean_point() {
    let e = read(HYPOID);
    let mut sk = e.sketch.clone();
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let d = diagnose(&mut sk, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "{}", gcs_core::diagnose::summary(&d));
    assert!(d.over.is_empty() && d.conflicts.as_deref().unwrap_or(&[]).is_empty(),
            "{}", gcs_core::diagnose::summary(&d));
    assert_eq!(d.n_equations, d.structural_rank, "{}", gcs_core::diagnose::summary(&d));
    let at = |n: &str| sk.world_point(ent(&e, n).i());
    let view = |n: &str| sk.basis(ent(&e, n).i());
    let (m, o, a) = (at("M"), at("O"), at("A"));
    let ((g1, g2), (p1, p2)) = (ends(&sk, ent(&e, "gax")), ends(&sk, ent(&e, "pax")));
    let (ag, ap) = (unit(sub(g2, g1)), unit(sub(p2, p1)));
    let (np, ng, nq) = ([0.0, -1.0, 0.0], view("G").normal(), view("Q").normal());
    let mut worst: Vec<(&str, f64)> = Vec::new();
    // each axis starts at its own apex, as drawn in the pitch plane
    worst.push(("gear axis through O", norm(sub(g1, o))));
    worst.push(("pinion axis through Ap", norm(sub(p1, a))));
    // each axial plane is square to P and holds its generator and its axis
    for (what, n, apex, axis) in [("G", ng, o, ag), ("Q", nq, a, ap)] {
        worst.push((what, dot(n, np).abs()));
        worst.push((what, dot(n, unit(sub(apex, m))).abs()));
        worst.push((what, dot(n, sub(m, view(what).o)).abs()));
        worst.push((what, dot(n, axis).abs()));
    }
    // the shaft angle and the offset, from the lifted axes alone
    worst.push(("shaft angle 90°", dot(ag, ap).abs()));
    let mm = cross(ag, ap);
    let offset = dot(mm, sub(p1, g1)).abs() / norm(mm);
    worst.push(("offset 20", (offset - 20.0).abs()));
    // M's distances from the two axes: the pitch radii
    worst.push(("gear pitch radius 96", (off_line(m, g1, ag) - 96.0).abs()));
    worst.push(("pinion pitch radius 48", (off_line(m, p1, ap) - 48.0).abs()));
    // the gear's pitch angle, between the generator from its apex and its axis
    let gamma = dot(unit(sub(m, o)), ag).acos().to_degrees();
    worst.push(("gear pitch angle 60°", (gamma - 60.0).abs()));
    // **the common pitch plane**: each cone's surface normal at M — in the plane of its axis and
    // its generator, square to the generator — is P's normal, so P touches both cones along
    // their generators at M
    for (what, apex, axis) in [("gear cone", o, ag), ("pinion cone", a, ap)] {
        let g = unit(sub(m, apex));
        worst.push((what, dot(np, g).abs()));
        worst.push((what, dot(np, unit(cross(g, axis))).abs()));
        let normal = unit(cross(g, cross(g, axis)));
        worst.push((what, norm(cross(normal, np))));
    }
    for (what, r) in &worst {
        eprintln!("{what}: {r:.3e}");
        assert!(*r < 1e-9, "{what}: {r}");
    }
    // the pinion's cone came out as the hypoid's, not the bevel's: its apex off the gear's
    // generator, and its pitch angle what the offset leaves (cos ε = tan Γ·tan γ)
    let eps = dot(unit(sub(a, m)), unit(sub(o, m))).acos();
    let gp = dot(unit(sub(m, a)), ap).acos();
    eprintln!("ε = {:.6}°, γ = {:.6}°, |MA| = {:.6}", eps.to_degrees(), gp.to_degrees(), norm(sub(a, m)));
    assert!(eps.to_degrees() > 1.0);
    assert!((eps.cos() - 60f64.to_radians().tan() * gp.tan()).abs() < 1e-9);
}

/// A sketch lifted to a program and read back: the text, and the drawing it elaborates to.
fn relift(sk: &Sketch) -> (String, Elaborated) {
    let text = gcs_core::program::to_program(sk).text().to_string();
    let again = read(&text);
    (text, again)
}

/// Every point of `a` where the same point of `b` is, in space.
fn same_points(a: &Sketch, b: &Sketch) {
    assert_eq!(a.points.len(), b.points.len());
    for i in 0..a.points.len() {
        let (x, y) = (a.world_point(i), b.world_point(i));
        assert!(norm(sub(x, y)) < 1e-7, "p{i}: {x:?} against {y:?}");
    }
}

/// **A solved plane lifts as the axes that solve it**: the axis seeded where the solve left it,
/// the plane over it, and read back it solves to the same place with the same freedoms.
#[test]
fn a_lifted_program_keeps_its_rays() {
    let e = read(&format!("{AXES}{AXES_IN_WORDS}"));
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let (text, again) = relift(&sk);
    assert!(text.contains(" := axis") && text.contains(" := plane(u: "), "{text}");
    assert!(text.contains("angle(90") && text.contains("distance(17.5)"), "{text}");
    let mut back = again.sketch.clone();
    let kinds: Vec<CKind> = back.user_constraints().iter().map(|c| c.kind).collect();
    assert!(kinds.contains(&CKind::Angle3) && kinds.contains(&CKind::LineLine3), "{kinds:?}\n{text}");
    // seeded where the solve left it: already solved, and nothing moves
    let before: Vec<[f64; 3]> = (0..back.points.len()).map(|i| back.world_point(i)).collect();
    assert!(solve(&mut back, SolveOpts::default()).success);
    for (i, x) in before.iter().enumerate() {
        assert!(norm(sub(*x, back.world_point(i))) < 1e-7, "p{i} moved");
    }
    same_points(&sk, &back);
    assert_eq!(diagnose(&mut back, DiagnoseOptions::default()).dof, 0);
}

/// The hypoid's planes over its generators lift as planes over the lines, not as stated axes
/// beside them, and read back solve to the same points.  A point of one view put on another
/// plane by a row lifts as `p coincident P`, which draws it there too (§6.7 [0.74]): a twin, its
/// image in `P`, beside every point the drawing had.
#[test]
fn a_lifted_program_keeps_its_planes_over_lines() {
    let e = read(HYPOID);
    let mut sk = e.sketch.clone();
    assert!(solve(&mut sk, SolveOpts::default()).success);
    let (text, again) = relift(&sk);
    // the axes along lines are intrinsic, the rows a twin replaces stated
    let all = |s: &Sketch, k: CKind| s.constraints.iter().filter(|c| c.kind == k).count();
    let stated = |s: &Sketch, k: CKind| s.user_constraints().iter().filter(|c| c.kind == k).count();
    let mut back = again.sketch.clone();
    assert_eq!(all(&back, CKind::Parallel3), all(&sk, CKind::Parallel3), "{text}");
    assert_eq!(stated(&back, CKind::ProjectSolved), stated(&sk, CKind::ProjectSolved), "{text}");
    assert_eq!(stated(&back, CKind::PointOnPlane), 0, "{text}");
    let twins: usize = back.twins.values().map(Vec::len).sum();
    assert_eq!(twins, stated(&sk, CKind::PointOnPlane), "{text}");
    assert!(solve(&mut back, SolveOpts::default()).success);
    // every point the drawing had stands where it stood; the twins come after them
    for i in 0..sk.points.len() {
        let (x, y) = (sk.world_point(i), back.world_point(i));
        assert!(norm(sub(x, y)) < 1e-7, "p{i}: {x:?} against {y:?}");
    }
    let d = diagnose(&mut back, DiagnoseOptions::default());
    assert_eq!(d.dof, 0, "{}", gcs_core::diagnose::summary(&d));
}

/// **A circle on a sphere**: `k on_sphere(view: v) s` puts every point of a circle drawn
/// in one plane on a sphere about a centre drawn in another — the sphere's centre on the circle's
/// axis, and the radii and the gap a right triangle.  The toe or heel circle of a gear blank on
/// its end sphere.
#[test]
fn a_circle_on_a_sphere_is_on_it_all_the_way_round() {
    for free in [false, true] {
        let side = if free {
            "a := axis hint(dir: (0, 1, 0))\nb := axis hint(dir: (0, 0, 1))\n\
             side := plane(u: a, v: b) hint(origin: (120, 0, 0))"
        } else {
            ""
        };
        let side_name = if free { "side" } else { "std.side" };
        let doc = |tie: &str| format!("\
unit mm
use std
use std.sets (on_sphere)
{side}
in std.front {{
  c := point hint((10, 20))
}}
s := std.sets.Sphere(c, r: 30)
k := circle(hint((15, 12))) hint(r: 15) in {side_name}
radius(18) k
{tie}
");
        let e = read(&doc(&format!("k on_sphere(view: {side_name}) s")));
        let mut sk = e.sketch.clone();
        let r = solve(&mut sk, SolveOpts::default());
        assert!(r.success, "{}", r.message);
        let k = ent(&e, "k");
        let (sc, kc) = (sk.world_point(ent(&e, "c").i()), sk.world_point(sk.round_center(k)));
        let b = sk.basis(sk.plane_of(sk.round_center(k)).unwrap());
        let (n, u, v) = (b.normal(), b.u, b.v);
        // the sphere's centre on the circle's axis, and every point of the circle 30 from it
        assert!(norm(cross(sub(sc, kc), n)) < 1e-9, "off the axis: {sc:?} {kc:?}");
        for i in 0..12 {
            let a = i as f64 * std::f64::consts::TAU / 12.0;
            let x = [0, 1, 2].map(|t| kc[t] + 18.0 * (a.cos() * u[t] + a.sin() * v[t]));
            assert!((norm(sub(x, sc)) - 30.0).abs() < 1e-9, "{}", norm(sub(x, sc)));
        }
        // three equations, independent wherever the circle is off the sphere's centre
        let d = diagnose(&mut sk, DiagnoseOptions::default());
        let mut wk = read(&doc("")).sketch;
        let dw = diagnose(&mut wk, DiagnoseOptions::default());
        assert_eq!(dw.dof, d.dof + 3, "three equations");
        assert!(d.over.is_empty(), "{}", gcs_core::diagnose::summary(&d));
    }
}

/// The midpoint and the mirror in a line, across planes, are the same statements in space.
#[test]
fn the_midpoint_and_the_mirror_read_in_space() {
    let e = read(&format!("{TWO_VIEWS}\
fix((5, 3)) lb.p1
fix((0, 0)) la.p1
fix((30, 10)) la.p2
c := point hint((20, 5)) in std.front
c midpoint lb
d := point hint((5, 30)) in std.front
f := point hint((10, 30)) in std.side
d symmetry(la) f
"));
    let mut sk = e.sketch.clone();
    let kinds: Vec<CKind> = sk.user_constraints().iter().map(|c| c.kind).collect();
    assert!(kinds.contains(&CKind::Midpoint3) && kinds.contains(&CKind::Symmetric3), "{kinds:?}");
    let r = solve(&mut sk, SolveOpts::default());
    assert!(r.success, "{}", r.message);
    let at = |n: &str| sk.world_point(ent(&e, n).i());
    let (b1, b2) = ends(&sk, ent(&e, "lb"));
    let mid = [0, 1, 2].map(|t| 0.5 * (b1[t] + b2[t]));
    assert!(norm(sub(at("c"), mid)) < 1e-9, "{:?} against {mid:?}", at("c"));
    // f is d turned half round la: their midpoint on la, and their chord square to it
    let (a1, a2) = ends(&sk, ent(&e, "la"));
    let (dd, ff) = (at("d"), at("f"));
    let m = [0, 1, 2].map(|t| 0.5 * (dd[t] + ff[t]));
    let dir = sub(a2, a1);
    assert!(norm(cross(sub(m, a1), dir)) / norm(dir) < 1e-9, "the midpoint is on the line");
    assert!(dot(sub(ff, dd), dir).abs() < 1e-9, "the chord is square to the line");
}

