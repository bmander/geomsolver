//! **A face carried along a path from where it is drawn** (#243): `solid({ p | some s: p in f0
//! at(under: along.f) s })`, `f0` a face of the drawing, `along` a frame along a path and `s` a
//! declared parameter, the path's own number — read as `p in SOLID at(under: …) s` is.  Its
//! station is the drawing and what carries it the frame's motion, so the section need not stand in
//! the frame, nor on the path, nor square to it at any place but the one it is drawn at.
//!
//! Gated by Pappus: a section carried square to its path sweeps its area times the way its centroid
//! goes, `∫(1 − κd) ds`, `d` how far the centroid stands toward the centre of curvature — the
//! length less `d` times the whole turn, along any path in a plane.
use gcs_core::brep::props;
use gcs_core::brep::topo::Brep;
use gcs_core::program::Elaborated;
use gcs_core::solid::ApproximationPolicy::Report;
use std::f64::consts::PI;

use crate::common::lenient::read;
use crate::common::text::solved;
use crate::common::{at, refused, solid_named};

const LEAD: &str = "unit mm\nuse std\nuse std.stations\nuse std.solids (cut)\n";

/// Paths in plan, each from the origin along x: a line, a quarter turn to the left about R25, the
/// two and a line again as one chain, and a spline that turns a quarter to the left.
const PATHS: &str = "in std.top {
  a := point
  fix((0, 0)) a
  b := point
  fix((20, 0)) b
  c := point
  fix((20, 25)) c
  d := point
  fix((45, 25)) d
  e := point
  fix((45, 45)) e
  c1 := point
  fix((0, 25)) c1
  d1 := point
  fix((25, 25)) d1
  run := line(a, b)
  turn := arc(center: c1, start: a, end: d1)
  route := line(a, b) -> arc(center: c, start: b, end: d) -> line(d, e)
  s1 := point
  fix((30, 0)) s1
  s2 := point
  fix((50, 25)) s2
  s3 := point
  fix((50, 60)) s3
  curvy := spline(a, s1, s2, s3)
}
";

/// A ring of radii 4 and 2 on the side plane about `(y, z)`, square to every path where it starts.
fn ring(y: f64, z: f64) -> String {
    format!("in std.side {{\n  o := point\n  fix(({y}, {z})) o\n  k := circle(center: o)\n  \
             radius(4) k\n  h := circle(center: o)\n  radius(2) h\n}}\n")
}

fn along(path: &str, over: &str, face: &str) -> String {
    format!("f0 := face({face})\nalong := std.stations.Along({path}, up: std.z)\n\
             param s: Scalar over ({over})\nbar := solid({{ p | some s: p in f0 at(under: along.f) s }})\n")
}

/// The exact B-rep of `name`, its boundary checked, held to its facets' volume.
fn exact(e: &Elaborated, name: &str) -> Brep {
    let i = solid_named(e, name);
    let x = e.sketch.exact_solid(i).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    x.brep.check(1e-9 * x.brep.size()).unwrap_or_else(|k| panic!("`{name}`: {}", k.msg));
    let (v, drawn) = (props::volume(&x.brep) / x.mm.powi(3),
                      e.sketch.evaluated_solid(i, Report).unwrap().volume());
    assert!((v - drawn).abs() < 5e-3 * v, "`{name}` is shown at {drawn} and built at {v}");
    x.brep.clone()
}

fn is(got: f64, want: f64, what: &str) {
    assert!((got / want - 1.0).abs() < 1e-9, "{what}: {got}, not {want}");
}

fn surfaces(b: &Brep) -> Vec<&'static str> {
    b.faces().iter().filter(|f| f.name.joined() != "start" && f.name.joined() != "end")
        .map(|f| f.surface.kind()).collect()
}

/// How long the quarter-turning spline is: its one Bézier span's speed, by Simpson.
fn curvy() -> f64 {
    let p = [[0.0, 0.0], [30.0, 0.0], [50.0, 25.0], [50.0, 60.0]];
    let speed = |t: f64| {
        let r = |k: usize| 3.0 * ((1.0 - t).powi(2) * (p[1][k] - p[0][k])
            + 2.0 * t * (1.0 - t) * (p[2][k] - p[1][k]) + t * t * (p[3][k] - p[2][k]));
        r(0).hypot(r(1))
    };
    let n = 2000;
    (0..=n).map(|i| {
        let w = if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 };
        w * speed(i as f64 / n as f64)
    }).sum::<f64>() / (3 * n) as f64
}

/// Along each kind of path, on it and off it: the ring's area times its centroid's way.  `y` is
/// toward every path's centre of curvature, and a quarter turned.
#[test]
fn a_section_sweeps_its_area_along_its_centroids_way() {
    let quarter = 25.0 * PI / 2.0;
    let paths = [("run", "0, 1", 20.0, 0.0), ("turn", "0, 1", quarter, PI / 2.0),
                 ("route", "0, 3", 40.0 + quarter, PI / 2.0), ("curvy", "0, 1", curvy(), PI / 2.0)];
    for (path, over, length, turned) in paths {
        for (y, z) in [(0.0, 0.0), (3.0, 5.0)] {
            for (face, area) in [("k", 16.0 * PI), ("k, h", 12.0 * PI)] {
                let e = solved(&format!("{LEAD}{PATHS}{}{}", ring(y, z), along(path, over, face)));
                let b = exact(&e, "bar");
                is(props::volume(&b), area * (length - y * turned), &format!("{face} along {path}, {y} off it"));
                match path {
                    "run" => assert!(surfaces(&b).iter().all(|k| *k == "cylinder"), "{:?}", surfaces(&b)),
                    "turn" => assert!(surfaces(&b).iter().all(|k| *k == "torus"), "{:?}", surfaces(&b)),
                    _ => {}
                }
            }
        }
    }
}

/// Part of a path is that part, from where the section is carried to there.
#[test]
fn part_of_a_path_is_that_part() {
    let e = solved(&format!("{LEAD}{PATHS}{}{}", ring(3.0, 0.0), along("route", "0.5, 1.5", "k")));
    is(props::volume(&exact(&e, "bar")), 16.0 * PI * (10.0 + 22.0 * PI / 4.0), "half a line, half a turn");
}

/// The section may read the number too: a disc whose radius runs from 4 to 2 along a line is a
/// frustum, its station solved at every value and carried.
#[test]
fn a_section_that_changes_as_it_goes() {
    let e = solved(&format!("{LEAD}{PATHS}param s: Scalar over (0, 1)\nin std.side {{\n  o := point\n  \
        fix((3, 5)) o\n  k := circle(center: o)\n  radius(4mm - 2mm * s) k\n}}\nf0 := face(k)\n\
        along := std.stations.Along(run, up: std.z)\n\
        bar := solid({{ p | some s: p in f0 at(under: along.f) s }})\n"));
    is(props::volume(&exact(&e, "bar")), PI * 20.0 / 3.0 * (16.0 + 8.0 + 4.0), "a frustum");
}

/// **The face the frame carries is the face, wherever it is drawn**: `f0` drawn in the frame is the
/// one the same words sweep without `at(…)`, the station standing where the frame does.
#[test]
fn a_face_drawn_in_the_frame_is_carried_as_one_drawn_beside_it() {
    let e = solved(&format!("{LEAD}{PATHS}along := std.stations.Along(route, up: std.z)\n\
        in along.f {{\n  k := circle(center: along.f.origin)\n  radius(4) k\n}}\nf0 := face(k)\n\
        param s: Scalar over (0, 3)\nbar := solid({{ p | some s: p in f0 at(under: along.f) s }})\n\
        same := solid({{ p | some s: p in f0 at s }})\n"));
    let [a, b] = ["bar", "same"].map(|n| exact(&e, n));
    is(props::volume(&a), props::volume(&b), "the two");
    is(props::volume(&a), 16.0 * PI * (40.0 + 25.0 * PI / 2.0), "on the path");
}

/// In a component, and that component's mirror image: the same volume, its centre reflected in the
/// front plane.
#[test]
fn a_mirrored_instance_carries_its_face_the_other_way() {
    let part = format!("component Bent() {{\n{PATHS}{}{}}}\n", ring(3.0, 5.0), along("route", "0, 3", "k"));
    let e = solved(&format!("{LEAD}{part}l := Bent()\nr := Bent() mirrored(front)\n"));
    let [l, r] = ["l.bar", "r.bar"].map(|n| exact(&e, n));
    let want = 16.0 * PI * (40.0 + 25.0 * PI / 2.0 - 3.0 * PI / 2.0);
    is(props::volume(&l), want, "as written");
    is(props::volume(&r), want, "mirrored");
    let [a, b] = [&l, &r].map(props::centroid);
    assert!((a[0] - b[0]).abs() < 1e-7 && (a[1] + b[1]).abs() < 1e-7 && (a[2] - b[2]).abs() < 1e-7
            && a[1] > 1.0, "{a:?} and {b:?}");
}

/// A dimension of the section or of the path changed, or the section moved, and the solid is built
/// again of what the drawing now is, nothing of the one before kept.
#[test]
fn the_drawing_changed_carries_the_face_again() {
    use gcs_core::solve::{solve, SolveOpts};
    let mut e = solved(&format!("{LEAD}in std.top {{\n  a := point\n  fix((0, 0)) a\n  b := point hint((20, 0))\n  \
        run := line(a, b)\n  a horizontal b\n  length(20) run\n}}\nin std.side {{\n  o := point\n  \
        fix((3, 5)) o\n  k := circle(center: o)\n  radius(4) k\n}}\n{}", along("run", "0, 1", "k")));
    is(props::volume(&exact(&e, "bar")), 16.0 * PI * 20.0, "as drawn");
    for (from, to, want) in [(20.0, 30.0, 16.0 * PI * 30.0), (4.0, 5.0, 25.0 * PI * 30.0)] {
        let id = e.sketch.constraints.iter().find(|c| c.kind.consts().contains(&from)).unwrap().id;
        let name = if from == 20.0 { "d" } else { "r" };
        assert!(e.sketch.set_constraint_num(id, name, to));
        assert!(solve(&mut e.sketch, SolveOpts::default()).success);
        is(props::volume(&exact(&e, "bar")), want, "changed");
    }
}

/// It is a solid as any is: cut from a block, and its end a plane to draw on.
#[test]
fn it_cuts_a_block_and_its_end_is_drawn_on() {
    let e = solved(&format!("{LEAD}{PATHS}{}{}in std.side {{\n  q0 := point\n  fix((-10, -10)) q0\n  \
        q1 := point\n  fix((10, -10)) q1\n  q2 := point\n  fix((10, 10)) q2\n  q3 := point\n  \
        fix((-10, 10)) q3\n}}\nblock := solid(std.solids.Prism(face(q0, q1, q2, q3, -> close), from: 0, to: 20))\n\
        bar cut block\nm := point\nm in bar.end\nm distance(0mm) std.y\n", ring(3.0, 5.0), along("run", "0, 1", "k")));
    is(props::volume(&exact(&e, "block")), 20.0 * (400.0 - 16.0 * PI), "the block bored");
    let _ = at(&e, "m");
}

/// What cannot be is refused by name: a section past the centre its path turns about sweeps through
/// itself, a number past the path's end stands nowhere, and a turn's or a slide's roll is written in
/// place.
#[test]
fn what_is_refused() {
    let why = |tail: &str, y: f64| {
        let e = solved(&format!("{LEAD}{PATHS}{}{tail}", ring(y, 0.0)));
        e.sketch.exact_solid(solid_named(&e, "bar")).map(|_| ()).unwrap_err().to_string()
    };
    let m = why(&along("turn", "0, 1", "k"), 23.0);
    assert!(m.contains("the swept volume crosses itself") && m.contains("centre of curvature"), "{m}");
    let m = why(&along("route", "0, 4", "k"), 0.0);
    assert!(m.contains("past") || m.contains("end"), "{m}");
    let tail = "f0 := face(k)\nparam t: Angle over (0deg, 90deg)\n\
                bar := solid({ p | some t: p in f0 at(under: std.z) t })\n";
    let (_, said) = read(&format!("{LEAD}{PATHS}{}{tail}", ring(10.0, 0.0)));
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(said[0].contains("over an interval written in place, `some t in (a, b)`"), "{said:?}");
    let _ = refused;
}
