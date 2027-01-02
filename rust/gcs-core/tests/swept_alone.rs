//! **A sweep asked for as a solid of its own is built exactly** (#243): `swung := solid({ p | some
//! t: p in tool at(under: axle) t })`, with no body cut by it, is the closed solid the kernel's own
//! door builds, and a body built of it, or bounded by it, reads that solid.  Gated by closed forms:
//! a tool turned about a line beside it by `α`, each circle about the line meeting it in one arc,
//! fills its own area and `α ∫ r dr` more a slice.
use gcs_core::brep::{export, props, sweep::Say};
use gcs_core::program::Elaborated;

use crate::common::parsed::determined;

/// A loft along `y` from 0 to 30, its section a square whose side is `side`, turned 40° about the
/// line x = 60 square to the plane it is drawn in.
fn swung(side: &str, more: &str) -> Elaborated { determined(&text(side, more)) }

/// `swung`'s document.
fn text(side: &str, more: &str) -> String {
    format!("unit mm
use std
use std.shapes
use std.stations
use std.solids
use std.solids (cut, union, common)

component Shrinking(g: line, up: axis, size: Length, s: Scalar) gives (f: face) {{
  st := std.stations.On(g, up: up, s: s)
  sq := std.shapes.CenteredRectangle(st.n.origin, w: {side}, h: {side}) in st.n
  f := face(sq.loop)
}}

in std.top {{
  o := point
  fix((0mm, 0mm)) o
  e := point
  fix((0mm, 30mm)) e
  guide := line(o, e)
  k := circle(center: o)
  radius(50mm) k
}}
param s: Scalar over (0, 1)
tool := solid({{ p | some s: p in Shrinking(guide, std.z, size: 20mm).f at s }})

param turned: Angle over (0deg, 40deg)
in std.front {{
  sc := point hint((60mm, 0mm))
  fix((60mm, 0mm)) sc
  scc := point hint((60mm, 5mm))
  fix((60mm, 5mm)) scc
  axle := line(sc, scc)
}}
swung := solid({{ p | some turned: p in tool at(under: axle) turned }})
slab := solid(std.solids.Prism(face(k), from: 4mm, to: 30mm))
{more}")
}

/// The solid `name` built exactly, its boundary checked, and its volume.
fn built(e: &Elaborated, name: &str) -> (export::Exact, f64) {
    let i = e.map.ent_named(name).unwrap_or_else(|| panic!("no solid `{name}`")).i();
    let say = Say { stage: &|_: &str| {}, mark: &|_| {} };
    let x = export::exact(&e.sketch, i, None, None, &say).unwrap_or_else(|r| panic!("`{name}`: {}", r.message));
    x.solid.check(1e-8 * x.solid.size()).unwrap_or_else(|k| panic!("`{name}`: {}", k.msg));
    let v = props::volume(&x.solid);
    (x, v)
}

fn near(got: f64, want: f64, rel: f64, what: &str) {
    assert!((got - want).abs() <= rel * want.abs(), "{what}: {got} against {want}");
}

/// 40° in radians.
const TURN: f64 = 2.0 * std::f64::consts::PI / 9.0;

/// **A box swung**: every circle about the line meets a slice of it, 20 wide and 30 long, in one
/// arc, from the radius 50 of its near corner to `√(70² + 30²)` of its far one, so the slice swept is
/// `600 + α (5800 − 2500)/2`, over 20 of them.
#[test]
fn a_box_swung_is_its_slices() {
    let e = swung("size", "");
    let (x, v) = built(&e, "swung");
    near(v, BOX, 1e-9, "the box swung");
    assert!(x.swept, "held as swept material is, to the drawing's own field");
}

/// **A block turned a quarter** the same way: `α = π/2`.
#[test]
fn a_block_turned_a_quarter_is_its_slices() {
    let src = text("size", "").replace("over (0deg, 40deg)", "over (0deg, 90deg)");
    let (_, v) = built(&determined(&src), "swung");
    near(v, 20.0 * (600.0 + std::f64::consts::FRAC_PI_2 * (5800.0 - 2500.0) / 2.0), 1e-9, "the quarter turn");
}

/// **A ball carried along a line is the capsule**: `4/3 π r³ + π r² l`.
#[test]
fn a_ball_along_a_line_is_the_capsule() {
    let e = determined("unit mm
use std
use std.solids
use std.motion (slides)
in std.front {
  o := point
  n := point
  s := point
  fix((0mm, 0mm)) o
  fix((0mm, 4mm)) n
  fix((0mm, -4mm)) s
  half := arc(center: o, start: s, end: n)
  up := line(n, s)
  spindle := line(s, n)
  tr := face(half, up)
}
ball := solid(std.solids.Revolution(tr, about: up))
go := frame
go slides(360mm) spindle
capsule := solid({ p | some t in (0deg, 30deg): p in ball at(under: go) t })
");
    let (_, v) = built(&e, "capsule");
    near(v, std::f64::consts::PI * (4.0 / 3.0 * 64.0 + 16.0 * 30.0), 1e-9, "the capsule");
}

const BOX: f64 = 20.0 * (600.0 + TURN * (5800.0 - 2500.0) / 2.0);

/// **A loft that comes to a point swung**: a slice at the height `z` is a triangle cut off at
/// `|x| = |z|`, its radii 50 to 70, and where `|z| < 3` the circles past 66.4 leave its far side and
/// come back within the turn, filling a segment of the circle through its far top corner besides:
/// `4000 + 20 α (70² − 50²)/2` and those segments.
#[test]
fn a_pyramid_swung_is_its_slices() {
    let e = swung("size * (1 - s)", "");
    let (_, v) = built(&e, "swung");
    // the segment cut by the far side's line, `d` from the centre, of the circle `c` past its foot
    let d = 4410.0_f64.sqrt();
    let segment = |z: f64| {
        let c = 10.0_f64.sqrt() * (3.0 - z);
        (d * d + c * c) * (c / d).atan() - c * d
    };
    let n = 200;
    let h = 3.0 / n as f64;
    let simpson = (0..n).map(|k| {
        let z = k as f64 * h;
        (segment(z) + 4.0 * segment(z + 0.5 * h) + segment(z + h)) * h / 6.0
    }).sum::<f64>();
    near(v, 4000.0 + 20.0 * TURN * (4900.0 - 2500.0) / 2.0 + 2.0 * simpson, 1e-7, "the pyramid swung");
}

/// **A body built of the sweep reads it**: a slab with the sweep put on it, bounded by it, and the
/// sweep with the slab cut from it, are one another's sums.
#[test]
fn a_body_is_built_of_a_sweep() {
    let e = swung("size", "more := solid(slab)
swung union more
both := solid(slab)
swung common both
rest := solid(swung)
slab cut rest
");
    let v = |name: &str| built(&e, name).1;
    let (more, both, rest) = (v("more"), v("both"), v("rest"));
    let slab = std::f64::consts::PI * 2500.0 * 26.0;
    near(more, slab + BOX - both, 1e-9, "the slab and the sweep");
    near(rest, BOX - both, 1e-9, "the sweep less the slab");
}

/// **The page's builder comes to the same solid**, a stage at a time.
#[test]
fn the_stepped_builder_builds_it() {
    let e = swung("size", "");
    let i = e.map.ent_named("swung").unwrap().i();
    let mut b = export::Builder::new(&e.sketch, i).unwrap_or_else(|r| panic!("{}", r.message));
    while !b.step().unwrap_or_else(|r| panic!("{}", r.message)) {}
    let (done, total) = b.stages();
    assert_eq!(done, total);
    assert!(!b.display().unwrap().triangles.is_empty());
}

/// **A motion that is no one screw is built too**: the library's torus tumbled through space, its
/// boundary checked.
#[test]
fn the_tumbled_torus_is_built() {
    let e = determined(include_str!("../../examples/swept_tumble.sv"));
    let (x, v) = built(&e, "tumbled");
    // (it holds the torus itself)
    let torus = 2.0 * std::f64::consts::PI.powi(2) * 0.25;
    assert!(v > torus, "{v} against the torus's own {torus}");
    assert!(x.swept);
}
