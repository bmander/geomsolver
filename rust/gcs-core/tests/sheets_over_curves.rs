//! **A spline over curves is a sheet** (Solvent [0.235], `flatten::sheets`): `side := spline(w0.c,
//! w1.c, w2.c, w3.c)`, its items waterlines each drawn in its plane at its height, is the
//! tensor-product surface — its rails `side.r0` … the splines up through the items' control
//! points — and `sec := side at v` is its curve at `v`, which a face family's station draws.
//!
//! Gated by what it is short for: the rails' curve at `v` is the tensor product to the solve's
//! tolerance; a loft over the sheet is the solid the rails written out by hand make, to the last
//! digits; written before its curves it is the same sheet; two sheets over curves sharing their
//! ends close a face, and the lens they bound is twice the half each bounds with a chord.  And the
//! refusal: curves of other numbers of control points.
use gcs_core::brep::geom::V;
use gcs_core::program::{Code, Elaborated};

use crate::common::ent;
use crate::common::parsed::{build, determined};

/// Four waterlines, each the port side `c` from the transom at `(0, 0)` round to `(b, 0)` drawn
/// in a horizontal plane at `z`, and its mirror `s` sharing its ends.
const WATERS: &str = "unit mm
use std

param v: Scalar over (0, 1)

component Water(z: Length, a: Length, b: Length) \
    gives (k0: point, k1: point, k2: point, k3: point, m1: point, m2: point, c: spline, s: spline) {
  n := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
  n.u parallel(sense: same) std.x
  n.v parallel(sense: same) std.y
  fix(origin == (0mm, 0mm, z)) n
  in n {
    k0 := point
    k1 := point
    k2 := point
    k3 := point
    m1 := point
    m2 := point
    fix((0mm, 0mm)) k0
    fix((0mm, a)) k1
    fix((b, a)) k2
    fix((b, 0mm)) k3
    fix((0mm, -a)) m1
    fix((b, -a)) m2
    c := spline(k0, k1, k2, k3)
    s := spline(k0, m1, m2, k3)
  }
}
";

/// The waterlines' heights and widths: `(z, a, b)`.
const AT: [(f64, f64, f64); 4] = [(0.0, 5.0, 20.0), (7.0, 8.0, 24.0), (14.0, 7.0, 28.0),
                                  (20.0, 6.0, 30.0)];

fn waters() -> String {
    AT.iter().enumerate()
        .map(|(i, (z, a, b))| format!("w{i} := Water(z: {z}mm, a: {a}mm, b: {b}mm)\n"))
        .collect()
}

/// The level plane through the first rail at `v`.
const LEVEL: &str = "
lv := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
lv.u parallel(sense: same) std.x
lv.v parallel(sense: same) std.y
lv.origin in(t == v) side.r0
";

/// The half: the sheet over the port sides, its curve at `v` closed by a chord.
const HALF: &str = "
in lv {
  sec := side at v
  shut := line(sec.k3, sec.k0)
  f := face(sec, shut)
}
hull := solid({ p | some v: p in f at v })
";

fn volume(e: &Elaborated, name: &str) -> f64 {
    let x = e.sketch.exact_solid(e.map.ent_named(name).unwrap().i())
        .unwrap_or_else(|m| panic!("`{name}`: {m}"));
    x.brep.check(1e-9 * x.brep.size()).unwrap_or_else(|k| panic!("`{name}`: {}", k.msg));
    gcs_core::brep::props::volume(&x.brep) / x.mm.powi(3)
}

fn at(e: &Elaborated, name: &str) -> V {
    e.sketch.world_point(e.map.ent_named(name).unwrap_or_else(|| panic!("no `{name}`")).i())
}

/// **The curve of a sheet at `v` is the tensor product**: each control point of `side at 0.4`
/// is `Σᵢ Bᵢ(0.4) Pᵢⱼ` over the waterlines' `j`-th control points, Bernstein's cubic basis the
/// sheet's own (four items, no knots); its rails are curves traced in space, and the curve is a
/// spline drawn in the level plane.
#[test]
fn the_curve_of_a_sheet_at_v_is_the_tensor_product_of_its_curves() {
    let e = determined(&format!("{WATERS}{}
side := spline(w0.c, w1.c, w2.c, w3.c)
lv := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
lv.u parallel(sense: same) std.x
lv.v parallel(sense: same) std.y
lv.origin in(t == 0.4) side.r0
in lv {{
  sec := side at 0.4
}}", waters()));
    for j in 0..4 {
        assert_eq!(e.map.ent_named(&format!("side.r{j}")).unwrap().kind,
                   gcs_core::model::EntKind::Traced);
    }
    assert_eq!(e.map.ent_named("sec").unwrap().kind, gcs_core::model::EntKind::Spline);
    let t: f64 = 0.4;
    let u = 1.0 - t;
    let basis = [u * u * u, 3.0 * t * u * u, 3.0 * t * t * u, t * t * t];
    for j in 0..4 {
        let want: V = std::array::from_fn(|k| (0..4).map(|i| {
            let (z, a, b) = AT[i];
            let p = [[0.0, 0.0, z], [0.0, a, z], [b, a, z], [b, 0.0, z]][j];
            basis[i] * p[k]
        }).sum());
        let got = at(&e, &format!("sec.k{j}"));
        assert!((0..3).all(|k| (got[k] - want[k]).abs() <= 1e-9),
                "k{j}: {got:?} against {want:?}");
    }
}

/// **A sheet is short for its rails**: the loft over `side at v` is the solid the rails written
/// by hand — each a spline over the waterlines' control points, the curve at `v` held on them —
/// make, volume for volume; and the sheet written before the waterlines it is over is the same.
#[test]
fn a_loft_over_a_sheet_is_the_loft_over_its_rails_written_out() {
    let sheet = determined(&format!("{WATERS}{}side := spline(w0.c, w1.c, w2.c, w3.c)
{LEVEL}{HALF}", waters()));
    let mut rails = String::new();
    for j in 0..4 {
        let poles: Vec<String> = (0..4).map(|i| format!("w{i}.k{j}")).collect();
        rails += &format!("r{j} := spline({})\n", poles.join(", "));
    }
    let level = LEVEL.replace("side.r0", "r0");
    let by_hand = determined(&format!("{WATERS}{}{rails}{level}
in lv {{
  q0 := point hint((0, 0))
  q1 := point hint((0, 5))
  q2 := point hint((20, 5))
  q3 := point hint((20, 0))
  sec := spline(q0, q1, q2, q3)
  shut := line(q3, q0)
  f := face(sec, shut)
}}
q0 in(t == v) r0
q1 in(t == v) r1
q2 in(t == v) r2
q3 in(t == v) r3
hull := solid({{ p | some v: p in f at v }})
", waters()));
    let first = determined(&format!("{WATERS}side := spline(w0.c, w1.c, w2.c, w3.c)
{}{LEVEL}{HALF}", waters()));
    let (a, b, c) = (volume(&sheet, "hull"), volume(&by_hand, "hull"), volume(&first, "hull"));
    assert!(a > 1000.0, "{a}");
    assert!((a - b).abs() <= 1e-12 * a, "the sheet {a} against its rails by hand {b}");
    assert_eq!(a, c, "written before its curves");
}

/// **Two sheets over curves sharing their ends close a face**: the port sheet and the starboard
/// sheet are over curves through the same transom and stem points, so their rails there are one
/// curve and their curves at `v` share the point on it — `face(a, b)` is a loop.  The lens they
/// bound is twice the half the port side bounds with its chord.
#[test]
fn sheets_over_curves_sharing_their_ends_close_a_face() {
    let lens = determined(&format!("{WATERS}{}
side := spline(w0.c, w1.c, w2.c, w3.c)
other := spline(w0.s, w1.s, w2.s, w3.s)
{LEVEL}
in lv {{
  a := side at v
  b := other at v
  f := face(a, b)
}}
hull := solid({{ p | some v: p in f at v }})
", waters()));
    let half = determined(&format!("{WATERS}{}side := spline(w0.c, w1.c, w2.c, w3.c)
{LEVEL}{HALF}", waters()));
    let (l, h) = (volume(&lens, "hull"), volume(&half, "hull"));
    assert!((l - 2.0 * h).abs() <= 1e-9 * l, "the lens {l} against twice the half {h}");
}

/// Where two sheets' curves at one `v` share a control point, it is each curve's by its own name,
/// whichever of the two is written first (P2, #61).
#[test]
fn a_shared_control_point_is_called_by_either_curve() {
    let curves = ["sec := side at v\n", "far := other at v\n"];
    for [a, b] in [[0, 1], [1, 0]] {
        let e = determined(&format!(
            "{WATERS}{}side := spline(w0.c, w1.c, w2.c, w3.c)\n\
             other := spline(w0.s, w1.s, w2.s, w3.s)\n{LEVEL}in lv {{\n{}{}\
             l := line(sec.k0, far.k3)\nm := line(far.k0, sec.k3)\n}}\n",
            waters(), curves[a], curves[b]));
        for k in ["k0", "k3"] {
            let named = |c: &str| {
                let name = format!("{c}.{k}");
                let to = e.map.read_through(&name).pop().map_or(name, |(_, to)| to);
                ent(&e, &to)
            };
            assert_eq!(named("sec"), named("far"), "{k}");
        }
    }
}

/// **A sheet's curves share one basis**: an item of another number of control points is refused
/// at it (E103).
#[test]
fn a_sheet_over_curves_of_other_numbers_of_control_points_is_refused() {
    let e = build(&format!("{WATERS}{}
e0 := point hint((0, 0, 30))
e1 := point hint((5, 5, 30))
e2 := point hint((10, 5, 30))
e3 := point hint((15, 0, 30))
e4 := point hint((20, 0, 30))
odd := spline(e0, e1, e2, e3, e4)
side := spline(w0.c, w1.c, odd)
", waters()));
    let d = e.errors().find(|d| d.code == Code::E103)
        .unwrap_or_else(|| panic!("no E103: {:?}", e.diags));
    assert!(d.message.contains("share one basis") && d.message.contains("`odd` has 5"),
            "{}", d.message);
}

/// **A sheet over two curves is ruled**: its rails are lines, each from one curve's control point
/// to the other's, so the curve at `v` has each control point `(1 − v) P₀ⱼ + v P₁ⱼ`; and the loft
/// over it is the loft over those lines written by hand.
#[test]
fn a_sheet_over_two_curves_is_ruled() {
    let at_v = determined(&format!("{WATERS}{}
side := spline(w0.c, w3.c)
lv := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0)))
lv.u parallel(sense: same) std.x
lv.v parallel(sense: same) std.y
lv.origin in(t == 0.3) side.r0
in lv {{
  sec := side at 0.3
}}", waters()));
    for j in 0..4 {
        assert_eq!(at_v.map.ent_named(&format!("side.r{j}")).unwrap().kind,
                   gcs_core::model::EntKind::Line);
        let pole = |(z, a, b): (f64, f64, f64)| [[0.0, 0.0, z], [0.0, a, z], [b, a, z], [b, 0.0, z]][j];
        let (p, q) = (pole(AT[0]), pole(AT[3]));
        let want: V = std::array::from_fn(|k| 0.7 * p[k] + 0.3 * q[k]);
        let got = at(&at_v, &format!("sec.k{j}"));
        assert!((0..3).all(|k| (got[k] - want[k]).abs() <= 1e-9), "k{j}: {got:?} against {want:?}");
    }
    let sheet = determined(&format!("{WATERS}{}side := spline(w0.c, w3.c)
{LEVEL}{HALF}", waters()));
    let rails: String = (0..4).map(|j| format!("r{j} := line(w0.k{j}, w3.k{j})\n")).collect();
    let by_hand = determined(&format!("{WATERS}{}{rails}{}
in lv {{
  q0 := point hint((0, 0))
  q1 := point hint((0, 5))
  q2 := point hint((20, 5))
  q3 := point hint((20, 0))
  sec := spline(q0, q1, q2, q3)
  shut := line(q3, q0)
  f := face(sec, shut)
}}
q0 in(t == v) r0
q1 in(t == v) r1
q2 in(t == v) r2
q3 in(t == v) r3
hull := solid({{ p | some v: p in f at v }})
", waters(), LEVEL.replace("side.r0", "r0")));
    let (a, b) = (volume(&sheet, "hull"), volume(&by_hand, "hull"));
    assert!(a > 1000.0, "{a}");
    assert!((a - b).abs() <= 1e-12 * a, "the ruled sheet {a} against its lines by hand {b}");
}

/// **A ruled sheet takes no knots**: its rails are lines, so knots or weights written on a sheet
/// over two curves are refused (E103).
#[test]
fn a_ruled_sheet_with_knots_is_refused() {
    let e = build(&format!("{WATERS}{}
side := spline(w0.c, w3.c) knots [0, 0, 1, 1]
", waters()));
    let d = e.errors().find(|d| d.code == Code::E103)
        .unwrap_or_else(|| panic!("no E103: {:?}", e.diags));
    assert!(d.message.contains("is ruled") && d.message.contains("no knots"), "{}", d.message);
}

/// **A row of a sheet named as something is already named is said, and nothing of it made**: the
/// points a curve read off a sheet brings with it stand before the curve's own name, and counted as
/// though they would be made they put every plane drawn after them a point's index off.
#[test]
fn a_row_named_twice_is_said_and_makes_nothing() {
    let doc = "unit mm
use std
in std.top {
  k0 := point
  k1 := point
  k2 := point
  k3 := point
  m0 := point
  m1 := point
  m2 := point
  m3 := point
  a := spline(k0, k1, k2, k3)
  b := spline(m0, m1, m2, m3)
}
s := spline(a, b)
param t: Scalar over (0, 1)
in std.top {
  a := s at t
}
";
    let (p, errors, _) = gcs_core::library::parse_linked(doc);
    assert!(errors.is_empty(), "{errors:?}");
    let e = gcs_core::program::elaborate(&p);
    let said: Vec<&str> = e.diags.iter().map(|d| d.message.as_str()).collect();
    assert_eq!(said, ["`a` is declared twice; the first is at line 12"]);
}

/// The waterlines as rows of a list ([0.238]): each row's points `c`, its spline `w` over them,
/// and the sheet over the rows' splines.
const ROWS: &str = "unit mm
use std

param v: Scalar over (0, 1)

repeat row in [{z: 0mm, k: 1}, {z: 10mm, k: 1.2}, {z: 20mm, k: 1.4}, {z: 30mm, k: 1.3}] {
  repeat q in [(0mm, 5mm), (10mm, 8mm), (20mm, 6mm), (30mm, 0mm)] {
    c := fix((q.x, row.k * q.y, row.z)) point
  }
  w := spline(c)
}
side := spline(w)
";

/// **A block's copies stand wherever a list of names does** ([0.238]): `spline(c)` over a row's
/// points and `spline(w)` over the rows is the net written out by name, bit for bit.
#[test]
fn a_sheet_over_a_blocks_copies_is_the_sheet_written_out() {
    let rows = determined(&format!("{ROWS}{LEVEL}{HALF}"));
    let mut by_name = String::from("unit mm\nuse std\n\nparam v: Scalar over (0, 1)\n");
    for (i, k) in [1.0, 1.2, 1.4, 1.3].iter().enumerate() {
        for (j, (x, y)) in [(0, 5.0), (10, 8.0), (20, 6.0), (30, 0.0)].iter().enumerate() {
            by_name += &format!("c{i}{j} := fix(({x}mm, {k} * {y}mm, {}mm)) point\n", 10 * i);
        }
        by_name += &format!("w{i} := spline(c{i}0, c{i}1, c{i}2, c{i}3)\n");
    }
    let named = determined(&format!("{by_name}side := spline(w0, w1, w2, w3)\n{LEVEL}{HALF}"));
    let (a, b) = (volume(&rows, "hull"), volume(&named, "hull"));
    assert!(a > 1000.0, "{a}");
    assert_eq!(a, b);
}

/// **The copies an instance made are its own**: `spline(d.c)` is over them, and a member it does
/// not have is refused (E101).
#[test]
fn a_spline_over_an_instances_copies() {
    let doc = |member: &str| format!("unit mm\nuse std\ncomponent Dots(k: Scalar) gives (c: point) {{
  repeat q in [(0mm, 5mm), (10mm, 8mm), (20mm, 6mm), (30mm, 0mm)] {{
    c := fix((q.x, k * q.y, 0mm)) point
  }}
}}
d := Dots(k: 2)
s := spline(d.{member})\n");
    let e = determined(&doc("c"));
    let s = e.map.ent_named("s").unwrap();
    assert_eq!(s.kind, gcs_core::model::EntKind::Traced);
    assert_eq!(e.sketch.traced[s.i()].args.len(), 4);
    let e = build(&doc("nope"));
    assert!(e.errors().any(|d| d.code == Code::E101 && d.message.contains("`d.nope`")),
            "{:?}", e.diags);
    assert!(e.errors().all(|d| !d.message.contains('#')), "{:?}", e.diags);
}

/// `side`'s image across the front plane, and the hull the two close.
const SHELL: &str = "
other := side mirrored(front)
in lv {
  a := side at v
  b := other at v
  aft := line(a.k0, b.k0)
  f := face(a, b, aft)
}
hull := solid({ p | some v: p in f at v })
";

/// **A sheet mirrored by name shares the points held on the mirror** ([0.238]): the stem's, at
/// `y = 0`, are their own images, so the two sides close there with no seam; the hull is twice
/// the half the centre plane closes, and its box is its own reflection.
#[test]
fn a_mirrored_sheet_shares_the_points_held_on_the_mirror() {
    let e = determined(&format!("{ROWS}{LEVEL}{SHELL}"));
    let stem = LEVEL.replace("side.r0", "side.r3");
    let half = determined(&format!("{ROWS}{stem}
in lv {{
  sec := side at v
  o := fix((-30mm, 0mm)) point
  up := line(sec.k0, o)
  shut := line(o, sec.k3)
  f := face(sec, shut, up)
}}
hull := solid({{ p | some v: p in f at v }})
"));
    let (l, h) = (volume(&e, "hull"), volume(&half, "hull"));
    assert!((l - 2.0 * h).abs() <= 1e-9 * l, "{l} against twice {h}");
    for j in 0..3 {
        let (p, q) = (at(&e, &format!("a.k{j}")), at(&e, &format!("b.k{j}")));
        assert!((p[0] - q[0]).abs() < 1e-9 && (p[1] + q[1]).abs() < 1e-9
                    && (p[2] - q[2]).abs() < 1e-9, "k{j}: {p:?} and {q:?}");
    }
    // the stem is one point, `a`'s, and not two that agree
    assert!(e.map.ent_named("a.k3").is_some() && e.map.ent_named("b.k3").is_none());
}

/// A sheet mirrored before what it is over is the same sheet.
#[test]
fn a_mirrored_sheet_may_be_written_first() {
    let (first, rest) = ROWS.split_once("repeat row").unwrap();
    let shell = SHELL.replace("other := side mirrored(front)\n", "");
    let early = determined(&format!("{first}other := side mirrored(front)\nrepeat row{rest}\
                                     {LEVEL}{shell}"));
    let late = determined(&format!("{ROWS}{LEVEL}{SHELL}"));
    assert_eq!(volume(&early, "hull"), volume(&late, "hull"));
}

/// A sheet's items may be curves over a block's copies, declared one by one, and an image of one:
/// each waits for what it is over, in whatever order they are written.
#[test]
fn a_sheet_over_named_curves_over_copies() {
    let e = determined("unit mm\nuse std
in std.top {
  repeat q in [(0mm, 1mm), (1mm, 5mm), (5mm, 6mm), (9mm, 1mm)] { a := fix(q) point }
  low := spline(a)
}
repeat q in [(0mm, 1mm, 5mm), (1mm, 5mm, 5mm), (5mm, 6mm, 5mm), (9mm, 1mm, 5mm)] {
  b := fix(q) point
}
high := spline(b)
wall := spline(low, high)
image := low mirrored(front)
over := spline(image, low)
");
    for n in ["wall", "over"] {
        for j in 0..4 {
            assert!(e.map.ent_named(&format!("{n}.r{j}")).is_some(), "{n}.r{j}");
        }
    }
}

/// **A component draws a sheet's curve in a plane of its own** ([0.271]): `rail := side at v` in a
/// component's level, whose control points are held by three rows on two unknowns each, the third
/// saying that the curve lies in the level (`parts::stands_over`).  It was a false E109.  The
/// component's body, over its own running number, is the half the document's own statements make.
#[test]
fn a_component_draws_a_sheets_curve_in_a_plane_of_its_own() {
    let ours = WATERS.replace("param v: Scalar over (0, 1)\n", "");
    let e = determined(&format!(
        "{ours}{}component Half(of: group) {{
  param v: Scalar over (0, 1)
  lv := plane
  lv.u parallel(sense: same) std.x
  lv.v parallel(sense: same) std.y
  lv.origin in(t == v) of.side.r0
  in lv {{
    sec := of.side at v
    shut := line(sec.k3, sec.k0)
    f := face(sec, shut)
  }}
  hull := solid({{ p | some v: p in f at v }})
}}
side := spline(w0.c, w1.c, w2.c, w3.c)
h := Half({{side: side}})
", waters()));
    let by_hand = determined(&format!("{WATERS}{}side := spline(w0.c, w1.c, w2.c, w3.c)\n{LEVEL}{HALF}",
                                      waters()));
    let (got, want) = (volume(&e, "h.hull"), volume(&by_hand, "hull"));
    assert!((got - want).abs() < 1e-9 * want, "{got} against {want}");
}

/// **A place a sheet is read at may be found** ([0.271]): `port at s` with `s` unknown, read by
/// every rail of the sheet and by the point on one that finds it.  The rails are splines over one
/// basis, so they share the place (`infer::one_basis`), and the curve starts at the sheet where
/// `s`'s seed is (`entities::sheet_seeds`): the level 14.6 up a 20 high sheet is found from a
/// seed at 0.7, and the curve there is the sheet's.
#[test]
fn a_sheet_is_read_where_a_height_finds_it() {
    let ours = WATERS.replace("param v: Scalar over (0, 1)\n", "param s: Scalar hint(0.7)\n");
    let e = determined(&format!(
        "{ours}{}side := spline(w0.c, w1.c, w2.c, w3.c)
lv := plane(u: hint(dir: (1, 0, 0)), v: hint(dir: (0, 1, 0))) hint(origin: (0, 0, 14.6))
lv.u parallel(sense: same) std.x
lv.v parallel(sense: same) std.y
fix(origin == (0mm, 0mm, 14.6mm)) lv
in lv {{
  sec := side at s
}}
", waters()));
    let s = e.sketch.params[e.sketch.free_vars["s"] as usize].value;
    // the rails' heights are the waterlines', a cubic over one span: Bernstein's
    let z = |s: f64| {
        let r = 1.0 - s;
        3.0 * AT[1].0 * s * r * r + 3.0 * AT[2].0 * s * s * r + AT[3].0 * s * s * s
    };
    assert!((z(s) - 14.6).abs() < 1e-9, "at {s}, {} up", z(s));
    for k in ["sec.k0", "sec.k3"] {
        assert!((at(&e, k)[2] - 14.6).abs() < 1e-9, "{k} at {:?}", at(&e, k));
    }
}

/// **A contact with a sheet's curve starts on the span it is on** ([0.271]): a sheet over a short
/// curve low down and a curve ten times as long up it, read near the top, and a point six tenths
/// along the curve there, its place on it written nowhere.  The place is sought as the relation is
/// stated, where the curve has the lower one's control points and the point is past its end, and
/// sought again once the curve starts where the sheet is (`entities::sheet_seeds`): kept, the
/// contact was compiled on the last span, and the solve met the point on that span's cubic.
#[test]
fn a_contact_with_a_sheets_curve_starts_on_the_span_it_is_on() {
    let text = "\
unit mm
use std
use std.place (aligned)
keel := plane
keel aligned std.top
deck := plane
deck aligned std.top
fix(origin == (0mm, 0mm, 0mm)) keel
fix(origin == (0mm, 0mm, 20mm)) deck
in keel {
  repeat q in [(0mm, 0mm), (2mm, 1mm), (4mm, 2mm), (6mm, 2mm), (8mm, 1mm), (10mm, 0mm)] { a := fix(q) point }
  low := spline(a) knots [0, 0, 0, 0, 0.4, 0.7, 1, 1, 1, 1]
}
in deck {
  repeat q in [(0mm, 0mm), (20mm, 10mm), (40mm, 20mm), (60mm, 20mm), (80mm, 10mm), (100mm, 0mm)] { b := fix(q) point }
  high := spline(b) knots [0, 0, 0, 0, 0.4, 0.7, 1, 1, 1, 1]
}
skin := spline(low, high)
param s: Scalar hint(0.8)
lv := plane
lv aligned std.top
fix(origin == (0mm, 0mm, 18mm)) lv
in lv {
  water := skin at s
  p := fix(x == 40mm) point hint((40, 15))
  p in water
}
";
    let e = build(text);
    assert!(e.ok(), "{:?}", e.diags);
    let place = |sk: &gcs_core::model::Sketch| {
        let c = sk.constraints.iter().find(|c| c.kind == gcs_core::constraints::CKind::PointOnSpline).unwrap();
        let gcs_core::constraints::Arg::Param(t) = c.args[2] else { panic!("{:?}", c.args) };
        sk.params[t as usize].value
    };
    let starts = place(&e.sketch);
    let ends = place(&crate::common::solved(&e));
    assert!((0.4..0.7).contains(&ends), "the point ends at {ends}");
    assert!((0.4..0.7).contains(&starts), "it starts at {starts}, and ends at {ends}");
}

/// **A reading of a sheet ends where its block does** ([0.271]): `in lv { sec := side at v }` on
/// one line.  The number ran to the line's end, the brace with it, and the block never closed.
#[test]
fn a_sheets_curve_is_read_in_a_block_on_one_line() {
    let e = determined(&format!("{}{}side := spline(w0.c, w1.c, w2.c, w3.c)
lv := plane
lv.u parallel(sense: same) std.x
lv.v parallel(sense: same) std.y
lv.origin in(t == 0.5) side.r0
in lv {{ sec := side at 0.5 }}
", WATERS.replace("param v: Scalar over (0, 1)\n", ""), waters()));
    let z = 0.375 * (AT[1].0 + AT[2].0) + 0.125 * AT[3].0;
    assert!((at(&e, "sec.k0")[2] - z).abs() < 1e-9, "{:?}", at(&e, "sec.k0"));
}

/// **A component lofts a ruled sheet of its own**: its rails are lines, and a control point drawn in
/// the level says as many rows on one as on a spline's.  The foot's segment holds 21.6 (a cubic
/// Bézier's area under its chord), the rim's is it twice as large, the body between them their
/// frustum.
#[test]
fn a_component_lofts_a_ruled_sheet() {
    let e = determined("\
unit mm
use std
use std.place (aligned)
component Cup() gives (body: solid) {
  low := plane
  low aligned std.top
  high := plane
  high aligned std.top
  fix(origin == (0mm, 0mm, 0mm)) low
  fix(origin == (0mm, 0mm, 20mm)) high
  in low {
    repeat q in [(0mm, 0mm), (2mm, 4mm), (8mm, 4mm), (10mm, 0mm)] { a := fix(q) point }
    foot := spline(a)
  }
  in high {
    repeat q in [(0mm, 0mm), (4mm, 8mm), (16mm, 8mm), (20mm, 0mm)] { b := fix(q) point }
    rim := spline(b)
  }
  skin := spline(foot, rim)
  param v: Scalar over (0, 1)
  lv := plane
  lv aligned std.top
  lv.origin in(t == v) skin.r0
  in lv {
    sec := skin at v
    shut := line(sec.k3, sec.k0)
    f := face(sec, shut)
  }
  body := solid({ p | some v: p in f at v })
}
c := Cup()
");
    let got = volume(&e, "c.body");
    let want = 20.0 * 21.6 * (1.0 + 2.0 + 4.0) / 3.0;
    assert!((got - want).abs() < 1e-9 * want, "{got} against {want}");
}
