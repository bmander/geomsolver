//! **A loft between edges of unlike kinds** (#243, [0.379]): a sheet between a line and an arc, or
//! two arcs, `spline(ea, eb)`, both written over the arc's own weights, and `std.stations.Ruled`
//! over faces of such edges.  Its section is the cubic whose control points run straight from
//! one edge's to the other's, so every volume here is held to that curve's area integrated apart;
//! two lines are held to the statements `Ruled` was written in before, bit for bit.
use gcs_core::diagnose::{diagnose, DiagnoseOptions};
use gcs_core::program::{solid_diagnostics, Elaborated};

use crate::common::parsed::determined;
use crate::common::refused;

type P = (f64, f64);

const EXAMPLE: &str = include_str!("../../examples/lofts/square_to_arcs.sv");
const RULED: &str = "body := solid({ p | some s: p in std.stations.Ruled(square, round).f at s })\n";

/// A 20 mm square in `std.front` and `round`, drawn by `end` in a plane 30 on, leaning `lean`
/// degrees; then `loft`.
fn drawn(lean: f64, end: &str, loft: &str) -> String {
    let (sn, cs) = lean.to_radians().sin_cos();
    format!("unit mm\nuse std\nuse std.place (horizontal, vertical)\nuse std.stations\nend_plane := plane\n\
        fix(origin == (0mm, 30mm, 0mm)) end_plane\nfix(dir == (1, 0, 0)) end_plane.u\n\
        fix(dir == (0, {sn:?}, {cs:?})) end_plane.v\nin std.front {{\n  \
        a0 := fix((-10, -10)) point\n  a1 := fix((10, -10)) point\n  a2 := fix((10, 10)) point\n  \
        a3 := fix((-10, 10)) point\n}}\nin end_plane {{\n  o := fix((0, 0)) point\n{end}}}\n\
        square := face(a0, a1, a2, a3, -> close)\nround := face(c0, c1, c2, c3)\n\
        param s: Scalar over (0, 1)\n{loft}")
}

/// Four arcs of radius `r` between corners at `at` degrees, `b0` … and `c0` ….
fn arcs(r: f64, at: [f64; 4]) -> String {
    let points = at.iter().enumerate().map(|(k, a)| format!(
        "  b{k} := fix(({r:?} * cos({a:?}deg), {r:?} * sin({a:?}deg))) point\n"));
    points.chain((0..4).map(|k| format!("  c{k} := arc(o, b{k}, b{})\n", (k + 1) % 4))).collect()
}

/// An edge as the four control points it has over the weights of an arc turning `2h`.
fn line(a: P, b: P, h: f64) -> [P; 4] {
    let l = h.cos() / (1.0 + 2.0 * h.cos());
    let on = |t: f64| (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
    [a, on(l), on(1.0 - l), b]
}

fn arc(r: f64, from: f64, to: f64) -> [P; 4] {
    let h = (to - from) / 2.0;
    let k = 2.0 * h.sin() / (1.0 + 2.0 * h.cos());
    let (a, b) = ((r * from.cos(), r * from.sin()), (r * to.cos(), r * to.sin()));
    [a, (a.0 - k * a.1, a.1 + k * a.0), (b.0 + k * b.1, b.1 - k * b.0), b]
}

/// Twice the area the rational cubic over `q`, weights `1, w, w, 1`, sweeps about the origin:
/// `∮ x dy − y dx`, by Simpson's rule on 400 pieces.
fn swept(q: &[P; 4], w: f64) -> f64 {
    let at = |t: f64| {
        let s = 1.0 - t;
        let b = [s * s * s, 3.0 * s * s * t * w, 3.0 * s * t * t * w, t * t * t];
        let d = [-3.0 * s * s, 3.0 * s * (s - 2.0 * t) * w, 3.0 * t * (2.0 * s - t) * w, 3.0 * t * t];
        let sum = |c: &[f64; 4], f: fn(&P) -> f64| (0..4).map(|i| c[i] * f(&q[i])).sum::<f64>();
        let (n, m) = (b.iter().sum::<f64>(), d.iter().sum::<f64>());
        let (x, y) = (sum(&b, |p| p.0) / n, sum(&b, |p| p.1) / n);
        let (dx, dy) = ((sum(&d, |p| p.0) - m * x) / n, (sum(&d, |p| p.1) - m * y) / n);
        x * dy - y * dx
    };
    let n = 400;
    let sum: f64 = (0..=n).map(|k| at(k as f64 / n as f64)
        * if k == 0 || k == n { 1.0 } else if k % 2 == 1 { 4.0 } else { 2.0 }).sum();
    sum / (3.0 * n as f64)
}

/// The loft `h` high between edges paired as control points, each pair with half its arc's angle:
/// the section's control points run linearly, so its area is quadratic and Simpson's rule exact.
fn loft(h: f64, pairs: &[([P; 4], [P; 4], f64)]) -> f64 {
    let area = |s: f64| pairs.iter().map(|(a, b, half)| {
        let q = std::array::from_fn(|i| (a[i].0 + s * (b[i].0 - a[i].0),
                                         a[i].1 + s * (b[i].1 - a[i].1)));
        swept(&q, (1.0 + 2.0 * half.cos()) / 3.0) / 2.0
    }).sum::<f64>();
    h / 6.0 * (area(0.0) + 4.0 * area(0.5) + area(1.0))
}

const SQUARE: [P; 4] = [(-10.0, -10.0), (10.0, -10.0), (10.0, 10.0), (-10.0, 10.0)];

/// The square lofted 30 to four arcs of radius `r` between corners at `at` degrees.
pub fn square_to_arcs(r: f64, at: [f64; 4]) -> f64 {
    let pairs: Vec<_> = (0..4).map(|k| {
        let (a, mut b) = (at[k].to_radians(), at[(k + 1) % 4].to_radians());
        while b <= a { b += std::f64::consts::TAU }
        let half = (b - a) / 2.0;
        (line(SQUARE[k], SQUARE[(k + 1) % 4], half), arc(r, a, b), half)
    }).collect();
    loft(30.0, &pairs)
}

fn index(e: &Elaborated, name: &str) -> usize {
    e.sketch.solids.iter().position(|s| s.name == name).unwrap()
}

fn volume(e: &Elaborated) -> f64 {
    let x = e.sketch.exact_solid(index(e, "body")).unwrap_or_else(|m| panic!("{m}"));
    x.brep.check(1e-9 * x.brep.size()).unwrap_or_else(|k| panic!("{}", k.msg));
    gcs_core::brep::props::volume(&x.brep) / x.mm.powi(3)
}

fn near(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() <= 1e-9 * want.abs(), "{what}: {got} against {want}");
}

/// What is said of `src`'s solids once it is solved.
fn said(src: &str) -> String {
    let (p, errs) = crate::common::parse(src);
    assert!(errs.is_empty(), "{errs:?}");
    let mut e = gcs_core::program::elaborate(&p);
    assert!(e.errors().next().is_none(), "{:?}", e.diags);
    gcs_core::solve::solve(&mut e.sketch, Default::default());
    solid_diagnostics(&e.sketch, &e.map, &p).iter().map(|d| d.message.clone())
        .collect::<Vec<_>>().join("\n")
}

const EVEN: [f64; 4] = [-135.0, -45.0, 45.0, 135.0];

/// **A square to a circle drawn as four arcs**: the section's area integrated apart, its walls
/// rational nets that hold the square's side at one end and the circle at the other, and the
/// STEP file of them read back.
#[test]
fn a_square_is_lofted_to_four_arcs() {
    use gcs_core::brep::{geom::Surface, step, step_check, step_read};
    near(square_to_arcs(10.0, EVEN), 10777.247685, "the quadrature");
    let e = determined(EXAMPLE);
    near(volume(&e), square_to_arcs(10.0, EVEN), "the square to arcs");
    let x = e.sketch.exact_solid(index(&e, "body")).unwrap();
    let text = step::write(&x.brep, "body", 1e-4, step::Fit::Exact).unwrap();
    assert!(text.contains("RATIONAL_B_SPLINE_SURFACE"));
    step_check::verify(&text, &step_check::Solid::of(&x.brep)).unwrap();
    // the walls as the file states them
    let read = step_read::read(&text).unwrap_or_else(|e| panic!("{e:?}"));
    let mut rims = 0;
    let mut walls = 0;
    for f in read[0].brep.faces() {
        let Surface::BSpline(_, n) = &f.surface else { continue };
        assert!(n.is_rational(), "{}", f.name.joined());
        walls += 1;
        let [u, v] = n.domain();
        for (i, j) in (0..=40).flat_map(|i| (0..=20).map(move |j| (i as f64 / 40.0, j as f64 / 20.0))) {
            let p = n.point(u[0] + i * (u[1] - u[0]), v[0] + j * (v[1] - v[0]));
            // at the ends the edges themselves
            if p[1].abs() < 1e-9 {
                let off = (p[0].abs().max(p[2].abs()) - 10.0).abs();
                assert!(off < 1e-9, "{p:?} is off the square by {off}");
                rims += 1;
            } else if (p[1] - 30.0).abs() < 1e-9 {
                let off = (p[0].hypot(p[2]) - 10.0).abs();
                assert!(off < 1e-9, "{p:?} is off the circle by {off}");
                rims += 1;
            }
        }
    }
    assert_eq!(walls, 4);
    assert!(rims >= 2 * 4 * 21, "{rims}");
}

/// **The weight follows the angle the solve finds**: the arcs' corners held by chords, so each arc
/// turns as far as its chord says, no two alike and one past none of them written.
#[test]
fn an_arcs_weight_follows_its_solved_angle() {
    let chords = [14.0, 15.0, 13.5f64];
    let end: String = (0..4).map(|k| format!(
            "  b{k} := point hint((10 * cos({0}deg), 10 * sin({0}deg)))\n", 90 * k as i32 - 130))
        .chain((0..4).map(|k| format!("  c{k} := arc(o, b{k}, b{})\n", (k + 1) % 4))).collect();
    let src = drawn(0.0, &format!("{end}  radius(10) c0\n  b0 distance(14) b1\n  \
        b1 distance(15) b2\n  b2 distance(13.5) b3\n  h := line(b0, b1)\n  horizontal h\n"), RULED);
    let turn = chords.map(|c| 2.0 * (c / 20.0).asin().to_degrees());
    let first = -90.0 - turn[0] / 2.0;
    let at = [first, first + turn[0], first + turn[0] + turn[1], first + turn.iter().sum::<f64>()];
    near(volume(&determined(&src)), square_to_arcs(10.0, at), "arcs of the angles their chords say");
}

/// **Half a turn is a pair like any other**: the tangents at its ends never meet, and nothing in
/// the control points asks that they do.
#[test]
fn a_half_turn_is_lofted() {
    let at = [-90.0, 90.0, 130.0, 170.0];
    near(volume(&determined(&drawn(0.0, &arcs(10.0, at), RULED))), square_to_arcs(10.0, at), "half a turn");
}

/// **One face mixes kinds**: the square to a slot of two lines and two half turns, either face
/// first, the walls between two lines beside those between a line and an arc.
#[test]
fn a_square_is_lofted_to_a_slot_either_way() {
    let slot = "  q := fix((4, 0)) point\n  b0 := fix((-4, -6)) point\n  b1 := fix((4, -6)) point\n  \
        b2 := fix((4, 6)) point\n  b3 := fix((-4, 6)) point\n  c0 := line(b0, b1)\n  \
        c1 := arc(q, b1, b2)\n  c2 := line(b2, b3)\n  p := fix((-4, 0)) point\n  c3 := arc(p, b3, b0)\n";
    let turn = std::f64::consts::FRAC_PI_2;
    let half = |from: f64, x: f64| arc(6.0, from, from + 2.0 * turn).map(|p| (p.0 + x, p.1));
    let want = loft(30.0, &[
        (line(SQUARE[0], SQUARE[1], turn), line((-4.0, -6.0), (4.0, -6.0), turn), turn),
        (line(SQUARE[1], SQUARE[2], turn), half(-turn, 4.0), turn),
        (line(SQUARE[2], SQUARE[3], turn), line((4.0, 6.0), (-4.0, 6.0), turn), turn),
        (line(SQUARE[3], SQUARE[0], turn), half(turn, -4.0), turn),
    ]);
    let src = drawn(0.0, slot, RULED);
    near(volume(&determined(&src)), want, "to the slot");
    let back = src.replace("Ruled(square, round)", "Ruled(round, square)");
    near(volume(&determined(&back)), want, "from the slot");
}

/// **The arcs' free ends stay where they are drawn, and no row is said past the points' two**: the
/// slot's half turns held by their radii and an upright chord each, so a free end's other root is
/// the arc's own start.  With each inner control point held at `s` besides on its rail, a row its
/// plane implies, the whole was over-determined and solved as one, and the ends fell there.
#[test]
fn a_loft_does_not_move_the_arcs_it_is_drawn_from() {
    let slot = "  q := fix((4, 0)) point\n  b0 := fix((-4, -6)) point\n  b1 := fix((4, -6)) point\n  \
        b2 := point hint((5, 4))\n  b3 := point hint((-6, 5))\n  c0 := line(b0, b1)\n  \
        c1 := arc(q, b1, b2)\n  c2 := line(b2, b3)\n  p := fix((-4, 0)) point\n  c3 := arc(p, b3, b0)\n  \
        construction v1 := line(b1, b2)\n  vertical v1\n  construction v3 := line(b3, b0)\n  vertical v3\n";
    let mut e = determined(&drawn(0.0, slot, RULED));
    let at = |n: &str| e.sketch.point_xy(e.map.ent_named(n).unwrap().i());
    let ((x2, y2), (x3, y3)) = (at("b2"), at("b3"));
    assert!((x2 - 4.0).hypot(y2 - 6.0) < 1e-9 && (x3 + 4.0).hypot(y3 - 6.0) < 1e-9);
    assert_eq!(diagnose(&mut e.sketch, DiagnoseOptions::default()).n_said_twice, 0);
    // the same drawn in a component, its rows no more than its own unknowns take (E109)
    let src = drawn(0.0, slot, "");
    let (head, body) = src.split_at(src.find("end_plane := plane").unwrap());
    let part = determined(&format!("{head}component Duct() {{\n{body}{RULED}}}\nleft := Duct()\n"));
    let x = part.sketch.exact_solid(index(&part, "left.body")).unwrap_or_else(|m| panic!("{m}"));
    near(gcs_core::brep::props::volume(&x.brep) / x.mm.powi(3), volume(&e), "in a component");
}

/// Two rounds of radii 6 and 10 in arcs of the same angles are a frustum of a cone.
#[test]
fn arcs_of_one_angle_are_lofted() {
    let small = |at: [f64; 4]| {
        let inner = arcs(6.0, at).replace('b', "d").replace('c', "k").replace("kos", "cos")
            .replace("ark(o", "arc(oo");
        drawn(0.0, &arcs(10.0, EVEN), RULED)
            .replace("  a0 :=", &format!("  oo := fix((0, 0)) point\n{inner}  a0 :="))
            .replace("face(a0, a1, a2, a3, -> close)", "face(k0, k1, k2, k3)")
    };
    let frustum = 30.0 * std::f64::consts::PI / 3.0 * (36.0 + 60.0 + 100.0);
    near(volume(&determined(&small(EVEN))), frustum, "two rounds");
    let why = said(&small([-135.0, -55.0, 45.0, 135.0]));
    assert!(why.contains("takes arcs of one angle, and these turn 80° and 90°"), "{why}");
}

/// **What no such sheet is, is refused by name**: an arc past half a turn beside a line, faces
/// that lean, a whole circle, an edge in space, and a relation of the section's edge.
#[test]
fn what_no_sheet_between_unlike_edges_is_is_refused() {
    let why = said(&drawn(0.0, &arcs(10.0, [-90.0, 120.0, 140.0, 160.0]), RULED));
    assert!(why.contains("takes an arc of 180° at most, and this one turns 210°"), "{why}");
    let why = said(&drawn(20.0, &arcs(10.0, EVEN), RULED));
    assert!(why.contains("the two faces are not parallel") && why.contains("std.panels.Developable"),
            "{why}");
    let why = said(&drawn(0.0, &arcs(10.0, EVEN), "l0 := line(a0, a1)\nskin := spline(l0, c0)\n\
        st := plane\nfix(origin == (0, 15, 0)) st\nfix(dir == (1, 0, 0)) st.u\n\
        fix(dir == (0, 0.6, 0.8)) st.v\nq := point in st\nq coincident skin.r0\n\
        r := point in st\nr coincident skin.r3\nin st { side := skin at 0.5 }\n"));
    assert!(why.contains("is read in a plane parallel to the two edges', and this one leans"), "{why}");
    let circle = drawn(0.0, "  c := circle(o)\n  radius(10) c\n", RULED)
        .replace("face(c0, c1, c2, c3)", "face(c)");
    refused(&circle, "E080", "draw the whole circle of `round` as 4 arcs", "use std.stations");
    let pair = "l0 := line(a0, a1)\nskin := spline(l0, c)\n";
    refused(&circle.replace(RULED, pair), "E103", "`c` is a whole circle, which has no corner", "c");
    let space = "z := fix((0, 5, 40)) point\nz2 := fix((9, 0, 40)) point\nl := line(z, z2)\n\
        skin := spline(l, c0)\nin std.front { c := skin at 0.5 }\n";
    let space = drawn(0.0, &arcs(10.0, EVEN), space);
    refused(&space, "E062", "one of these is drawn in space", "skin := spline(l, c0)");
    let author = author("", "    m := point\n    m coincident side0\n");
    refused(&author, "E040", "a curve of the sheet between an arc and another edge", "side0");
}

/// The square to the four arcs by an author's own component, no word of the library's but the
/// plane: `held` stated in it, and `more` in its plane's block.
fn author(held: &str, more: &str) -> String {
    let each = |f: &dyn Fn(usize) -> String| (0..4).map(f).collect::<String>();
    let formals = each(&|k| format!("l{k}: line, k{k}: arc, "));
    let given = each(&|k| format!("m{k}, c{k}, "));
    let loft = format!("component Mine({formals}s: Scalar) {{\n{}  \
        st := std.stations.Across(skin0.r0, skin1.r0, skin2.r0, s: s)\n{held}  in st.n {{\n{}{more}  }}\n  \
        f := face(side0, side1, side2, side3)\n}}\n{}\
        body := solid({{ p | some s: p in Mine({}).f at s }})\n",
        each(&|k| format!("  skin{k} := spline(l{k}, k{k})\n")),
        each(&|k| format!("    side{k} := skin{k} at s\n")),
        each(&|k| format!("m{k} := line(a{k}, a{})\n", (k + 1) % 4)),
        given.trim_end_matches(", "));
    drawn(0.0, &arcs(10.0, EVEN), &loft)
}

/// **A point the block holds on a sheet's rail, in the plane its curve is read in, is the curve's
/// point there** — in any block, not the library's alone: the same solid either way, and no second
/// point drawn where one is.
#[test]
fn a_point_held_on_a_rail_is_the_curves() {
    let plain = determined(&author("", ""));
    let held = determined(&author("  q := point in st.n\n  q coincident skin0.r0\n", ""));
    near(volume(&plain), square_to_arcs(10.0, EVEN), "an author's own block");
    near(volume(&held), volume(&plain), "with a point held on a rail");
    // the point is one: it takes the place of the curve's, and adds none
    assert_eq!(held.sketch.points.len(), plain.sketch.points.len());
    // and one drawn on the rail in space, in no plane of the reading's, is its own
    let other = determined(&author("  q := point\n  q coincident(t == 0.25) skin0.r0\n", ""));
    near(volume(&other), volume(&plain), "with a point elsewhere on the rail");
    assert!(other.sketch.points.len() > plain.sketch.points.len());
}

/// `Ruled` as it was written before an arc could be a pair.
const BEFORE: &str = "component Before(a: face, b: face, s: Scalar) {
  cycle (ea, eb) in (a, b) {
    private construction rail := line(ea.p1, eb.p1)
    q := point in st.n
    q coincident rail
    in st.n {
      side := line(q, next.q)
    }
  }
  st := std.stations.Across(rail[0], rail[1], rail[2], s: s)
  f := face(side)
}
";

/// **Two lines are what they were**: the same unknowns, and the volume bit for bit, with the faces
/// parallel and with one leaning, where the section is cut where the plane meets the rails.
#[test]
fn faces_of_lines_are_lofted_as_they_were() {
    for lean in [0.0, 20.0] {
        let end = "  c0 := fix((0, -12)) point\n  c1 := fix((12, 0)) point\n  c2 := fix((0, 12)) point\n  \
                   c3 := fix((-12, 0)) point\n";
        let now = drawn(lean, end, RULED).replace("c2, c3)", "c2, c3, -> close)");
        let mut both = [now.clone(), format!("{}{BEFORE}", now.replace("std.stations.Ruled(", "Before("))]
            .map(|src| determined(&src));
        assert_eq!(volume(&both[0]).to_bits(), volume(&both[1]).to_bits(), "leaning {lean}");
        let [a, b] = both.each_mut().map(|e| {
            let d = diagnose(&mut e.sketch, DiagnoseOptions::default());
            (e.sketch.params.len(), e.sketch.constraints.len(), d.dof)
        });
        assert_eq!(a, b, "leaning {lean}");
    }
}
