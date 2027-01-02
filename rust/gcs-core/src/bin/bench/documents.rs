//! The documents the benchmark reads, apart from what times them: a module of the `bench` binary
//! and of the core's suite (`bench_documents`), which elaborates each, so one the language has moved
//! on from fails a test and not the next person to time something.

use gcs_core::fmath::Det;
pub const CONTACT: &str = include_str!("../../../../examples/spiral_bevel/contact.sv");
pub const BORES: &str = include_str!("../../../../examples/rounds/bores.sv");
pub const CONROD: &str = include_str!("../../../../examples/engine/conrod.sv");

/// `rounds/casting.sv` a rung at a time: as drawn, cored, and with each of its rounds more.
pub fn casting() -> Vec<(String, String)> {
    let text = include_str!("../../../../examples/rounds/casting.sv");
    let (head, rounds) = text.split_once("// the rounds, one a statement\n").expect("the rounds");
    let (plain, _) = head.split_once("// the cored hole").expect("the cored hole");
    let rounds: Vec<&str> = rounds.lines().filter(|l| !l.trim().is_empty()).collect();
    let mut rungs = vec![("as drawn".to_string(), plain.to_string()), ("cored".to_string(), head.to_string())];
    for k in 1..=rounds.len() {
        rungs.push((format!("{k} round(s)"), format!("{head}{}\n", rounds[..k].join("\n"))));
    }
    rungs
}

/// The shaper's run of bites, one every STEP degrees of the tool's turn.
pub fn bites(step: u32) -> String {
    BITES.replace("wheel := solid(blank)", &format!("step := {step}deg\nwheel := solid(blank)"))
}

const BITES: &str = "\
unit mm
use std
use std.place (vertical, coords)
use std.motion (turns)
use std.solids
use std.solids (cut)
in std.front {
  construction stem := vertical line(std.origin, hint((0, 10)))
  length(10mm) stem
  wc := point hint((-50, 0))
  std.origin distance(-50mm, along: u) wc
  construction spindle := vertical line(wc, hint((-50, 10)))
  length(10mm) spindle
}
in std.top {
  repeat 4 as k {
    a := point hint((30 * cos(90deg * k) - 4 * sin(90deg * k), 30 * sin(90deg * k) + 4 * cos(90deg * k)))
    b := point hint((30 * cos(90deg * k) + 4 * sin(90deg * k), 30 * sin(90deg * k) - 4 * cos(90deg * k)))
    c := point hint((4 * cos(90deg * k + 45deg) * sqrt(2), 4 * sin(90deg * k + 45deg) * sqrt(2)))
    a coords(du: 30mm * cos(90deg * k) - 4mm * sin(90deg * k), dv: 30mm * sin(90deg * k) + 4mm * cos(90deg * k)) std.top
    b coords(du: 30mm * cos(90deg * k) + 4mm * sin(90deg * k), dv: 30mm * sin(90deg * k) - 4mm * cos(90deg * k)) std.top
    c coords(du: 4mm * sqrt(2) * cos(90deg * k - 45deg), dv: 4mm * sqrt(2) * sin(90deg * k - 45deg)) std.top
  }
  plus := face(c[0], b[0], a[0], c[1], b[1], a[1], c[2], b[2], a[2], c[3], b[3], a[3], -> close)
  wo := point
  wo coincident wc
  rim := circle(center: wo) hint(r: 40)
  radius(40mm) rim
}
star := solid(std.solids.Prism(plus, from: -10mm, to: 0mm))
tool_turn := frame
tool_turn turns(1) stem
wheel_turn := frame
wheel_turn turns(-4 / 6) spindle
blank := solid(std.solids.Prism(face(rim), from: -8mm, to: -2mm))
wheel := solid(blank)
repeat round(540deg / step) as j {
  bite := star at(under: tool_turn, seen_from: wheel_turn) (j * step)
  bite cut wheel
}
";

/// **A four-bar's coupler curve held to `n` points**, its six lengths unknown: `n` contacts with
/// one traced curve, or `n` drawn copies of the linkage, each at a crank angle of its own.  The
/// points lie on the curve of the linkage 10, 35, 25 on a ground of 40, and the lengths start a
/// tenth over it.  Each copy starts drawn where its point is, as a person would draw it.
pub fn coupler(n: usize, traced: bool) -> String {
    let mut s = bar("param r: Length hint(11mm)
param l: Length hint(38.5mm)
param k: Length hint(27.5mm)
param g: Length hint(44mm)
param a: Length hint(19.25mm)
param h: Length hint(13.2mm)
", "o distance(g) q");
    let at: Vec<f64> = (0..n).map(|i| 15.0 + 360.0 * i as f64 / n as f64).collect();
    for (i, &t) in at.iter().enumerate() {
        let [_, _, (x, y)] = pose(t);
        s += &format!("  p{i} := fix(({x:.9}, {y:.9})) point\n");
        if !traced {
            s += &format!("  b{i} := Bar(o, q, u: hint({:.3}deg), {})\n  p{i} coincident b{i}.p\n",
                          t + 4.0, seat(t + 4.0));
        }
    }
    if traced {
        s += &format!("  drawn := Bar(o, q, u: t, {})\n}}\npath := trace(drawn.p over t)\n\
                       in std.front {{\n", seat(0.0));
        for (i, &t) in at.iter().enumerate() {
            s += &format!("  p{i} in path hint(t: {:.3}deg)\n", t + 4.0);
        }
    }
    s + "}\n"
}

/// **A point carried round a coupler curve**, every length given: on the trace, or on a copy of
/// the linkage, which states the way round its pins stand (`ccw`) or leaves it to its start.  The
/// point is `p0`.
pub fn ridden(traced: bool, stated: bool) -> String {
    let mut s = bar("r := 10\nl := 35\nk := 25\ng := 40\na := 17.5\nh := 12\n",
                    "o distance(g) q");
    let [_, _, (x, y)] = pose(0.0);
    s += &format!("  p0 := point hint(({x:.9}, {y:.9}))\n");
    if !stated {
        s = s.lines().filter(|l| !l.starts_with("  ccw(")).map(|l| format!("{l}\n")).collect();
    }
    s + &match traced {
        true => format!("  drawn := Bar(o, q, u: t, {})\n}}\npath := trace(drawn.p over t)\n\
                         in std.front {{\n  p0 in path hint(t: 0deg)\n}}\n", seat(0.0)),
        false => format!("  b0 := Bar(o, q, u: hint(0deg), {})\n  p0 coincident b0.p\n}}\n",
                         seat(0.0)),
    }
}

/// The crank pin, the rocker pin and the coupler's point of the linkage at crank angle `t`.
pub fn pose(t: f64) -> [(f64, f64); 3] {
    let (r, l, k, g, a, h) = (10.0, 35.0, 25.0, 40.0, 17.5, 12.0);
    let (sin, cos) = t.to_radians().dsin_cos();
    let b = (r * cos, r * sin);
    let (dx, dy): (f64, f64) = (g - b.0, -b.1);
    let d = dx.dhypot(dy);
    let x = (l * l - k * k + d * d) / (2.0 * d);
    let y = f64::sqrt(l * l - x * x);
    let c = (b.0 + (x * dx - y * dy) / d, b.1 + (x * dy + y * dx) / d);
    let e = ((c.0 - b.0) / l, (c.1 - b.1) / l);
    [b, c, (b.0 + a * e.0 - h * e.1, b.1 + a * e.1 + h * e.0)]
}

/// What a `Bar` is given besides its ground and its crank's angle: the lengths, and where its two
/// pins start.
fn seat(t: f64) -> String {
    let [b, c, _] = pose(t);
    format!("r: r, l: l, k: k, a: a, h: h, bx: {:.2}, by: {:.2}, cx: {:.2}, cy: {:.2}",
            b.0, b.1, c.0, c.1)
}

/// The linkage as a component, `lengths` before it, and its ground as `width` states it.
fn bar(lengths: &str, width: &str) -> String {
    format!("unit mm
use std
param t: Angle over (0deg, 360deg)
{lengths}component Bar(o: point, q: point, u: Angle, r: Length, l: Length, k: Length, a: Length,
              h: Length, bx: Length, by: Length, cx: Length, cy: Length)
    gives (p: point) {{
  datum := line(o, q)
  b := point hint((bx, by))
  crank := line(o, b)
  length(r) crank
  datum angle(u) crank
  c := point hint((cx, cy))
  coupler := line(b, c)
  length(l) coupler
  rocker := line(q, c)
  length(k) rocker
  m := point hint(((bx + cx) / 2, (by + cy) / 2))
  m in coupler
  b distance(a) m
  p := point hint(((bx + cx) / 2 - (cy - by) / 3, (by + cy) / 2 + (cx - bx) / 3))
  arm := line(m, p)
  arm perpendicular coupler
  length(h) arm
  ccw(b, q, c)
  ccw(b, c, p)
}}
in std.front {{
  o := fix((0, 0)) point
  q := point hint((40, 0))
  o level(v) q
  {width}
")
}

/// **Chains of `n` links**, each a rod folded at right angles on the last, the first held:
/// `copies` of them.  Pulling the loose end of one moves as many links as the pull unfolds.
pub fn chains(n: usize, copies: usize) -> String {
    let mut s = String::from("unit mm\nuse std\nin std.front {\n");
    for c in 0..copies {
        for i in 0..=n {
            let (x, y) = (5 * i, 100 * c + if i % 2 == 0 { 0 } else { 5 });
            s += &match i {
                0 => format!("  p{c}_0 := fix(({x}, {y})) point\n"),
                _ => format!("  p{c}_{i} := point hint(({x}, {y}))\n  p{c}_{} distance({}) p{c}_{i}\n",
                             i - 1, 50f64.sqrt()),
            };
        }
    }
    s + "}\n"
}
