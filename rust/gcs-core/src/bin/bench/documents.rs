//! The documents the benchmark reads, apart from what times them: a module of the `bench` binary
//! and of the core's suite (`bench_documents`), which elaborates each, so one the language has moved
//! on from fails a test and not the next person to time something.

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
