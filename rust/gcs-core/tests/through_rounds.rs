//! **A tool through everything cuts a body whose fillet is a ball rolled** (#1891): the ball is
//! rolled on what the body's other terms leave, the tool's cut among them, so the round waits on the
//! tool and is none of the material the tool is ended by.  Each case is held to the same drawing
//! with a tool that states its ends, well past everything, whichever is written first.
use gcs_core::brep::{export, props::volume, sweep::Say};
use gcs_core::program::Elaborated;

use crate::common::{ent, text::solved};

/// A block 40 square and 20 high, a boss `p` leaning out of it, and a line `spin` up through
/// (16.7, 14.3), a quarter turn about which carries the drill at (8, 8) to (23, 5.6): through the
/// fill at the boss's foot, clear of the boss.
pub const DRAWN: &str = "unit mm\nuse std\nuse std.solids (cut, union)\nuse std.sets\n\
    use std.rounds (round)\nuse std.motion (turns)\nin std.top {\n\
    loop := step(u: 40mm, v: 0mm) (r := line) -> step(v: 40mm) (b := line) ->\n\
    step(u: 0mm) (l := line) -> step(v: 0mm) (f := line) -> close\n\
    c := point hint((8mm, 8mm))\nfix((8mm, 8mm)) c\nhole := circle(center: c)\nradius(3mm) hole\n}\n\
    so := point hint((16.7, 14.3, 0))\nst := point hint((16.7, 14.3, 1))\n\
    fix((16.7, 14.3, 0)) so\nfix((16.7, 14.3, 1)) st\nspin := line(so, st)\n\
    turn := frame\nturn turns(1) spin\n\
    part := solid(std.solids.Prism(face(loop), from: 0mm, to: 20mm))\n";

const ROUND: &str = "part.p round(r: 1mm) part.near\n";
pub const THROUGH: &str = "construction drill := solid(std.solids.Through(face(hole)))\n";
pub const ENDED: &str = "construction drill := solid(std.solids.Prism(face(hole), from: -200mm, to: 200mm))\n";

const SILENT: Say = Say { stage: &|_| {}, mark: &|_| {} };

/// A boss `name` of radius 4 from `(x, y, 10)` to `(to, y, 30)`, standing on `part`.
fn boss(name: &str, [x, y]: [f64; 2], to: f64) -> String {
    format!("{name}a := point hint(({x}, {y}, 10))\n{name}b := point hint(({to}, {y}, 30))\n\
        fix(({x}, {y}, 10)) {name}a\nfix(({to}, {y}, 30)) {name}b\n{name}x := line({name}a, {name}b)\n\
        {name} := solid({{ q | q in std.sets.Cylinder({name}x, r: 4mm); \
        {name}a distance(in: (0mm, 40mm), along: {name}x) q }})\n{name} union part\n")
}

fn leaning() -> String { format!("{DRAWN}{}", boss("p", [20.0, 10.0], 26.0)) }

/// The volume of `name`, a valid solid, as the kernel's export builds it and as a reader of its
/// faces does.
pub fn built(e: &Elaborated, name: &str) -> f64 {
    let i = ent(e, name).i();
    let b = export::exact(&e.sketch, i, None, None, &SILENT)
        .unwrap_or_else(|m| panic!("`{name}` exported: {m}")).solid;
    b.check(1e-9 * b.size()).unwrap();
    let read = e.sketch.exact_solid(i).unwrap_or_else(|m| panic!("`{name}`: {m}"));
    let (v, w) = (volume(&b), volume(&read.brep));
    assert!((v - w).abs() < 1e-6 * v, "`{name}`: {v} exported, {w} read");
    v
}

/// The drill all that is within a cylinder, a set with no end that is no prism (#1968).
const ENDLESS: &str = "drt := point hint((8, 8, 1))\nfix((8, 8, 1)) drt\ndrl := line(c, drt)\n\
    construction drill := solid({ q | q in std.sets.Cylinder(drl, r: 3mm) })\n";

/// `name` of `drawn`, the drill going through everything in it, as with the drill that has ends; and
/// as with a cylinder that has none.
pub fn as_with_ends(drawn: &str, name: &str) -> f64 {
    assert!(drawn.contains(THROUGH));
    let [through, ended, endless] =
        [THROUGH, ENDED, ENDLESS].map(|drill| built(&solved(&drawn.replace(THROUGH, drill)), name));
    assert!((through - ended).abs() < 1e-7 * ended, "`{name}`: {through} against {ended}\n{drawn}");
    assert!((endless - ended).abs() < 1e-7 * ended, "`{name}`: {endless} of a cylinder against {ended}\n{drawn}");
    through
}

/// The issue's document, the round written before the cut and after it; and a second boss leaning
/// the other way, whose fill is built as one with the first's.
#[test]
fn a_drill_through_everything_cuts_a_body_with_a_rolled_round() {
    let one = leaning();
    for lines in [format!("{ROUND}drill cut part\n"), format!("drill cut part\n{ROUND}")] {
        let v = as_with_ends(&format!("{one}{THROUGH}{lines}"), "part");
        assert!((v - 32926.739).abs() < 1e-3, "{v}");
    }
    let two = format!("{one}{}{THROUGH}{ROUND}part.p2 round(r: 1mm) part.near\ndrill cut part\n",
                      boss("p2", [28.0, 30.0], 22.0));
    as_with_ends(&two, "part");
}

/// A copy of the drill a motion places, alone and beside the drill it is a copy of; and beside a
/// round that is no rolled ball, an upright boss's, whose body the copy's key was read through
/// without end too.
#[test]
fn a_placed_copy_of_the_drill_cuts_a_body_with_a_round() {
    let copy = "moved := drill at(under: turn) 90deg\nmoved cut part\n";
    let upright = format!("{DRAWN}{}", boss("p", [30.0, 25.0], 30.0));
    let slant = format!("{DRAWN}{}", boss("p", [30.0, 25.0], 32.0));
    for drawn in [upright, slant] {
        let alone = as_with_ends(&format!("{drawn}{THROUGH}{ROUND}{copy}"), "part");
        let both = as_with_ends(&format!("{drawn}{THROUGH}{ROUND}{copy}drill cut part\n"), "part");
        let bore = std::f64::consts::PI * 9.0 * 20.0;
        assert!((alone - both - bore).abs() < 1e-6 * alone, "{alone} less one bore, {both}");
    }
}

/// One drill through two bodies, one with the round: each is built, the other alone too, whose
/// recipe holds nothing of the body the round is rolled on.
#[test]
fn a_drill_through_two_bodies_reads_no_round_of_the_other() {
    let drawn = format!("{}{THROUGH}{ROUND}drill cut part\n\
        other := solid(std.solids.Prism(face(loop), from: -30mm, to: -25mm))\ndrill cut other\n", leaning());
    let v = as_with_ends(&drawn, "part");
    assert!((v - 32926.739).abs() < 1e-3, "{v}");
    let other = as_with_ends(&drawn, "other");
    let want = 5.0 * (1600.0 - 9.0 * std::f64::consts::PI);
    assert!((other - want).abs() < 1e-9 * want, "{other} against {want}");
}

/// **It goes through a fill it cuts.**  A body made of the rounded one is cut with its fills in
/// place: by the drill that cut the first body too, whose round then waits on the drill the second
/// body's material ends; and by a copy of it standing in the fill, which takes more than the bore
/// through the block alone.  The round is written before the drill's first cut and after it.
#[test]
fn a_drill_goes_through_the_fill_of_a_body_beneath() {
    let cap = "cap := solid(std.solids.Prism(face(loop), from: -5mm, to: 1mm))\ncap union whole\n";
    for lines in [format!("{ROUND}drill cut part\n"), format!("drill cut part\n{ROUND}")] {
        let base = format!("{}{THROUGH}{lines}whole := solid(part)\n", leaning());
        as_with_ends(&format!("{base}{cap}drill cut whole\n"), "whole");
        let part = built(&solved(&base), "part");
        let whole = as_with_ends(&format!("{base}moved := drill at(under: turn) 90deg\nmoved cut whole\n"), "whole");
        let sharp = as_with_ends(&format!("{base}moved := drill at(under: turn) 90deg\nmoved cut whole\n")
            .replace(ROUND, ""), "whole");
        let plain = built(&solved(&base.replace(ROUND, "")), "part");
        assert!(part - whole > plain - sharp + 0.1, "{} of the fill's body, {} of the sharp one's",
                part - whole, plain - sharp);
    }
}

/// **And through what reaches beyond the rest**: the block raised 50 over its top, past the boss, read
/// off the body's own faces as a round is, so it goes on late, and no ball rolled; so it is material
/// the drill is ended by.  A drill through a body made of it goes through its whole height, whether it
/// cut the body beneath too or not, and whichever of the two is written first.
#[test]
fn a_drill_goes_through_a_late_term_beyond_the_rest_of_the_body() {
    let raised = "raised := solid({ q | q not in part.low.near.side; q distance(<= 50mm, side: outside) part.low.near\n\
        q in part.low.l.side; q in part.low.r.side; q in part.low.f.side; q in part.low.b.side })\n\
        raised union part\n";
    let drawn = leaning().replace("part := solid(std", "low := solid(std").replace("p := solid(", "part := solid(low)\np := solid(");
    let round = ROUND.replace("part.near", "part.low.near");
    let want = 70.0 * (1600.0 - std::f64::consts::PI * 9.0);
    for lines in [format!("{round}{raised}"), format!("{raised}{round}drill cut part\n"), format!("drill cut part\n{round}{raised}")] {
        let v = as_with_ends(&format!("{drawn}{THROUGH}{lines}whole := solid(part)\ndrill cut whole\n"), "whole");
        assert!((v - want).abs() < 1e-6 * v, "{v} against {want}\n{lines}");
    }
}

/// **A roll through everything** (#271) reads the same material: a ball turned through the block
/// and out of it, as over a stated roll that reaches further; and through a second body beside, whose
/// graph holds nothing of the body the round is rolled on.
#[test]
fn a_roll_through_everything_cuts_beside_a_rolled_round() {
    let ball = "mo := point hint((48, 30, 0))\nmt := point hint((48, 30, 1))\nfix((48, 30, 0)) mo\n\
        fix((48, 30, 1)) mt\nmid := line(mo, mt)\nwheel := frame\nwheel turns(1) mid\n\
        tc := point hint((38, 30, 20))\nfix((38, 30, 20)) tc\nball := std.sets.Ball(tc, r: 3mm)\n\
        construction tool := solid(ball)\n\
        construction removal := solid({ p | some t: p in tool at(under: wheel) t })\n";
    let beside = "slab := solid(std.solids.Prism(face(loop), from: 22mm, to: 30mm))\n\
        other := solid(slab)\nremoval cut other\n";
    let drawn = format!("{}{ball}{ROUND}removal cut part\n{beside}", leaning());
    let stated = drawn.replace("some t:", "some t in (-90deg, 90deg):");
    for name in ["part", "other"] {
        let [through, over] = [&drawn, &stated].map(|s| {
            let e = solved(s);
            let x = export::exact(&e.sketch, ent(&e, name).i(), None, None, &SILENT)
                .unwrap_or_else(|m| panic!("`{name}`: {m}"));
            volume(&x.solid)
        });
        assert!((through - over).abs() < 1e-6 * over, "`{name}`: {through} against {over}");
    }
}

/// The picture of the body is evaluated, where it was refused for what was not built before it.
#[test]
fn the_body_is_drawn() {
    let e = solved(&format!("{}{THROUGH}{ROUND}drill cut part\n", leaning()));
    let x = e.sketch.evaluated_solid(ent(&e, "part").i(), gcs_core::solid::ApproximationPolicy::Mesh).unwrap();
    let v = x.volume();
    assert!((v - 32926.739).abs() < 0.01 * v, "{v}");
}
