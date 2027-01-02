//! **The foot of a rib whose rounded top comes down to it** (#1873): a rib, its sloping top's edges
//! rounded into its sides, unioned across a shaft that is a cylinder and then a cone.  Down the cone
//! the ball of the foot's fillet touches the top's round and not the rib's side, from just past the
//! cylinder's edge to the rib's low end, where the rib's end cuts the run off.
use crate::common::rounds::{exact, exported_volume, volume};
use crate::common::text::solved;

/// The issue's shaft and rib, the rib's top rounded 2 (`rounded`) or left sharp, then `rest`.
fn part(rounded: bool, rest: &str) -> String {
    let mut s = String::from("unit mm\nuse std\nuse std.solids (union)\nuse std.rounds (round)\n\
        in std.front {\n  \
          sec := step(v: 30mm) (back := line) -> step(u: 60mm) (side := line) ->\n    \
            step(u: 100mm, v: 20mm) (slope := line) -> step(v: 0mm) (end := line) ->\n    \
            step(u: 0mm) (axis_ := line) -> close\n  \
          web := step(u: 20mm, v: 10mm) (r4 := line) -> step(v: 45mm) (r0 := line) ->\n    \
            step(u: 90mm, v: 25mm) (top := line) -> step(v: 10mm) (r2 := line) -> close\n}\n\
        shaft := solid(std.solids.Revolution(face(sec), about: std.x))\n\
        rib := solid(std.solids.Prism(face(web), from: -4mm, to: 4mm))\n");
    if rounded {
        s += "rib.top round(r: 2mm) rib.near\nrib.top round(r: 2mm) rib.far\n";
    }
    s + "part := solid(shaft)\nrib union part\n" + rest
}

/// The volume `rest` adds to the part, built exactly.
fn added(rounded: bool, rest: &str) -> f64 {
    volume(&solved(&part(rounded, rest)), "part") - volume(&solved(&part(rounded, "")), "part")
}

/// What a ball of `r` rolled down the cone against the rib's side `y = 4` and the round of 2 its
/// top goes on into leaves unreached, by its definition alone: `x` along the shaft's axis, `z` up the
/// rib; the balls by their centres, each `r` off the cone and off the side or, past their seam, the
/// round; over each `(x, z)` between the balls' touches the column from the rib or the cone out to
/// the nearest ball, within the cylinder and short of the rib's end, as the faces its run ends on cut
/// it off.
fn unreached(r: f64) -> f64 {
    let (half, rim) = (4.0, 2.0);
    let (ca, sa) = (4.0 / 17f64.sqrt(), 1.0 / 17f64.sqrt());
    let (cb, sb) = (7.0 / 53f64.sqrt(), 2.0 / 53f64.sqrt());
    let cone = |x: f64| 30.0 - (x - 60.0) / 4.0;
    // how far a point stands past the seam, up the rib's top's normal
    let past = |x: f64, z: f64| (z - (25.0 - rim / cb + (90.0 - x) * 2.0 / 7.0)) * cb;
    // `y` a distance `d` out of the round's axis, or `flat` short of the seam
    let out = |h: f64, d: f64, flat: f64| if h <= 0.0 { flat } else { half - rim + (d * d - h * h).max(0.0).sqrt() };
    // each centre, and the `(x, z)` of its touches on the cone and on the rib
    let n = 7200;
    let balls: Vec<([f64; 3], [f64; 2], [f64; 2])> = (0..=n).map(|i| {
        let x = 57.0 + 36.0 * i as f64 / n as f64;
        let big = cone(x) + r / ca;
        let mut z = (big * big - (half + r).powi(2)).sqrt();
        for _ in 0..60 {
            z = (big * big - out(past(x, z), rim + r, half + r).powi(2)).sqrt();
        }
        let h = past(x, z);
        let onto = if h <= 0.0 { [x, z] } else { let k = h * r / (rim + r); [x - k * sb, z - k * cb] };
        ([x, out(h, rim + r, half + r), z], [x - r * sa, z * (big - r * ca) / big], onto)
    }).collect();
    let touch = |x: f64, of: &dyn Fn(usize) -> [f64; 2]| {
        let (mut lo, mut hi) = (0, n);
        while hi - lo > 1 {
            let m = (lo + hi) / 2;
            if of(m)[0] < x { lo = m } else { hi = m }
        }
        let ([a, p], [b, q]) = (of(lo), of(hi));
        p + (q - p) * (x - a) / (b - a)
    };
    let (nx, nz) = (400, 400);
    let dx = 31.0 / nx as f64;
    (0..nx).map(|i| {
        let x = 59.0 + (i as f64 + 0.5) * dx;
        let (low, high) = (touch(x, &|k| balls[k].1), touch(x, &|k| balls[k].2));
        let dz = (high - low) / nz as f64;
        let from = balls.partition_point(|b| b.0[0] < x - r);
        let to = balls.partition_point(|b| b.0[0] <= x + r);
        (0..nz).map(|j| {
            let z = low + (j as f64 + 0.5) * dz;
            let near = |k: usize| {
                let [cx, cy, cz] = balls[k].0;
                let q = r * r - (x - cx).powi(2) - (z - cz).powi(2);
                if q < 0.0 { f64::INFINITY } else { cy - q.sqrt() }
            };
            let k = (from..to).min_by(|&a, &b| near(a).total_cmp(&near(b))).unwrap();
            // (the least between the centres, by the parabola through the three about it)
            let (a, b, c) = (near(k - 1), near(k), near(k + 1));
            let bend = a - 2.0 * b + c;
            let ball = if bend.is_finite() && bend > 0.0 { b - (a - c).powi(2) / (8.0 * bend) } else { b };
            let rib = out(past(x, z), rim, half);
            let inner = rib.max((cone(x).powi(2) - z * z).max(0.0).sqrt());
            (ball.min((900.0 - z * z).max(0.0).sqrt()) - inner).max(0.0) * dz * dx
        }).sum::<f64>()
    }).sum()
}

/// The issue's document, its foot filleted all round by 1 and, as the issue has it, by 2: built exactly,
/// closed and sound, and as much added as its runs along the cylinder, down the cone on either side and
/// across the low end come to.  By 2 the top's rounds bring the low end's corners down to 0.744 off the
/// cone, where the ball touches it 1.51 off: refused (#1915), and now held by the end's edge (#1931,
/// `edge_held`, which measures that run).
#[test]
fn a_round_topped_ribs_foot_is_filleted_across_a_cylinder_and_a_cone() {
    for r in [1.0, 2.0] {
        let b = exact(&solved(&part(true, &format!("part.rib round(r: {r}mm) part.shaft\n"))), "part");
        b.check(1e-4).unwrap();
        let all = gcs_core::brep::props::volume(&b) - volume(&solved(&part(true, "")), "part");
        let runs: f64 = ["rib round(r: R) part.shaft.side", "rib.near round(r: R) part.shaft.slope",
            "rib.far round(r: R) part.shaft.slope", "rib.r2 round(r: R) part.shaft.slope"].iter()
            .map(|rest| added(true, &format!("part.{}\n", rest.replace('R', &format!("{r}mm"))))).sum();
        assert!((all - runs).abs() < 1e-5 * runs, "{r}: {all} added all round, {runs} by its runs");
    }
}

/// The run down the cone alone, on either side, against its ball's definition: at 2 its touch is
/// past the seam from end to end, at 1 from partway down.
#[test]
fn a_round_topped_ribs_foot_down_a_cone_is_its_balls_envelope() {
    for r in [2.0, 1.0] {
        let want = unreached(r);
        for side in ["near", "far"] {
            let took = added(true, &format!("part.rib.{side} round(r: {r}mm) part.shaft.slope\n"));
            assert!((took - want).abs() < 2e-5 * want, "{side} at {r}: {took} added, {want} by its balls");
        }
    }
}

/// What built before still does: the rib's top left sharp, its foot rounded 1, and rounded 2
/// against the cylinder alone, each to the volume it had.
#[test]
fn the_feet_beside_it_are_as_they_were() {
    for (rounded, rest, want) in [
        (false, "part.rib round(r: 2mm) part.shaft\n", 253072.541489),
        (true, "part.rib round(r: 1mm) part.shaft\n", 252884.130195),
        (true, "part.rib round(r: 2mm) part.shaft.side\n", 252911.936450),
    ] {
        let got = volume(&solved(&part(rounded, rest)), "part");
        assert!((got - want).abs() < 1e-3, "{rest}: {got}, {want} before");
    }
}

/// A rib down onto a barrel of 40, its top ending at `end`, `rib.top`'s edges rounded by `rounds`, and
/// the foot of `on` all round it (#1886).
pub fn flush(end: &str, rounds: &str, on: &str) -> String {
    format!("unit mm\nuse std\nuse std.solids (union)\nuse std.rounds (round)\n\
        in std.front {{\n  \
          sec := step(v: 40mm) (n0 := line) -> step(u: 140mm) (side := line) ->\n    \
            step(v: 0mm) (n1 := line) -> step(u: 0mm) (ax := line) -> close\n  \
          web := step(u: 40mm, v: 0mm) (r0 := line) -> step(v: 80mm) (r1 := line) ->\n    \
            step({end}) (top := line) -> step(v: 0mm) (end := line) -> close\n}}\n\
        nose := solid(std.solids.Revolution(face(sec), about: ax))\n\
        rib := solid(std.solids.Prism(face(web), from: -4mm, to: 4mm))\n{rounds}\
        body := solid(nose)\nrib union body\n{on} round(r: 2mm) body.nose\n")
}

pub const TOP: &str = "rib.top round(r: 2mm) rib.near\nrib.top round(r: 2mm) rib.far\n";

/// Why `src`'s `body` is refused.
fn refusal(src: &str) -> String { crate::common::rounds::refused(&solved(src), "body") }

/// **A rib ending flush on the barrel is told so, its top rounded or not** (#1886): the end named, and
/// how far it stands off the barrel; nothing of run sections, nor of naming the rounds, which moves
/// nothing (named, it is refused the same).
#[test]
fn a_foot_round_a_flush_rib_names_the_ribs_end() {
    let sharp = refusal(&flush("u: 100mm, v: 40mm", "", "body.rib"));
    assert!(sharp.contains("larger than `rib.end` can hold") && sharp.contains("with `rib.top` 0mm off `nose.side`"), "{sharp}");
    let named = TOP.replacen("rib.top", "p := rib.top", 1).replace("\nrib.top", "\nq := rib.top");
    for (end, off) in [("u: 100mm, v: 40mm", "0.05"), ("u: 100mm, v: 40.3mm", "0.35")] {
        for rounds in [TOP, &named] {
            let why = refusal(&flush(end, rounds, "body.rib"));
            assert!(why.contains("where `rib.end` cuts its run off"), "{why}");
            assert!(why.contains(&format!("stands no more than {off}")) && why.contains("mm off `nose.side`"), "{why}");
            assert!(!why.contains("section") && !why.contains("name each of those statements"), "{why}");
        }
    }
}

/// **A rib ending lower than the ball's touch is filleted to its end's edge, its top rounded or not**
/// (#1906, #1931, #1969): a ball in the corner of the barrel and `rib.end`, 0.5 proud, touches the end's plane 2 up,
/// where there is no rib, and rests on its top edge.  The rounds of a rounded top bring that edge down to
/// nothing at the run's own ends, where the ball goes on over them at its own section.  Each as much as its balls
/// leave, worked out without the kernel: `cad-kernel`'s `runs_out::by_balls` for the end's foot, and for the foot all
/// round that, the heel's run by itself, and the two sides' with the rounds they go on into (integrated apart,
/// numpy, over columns square to the side, cut off at the end's plane).
#[test]
fn a_foot_round_a_rib_half_proud_is_held_by_its_edge_its_top_rounded_or_not() {
    let low = "u: 100mm, v: 40.5mm";
    let at = |rounds: &str, on: &str, r: f64| flush(low, rounds, on).replace(&format!("{on} round(r: 2mm)"), &format!("{on} round(r: {r}mm)"));
    let held = |on: &str, r: f64| volume(&solved(&at("", on, r)), "body");
    assert!(held("body.rib.end", 0.4) > held("body.rib.end", 0.2));
    let bare = volume(&solved(&flush(low, "", "body.rib").replace("body.rib round(r: 2mm) body.nose\n", "")), "body");
    let end = held("body.rib.end", 2.0) - bare;
    let want = crate::overhangs::past_the_end(2.0);
    assert!((end - want).abs() < 3e-5, "{end}, {want} by its balls");
    assert!(held("body.rib", 2.0) > held("body.rib.end", 2.0));
    // the end upright, and leaning out over its foot from `u: 80` on the axis
    for (lean, runs) in [(false, [(0.2, 0.056374, 0.394009), (0.4, 0.218174, 1.561852), (2.0, 1.377156, 36.386214)]),
        (true, [(0.2, 0.161265, 0.393575), (0.4, 0.584951, 1.560236), (2.0, 1.892841, 36.358791)])] {
        let doc = |on: &str, r: f64| {
            let src = at(TOP, on, r);
            if lean { src.replace("step(v: 0mm) (end := line)", "step(u: 80mm, v: 0mm) (end := line)") } else { src }
        };
        let bare = volume(&solved(&doc("body.rib", 2.0).replace("body.rib round(r: 2mm) body.nose\n", "")), "body");
        let added = |on: &str, r: f64| volume(&solved(&doc(on, r)), "body") - bare;
        for (r, end, side) in runs {
            // (written, and no face of it thinner than the file's tolerance)
            let got = exported_volume(&doc("body.rib.end", r), "body") - bare;
            assert!((got - end).abs() < 1e-5, "{lean} {r}: {got}, {end} by its balls");
            let (all, heel) = (added("body.rib", r), added("body.rib.r1", r));
            let want = end + heel + 2.0 * side;
            assert!((all - want).abs() < 1e-4, "{lean} {r}: {all} all round, {want} by its balls");
        }
    }
}

/// **A chamfer there is refused, and says that no leg would fit** (#1969): a chamfer states its legs, and the end's edge
/// comes down to the barrel itself at the run's ends.
#[test]
fn a_chamfer_at_an_end_that_comes_to_nothing_says_no_leg_fits() {
    for leg in ["0.1mm", "2mm"] {
        let src = flush("u: 100mm, v: 40.5mm", TOP, "body.rib.end").replace("(round)", "(round, chamfer)")
            .replace("body.rib.end round(r: 2mm)", &format!("body.rib.end chamfer({leg})"));
        let why = refusal(&src);
        assert!(why.contains("its flat is wider than `rib.end` can hold")
            && why.contains("no leg on `rib.end` would fit, however short, where it comes down to `nose.side`"), "{leg}: {why}");
    }
}

/// The rib's end standing 2 proud, a window through the rib under the foot's ball: the run is refused at
/// its seam, and the end, which the ball clears, is not blamed.
#[test]
fn a_foot_refused_for_a_window_in_the_rib_does_not_blame_its_end() {
    let window = "in std.front {\n  h := step(u: 60mm, v: 41mm) line -> step(v: 45mm) line -> step(u: 66mm) line ->\n    \
        step(v: 41mm) line -> close\n}\nhole := solid(std.solids.Prism(face(h), from: -10mm, to: 10mm))\n";
    let src = flush("u: 97mm, v: 42mm", TOP, "body.rib").replace("(union)", "(union, cut)")
        .replace("rib union body\n", &format!("rib union body\n{window}hole cut body\n"));
    let why = refusal(&src);
    assert!(why.contains("no one section joins the run to the piece going on") && !why.contains("rib.end"), "{why}");
}

/// The same rib ending 10 inside the barrel builds as it did, and ending 2 proud, its top sharp; its top
/// rounded, the end's corners come down to the barrel under the ball, which goes on over the rounds well past the
/// rib's sides (#1969): what the balls leave, as above.
#[test]
fn a_foot_round_a_rib_ending_clear_of_flush_is_built() {
    for (end, rounds, want) in [("u: 97mm, v: 42mm", "", 713408.863804), ("u: 115mm, v: 30mm", TOP, 713305.267664)] {
        let got = volume(&solved(&flush(end, rounds, "body.rib")), "body");
        assert!((got - want).abs() < 1e-5, "{end}: {got}, {want} before");
    }
    let proud = |on: &str| volume(&solved(&flush("u: 97mm, v: 42mm", TOP, on)), "body");
    let bare = volume(&solved(&flush("u: 97mm, v: 42mm", TOP, "body.rib").replace("body.rib round(r: 2mm) body.nose\n", "")), "body");
    let end = proud("body.rib.end") - bare;
    assert!((end - 6.783976).abs() < 3e-4, "{end}, 6.783976 by its balls");
    let all = proud("body.rib") - bare;
    let want = end + proud("body.rib.r1") - bare + 2.0 * 35.535937;
    assert!((all - want).abs() < 1e-4, "{all} all round, {want} by its balls");
}
