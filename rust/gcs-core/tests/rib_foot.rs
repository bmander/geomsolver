//! **The foot of a rib whose rounded top comes down to it** (#1873): a rib, its sloping top's edges
//! rounded into its sides, unioned across a shaft that is a cylinder and then a cone.  Down the cone
//! the ball of the foot's fillet touches the top's round and not the rib's side, from just past the
//! cylinder's edge to the rib's low end, where the rib's end cuts the run off.
use crate::common::rounds::{exact, volume};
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

/// The issue's document: the foot filleted all round, built exactly, closed and sound, and as much
/// added as its runs along the cylinder, down the cone on either side and across the low end come to.
#[test]
fn a_round_topped_ribs_foot_is_filleted_across_a_cylinder_and_a_cone() {
    let e = solved(&part(true, "part.rib round(r: 2mm) part.shaft\n"));
    let b = exact(&e, "part");
    b.check(1e-4).unwrap();
    let all = gcs_core::brep::props::volume(&b) - volume(&solved(&part(true, "")), "part");
    let runs: f64 = ["part.rib round(r: 2mm) part.shaft.side\n", "part.rib.near round(r: 2mm) part.shaft.slope\n",
        "part.rib.far round(r: 2mm) part.shaft.slope\n", "part.rib.r2 round(r: 2mm) part.shaft.slope\n"].iter()
        .map(|rest| added(true, rest)).sum();
    assert!((all - runs).abs() < 1e-5 * runs, "{all} added all round, {runs} by its runs");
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
