//! **A fillet held by the edge its face ends at** (#1931): where a face is too low for the ball to touch,
//! the ball rests on the edge the face ends at, and the fill stops there.  Each solid is built exactly, the
//! gate holding it to its field, and measured against what its balls leave, found without the program.
use crate::common::rounds::{exact, refused, volume};
use crate::common::{ent, text::solved};
use gcs_core::brep::{geom::V, props, topo::Brep};
use gcs_core::solid::MaterialField;
use std::f64::consts::{PI, TAU};

const HEAD: &str = "unit mm\nuse std\nuse std.solids (union, cut)\nuse std.rounds (round, chamfer)\n";

/// The area of `b`'s faces on the plane through `o` that look against `n`: the back of what stands past
/// that plane, bare in the air.
pub fn bare_back(b: &Brep, o: V, n: V) -> f64 {
    let dot = |a: V, b: V| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    b.faces().iter().filter(|f| f.surface.kind() == "plane" && f.surface.implicit(o).abs() < 1e-6
        && dot(f.outward_gradient(o), n) < -(1.0 - 1e-9)).map(|f| props::area(b, f)).sum()
}

/// What lies under a ball of `r` standing on a floor and held by an edge `h` up, from the wall to its
/// touch: its centre `d = √(r² − (r − h)²)` out.
pub fn under(r: f64, h: f64) -> f64 {
    let d = (r * r - (r - h).powi(2)).sqrt();
    r * d - 0.5 * (d * (r - h) + r * r * (d / r).asin())
}

/// The issue's shaft, a cylinder and then a cone, its rib's top rounded 2, and the foot by `rest`.
fn shaft(rest: &str) -> String {
    format!("{HEAD}in std.front {{\n  \
          sec := step(v: 30mm) (back := line) -> step(u: 60mm) (side := line) ->\n    \
            step(u: 100mm, v: 20mm) (slope := line) -> step(v: 0mm) (end := line) ->\n    \
            step(u: 0mm) (axis_ := line) -> close\n  \
          web := step(u: 20mm, v: 10mm) (r4 := line) -> step(v: 45mm) (r0 := line) ->\n    \
            step(u: 90mm, v: 25mm) (top := line) -> step(v: 10mm) (r2 := line) -> close\n}}\n\
        shaft := solid(std.solids.Revolution(face(sec), about: std.x))\n\
        rib := solid(std.solids.Prism(face(web), from: -4mm, to: 4mm))\n\
        rib.top round(r: 2mm) rib.near\nrib.top round(r: 2mm) rib.far\n\
        part := solid(shaft)\nrib union part\n{rest}\n")
}

/// **The issue's document**: by 2 its foot is built all round, nothing of it bare past the rib's end.  Its
/// low end's fill is what the balls leave there: each on the cone and as near the end's outline — flat
/// between two quarter ellipses — as its radius, integrated by a program apart (numpy, over rows square
/// to the end, doubled until it held to 2e-5): 3.77371.
#[test]
fn a_rib_whose_rounds_bring_its_end_down_to_a_cone_is_filleted_by_two() {
    let bare = volume(&solved(&shaft("")), "part");
    let end = volume(&solved(&shaft("part.rib.r2 round(r: 2mm) part.shaft.slope")), "part") - bare;
    // (the two bodies are measured to some 1e-9 of theirs)
    assert!((end - 3.77371).abs() < 2e-9 * bare, "{end}");
    let b = exact(&solved(&shaft("part.rib round(r: 2mm) part.shaft")), "part");
    b.check(1e-4).unwrap();
    let back = bare_back(&b, [90.0, 0.0, 23.0], [1.0, 0.0, 0.0]);
    assert!(back < 1e-6, "{back} bare past the rib's end");
    let runs: f64 = ["part.rib round(r: 2mm) part.shaft.side", "part.rib.near round(r: 2mm) part.shaft.slope",
        "part.rib.far round(r: 2mm) part.shaft.slope"].iter().map(|rest| volume(&solved(&shaft(rest)), "part") - bare).sum();
    let all = props::volume(&b) - bare;
    assert!((all - runs - end).abs() < 1e-5 * all, "{all} all round, {runs} and {end} by its runs");
}

/// A plate and a rib on it from x = 10 to 50 and 8 thick, of the section `web`, then `rest`.
fn on_a_plate(web: &str, rest: &str) -> String {
    format!("{HEAD}in std.front {{\n  \
          sec := step(u: 0mm, v: -5mm) (b0 := line) -> step(u: 60mm) (b1 := line) ->\n    \
            step(v: 0mm) (b2 := line) -> step(u: 0mm) (floor := line) -> close\n  \
          w := step(u: 10mm, v: 0mm) (r0 := line) -> {web} ->\n    step(v: 0mm) (end := line) -> close\n  web := face(w)\n}}\n\
        base := solid(std.solids.Prism(face(sec), from: -20mm, to: 20mm))\n\
        rib := solid(std.solids.Prism(web, from: -4mm, to: 4mm))\n\
        body := solid(base)\nrib union body\n{rest}\n")
}

/// **A rib low all along**: its foot is the prism under the ball its top edge holds, from a rib a tenth of
/// the ball high to one a hair under the touch; at the touch and over it, the ball's own on the side.
#[test]
fn a_rib_lower_than_its_ball_all_along_is_filleted_to_its_top() {
    for h in [0.1, 0.5, 0.95, 1.0, 2.0] {
        let web = format!("step(v: {h}mm) (r1 := line) -> step(u: 50mm) (top := line)");
        let bare = volume(&solved(&on_a_plate(&web, "")), "body");
        let b = exact(&solved(&on_a_plate(&web, "body.rib.near round(r: 1mm) body.base.floor")), "body");
        b.check(1e-4).unwrap();
        let (got, want) = (props::volume(&b) - bare, 40.0 * if h < 1.0 { under(1.0, h) } else { 1.0 - PI / 4.0 });
        assert!((got - want).abs() < 1e-6, "{h}: {got}, {want}");
        for y in [-4.0, 4.0] {
            assert_eq!(bare_back(&b, [30.0, y, 0.05], [0.0, y / 4.0, 0.0]), 0.0, "{h}");
        }
    }
}

/// **A rib low in its middle alone**: its top scooped by a cylinder of 60 to 0.4 over the plate, the ball
/// goes from the side onto the scoop's edge and back: its depth out of the side at each `x`, and the section
/// under it there as the balls either side leave it, found from `held_under`.
#[test]
fn a_rib_low_in_its_middle_is_filleted_to_the_edge_there() {
    let web = "step(v: 3mm) (r1 := line) -> step(u: 50mm) (top := line)";
    let scoop = "in std.front {\n  c := point\n  fix((30, 60.4)) c\n  k := circle(center: c)\n  fix(r == 60mm) k\n}\n\
        scoop := solid(std.solids.Prism(face(k), from: -10mm, to: 10mm))\nscoop cut body\n";
    let bare = volume(&solved(&on_a_plate(web, scoop)), "body");
    let b = exact(&solved(&on_a_plate(web, &format!("{scoop}body.rib.near round(r: 1mm) body.base.floor"))), "body");
    b.check(1e-4).unwrap();
    for y in [-4.0, 4.0] {
        assert_eq!(bare_back(&b, [30.0, y, 0.05], [0.0, y / 4.0, 0.0]), 0.0);
    }
    // the centre's depth where it stands over the scoop by `e`
    let depth = |x: f64| { let e = 60.0 - (x - 30.0).hypot(59.4); if e > 0.0 { (1.0 - e * e).sqrt() } else { 1.0 } };
    let got = props::volume(&b) - bare;
    let want = held_under(1.0, &depth, [10.0, 50.0]);
    assert!((got - want).abs() < 2e-5, "{got}, {want}");
}

/// What balls of `r` on a flat floor leave under them, their centres `depth(x)` out from a wall at each
/// `x`, over `span` (`hung`).
pub fn held_under(r: f64, depth: &dyn Fn(f64) -> f64, span: [f64; 2]) -> f64 {
    hung(r, span, depth, &|_, _| 0.0, &|t| [t, depth(t), r])
}

/// **What the balls of `r` about `ball(t)` leave over a floor beside a wall**: in the frame whose first way
/// runs along the wall, whose second is out of it and whose third is up, `ball(t)` the centre over `t` along
/// it, `floor` the floor's height, and `far(x)` how far out the fill's foot is, over `span` along the wall.
/// The lowest of the balls over each point of the floor, by Simpson's rule along the wall and the midpoint's in
/// the root of the way out.
pub fn hung(r: f64, span: [f64; 2], far: &dyn Fn(f64) -> f64, floor: &dyn Fn(f64, f64) -> f64, ball: &dyn Fn(f64) -> V) -> f64 {
    let (n, m) = (200, 1000);
    let long = span[1] - span[0];
    // (the balls change slowly along the wall, so the lowest over a point stands near it)
    let step = 0.02 * r;
    let low = |x: f64, d: f64| {
        let f = |t: f64| {
            let [a, b, c] = ball(t);
            let s = r * r - (x - a).powi(2) - (d - b).powi(2);
            if s > 0.0 { c - s.sqrt() } else { f64::INFINITY }
        };
        let near = (-45..=45).map(|i| x + step * i as f64).min_by(|&s, &t| f(s).total_cmp(&f(t))).unwrap();
        let (mut a, mut z) = (near - step, near + step);
        for _ in 0..30 { let (p, q) = (a + (z - a) / 3.0, z - (z - a) / 3.0); if f(p) < f(q) { z = q } else { a = p } }
        // (on the wall itself, where the ball beside it only touches, as high as its centre)
        let least = f(0.5 * (a + z)).min(f(near));
        if least.is_finite() { least } else { ball(x)[2] }
    };
    (0..=n).map(|i| {
        let x = span[0] + long * i as f64 / n as f64;
        let weight = if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 } / 3.0;
        let root = far(x).sqrt();
        weight * (0..m).map(|k| { let s = root * (k as f64 + 0.5) / m as f64; 2.0 * s * (low(x, s * s) - floor(x, s * s)) }).sum::<f64>() * root / m as f64
    }).sum::<f64>() * long / n as f64
}

/// **A boss lower than the ball touches it**, its foot filled to its rim: the section under the ball turned
/// about the boss (Pappus, its first moment by the midpoint rule).
#[test]
fn a_boss_lower_than_its_ball_is_filleted_to_its_rim() {
    let src = |rest: &str| format!("{HEAD}in std.front {{\n  \
          p := step(u: 0mm, v: -5mm) (b0 := line) -> step(u: 20mm) (b1 := line) ->\n    \
            step(v: 0mm) (floor := line) -> step(u: 0mm) (ax := line) -> close\n  \
          q := step(u: 0mm, v: -1mm) (c0 := line) -> step(u: 6mm) (wall := line) ->\n    \
            step(v: 0.6mm) (top := line) -> step(u: 0mm) (bx := line) -> close\n}}\n\
        plate := solid(std.solids.Revolution(face(p), about: std.z))\n\
        boss := solid(std.solids.Revolution(face(q), about: std.z))\n\
        body := solid(plate)\nboss union body\n{rest}\n");
    let (r, h) = (1.5f64, 0.6);
    let d = (r * r - (r - h) * (r - h)).sqrt();
    let n = 200_000;
    let want = TAU * (0..n).map(|i| {
        let x = d * (i as f64 + 0.5) / n as f64;
        (6.0 + x) * (r - (r * r - (x - d).powi(2)).sqrt())
    }).sum::<f64>() * d / n as f64;
    let bare = volume(&solved(&src("")), "body");
    let got = volume(&solved(&src("body.boss round(r: 1.5mm) body.plate")), "body") - bare;
    assert!((got - want).abs() < 1e-5, "{got}, {want}");
}

/// A chamfer's flat meets its face and no edge holds it: refused there still, the face named.
#[test]
fn a_flat_wider_than_its_face_is_refused_still() {
    let web = "step(v: 0.5mm) (r1 := line) -> step(u: 50mm) (top := line)";
    let why = refused(&solved(&on_a_plate(web, "body.rib.near chamfer(1mm) body.base.floor")), "body");
    assert!(why.contains("its flat is wider than `rib.near` can hold"), "{why}");
}

/// **A gusset coming down to nothing, cut in two by a slot**: the tall piece's top does not hold the ball
/// beside the other piece, whose own top the run ends on.  Each piece's foot is the same gusset's with the
/// other piece away.
#[test]
fn a_rim_holds_no_ball_along_the_piece_of_a_wall_it_does_not_bound() {
    let web = "step(v: 5mm) (r1 := line) -> step(u: 50mm, v: 0mm) (top := line)";
    let src = |from: f64, to: f64, rest: &str| on_a_plate(web, &format!(
        "in std.front {{\n  s := step(u: {from}mm, v: 0mm) (s0 := line) -> step(u: {to}mm) (s1 := line) ->\n    \
           step(v: 9mm) (s2 := line) -> step(u: {from}mm) (s3 := line) -> close\n}}\n\
         slot := solid(std.solids.Prism(face(s), from: -6mm, to: 6mm))\nslot cut body\n{rest}"))
        .replace("(top := line) ->\n    step(v: 0mm) (end := line) -> close", "(top := line) -> close");
    for r in [1.0, 2.0] {
        let round = format!("body.rib.near round(r: {r}mm) body.base.floor");
        let foot = |from: f64, to: f64| volume(&solved(&src(from, to, &round)), "body") - volume(&solved(&src(from, to, "")), "body");
        let (both, tall, low) = (foot(28.0, 31.0), foot(28.0, 51.0), foot(9.0, 31.0));
        assert!((both - tall - low).abs() < 1e-6, "{r}: {both}, {tall} and {low}");
    }
}

/// **A ledge before a taller wall**, nearer behind it than the ball the ledge's edge holds: the ball would
/// stand in that wall, and is refused; set back farther than the ball comes, it is built.
#[test]
fn a_ball_held_by_a_ledge_stands_clear_of_the_wall_behind_it() {
    let src = |h: f64, back: f64, rest: &str| {
        let u = 4.0 - back;
        format!("{HEAD}in std.front {{\n  \
              sec := step(u: 0mm, v: -5mm) (b0 := line) -> step(u: 20mm) (b1 := line) ->\n    \
                step(v: 0mm) (floor := line) -> step(u: 4mm) (fl := line) -> step(v: {h}mm) (low := line) ->\n    \
                step(u: {u}mm) (ledge := line) -> step(v: 6mm) (up := line) -> step(u: 0mm) (top := line) -> close\n}}\n\
            body := solid(std.solids.Prism(face(sec), from: -10mm, to: 10mm))\n{rest}\n")
    };
    let round = "body.low round(r: 1mm) body.fl";
    for (h, back) in [(0.1, 0.3), (0.5, 0.1)] {
        let why = refused(&solved(&src(h, back, round)), "body");
        assert!(why.contains("than `low` can hold"), "{h} {back}: {why}");
    }
    for (h, back) in [(0.1, 0.6), (0.5, 0.2)] {
        let got = volume(&solved(&src(h, back, round)), "body") - volume(&solved(&src(h, back, "")), "body");
        assert!((got - 20.0 * under(1.0, h)).abs() < 1e-6, "{h} {back}: {got}");
    }
}

/// **The points on a wall as far as it reaches are on it**, not behind it: a tube about the line of them a
/// millimetre over the floor is a tube, its volume the one about the whole surface's.
#[test]
fn a_wall_as_far_as_it_reaches_is_its_surface_and_not_what_is_behind_it() {
    let web = "step(v: 2mm) (r1 := line) -> step(u: 50mm) (top := line)";
    let tube = |on: &str| solved(&on_a_plate(web, &format!("component Tube(a: face, b: face) := {{ p |\n  \
          crease := {{ q | q in a; q in b }}\n  \
          wall := {{ q | q in boundary(a.smooth); q in crease.reach }}\n  \
          at := {{ c | {on}; c distance(1mm) boundary(b.side); c not in b.side; c in crease.ends }}\n  \
          distance(p, at) <= 0.6mm\n}}\n\
        tube := solid(Tube(body.rib.near, body.base.floor))")));
    for on in ["distance(c, wall) <= 0mm", "c distance(<= 0mm) boundary(a.smooth)"] {
        let e = tube(on);
        let field = MaterialField::read(&e.sketch, ent(&e, "tube").i(), 1e-10).unwrap();
        let held = |y: f64, z: f64| field.value([30.0, y, z]) < 0.0;
        let side = if held(4.0, 1.0) { 1.0 } else { -1.0 };
        assert!(held(side * 4.0, 1.0) && held(side * 4.5, 1.0) && held(side * 3.5, 1.0), "{on}");
        for (y, z) in [(3.3, 1.0), (2.0, 1.0), (0.0, 1.0), (4.7, 1.0), (4.0, 1.7)] {
            assert!(!held(side * y, z), "{on}: {y} {z}");
        }
    }
}

/// What balls of `r` rolled on a floor `z = 0` against the side `y = 4` of a rib from x = 10 to 50, its top
/// sloping from 5 to 0.5 and rounded 2 there, leave under them from x = 10 to where the round comes down to
/// the floor, by their definition: each ball's centre `r` up, and `r` off the side or, past their seam, the
/// round; at each height of each section, out from the rib to the nearest ball.
fn beside_a_sloping_round(r: f64) -> f64 {
    let (half, rim, slope) = (4.0, 2.0, 4.5 / 40.0);
    let (c, s) = (1.0 / f64::hypot(1.0, slope), slope / f64::hypot(1.0, slope));
    // (how far past the seam, square to the top; and `y` at `d` from the round's axis)
    let past = |x: f64, z: f64| (z - (5.0 - (x - 10.0) * slope) + rim / c) * c;
    let out = |h: f64, d: f64, flat: f64| if h <= 0.0 { flat } else { half - rim + (d * d - h * h).max(0.0).sqrt() };
    let stop = 10.0 + (5.0 - rim / c) / slope;
    // before `from` every ball within reach touches the side
    let from = stop - r / slope - 3.0 * r;
    let step = r / 400.0;
    let n = ((stop - from + 4.0 * r) / step) as usize;
    let balls: Vec<(V, [f64; 2])> = (0..=n).map(|i| {
        let x = from - 2.0 * r + step * i as f64;
        let h = past(x, r);
        let k = if h > 0.0 { h * r / (rim + r) } else { 0.0 };
        ([x, out(h, rim + r, half + r), r], [x - k * s, r - k * c])
    }).collect();
    let (nx, nz) = (200, 200);
    let section = |x: f64| -> f64 {
        let i = balls.partition_point(|b| b.1[0] < x);
        let (a, b) = (balls[i - 1].1, balls[i].1);
        let high = a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]);
        let near = &balls[balls.partition_point(|b| b.0[0] < x - r)..balls.partition_point(|b| b.0[0] < x + r)];
        (0..nz).map(|j| {
            let z = high * (j as f64 + 0.5) / nz as f64;
            let ball = near.iter().filter_map(|(p, _)| {
                let q = r * r - (x - p[0]).powi(2) - (z - r).powi(2);
                (q > 0.0).then(|| p[1] - q.sqrt())
            }).fold(f64::INFINITY, f64::min);
            (ball - out(past(x, z), rim, half)).max(0.0)
        }).sum::<f64>() * high / nz as f64
    };
    (from - 10.0) * r * r * (1.0 - PI / 4.0)
        + (0..nx).map(|i| section(from + (stop - from) * (i as f64 + 0.5) / nx as f64)).sum::<f64>() * (stop - from) / nx as f64
}

/// **A side that goes on into the round of its top before the run ends leaves nothing bare** (#1957): where
/// the top slopes down to the floor, the seam between the side and the top's round leans back over the run
/// from the edge's own end, and the ball's touch crosses it short of that end.  The run carried straight on
/// along the side's plane stood off the round past it: 0.044 and 0.178 mm² bare by 0.1 and 0.2 on a plate,
/// 0.006 to 0.099 by 0.1 to 0.4 beside a rib half proud of a barrel.  What is added is what the balls leave:
/// on the plate by `beside_a_sloping_round`, on the barrel by the same integral (numpy, rows doubled until
/// it held to 3e-5).
#[test]
fn a_side_rounded_past_the_seam_of_its_tops_round_is_covered() {
    let web = "step(v: 5mm) (r1 := line) -> step(u: 50mm, v: 0.5mm) (top := line)";
    let plate = |rest: &str| on_a_plate(web, rest).replace("body := solid(base)", "rib.top round(r: 2mm) rib.near\nbody := solid(base)");
    let bare = volume(&solved(&plate("")), "body");
    for r in [0.1, 0.2, 0.3, 0.5, 1.0] {
        let b = exact(&solved(&plate(&format!("body.rib.near round(r: {r}mm) body.base.floor"))), "body");
        b.check(1e-4).unwrap();
        assert!(bare_back(&b, [30.0, -4.0, 0.0], [0.0, -1.0, 0.0]) < 1e-9, "{r}");
        let (got, want) = (props::volume(&b) - bare, beside_a_sloping_round(r));
        assert!((got - want).abs() < 1e-4 * want, "{r}: {got}, {want}");
    }
    let barrel = |rest: &str| crate::rib_foot::flush("u: 100mm, v: 40.5mm", crate::rib_foot::TOP, "body.rib")
        .replace("body.rib round(r: 2mm) body.nose\n", rest);
    let bare = volume(&solved(&barrel("")), "body");
    for (r, want) in [(0.1, 0.09682), (0.2, 0.38583), (0.3, 0.86482), (0.4, 1.53157), (1.0, 9.3473)] {
        let b = exact(&solved(&barrel(&format!("body.rib.near round(r: {r}mm) body.nose\n"))), "body");
        b.check(1e-4).unwrap();
        assert!(bare_back(&b, [70.0, -4.0, 40.0], [0.0, -1.0, 0.0]) < 1e-9, "{r}");
        let got = props::volume(&b) - bare;
        // (the body is measured to some 1e-11 of its 713,346)
        assert!((got - want).abs() < 2e-5 + 3e-5 * want, "{r}: {got}, {want}");
    }
}

/// **A flat there is refused, and said by the seam** (#1957): no ball rolls it on over the round.
#[test]
fn a_flat_past_the_seam_of_its_tops_round_is_refused() {
    let web = "step(v: 5mm) (r1 := line) -> step(u: 50mm, v: 0.5mm) (top := line)";
    let src = on_a_plate(web, "body.rib.near chamfer(0.5mm) body.base.floor")
        .replace("body := solid(base)", "rib.top round(r: 2mm) rib.near\nbody := solid(base)");
    let why = refused(&solved(&src), "body");
    assert!(why.contains("`rib.taken.round`, which `rib.near` goes on into smoothly across the seam at"), "{why}");
}

/// **A low rib on a plate little wider than it** (#1957): its foot rests on the rib's top edge and the plate's
/// side edge at once, built where either edge is nearer than the ball touches its face: under the arc
/// between the two, from straight all along to a top coming down from over the ball's touch to a tenth of it, the
/// ball going from the plate's edge and the rib's side onto both edges, and onto the rib's alone.
#[test]
fn a_rib_low_on_a_narrow_plate_is_filleted_between_its_top_and_the_plates_edge() {
    let doc = |web: &str, a: f64, r: f64, rest: bool| {
        let word = if rest { format!("body.rib.near round(r: {r}mm) body.base.floor") } else { String::new() };
        on_a_plate(web, &word).replace("from: -20mm, to: 20mm", &format!("from: {}mm, to: {}mm", -4.0 - a, 4.0 + a))
    };
    let added = |web: &str, a: f64, r: f64| {
        let b = exact(&solved(&doc(web, a, r, true)), "body");
        b.check(1e-4).unwrap();
        for y in [-4.0, 4.0] {
            assert_eq!(bare_back(&b, [30.0, y, 0.05], [0.0, y / 4.0, 0.0]), 0.0, "{web} {a} {r}");
        }
        assert_eq!(bare_back(&b, [30.0, 0.0, 0.0], [0.0, 0.0, 1.0]), 0.0, "{web} {a} {r}");
        props::volume(&b) - volume(&solved(&doc(web, a, r, false)), "body")
    };
    for (a, h, r) in [(0.5, 0.5, 1.0), (0.3, 0.6, 1.0), (0.5, 0.5, 3.0), (1.0, 0.25, 2.0)] {
        let web = format!("step(v: {h}mm) (r1 := line) -> step(u: 50mm) (top := line)");
        // (the triangle between the edges and the corner, less the arc's bulge into it)
        let half = (0.5 * f64::hypot(a, h) / r).asin();
        // (by the rib's edge alone where the ball it holds touches the plate within it)
        let within = (r * r - (r - h).powi(2)).sqrt() <= a;
        let want = 40.0 * if within { under(r, h) } else { 0.5 * a * h - r * r * (half - half.sin() * half.cos()) };
        let got = added(&web, a, r);
        assert!((got - want).abs() < 1e-6, "{a} {h} {r}: {got}, {want}");
    }
    // the centre over each x, from its distances to the side as far as it reaches and to the plate
    let (a, slope) = (0.6, 1.5 / 40.0);
    let off = |past: f64| (1.0 - past.max(0.0).powi(2)).max(0.0).sqrt();
    let ball = |x: f64| -> V {
        let top = 1.6 - slope * (x - 10.0);
        let side = |d: f64| off((off(d - a) - top) / f64::hypot(1.0, slope));
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..50 { let m = 0.5 * (lo + hi); if side(m) > m { lo = m } else { hi = m } }
        [x, lo, off(lo - a)]
    };
    let got = added("step(v: 1.6mm) (r1 := line) -> step(u: 50mm, v: 0.1mm) (top := line)", a, 1.0);
    let want = hung(1.0, [10.0, 50.0], &|x| ball(x)[1].min(a), &|_, _| 0.0, &ball);
    assert!((got - want).abs() < 5e-5, "{got}, {want}");
}
