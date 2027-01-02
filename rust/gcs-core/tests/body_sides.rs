//! **The side a body's faces are read by where the nearest point is an edge or a corner** (#1949):
//! `p inside B` reads the faces of `B` as one (`faces::Reading::side`), and a point nearest an edge
//! is as near each face there.  Read by the first of them, a point of the material under the acute
//! foot of a leaning boss was out past the boss's wall run on into the block.  Each body here has a
//! distance worked out apart from its boundary: prisms over an outline of lines and arcs, whose
//! corners turn either way, acute, square and obtuse, and tangent; a block its corner is cut out of;
//! the leaning boss, its foot an ellipse across the block's edge.
use gcs_core::vocab::Cmp;
use gcs_core::model::{RegionShape, SolidDef};
use gcs_core::program::Elaborated;
use gcs_core::rng::Rng;
use gcs_core::solid::faces::{reading, Reading};
use gcs_core::space::{norm, sub};
use std::f64::consts::PI;

use crate::common::text::solved;
use crate::grown_leaning::{self, block, searched, Leaning};
use crate::rim_seams::{document, lobed, stated, step, Outline, Seg, Word};

type V = [f64; 3];

/// The faces of the body the document shrinks, as its set `p inside B` reads them.
pub(crate) fn inside(e: &Elaborated) -> Reading {
    let face = e.sketch.solids.iter().find_map(|s| match &s.def {
        SolidDef::Region { terms, .. } => terms.iter().find_map(|t| match &t.shape {
            RegionShape::FaceSide { face } if t.cmp == Cmp::Le => Some(face.clone()),
            _ => None,
        }),
        _ => None,
    }).expect("a body shrunk");
    reading(&e.sketch, &face, &mut Vec::new()).unwrap()
}

/// `r` held to the signed distance `want` at `p`: the body's own distance that, and the side its
/// faces are read by on the same side and no farther, whichever order the faces are asked in.
fn held(r: &Reading, says: &str, p: V, want: f64) {
    let (got, _) = r.body.signed_distance(p);
    assert!((got - want).abs() <= 1e-6, "{says}: {got} at {p:?}, not {want}");
    let side = r.side(p);
    assert!(side * want > 0.0, "{says}: the side read {side} at {p:?}, {want} off");
    assert!(side.abs() <= want.abs() + 1e-6, "{says}: the side read {side} at {p:?}, {want} off");
    let (v, g) = r.side_grad(p);
    assert!(v == side && (norm(g) - 1.0).abs() < 1e-9, "{says}: {v} by {g:?} at {p:?}, not {side}");
    let turned: Vec<usize> = r.faces.iter().rev().copied().collect();
    let [a, b] = [&r.faces, &turned].map(|fs| r.body.side(r.body.nearest_face(fs, p, &[]).unwrap(), p));
    assert!((a - b).abs() <= 1e-6, "{says}: {a} or {b} at {p:?}, by the order of the faces");
}

/// `held` at `n` points of the box from `lo` to `hi`.
fn held_over(r: &Reading, says: &str, [lo, hi]: [V; 2], n: usize, want: &dyn Fn(V) -> f64) {
    let mut rng = Rng::new(1949);
    for _ in 0..n {
        let p: V = std::array::from_fn(|k| rng.uniform(lo[k], hi[k]));
        let d = want(p);
        if d.abs() > 1e-4 { held(r, says, p, d) }
    }
}

/// The signed distance of `p` from outline `o`: the least from its strokes, each in closed form, and
/// within where they wind about `p`.
fn off(o: &Outline, p: [f64; 2]) -> f64 {
    let to = |q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
    let angle = |a: [f64; 2], b: [f64; 2]| {
        let (a, b) = ([a[0] - p[0], a[1] - p[1]], [b[0] - p[0], b[1] - p[1]]);
        (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1])
    };
    let (mut d, mut wound) = (f64::INFINITY, 0.0);
    for g in o {
        match *g {
            Seg::Line(a, b) => {
                let w = [b[0] - a[0], b[1] - a[1]];
                let t = ((p[0] - a[0]) * w[0] + (p[1] - a[1]) * w[1]) / (w[0] * w[0] + w[1] * w[1]);
                let t = t.clamp(0.0, 1.0);
                d = d.min(to([a[0] + t * w[0], a[1] + t * w[1]]));
                wound += angle(a, b);
            }
            Seg::Arc { c, s, e, .. } => {
                let r = (s[0] - c[0]).hypot(s[1] - c[1]);
                let (from, sweep) = ((s[1] - c[1]).atan2(s[0] - c[0]), g.sweep());
                let at = (p[1] - c[1]).atan2(p[0] - c[0]);
                let on = ((at - from) * sweep.signum()).rem_euclid(2.0 * PI) <= sweep.abs();
                d = d.min(if on { (to(c) - r).abs() } else { to(s).min(to(e)) });
                let point = |k: usize| {
                    let t = from + sweep * k as f64 / 256.0;
                    [c[0] + r * t.cos(), c[1] + r * t.sin()]
                };
                wound += (0..256).map(|k| angle(point(k), point(k + 1))).sum::<f64>();
            }
        }
    }
    if wound.abs() > PI { -d } else { d }
}

/// The faces of the prism 10 thick over outline `o`.
fn shrunk(o: &Outline) -> Reading {
    let text = document(o, "near", Word::Round(1.0))
        .replace("plate.near round(r: 1mm) plate\n", "g := std.rounds.Grown(plate, d: -0.5mm)\n");
    inside(&solved(&text))
}

/// That prism's faces held over the box 12 past it every way.
fn prism(o: &Outline, says: &str) {
    let r = shrunk(o);
    let (mut lo, mut hi) = r.body.bounds();
    for k in 0..3 { (lo[k], hi[k]) = (lo[k] - 12.0, hi[k] + 12.0) }
    held_over(&r, says, [lo, hi], 4000, &|p| {
        let (s, z) = (off(o, [p[0], p[1]]), (-p[2]).max(p[2] - 10.0));
        if s.max(z) > 0.0 { s.max(0.0).hypot(z.max(0.0)) } else { s.max(z) }
    });
}

/// The outline through `at`, its lines end to end.
fn polygon(at: &[[f64; 2]]) -> Outline {
    (0..at.len()).map(|k| Seg::Line(at[k], at[(k + 1) % at.len()])).collect()
}

/// Uprights concave by voids of 39, 90 and 135 degrees and convex by 16, 23, 90 and 135, each
/// meeting the rims, which are convex, at a corner.
#[test]
fn an_edge_of_any_angle_is_read_on_the_side_its_faces_say() {
    prism(&polygon(&[[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [52.0, 12.0], [40.0, 40.0], [40.0, 20.0],
                     [25.0, 20.0], [10.0, 35.0], [0.0, 35.0]]), "a toothed plate");
}

/// Arcs tangent to each other and to a line: a seam, where the faces are one surface going on.
#[test]
fn a_tangent_seam_is_read_on_the_side_its_faces_say() {
    prism(&stated(&lobed(6, 45.0, 10.0, 40.0)), "lobes and waists");
    prism(&stated(&step(5.0, 13.75)), "a step of tangent arcs");
}

/// Two rods side by side on a plate, and two scallops side by side in it: from farther under the
/// valley between the rods, or over the ridge between the scallops, than they are thick, both their
/// surfaces have the point on the wrong side, and neither says it.
#[test]
fn an_edge_between_rods_is_read_on_its_side_from_past_them() {
    for (ccw, name) in [(true, "two rods"), (false, "two scallops")] {
        // (thin beside the plate's 10, so a point past their axes is still nearest their edge)
        let (r, c) = (1.2, 0.9);
        let mid = [30.0, 20.0 + if ccw { 1.0 } else { -1.0 } * f64::sqrt(r * r - c * c)];
        let o = vec![Seg::Line([0.0, 0.0], [60.0, 0.0]), Seg::Line([60.0, 0.0], [60.0, 20.0]),
            Seg::Line([60.0, 20.0], [30.0 + c + r, 20.0]),
            Seg::Arc { c: [30.0 + c, 20.0], s: [30.0 + c + r, 20.0], e: mid, ccw },
            Seg::Arc { c: [30.0 - c, 20.0], s: mid, e: [30.0 - c - r, 20.0], ccw },
            Seg::Line([30.0 - c - r, 20.0], [0.0, 20.0]), Seg::Line([0.0, 20.0], [0.0, 0.0])];
        prism(&o, name);
        // the edge nearest, and the point outside each rod it is under, or within each scallop's hole
        // run on over it
        let r = shrunk(&o);
        let p = [30.0, if ccw { 18.5 } else { 21.5 }, 5.0];
        let want = off(&o, [p[0], p[1]]);
        assert!((want.abs() - (p[1] - mid[1]).abs()).abs() < 1e-12);
        let near = r.faces.iter().filter(|&&f| (r.body.patch_distance(f, p) - want.abs()).abs() < 1e-9);
        assert!(near.clone().count() == 2 && near.clone().all(|&f| r.body.side(f, p) * want < 0.0), "{name}");
        assert!((r.side(p) - want).abs() < 1e-9, "{name}: {} at {p:?}, not {want}", r.side(p));
    }
}

/// Two rods touching side by side: under the cusp between them the two walls look opposite ways, and
/// add to no way out.
#[test]
fn a_cusp_is_read_on_the_side_the_material_is() {
    prism(&vec![Seg::Line([0.0, 0.0], [60.0, 0.0]), Seg::Line([60.0, 0.0], [60.0, 20.0]),
        Seg::Line([60.0, 20.0], [34.0, 20.0]),
        Seg::Arc { c: [32.0, 20.0], s: [34.0, 20.0], e: [30.0, 20.0], ccw: true },
        Seg::Arc { c: [28.0, 20.0], s: [30.0, 20.0], e: [26.0, 20.0], ccw: true },
        Seg::Line([26.0, 20.0], [0.0, 20.0]), Seg::Line([0.0, 20.0], [0.0, 0.0])], "two rods touching");
}

/// The cusp under two rods touching aslant, and the one over two scallops: the walls' normals there
/// are opposite but for their rounding, and what they add to is that and no way out.  The body's
/// distance, from every way about it, is signed by where the solid is (#1975).
#[test]
fn the_distance_from_a_cusp_aslant_is_signed_as_the_material_is() {
    for turn in [17.0, 29.0, 41.0, 53.0f64] {
        for ccw in [true, false] {
            // (a strip along the way `turn`, its far side through the cusp at the origin)
            let (sin, cos) = turn.to_radians().sin_cos();
            let at = |x: f64, y: f64| [x * cos - y * sin, x * sin + y * cos];
            let seg = |a: [f64; 2], b: [f64; 2]| Seg::Line(at(a[0], a[1]), at(b[0], b[1]));
            let arc = |x: f64| Seg::Arc { c: at(x, 0.0), s: at(x + 2.0, 0.0), e: at(x - 2.0, 0.0), ccw };
            let o = vec![seg([-30.0, -20.0], [30.0, -20.0]), seg([30.0, -20.0], [30.0, 0.0]),
                seg([30.0, 0.0], [4.0, 0.0]), arc(2.0), arc(-2.0), seg([-4.0, 0.0], [-30.0, 0.0]),
                seg([-30.0, 0.0], [-30.0, -20.0])];
            let (r, says) = (shrunk(&o), format!("a cusp {turn} round, {ccw}"));
            let mut rng = Rng::new(1975);
            for _ in 0..400 {
                let (a, d) = (rng.uniform(0.0, 2.0 * PI), 10f64.powf(rng.uniform(-3.0, 0.5)));
                let p = [d * a.cos(), d * a.sin(), 5.0];
                let want = off(&o, [p[0], p[1]]);
                // (nearer than the outline's chords say which side, as `beside` leaves them)
                let (got, _) = r.body.signed_distance(p);
                assert!(want.abs() <= 1e-4 || (got - want).abs() <= 1e-6, "{says}: {got} at {p:?}, not {want}");
            }
        }
    }
}

/// A block its corner is cut out of: the notch's corner, where three concave edges meet, and the
/// three where one of them runs out between two convex ones and the notch's own.
#[test]
fn a_corner_is_read_on_the_side_all_its_faces_say() {
    let text = "unit mm\nuse std\nuse std.solids (cut)\nuse std.rounds\nin std.top {\n  \
        loop := step(u: 20mm, v: 0mm) (r := line) -> step(v: 20mm) (b := line) ->\n    \
        step(u: 0mm) (l := line) -> step(v: 0mm) (f := line) -> close\n  \
        bite := step(u: 30mm, v: 8mm) (q := line) -> step(v: 30mm) (h := line) ->\n    \
        step(u: 8mm) (m := line) -> step(v: 8mm) (n := line) -> close\n}\n\
        part := solid(std.solids.Prism(face(loop), from: 0mm, to: 20mm))\n\
        out := solid(std.solids.Prism(face(bite), from: 8mm, to: 30mm))\nout cut part\n\
        g := std.rounds.Grown(part, d: -0.5mm)\n";
    let r = inside(&solved(text));
    // (each face in squares to the axes: the three far ones whole, the three the notch is cut from
    // in two strips, and the notch's own)
    let mut squares: Vec<[[f64; 2]; 3]> = Vec::new();
    for k in 0..3 {
        let on = |at: f64, a: [f64; 2], b: [f64; 2]| {
            let mut s = [[at, at]; 3];
            (s[(k + 1) % 3], s[(k + 2) % 3]) = (a, b);
            s
        };
        squares.extend([on(0.0, [0.0, 20.0], [0.0, 20.0]), on(20.0, [0.0, 8.0], [0.0, 20.0]),
                        on(20.0, [8.0, 20.0], [0.0, 8.0]), on(8.0, [8.0, 20.0], [8.0, 20.0])]);
    }
    held_over(&r, "a notched block", [[-10.0; 3], [30.0; 3]], 8000, &|p| {
        let d = squares.iter().map(|s| norm(sub(p, std::array::from_fn(|k| p[k].clamp(s[k][0], s[k][1])))))
            .fold(f64::INFINITY, f64::min);
        let within = p.iter().all(|&x| x > 0.0 && x < 20.0) && p.iter().any(|&x| x < 8.0);
        if within { -d } else { d }
    });
}

/// The issue's boss, leaning across the block's edge: about its foot, an ellipse the wall meets the
/// top along at every angle and the block's edge cuts across.
#[test]
fn a_leaning_boss_is_read_on_its_side_about_its_foot() {
    let c = Leaning::boss([20.0, -1.0, 10.0], [20.0, 2.0, 30.0]);
    let e = grown_leaning::document(c.foot, c.to, "std.sets.Cylinder(px, r: 4mm)", c.span, "union", -1.0);
    let r = inside(&e);
    let says = "a leaning boss";
    held(&r, says, [17.188380, -0.155592, 12.529446], -searched([17.188380, -0.155592, 12.529446], &c, false));
    let mut rng = Rng::new(1949);
    let mut left = 150;
    while left > 0 {
        let p: V = [rng.uniform(13.0, 27.0), rng.uniform(-6.0, 7.0), rng.uniform(8.0, 24.0)];
        let near = block(p).min(c.distance(p));
        let d = if near > 0.0 { near } else { -searched(p, &c, false) };
        // (the cheap points first: most of the box is beside one face alone)
        if d.abs() < 1e-4 || r.faces.iter().filter(|&&f| r.body.patch_distance(f, p) <= d.abs() + 1e-9).count() < 2 {
            continue;
        }
        left -= 1;
        held(&r, says, p, d);
    }
}
