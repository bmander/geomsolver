//! **A body with a leaning boss or hole grown and shrunk** (#1914): where a cylinder leans on a
//! plane they meet in an ellipse, and the field about such a body reads its signed distance as it
//! does about an upright one's circles.  Read for its want as each face's surface alone, a block's
//! edges stood square in the field where the exact build rounds them, and the build was refused.
//! The block is 40 × 40 × 20 and the boss a cylinder of radius 4, its axis 40 long from a foot
//! 10 up in the block, so both are convex and their union's distance outside is the less of two
//! closed forms; within, the distance is searched for over the patches of the boundary.
use gcs_core::brep::props::volume;
use gcs_core::brep::{Located, Place};
use gcs_core::program::Elaborated;
use gcs_core::rng::Rng;
use gcs_core::solid::region::{route, Route};
use gcs_core::solid::{Exact, MaterialField};
use gcs_core::space::{add, cross, dot, norm, scale, sub};
use std::f64::consts::PI;

use crate::common::{ent, text::solved};

type V = [f64; 3];
const SIZE: V = [40.0, 40.0, 20.0];
const R: f64 = 4.0;

/// The cylinder about the axis from `foot` toward `to`, between `span` along it from `foot`.
#[derive(Clone, Copy)]
pub(crate) struct Leaning { pub(crate) foot: V, pub(crate) to: V, pub(crate) span: [f64; 2] }

impl Leaning {
    pub(crate) fn boss(foot: V, to: V) -> Leaning { Leaning { foot, to, span: [0.0, 40.0] } }

    /// How far along the axis, and how far off it.
    fn at(&self, p: V) -> (f64, f64) {
        let a = self.along();
        let w = sub(p, self.foot);
        let s = dot(w, a);
        (s, norm(sub(w, scale(a, s))))
    }
    fn along(&self) -> V { let a = sub(self.to, self.foot); scale(a, 1.0 / norm(a)) }

    /// The signed distance from it, positive outside.
    pub(crate) fn distance(&self, p: V) -> f64 {
        let (s, r) = self.at(p);
        convex([r - R, (self.span[0] - s).max(s - self.span[1])])
    }

    /// The document of the block, with this united (`union`) or cut from it (`cut`), grown by `d`.
    fn grown(&self, verb: &str, d: f64) -> Elaborated {
        document(self.foot, self.to, &format!("std.sets.Cylinder(px, r: {R}mm)"), self.span, verb, d)
    }
}

/// The document of the block, with `set` about the line `px` from `pa` toward `pb`, kept between
/// `span` along it, united with it (`union`) or cut from it (`cut`), and grown by `d`.
pub(crate) fn document(pa: V, pb: V, set: &str, [lo, hi]: [f64; 2], verb: &str, d: f64) -> Elaborated {
    let say = |p: V| format!("({}, {}, {})", p[0], p[1], p[2]);
    let (a, b) = (say(pa), say(pb));
    solved(&format!("unit mm\nuse std\nuse std.solids (cut, union)\nuse std.sets\nuse std.rounds\n\
        in std.top {{\n  loop := step(u: 40mm, v: 0mm) (r := line) -> step(v: 40mm) (b := line) ->\n    \
        step(u: 0mm) (l := line) -> step(v: 0mm) (f := line) -> close\n  \
        c := point hint((8mm, 8mm))\n  fix((8mm, 8mm)) c\n}}\n\
        pa := point hint({a})\npb := point hint({b})\nfix({a}) pa\nfix({b}) pb\npx := line(pa, pb)\n\
        p := solid({{ q | q in {set}; pa distance(in: ({lo}mm, {hi}mm), along: px) q }})\n\
        part := solid(std.solids.Prism(face(loop), from: 0mm, to: 20mm))\np {verb} part\n\
        big := std.rounds.Grown(part, d: {d}mm)\n"))
}

/// The signed distance from what two square bounds hold, `x` the point's from each.
fn convex<const N: usize>(x: [f64; N]) -> f64 {
    let out = x.iter().map(|v| v.max(0.0).powi(2)).sum::<f64>().sqrt();
    if out > 0.0 { out } else { x.iter().copied().fold(f64::NEG_INFINITY, f64::max) }
}

/// The signed distance from the block.
pub(crate) fn block(p: V) -> f64 { convex([0, 1, 2].map(|k| (-p[k]).max(p[k] - SIZE[k]))) }

/// The least distance of `p` from the points `at` gives over the box `over`: the best of a grid,
/// then grids closing about it, `at` none where its point is no part of the boundary.
pub(crate) fn least<const N: usize>(p: V, over: [[f64; 2]; N], first: usize, at: &dyn Fn([f64; N]) -> Option<V>) -> f64 {
    let (mut best, mut found) = ((f64::INFINITY, [0.0; N]), over);
    let mut n = first;
    for _ in 0..60 {
        for k in 0..(n + 1).pow(N as u32) {
            let u = std::array::from_fn(|i| {
                let j = k / (n + 1).pow(i as u32) % (n + 1);
                found[i][0] + (found[i][1] - found[i][0]) * j as f64 / n as f64
            });
            if let Some(q) = at(u) {
                let d = norm(sub(p, q));
                if d < best.0 { best = (d, u) }
            }
        }
        if best.0.is_infinite() { return best.0 }
        let shrink = if n == first { 4.0 / first as f64 } else { 0.6 };
        found = std::array::from_fn(|i| {
            let half = 0.5 * shrink * (found[i][1] - found[i][0]);
            [(best.1[i] - half).max(over[i][0]), (best.1[i] + half).min(over[i][1])]
        });
        n = 6;
    }
    best.0
}

/// The distance of `p` from the boundary of the block with `c` united or (`cut`) taken out: the
/// least from its patches — the block's sides outside `c`, `c`'s wall and ends outside the block
/// (inside it, cut) — and from the curves where `c`'s wall meets each side.
pub(crate) fn searched(p: V, c: &Leaning, cut: bool) -> f64 {
    let a = c.along();
    let e1 = { let x = cross(a, [0.0, 1.0, 0.0]); scale(x, 1.0 / norm(x)) };
    let e2 = cross(a, e1);
    let round = |t: f64, r: f64| add(scale(e1, r * t.cos()), scale(e2, r * t.sin()));
    let kept = |q: V| (block(q) <= 0.0) == cut;
    let turn = [0.0, 2.0 * PI];
    let mut d = least(p, [turn, c.span], 80, &|[t, s]| {
        Some(add(c.foot, add(scale(a, s), round(t, R)))).filter(|&q| kept(q))
    });
    for s in c.span {
        d = d.min(least(p, [turn, [0.0, R]], 48, &|[t, r]| {
            Some(add(c.foot, add(scale(a, s), round(t, r)))).filter(|&q| kept(q))
        }));
    }
    for k in 0..3 {
        let (i, j) = ((k + 1) % 3, (k + 2) % 3);
        for level in [0.0, SIZE[k]] {
            d = d.min(least(p, [[0.0, SIZE[i]], [0.0, SIZE[j]]], 80, &|[u, v]| {
                let mut q = [0.0; 3];
                (q[i], q[j], q[k]) = (u, v, level);
                (c.distance(q) >= 0.0).then_some(q)
            }));
            if a[k].abs() < 1e-9 { continue }
            d = d.min(least(p, [turn], 720, &|[t]| {
                let q = add(c.foot, round(t, R));
                let s = (level - q[k]) / a[k];
                let mut q = add(q, scale(a, s));
                q[k] = level;
                (s >= c.span[0] && s <= c.span[1] && block(q) <= 1e-12).then_some(q)
            }));
        }
    }
    d
}

/// `big.body` of `e`, built by the kernel as a body grown, or as one shrunk.
fn built(e: &Elaborated, d: f64, says: &str) -> std::rc::Rc<Exact> {
    let s = ent(e, "big.body").i();
    if d > 0.0 {
        match route(&e.sketch, s) {
            Ok(Route::Grown(Ok(_))) => {}
            Ok(Route::Grown(Err(why))) => panic!("{says}: {why}"),
            Ok(_) => panic!("{says}: not built as a body grown"),
            Err(why) => panic!("{says}: {why}"),
        }
    }
    e.sketch.exact_solid(s).unwrap_or_else(|why| panic!("{says}: {why}"))
}

/// The field and the exact body of the block with `c`, grown by `d`, held at `n` points about its
/// boundary to `far`, the signed distance from the block with `c`; and its volume.
fn held(c: &Leaning, verb: &str, d: f64, n: usize, far: &dyn Fn(V) -> f64) -> f64 {
    let says = format!("{verb} {:?} to {:?} by {d}", c.foot, c.to);
    held_to(&c.grown(verb, d), &says, d, n, &|q| block(q).min(c.distance(q)), far)
}

/// `held` of a document `e`, `near` the less of the distances from the block and from the solid.
pub(crate) fn held_to(e: &Elaborated, says: &str, d: f64, n: usize, near: &dyn Fn(V) -> f64, far: &dyn Fn(V) -> f64) -> f64 {
    let exact = built(e, d, says);
    let field = MaterialField::read(&e.sketch, ent(e, "big.body").i(), 1e-10).unwrap();
    let at = Located::new(&exact.brep, 1e-7);
    let mut rng = Rng::new(1914);
    let (lo, hi) = exact.brep.bounds();
    let mut left = n;
    while left > 0 {
        let q: V = std::array::from_fn(|k| rng.uniform(lo[k] - 1.0, hi[k] + 1.0));
        // (a cheap bound first: nearly all of the box is far from the boundary)
        if (near(q) - d).abs() > 1.5 { continue }
        let want = far(q) - d;
        if want.abs() > 1.0 || want.abs() < 1e-5 { continue }
        left -= 1;
        let got = field.side(q);
        // (a set's distance is nothing within it, so the body grown reads no deeper than `-d`)
        let reads = if d > 0.0 { want.max(-d) } else { want };
        assert!((got - reads).abs() <= 1e-6, "{says}: the field reads {got} at {q:?}, not {reads}");
        let place = at.solid_place(q);
        assert_eq!(place, if want < 0.0 { Place::In } else { Place::Out }, "{says}: {q:?}, {want} off");
    }
    volume(&exact.brep)
}

/// Steiner's for the block and for the cylinder, each grown by `d`, less what the two share, read
/// by quadrature: over a grid of the plane, the stretch of each upright line within `d` of both.
fn grown_volume(c: &Leaning, d: f64) -> f64 {
    let [x, y, z] = SIZE;
    let l = c.span[1] - c.span[0];
    let ball = 4.0 / 3.0 * PI * d.powi(3);
    let first = x * y * z + 2.0 * (x * y + y * z + z * x) * d + PI * (x + y + z) * d * d + ball;
    let second = PI * R * R * l + 2.0 * PI * R * (l + R) * d + PI * (l + PI * R) * d * d + ball;
    // the axis runs 10 up in the block and its top 2 or more over it: about the foot, as far as
    // the leaning cylinder goes below the block's grown top
    let reach = R + d + 1e-9;
    let top = add(c.foot, scale(c.along(), 10.0 + (z + d) / c.along()[2]));
    let over = [0, 1].map(|k| [c.foot[k].min(top[k]) - reach, c.foot[k].max(top[k]) + reach]);
    const N: usize = 480;
    let h = over.map(|o| (o[1] - o[0]) / N as f64);
    // the ends of the stretch of the upright line at (u, v) within `d` of a convex solid
    let stretch = |u: f64, v: f64, f: &dyn Fn(V) -> f64| -> Option<[f64; 2]> {
        let g = |z: f64| f([u, v, z]);
        let (mut lo, mut hi) = (-10.0, 60.0);
        for _ in 0..60 {
            let (a, b) = (lo + 0.382 * (hi - lo), lo + 0.618 * (hi - lo));
            if g(a).min(g(b)) <= d { lo = if g(a) <= d { a } else { b }; hi = lo; break }
            if g(a) < g(b) { hi = b } else { lo = a }
        }
        let mid = 0.5 * (lo + hi);
        if g(mid) > d { return None }
        let end = |mut out: f64| {
            let mut within = mid;
            for _ in 0..40 {
                let m = 0.5 * (within + out);
                if g(m) <= d { within = m } else { out = m }
            }
            within
        };
        Some([end(-20.0), end(80.0)])
    };
    let mut shared = 0.0;
    for i in 0..N {
        for j in 0..N {
            let (u, v) = (over[0][0] + (i as f64 + 0.5) * h[0], over[1][0] + (j as f64 + 0.5) * h[1]);
            let Some(b) = stretch(u, v, &|p| c.distance(p)) else { continue };
            let Some(a) = stretch(u, v, &block) else { continue };
            shared += (a[1].min(b[1]) - a[0].max(b[0])).max(0.0) * h[0] * h[1];
        }
    }
    first + second - shared
}

/// The issue's table: every lean at 2, and the farthest at every thickness — the field and the
/// exact body each the true distance's, at the block's edges and at the boss.
#[test]
fn a_block_with_a_leaning_boss_is_grown() {
    for (x, d) in [(20.0, 2.0), (21.0, 2.0), (22.0, 2.0), (24.0, 2.0), (26.0, 2.0),
                   (26.0, 0.5), (26.0, 1.0), (26.0, 3.0)] {
        let c = Leaning::boss([20.0, 10.0, 10.0], [x, 10.0, 30.0]);
        let got = held(&c, "union", d, 400, &|q| block(q).min(c.distance(q)));
        let want = grown_volume(&c, d);
        assert!((got - want).abs() <= 1e-5 * want, "x = {x} by {d}: {got} against {want}");
    }
}

/// A boss leaning in two directions.
#[test]
fn a_block_with_a_boss_leaning_two_ways_is_grown() {
    let c = Leaning::boss([20.0, 10.0, 10.0], [26.0, 14.0, 30.0]);
    let got = held(&c, "union", 1.0, 400, &|q| block(q).min(c.distance(q)));
    let want = grown_volume(&c, 1.0);
    assert!((got - want).abs() <= 1e-5 * want, "{got} against {want}");
}

/// A body shrunk, and a leaning hole grown and shrunk: the distance searched for over the
/// boundary's patches.
#[test]
fn a_leaning_boss_is_shrunk_and_a_leaning_hole_grown_and_shrunk() {
    let boss = Leaning::boss([20.0, 10.0, 10.0], [26.0, 10.0, 30.0]);
    held(&boss, "union", -1.0, 60, &|q| {
        let v = block(q).min(boss.distance(q));
        if v > 0.0 { v } else { -searched(q, &boss, false) }
    });
    let hole = Leaning { span: [-30.0, 40.0], ..boss };
    for d in [1.0, -1.0] {
        held(&hole, "cut", d, 60, &|q| {
            let within = block(q) < 0.0 && hole.distance(q) > 0.0;
            if within { -searched(q, &hole, true) } else { searched(q, &hole, true) }
        });
    }
}

/// A boss leaning across the block's edge: at the vertex where it crosses, the wall its foot
/// sweeps comes to the block's planes at its corner alone (the kernel's
/// `grown_over_an_edge`, which holds its volumes).
#[test]
fn a_block_with_a_boss_leaning_across_its_edge_is_grown() {
    for (foot, to, d) in [([20.0, 2.0, 10.0], [26.0, 2.0, 30.0], 1.0),
                          ([20.0, 1.0, 10.0], [26.0, 4.0, 30.0], 2.0)] {
        let c = Leaning::boss(foot, to);
        held(&c, "union", d, 400, &|q| block(q).min(c.distance(q)));
    }
}

/// Bosses leaning square to the edge they cross (#1933), the seam up each one's side where its
/// foot's ellipse crosses that edge: grown, and shrunk.
#[test]
fn a_block_with_a_boss_leaning_square_across_its_edge_is_grown_and_shrunk() {
    for (y, to, d) in [(-1.0, 2.0, 2.0), (-1.0, 2.0, 3.0), (-2.0, 3.0, 1.0), (0.0, 3.0, 2.0)] {
        let c = Leaning::boss([20.0, y, 10.0], [20.0, to, 30.0]);
        held(&c, "union", d, 400, &|q| block(q).min(c.distance(q)));
    }
    let c = Leaning::boss([20.0, -1.0, 10.0], [20.0, 2.0, 30.0]);
    held(&c, "union", -2.0, 60, &|q| {
        let v = block(q).min(c.distance(q));
        if v > 0.0 { v } else { -searched(q, &c, false) }
    });
}

/// Bosses shrunk over the acute side of their foot (#1949), where the edge is as near as the wall
/// run on into the block and the block's top run on under the boss: the issue's by 1 and by a
/// little more, one a millimetre farther in, and two leaning farther.
#[test]
fn a_boss_is_shrunk_over_the_acute_side_of_its_foot() {
    for (foot, to, d) in [([20.0, -1.0, 10.0], [20.0, 2.0, 30.0], -1.0), ([20.0, -1.0, 10.0], [20.0, 2.0, 30.0], -1.01),
                          ([20.0, 0.0, 10.0], [20.0, 3.0, 30.0], -1.0), ([20.0, 10.0, 10.0], [26.0, 14.0, 30.0], -1.0),
                          ([20.0, 10.0, 10.0], [24.0, 10.0, 30.0], -2.0)] {
        let c = Leaning::boss(foot, to);
        held(&c, "union", d, 60, &|q| {
            let v = block(q).min(c.distance(q));
            if v > 0.0 { v } else { -searched(q, &c, false) }
        });
    }
}

/// The volume within `big.body` of `e` meshed from its field alone, its mesh closed.
pub(crate) fn meshed(e: &Elaborated, says: &str) -> f64 {
    let s = ent(e, "big.body").i();
    let mesh = gcs_core::solid::FieldMesher::new(&e.sketch, s).unwrap().finish().unwrap_or_else(|why| panic!("{says}: {why}"));
    let mut uses = std::collections::BTreeMap::new();
    let mut six = 0.0;
    for t in &mesh.triangles {
        for k in 0..3 { *uses.entry((t[k], t[(k + 1) % 3])).or_insert(0) += 1 }
        let [a, b, c] = t.map(|v| mesh.vertices[v as usize]);
        six += dot(a, cross(b, c));
    }
    assert!(uses.iter().all(|(&(a, b), &n)| n == 1 && uses.get(&(b, a)) == Some(&1)), "{says}: not closed");
    six / 6.0
}

/// Two of them meshed from their fields alone, as the page meshes them: read on the wrong side in
/// the acute wedge under the foot, each had a pocket of nothing there and no mesh closed.
#[test]
fn a_boss_shrunk_over_its_foot_is_meshed_from_its_field() {
    for (to, d) in [([26.0, 14.0, 30.0], -1.0), ([24.0, 10.0, 30.0], -2.0)] {
        let e = Leaning::boss([20.0, 10.0, 10.0], to).grown("union", d);
        let s = ent(&e, "big.body").i();
        let got = meshed(&e, &format!("{to:?}"));
        let want = volume(&e.sketch.exact_solid(s).unwrap().brep);
        assert!((got - want).abs() <= 2e-3 * want, "{to:?}: {got} against {want}");
    }
}

/// Bosses leaning a hair off square to the edge they cross, either way (#1950).
#[test]
fn a_block_with_a_boss_leaning_nearly_square_across_its_edge_is_grown() {
    for to in [[19.88, -1.26, 30.0], [20.12, -1.26, 30.0]] {
        let c = Leaning::boss([20.0, 0.8, 10.0], to);
        held(&c, "union", 2.0, 400, &|q| block(q).min(c.distance(q)));
    }
}

/// The two leans #1972 is of, each of the faces any lean beside it has, every one named as the
/// body's: one whose touch with the wall its foot sweeps stands a hair past that wall's own edge, and
/// one whose meeting with the wall ends at the corner, off its own branch.
#[test]
fn a_block_with_a_boss_leaning_square_to_within_a_hair_is_grown() {
    for x in [20.000187, 20.035] {
        let c = Leaning::boss([20.0, 0.8, 10.0], [x, -1.26, 30.0]);
        held(&c, "union", 2.0, 400, &|q| block(q).min(c.distance(q)));
        let e = c.grown("union", 2.0);
        let brep = &built(&e, 2.0, &format!("x = {x}")).brep;
        assert_eq!((brep.faces().len(), brep.edges().len()), (32, 85), "x = {x}");
        assert!(brep.faces().iter().all(|f| f.name.solid == "big.body" && f.name.face == "near"), "x = {x}");
    }
}

/// A boss whose end's plane passes a corner of the wall its foot sweeps, a corner the unions before have
/// cut off that wall's face (#1950).
#[test]
fn a_block_with_a_boss_whose_plane_passes_a_cut_corner_is_grown() {
    for (foot, to, d) in [([20.0, -1.22, 10.0], [14.97, 4.72, 30.0], 3.0),
                          ([20.0, -2.0, 10.0], [17.0, 4.0, 30.0], 3.0)] {
        let c = Leaning::boss(foot, to);
        held(&c, "union", d, 400, &|q| block(q).min(c.distance(q)));
    }
}

/// The boss a cone makes about the upright line through (20, 10): its apex at the height `apex`,
/// opening up it (`up` 1) or down it (-1) by `half` degrees, kept between `span` from the apex.
#[derive(Clone, Copy)]
struct Tapered { apex: f64, up: f64, half: f64, span: [f64; 2] }

impl Tapered {
    fn slope(&self) -> f64 { self.half.to_radians().tan() }

    /// The signed distance from it: in the plane through its axis, from the convex figure its two
    /// sides and two ends bound, whose corners are on its ends.
    fn distance(&self, p: V) -> f64 {
        let (r, s) = ((p[0] - 20.0).hypot(p[1] - 10.0), (p[2] - self.apex) * self.up);
        let (sin, cos) = self.half.to_radians().sin_cos();
        let [a, b] = self.span;
        let within = (r * cos - s * sin).max(a - s).max(s - b);
        if within <= 0.0 { return within }
        let to = |p: [f64; 2], q: [f64; 2]| {
            let (d, w) = ([q[0] - p[0], q[1] - p[1]], [r - p[0], s - p[1]]);
            let t = ((d[0] * w[0] + d[1] * w[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0.0, 1.0);
            (w[0] - t * d[0]).hypot(w[1] - t * d[1])
        };
        let (ra, rb) = (a * self.slope(), b * self.slope());
        to([ra, a], [rb, b]).min(to([0.0, a], [ra.max(1e-12), a])).min(to([0.0, b], [rb, b]))
    }

    fn grown(&self, verb: &str, d: f64) -> Elaborated {
        document([20.0, 10.0, self.apex], [20.0, 10.0, self.apex + 90.0 * self.up],
            &format!("std.sets.Cone(px, half: {}deg)", self.half), self.span, verb, d)
    }

    /// The distance of `p` from the boundary of the block with it united, or (`cut`) taken out,
    /// searched for over the boundary's patches: the wall, its ends, the block's sides, and the
    /// circles the wall meets the block's top and bottom in.
    fn searched(&self, p: V, cut: bool) -> f64 {
        let turn = [0.0, 2.0 * PI];
        let at = |t: f64, r: f64, s: f64| [20.0 + r * t.cos(), 10.0 + r * t.sin(), self.apex + self.up * s];
        let kept = |q: V| (block(q) <= 0.0) == cut;
        let k = self.slope();
        let mut d = least(p, [turn, self.span], 80, &|[t, s]| Some(at(t, k * s, s)).filter(|&q| kept(q)));
        for s in self.span {
            d = d.min(least(p, [turn, [0.0, k * s]], 48, &|[t, r]| Some(at(t, r, s)).filter(|&q| kept(q))));
        }
        for k in 0..3 {
            let (i, j) = ((k + 1) % 3, (k + 2) % 3);
            for level in [0.0, SIZE[k]] {
                d = d.min(least(p, [[0.0, SIZE[i]], [0.0, SIZE[j]]], 80, &|[u, v]| {
                    let mut q = [0.0; 3];
                    (q[i], q[j], q[k]) = (u, v, level);
                    (self.distance(q) >= 0.0).then_some(q)
                }));
            }
        }
        for level in [0.0, SIZE[2]] {
            let s = (level - self.apex) * self.up;
            if s < self.span[0] || s > self.span[1] { continue }
            d = d.min(least(p, [turn], 720, &|[t]| Some(at(t, k * s, s)).filter(|&q| block(q) <= 1e-12)));
        }
        d
    }

    /// The volume of the block with it, grown by `d`: Steiner's for the block, and what of the boss
    /// grown stands over it, its discs summed — each clear of the block's three farther sides, and
    /// less the segment the block grown, rounded at its top, still holds.
    fn grown_volume(&self, d: f64) -> f64 {
        let [x, y, z] = SIZE;
        let first = x * y * z + 2.0 * (x * y + y * z + z * x) * d + PI * (x + y + z) * d * d + 4.0 / 3.0 * PI * d.powi(3);
        let top = self.span.map(|s| self.apex + self.up * s).into_iter().fold(0.0, f64::max) + d;
        const N: usize = 20_000;
        let mut over = 0.0;
        for (lo, hi) in [(z, z + d), (z + d, top)] {
            let h = (hi - lo) / N as f64;
            for i in 0..N {
                let level = lo + (i as f64 + 0.5) * h;
                let (mut within, mut out) = (0.0, 30.0);
                if self.distance([20.0, 10.0, level]) > d { continue }
                for _ in 0..50 {
                    let m = 0.5 * (within + out);
                    if self.distance([20.0 + m, 10.0, level]) <= d { within = m } else { out = m }
                }
                let r: f64 = within;
                // the block grown reaches past its near side by this, at this level
                let past = 10.0 + (d * d - (level - z).powi(2)).max(0.0).sqrt();
                over += h * if level > z + d { PI * r * r } else if past >= r { 0.0 } else {
                    r * r * (past / r).acos() - past * (r * r - past * past).sqrt()
                };
            }
        }
        first + over
    }
}

/// **An upright tapered boss grown** (#1933): its wall is a cone, whose nearest point is read on the
/// one nappe the boss has — opening up and down, its apex far under it, just over it and at its own
/// tip, by slight angles and wide.
#[test]
fn a_block_with_a_tapered_boss_is_grown() {
    let issue = Tapered { apex: -60.0, up: 1.0, half: 5.0, span: [65.0, 95.0] };
    for (c, d) in [(issue, 2.0), (issue, 0.5), (issue, 3.0),
                   (Tapered { apex: -160.0, up: 1.0, half: 2.0, span: [165.0, 195.0] }, 1.0),
                   (Tapered { apex: -10.0, up: 1.0, half: 12.0, span: [15.0, 45.0] }, 1.0),
                   (Tapered { apex: 50.0, up: -1.0, half: 10.0, span: [15.0, 45.0] }, 2.0),
                   (Tapered { apex: 36.0, up: -1.0, half: 14.0, span: [1.0, 31.0] }, 1.0)] {
        let says = format!("{} deg, its apex at {}, by {d}", c.half, c.apex);
        let near = |q| block(q).min(c.distance(q));
        let got = held_to(&c.grown("union", d), &says, d, 400, &near, &near);
        let want = c.grown_volume(d);
        assert!((got - want).abs() <= 1e-6 * want, "{says}: {got} against {want}");
    }
}

/// A tapered boss shrunk, and a tapered hole grown and shrunk: where its wall is concave, or the
/// distance is read from within it, the nearest point of it searched for.
#[test]
fn a_tapered_boss_is_shrunk_and_a_tapered_hole_grown_and_shrunk() {
    let boss = Tapered { apex: -60.0, up: 1.0, half: 5.0, span: [65.0, 95.0] };
    for (c, d) in [(boss, -1.0), (Tapered { apex: 50.0, up: -1.0, half: 10.0, span: [15.0, 45.0] }, -1.5)] {
        let near = |q| block(q).min(c.distance(q));
        held_to(&c.grown("union", d), &format!("{} deg shrunk by {d}", c.half), d, 60, &near, &|q| {
            let v = near(q);
            if v > 0.0 { v } else { -c.searched(q, false) }
        });
    }
    let hole = Tapered { span: [50.0, 95.0], ..boss };
    for d in [1.0, -1.0] {
        let near = |q| block(q).min(hole.distance(q));
        held_to(&hole.grown("cut", d), &format!("a tapered hole by {d}"), d, 60, &near, &|q| {
            let within = block(q) < 0.0 && hole.distance(q) > 0.0;
            if within { -hole.searched(q, true) } else { hole.searched(q, true) }
        });
    }
}

/// **How far a cone's face is, read on its own nappe** (#1949): over the tip of a wide boss its
/// wall's other nappe is the nearer, and no part of the boss.  The wall is a frustum's, whose
/// nearest point is its generator's in the point's own plane.
#[test]
fn a_cones_face_is_as_far_as_its_own_nappe_is() {
    let c = Tapered { apex: 30.0, up: -1.0, half: 40.0, span: [1.0, 11.0] };
    let body = crate::body_sides::inside(&c.grown("union", -0.5)).body;
    let walls: Vec<usize> = (0..body.brep().0.faces().len()).filter(|&f| body.cone(f).is_some()).collect();
    assert!(!walls.is_empty());
    let mut rng = Rng::new(1949);
    for _ in 0..400 {
        let (x, turn, h) = (rng.uniform(0.0, 14.0), rng.uniform(0.0, 2.0 * PI), rng.uniform(0.0, 8.0));
        let p = [20.0 + x * turn.cos(), 10.0 + x * turn.sin(), c.apex + h];
        // (the generator from the boss's top to the block's, at 1 and 10 under the apex)
        let (w, t) = ([x - c.slope(), -h - 1.0], [9.0 * c.slope(), 9.0]);
        let s = ((w[0] * t[0] + w[1] * t[1]) / (t[0] * t[0] + t[1] * t[1])).clamp(0.0, 1.0);
        let want = (w[0] - s * t[0]).hypot(w[1] - s * t[1]);
        let got = body.nearest_distance(&walls, p);
        assert!((got - want).abs() <= 1e-9 * (1.0 + want), "{got} at {p:?}, not {want}");
    }
}
