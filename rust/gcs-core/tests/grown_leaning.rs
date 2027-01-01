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
struct Leaning { foot: V, to: V, span: [f64; 2] }

impl Leaning {
    fn boss(foot: V, to: V) -> Leaning { Leaning { foot, to, span: [0.0, 40.0] } }

    /// How far along the axis, and how far off it.
    fn at(&self, p: V) -> (f64, f64) {
        let a = self.along();
        let w = sub(p, self.foot);
        let s = dot(w, a);
        (s, norm(sub(w, scale(a, s))))
    }
    fn along(&self) -> V { let a = sub(self.to, self.foot); scale(a, 1.0 / norm(a)) }

    /// The signed distance from it, positive outside.
    fn distance(&self, p: V) -> f64 {
        let (s, r) = self.at(p);
        convex([r - R, (self.span[0] - s).max(s - self.span[1])])
    }

    /// The document of the block, with this united (`union`) or cut from it (`cut`), grown by `d`.
    fn grown(&self, verb: &str, d: f64) -> Elaborated {
        let say = |p: V| format!("({}, {}, {})", p[0], p[1], p[2]);
        let (a, b, [lo, hi]) = (say(self.foot), say(self.to), self.span);
        solved(&format!("unit mm\nuse std\nuse std.solids (cut, union)\nuse std.sets\nuse std.rounds\n\
            in std.top {{\n  loop := step(u: 40mm, v: 0mm) (r := line) -> step(v: 40mm) (b := line) ->\n    \
            step(u: 0mm) (l := line) -> step(v: 0mm) (f := line) -> close\n  \
            c := point hint((8mm, 8mm))\n  fix((8mm, 8mm)) c\n}}\n\
            pa := point hint({a})\npb := point hint({b})\nfix({a}) pa\nfix({b}) pb\npx := line(pa, pb)\n\
            p := solid({{ q | q in std.sets.Cylinder(px, r: {R}mm); pa distance(in: ({lo}mm, {hi}mm), along: px) q }})\n\
            part := solid(std.solids.Prism(face(loop), from: 0mm, to: 20mm))\np {verb} part\n\
            big := std.rounds.Grown(part, d: {d}mm)\n"))
    }
}

/// The signed distance from what two square bounds hold, `x` the point's from each.
fn convex<const N: usize>(x: [f64; N]) -> f64 {
    let out = x.iter().map(|v| v.max(0.0).powi(2)).sum::<f64>().sqrt();
    if out > 0.0 { out } else { x.iter().copied().fold(f64::NEG_INFINITY, f64::max) }
}

/// The signed distance from the block.
fn block(p: V) -> f64 { convex([0, 1, 2].map(|k| (-p[k]).max(p[k] - SIZE[k]))) }

/// The least distance of `p` from the points `at` gives over the box `over`: the best of a grid,
/// then grids closing about it, `at` none where its point is no part of the boundary.
fn least<const N: usize>(p: V, over: [[f64; 2]; N], first: usize, at: &dyn Fn([f64; N]) -> Option<V>) -> f64 {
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
fn searched(p: V, c: &Leaning, cut: bool) -> f64 {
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
    let e = c.grown(verb, d);
    let exact = built(&e, d, &says);
    let field = MaterialField::read(&e.sketch, ent(&e, "big.body").i(), 1e-10).unwrap();
    let at = Located::new(&exact.brep, 1e-7);
    let mut rng = Rng::new(1914);
    let (lo, hi) = exact.brep.bounds();
    let mut left = n;
    while left > 0 {
        let q: V = std::array::from_fn(|k| rng.uniform(lo[k] - 1.0, hi[k] + 1.0));
        // (a cheap bound first: nearly all of the box is far from the boundary)
        if (block(q).min(c.distance(q)) - d).abs() > 1.5 { continue }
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
