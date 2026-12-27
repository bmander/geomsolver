//! Rings that run through a point and come out on their other side.
//!
//! An edge bounds the sweep where one of its faces comes forward and the
//! other goes back. Where it moves along itself for an instant both change
//! over at once: what it bounds narrows to a point and goes on beyond, its
//! contacts with the two faces having crossed. So with a surface the motion
//! keeps, which an edge can touch at one place all along. A contact is traced on
//! through that point as if nothing were there, and the edge's ring is a
//! bow with one of its loops the wrong way round. Here each contact is
//! parted at the point, and a ring that crosses itself there goes round
//! one loop and then the other.
use super::piece::{edge_curve, Material};
use super::source::Source;
use crate::{
    swept::degree::{Generator, Hit, Seam},
    trajectory::Twist,
    util::space::*,
    V,
};

type Wire = (Generator, Vec<(usize, usize, bool)>);

/// What an edge's velocity has across it at `u` and `t`, in two directions.
fn sideways(src: &Source, edge: usize, u: f64, t: f64, axes: [V; 2]) -> Option<[f64; 2]> {
    let (p, d) = edge_curve(src.tool, edge).d1(u);
    let v = Twist::body(src.path.at(t).ok()?).velocity(p);
    let v = sub(v, scale(d, dot(v, d) / dot(d, d)));
    Some(axes.map(|a| dot(a, v)))
}

/// Where an edge moves along itself, near `u` and `t`.
fn still(src: &Source, edge: usize, mut x: [f64; 2], reach: [f64; 2]) -> Option<[f64; 2]> {
    let from = x;
    for _ in 0..30 {
        let (a, b) = across(normalised(edge_curve(src.tool, edge).d1(x[0]).1)?);
        let f = |x: [f64; 2]| sideways(src, edge, x[0], x[1], [a, b]);
        let r = f(x)?;
        let mut j = [[0.; 2]; 2];
        for k in 0..2 {
            let h = 1e-4 * reach[k].max(1e-9);
            let (mut p, mut q) = (x, x);
            p[k] = (x[k] + h).min(if k == 1 { 1. } else { f64::MAX });
            q[k] = (x[k] - h).max(if k == 1 { 0. } else { f64::MIN });
            let (y, z) = (f(p)?, f(q)?);
            (0..2).for_each(|i| j[i][k] = (y[i] - z[i]) / (p[k] - q[k]));
        }
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        let step = [(r[0] * j[1][1] - r[1] * j[0][1]) / det, (r[1] * j[0][0] - r[0] * j[1][0]) / det];
        if !step.iter().all(|s| s.is_finite()) {
            return None;
        }
        (0..2).for_each(|k| x[k] -= step[k].clamp(-reach[k], reach[k]));
        x[1] = x[1].clamp(0., 1.);
        if (0..2).any(|k| (x[k] - from[k]).abs() > 2. * reach[k]) {
            return None;
        }
        if (0..2).all(|k| step[k].abs() < 1e-12 * (1. + x[k].abs())) {
            return Some(x);
        }
    }
    None
}

/// A contact of an edge with one of its faces where it runs through such a
/// point.
struct Pass {
    arc: usize,
    side: usize,
    /// The point lies after this station.
    after: usize,
    at: [f64; 2],
    /// How far before or after that step it lies, for a part of the step.
    beside: f64,
    /// It is the end of the trace, which was followed to it.
    ends: bool,
}

/// Where within the step after station `k` a quantity read along an arc comes
/// to nought: once where it changes sign, and twice where it goes on from
/// either side to beyond it.
fn turns(line: &[Seam], ways: &[f64], k: usize) -> Vec<f64> {
    let (a, b) = (ways[k], ways[k + 1]);
    if a * b < 0. {
        return vec![a / (a - b)];
    }
    if !(a * b > 0.) || k == 0 || k + 2 >= line.len() {
        return vec![];
    }
    let gap = |i: usize| distance(line[i].point, line[i + 1].point).max(1e-12);
    let first = a / (ways[k - 1] - a) * gap(k - 1) / gap(k);
    let last = b / (ways[k + 2] - b) * gap(k + 1) / gap(k);
    if first > 0. && last > 0. && first + last < 1. { vec![first, 1. - last] } else { vec![] }
}

fn passes(src: &Source, arcs: &[Vec<Seam>], arc: usize) -> Vec<Pass> {
    let line = &arcs[arc];
    let mut out = vec![];
    for side in 0..2 {
        let (Generator::Edge(e), Generator::Face(_) | Generator::Slid(_)) =
            (line[0].sides[side].generator, line[0].sides[1 - side].generator) else { continue };
        let m = Material::new(src, Generator::Edge(e));
        // On the contact the velocity lies in the face, to one side of the
        // edge or the other.
        let way = |z: &Seam| -> f64 {
            let h = &z.sides[side];
            let Some((_, d, ..)) = m.jet(h.args) else { return 0. };
            dot(cross(d[0], d[2]), h.normal)
        };
        let ways: Vec<f64> = line.iter().map(way).collect();
        for k in 0..line.len() - 1 {
            let x = line[k].sides[side].args;
            let mut y = line[k + 1].sides[side].args;
            m.near(&mut y, x);
            for f in turns(line, &ways, k) {
                let from = [x[0] + f * (y[0] - x[0]), x[2] + f * (y[2] - x[2])];
                // It can turn back in one of the two on the way, so each is looked
                // for as far as the step is long.
                let Some((_, d, ..)) = m.jet(x) else { continue };
                let speed = [norm(d[0]), norm(d[2])];
                let step = [(y[0] - x[0]) * speed[0], (y[2] - x[2]) * speed[1]];
                let length = step[0].hypot(step[1]);
                let reach = speed.map(|s| length / s.max(1e-9));
                let least = [1e-6 * (1. + x[0].abs()), 1e-7];
                let reach = [0, 1].map(|k| reach[k].max(least[k]));
                let ends = |at: &[f64; 2]| {
                    let there = src.path.at(at[1]).ok().map(|m| m.point(edge_curve(src.tool, e).d1(at[0]).0));
                    [&line[0], &line[line.len() - 1]].iter().any(|z| there.is_none_or(|p| distance(p, z.point) < 1e-5))
                };
                // (and beside the step, not before or after it)
                let beside = |at: &[f64; 2]| {
                    let d = [(at[0] - x[0]) * speed[0], (at[1] - x[2]) * speed[1]];
                    let f = (d[0] * step[0] + d[1] * step[1]) / (length * length);
                    (-f).max(f - 1.).max(0.)
                };
                let Some(at) = still(src, e, from, reach).filter(|at| beside(at) < 0.1) else { continue };
                let pass = Pass { arc, side, after: k, at, beside: beside(&at), ends: ends(&at) };
                // One by a station is found from the steps on both sides of it.
                let same = |p: &&mut Pass| {
                    p.side == side && p.after + 1 >= k && (0..2).all(|i| (p.at[i] - at[i]).abs() < least[i])
                };
                match out.iter_mut().find(same) {
                    Some(p) if pass.beside < p.beside => *p = pass,
                    Some(_) => {}
                    None => out.push(pass),
                }
            }
        }
    }
    out
}

/// How an edge's contact with a face runs through such a point, in the
/// edge's arguments and the velocity's rates of them.
///
/// The contact is where the velocity's part across the edge has none along
/// the face's normal. At the point there is no such part, so its derivatives
/// are the whole of it, and the normal may turn as it likes.
fn through(src: &Source, edge: usize, face: usize, uv: [f64; 2], at: [f64; 2]) -> Option<[f64; 2]> {
    let (a, b) = across(normalised(edge_curve(src.tool, edge).d1(at[0]).1)?);
    let [_, p, q, ..] = super::source::second(&src.tool.faces()[face].surface, src.periods[face], uv)?;
    let n = normalised(cross(p, q))?;
    let along = |x: [f64; 2]| {
        let [v, w] = sideways(src, edge, x[0], x[1], [a, b])?;
        Some(v * dot(a, n) + w * dot(b, n))
    };
    let mut g = [0.; 2];
    for k in 0..2 {
        // As far on both sides as the motion has.
        let h = 1e-5 * if k == 0 { 1. + at[0].abs() } else { 1. };
        let h = if k == 1 { h.min(at[1]).min(1. - at[1]) } else { h };
        let (mut x, mut y) = (at, at);
        x[k] -= h;
        y[k] += h;
        g[k] = (along(y)? - along(x)?) / (2. * h);
    }
    let d = [-g[1], g[0]];
    (d.iter().all(|x| x.is_finite()) && d[0].hypot(d[1]) > 0.).then_some(d)
}

/// The contact at the point itself.
fn station(src: &Source, line: &[Seam], p: &Pass) -> Option<Seam> {
    let (a, b) = (&line[p.after], &line[p.after + 1]);
    let Generator::Edge(e) = a.sides[p.side].generator else { return None };
    let q = edge_curve(src.tool, e).d1(p.at[0]).0;
    let m = src.path.at(p.at[1]).ok()?;
    let point = m.point(q);
    let mut out = *a;
    out.point = point;
    out.tangent = normalised(sub(b.point, a.point))?;
    for s in 0..2 {
        let normal = normalised(add(a.sides[s].normal, b.sides[s].normal))?;
        let args = if s == p.side {
            [p.at[0], 0., p.at[1]]
        } else {
            let x = a.sides[s].args;
            // A kept surface is where it is in space, at no instant of its own.
            let (surface, periods, q, t) = match a.sides[s].generator {
                Generator::Face(f) => (&src.tool.faces()[f].surface, src.periods[f], q, p.at[1]),
                Generator::Slid(k) => (&src.kept[k], src.kept[k].periods(), point, x[2]),
                _ => return None,
            };
            let mut uv = surface.inverse_near(q, [x[0], x[1]]);
            for k in 0..2 {
                if let Some(w) = periods[k] {
                    uv[k] -= w * ((uv[k] - x[k]) / w).round();
                }
            }
            [uv[0], uv[1], t]
        };
        out.sides[s] = Hit { args, normal, point, ..a.sides[s] };
    }
    Some(out)
}

/// Where a ring comes to a point of its edge, and goes on after use `after`.
struct Joint {
    wire: usize,
    after: usize,
    /// The ways it comes from and goes to.
    ways: [[f64; 2]; 2],
}

/// Whether an edge bounds the sweep at `u` and `t`: the one of its faces
/// comes forward there and the other goes back.
fn bounds(src: &Source, edge: usize, u: f64, t: f64) -> Option<bool> {
    let tool = src.tool;
    let id = tool.edge_ids().nth(edge)?;
    let e = tool.edge(id);
    let v = Twist::body(src.path.at(t).ok()?).velocity(edge_curve(tool, edge).d1(u).0);
    let mut out = 1.;
    for side in tool.edge_uses(id) {
        let f = tool.face(side.face);
        let uv = f.loops[side.lp][side.at].pcurve.at(u, e, &f.surface, tool.vertices());
        out *= dot(f.surface.normal(uv)?, v) * if f.reversed { -1. } else { 1. };
    }
    Some(out < 0.)
}

/// The shell of ring `x` turned to run the other way, unless `w` is of it too.
fn turn(wires: &mut [Wire], x: usize, w: usize) -> bool {
    let mut own = vec![false; wires.len()];
    let mut arcs = std::collections::BTreeSet::new();
    let mut next = vec![x];
    own[x] = true;
    while let Some(i) = next.pop() {
        arcs.extend(wires[i].1.iter().map(|u| u.0));
        for (k, other) in wires.iter().enumerate() {
            if !own[k] && other.1.iter().any(|u| arcs.contains(&u.0)) {
                own[k] = true;
                next.push(k);
            }
        }
    }
    if own[w] {
        return false;
    }
    for (_, uses) in wires.iter_mut().zip(own).filter(|w| w.1).map(|w| w.0) {
        uses.reverse();
        uses.iter_mut().for_each(|u| u.2 = !u.2);
    }
    true
}

/// `arcs` and `wires` with every such ring parted.
pub fn part(src: &Source, arcs: &mut Vec<Vec<Seam>>, wires: &mut Vec<Wire>) {
    let mut found: Vec<Pass> = crate::util::par::indices(arcs.len(), |i| passes(src, arcs, i)).into_iter().flatten().collect();
    let mut points: Vec<(Generator, [f64; 2])> = vec![];
    while let Some(p) = found.pop() {
        points.push((arcs[p.arc][0].sides[p.side].generator, p.at));
        if p.ends {
            continue;
        }
        let Some(z) = station(src, &arcs[p.arc], &p) else { continue };
        let next = arcs.len();
        let line = &arcs[p.arc];
        // A station at the point gives way to it.
        let here = |s: &Seam| distance(s.point, z.point) < 1e-6;
        let (lo, hi) = (p.after, p.after + 1);
        let lo = if lo > 0 && here(&line[lo]) { lo } else { lo + 1 };
        let hi = if hi + 1 < line.len() && here(&line[hi]) { hi + 1 } else { hi };
        let mut first = line[..lo].to_vec();
        first.push(z);
        let mut second = vec![z];
        second.extend_from_slice(&line[hi..]);
        // The passes still to come lie on one part or the other.
        for y in found.iter_mut().filter(|y| y.arc == p.arc && y.after > p.after) {
            y.arc = next;
            y.after = (y.after + 1).saturating_sub(hi);
        }
        arcs[p.arc] = first;
        arcs.push(second);
        for (_, uses) in wires.iter_mut() {
            *uses = uses
                .iter()
                .flat_map(|&(arc, side, back)| match (arc == p.arc, back) {
                    (false, _) => vec![(arc, side, back)],
                    (true, false) => vec![(arc, side, false), (next, side, false)],
                    (true, true) => vec![(next, side, true), (arc, side, true)],
                })
                .collect();
        }
    }
    let mut done: Vec<(Generator, [f64; 2])> = vec![];
    for (edge, at) in points {
        let m = Material::new(src, edge);
        let off = |x: V| {
            let mut x = x;
            m.near(&mut x, [at[0], 0., at[1]]);
            [x[0] - at[0], x[2] - at[1]]
        };
        let here = |x: V| {
            let d = off(x);
            d[0].abs() < 1e-6 * (1. + at[0].abs()) && d[1].abs() < 1e-6
        };
        if done.iter().any(|d| d.0 == edge && here([d.1[0], 0., d.1[1]])) {
            continue;
        }
        done.push((edge, at));
        uncross(&m, arcs, wires, edge, at, &here, &off);
    }
}

/// The two passes of an edge's rings through a point go over to each other's
/// ways on, where they cross.
fn uncross(
    m: &Material,
    arcs: &[Vec<Seam>],
    wires: &mut Vec<Wire>,
    edge: Generator,
    at: [f64; 2],
    here: &dyn Fn(V) -> bool,
    off: &dyn Fn(V) -> [f64; 2],
) {
    let speed = m.jet([at[0], 0., at[1]]).map_or([1.; 2], |j| [norm(j.1[0]), norm(j.1[2])]);
    // The first station of a use well away from its end, from the point.
    let way = |(arc, side, back): (usize, usize, bool), last: bool| -> [f64; 2] {
        let line = &arcs[arc];
        let from_end = last != back;
        let n = line.len();
        let x = |i: usize| off(line[if from_end { n - 1 - i } else { i }].sides[side].args);
        let scaled = |d: [f64; 2]| [d[0] * speed[0], d[1] * speed[1]];
        let i = (1..n).find(|&i| { let d = scaled(x(i)); d[0].hypot(d[1]) > 1e-2 }).unwrap_or(n - 1);
        let chord = scaled(x(i));
        // Two contacts can cross at less of an angle than either bends by on
        // the way to there.
        let end = &line[if from_end { n - 1 } else { 0 }].sides;
        let (Generator::Edge(e), Generator::Face(f)) = (end[side].generator, end[1 - side].generator) else { return chord };
        let Some(d) = through(m.src, e, f, [end[1 - side].args[0], end[1 - side].args[1]], at).map(scaled) else { return chord };
        if d[0] * chord[0] + d[1] * chord[1] < 0. { [-d[0], -d[1]] } else { d }
    };
    let mut joints: Vec<Joint> = vec![];
    for (w, (g, uses)) in wires.iter().enumerate().filter(|w| w.1 .0 == edge) {
        debug_assert!(*g == edge);
        for (k, &u) in uses.iter().enumerate() {
            let v = uses[(k + 1) % uses.len()];
            let line = &arcs[u.0];
            if here(line[if u.2 { 0 } else { line.len() - 1 }].sides[u.1].args) {
                joints.push(Joint { wire: w, after: k, ways: [way(u, true), way(v, false)] });
            }
        }
    }
    let [a, b] = &joints[..] else { return };
    // Whether one of the other's ways lies on either side of a pass.
    let angle = |x: [f64; 2]| x[1].atan2(x[0]);
    let from = angle(a.ways[0]);
    let round = |x: [f64; 2]| (angle(x) - from).rem_euclid(std::f64::consts::TAU);
    let on = round(a.ways[1]);
    if (round(b.ways[0]) < on) == (round(b.ways[1]) < on) {
        return;
    }
    let (w, x) = (a.wire, b.wire);
    // Rings of two shells may meet here, each traced either way round. The
    // edge bounds the sweep in two opposite parts of the four about the point,
    // and a ring that comes in along the one side of a part goes out along its
    // other. Neither ring has a side of its own before they are parted.
    let out = round(b.ways[1]) < on;
    let side = round(b.ways[usize::from(out)]);
    let bounds = |angle: f64| {
        let Generator::Edge(e) = edge else { return None };
        const OFF: f64 = 1e-3;
        let d = [angle.cos() / speed[0], angle.sin() / speed[1]].map(|d| OFF * d);
        bounds(m.src, e, at[0] + d[0], at[1] + d[1])
    };
    let within = [from + 0.5 * side, from + 0.5 * (side + on)].map(bounds);
    let against = matches!(within, [Some(i), Some(j)] if i != j && i != out);
    let (after, last) = (a.after, b.after);
    if w != x {
        let n = wires[x].1.len();
        let last = if against && turn(wires, x, w) { (2 * n - 2 - last) % n } else { last };
        join(wires, w, after, x, last);
    } else {
        let (i, j) = (after.min(last), after.max(last));
        let mut rest = wires[w].1.clone();
        let own: Vec<_> = rest.drain(i + 1..=j).collect();
        if rest.is_empty() || own.is_empty() {
            return;
        }
        wires[w].1 = rest;
        wires.push((edge, own));
    }
}

/// Ring `x` goes into ring `w`, from after its own use `b` to after use `a`.
fn join(wires: &mut Vec<Wire>, w: usize, a: usize, x: usize, b: usize) {
    let mut other = wires[x].1.clone();
    let n = other.len();
    other.rotate_left((b + 1) % n);
    wires[w].1.splice(a + 1..a + 1, other);
    wires.remove(x);
}
