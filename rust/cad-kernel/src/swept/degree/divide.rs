//! A source's closed faces divided, before it is swept.
//!
//! A ball is one face wrapped round to a seam and pinched at two poles, and
//! no chart of it is regular all over. What its contact bounds then has rings
//! that wind, or holds a pole, or has no ring at all. Cut into patches that
//! each lie in one regular chart, the solid is the same, point for point, and
//! every sheet it sweeps ends at a ring in a plane of parameters.
//!
//! The cuts are circles of the surface, and are found in space: the seam and
//! the poles bound nothing, so they are dropped first, and a cut splits what
//! is left of the boundary where its side changes sign.
use super::trim::Domain;
use crate::{
    geom::{Curve, Frame, Rigid, Surface},
    topo::{Brep, Coedge, EdgeCurve, EdgeId, Editor, Face, FaceId, Pcurve, VertexId},
    util::space::*,
    KernelError, V,
};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// The way each edge of a boundary is taken.
type Loop = Vec<(EdgeId, bool)>;

/// Closed curves of a surface, and a function that changes sign across them
/// and nowhere else on it.
struct Cut {
    curves: Vec<Curve>,
    side: Box<dyn Fn(V) -> f64>,
    /// How near its curves a vertex is on them.
    near: f64,
}

/// Where a cut starts from. Off every angle a drawing uses, so that it runs
/// along no edge, and along no contact of a motion straight on.
const OFF: f64 = 0.3819660113;

/// A circle of a cut. One that nothing crosses has a vertex where it begins,
/// and that is off those angles too: a torus turned about its axis touches the
/// cylinder about it all along its equator, and a vertex there would be on the
/// contact at every instant.
fn arc(o: V, z: V, r: f64) -> Curve {
    let f = Frame::about(o, z);
    let a = 2. * OFF;
    Curve::Circle(Frame::new(o, z, f.dir([a.cos(), a.sin(), 0.])), r)
}

/// Planes through the centre, square to each other.
fn sphere_cuts(f: &Frame, r: f64, phase: f64) -> Vec<Cut> {
    // Turned about a leaning axis, off the frame's own planes.
    let turn = Rigid::turn([0.; 3], unit([0.41, 0.83, 0.37]), OFF + phase);
    let c = f.o;
    [f.x, f.y, f.z]
        .map(|n| turn.vector(n))
        .into_iter()
        .map(|n| Cut {
            curves: vec![arc(c, n, r)],
            side: Box::new(move |p| dot(n, sub(p, c))),
            near: 1e-9 * r,
        })
        .collect()
}

/// Two planes through the axis, and the circles at two heights of the tube.
fn torus_cuts(f: &Frame, big: f64, r: f64, wraps: [bool; 2], phase: f64) -> Vec<Cut> {
    let f = *f;
    let mut out = vec![];
    if wraps[0] {
        for k in 0..2 {
            let a = OFF + phase + k as f64 * FRAC_PI_2;
            let e = f.dir([a.cos(), a.sin(), 0.]);
            let n = cross(f.z, e);
            let curves = [big, -big].map(|x| arc(add(f.o, scale(e, x)), n, r)).to_vec();
            let side = Box::new(move |p| dot(n, sub(p, f.o)));
            out.push(Cut { curves, side, near: 1e-9 * big });
        }
    }
    if wraps[1] {
        let b = OFF + phase;
        let curves = [b, b + PI]
            .map(|v| arc(add(f.o, scale(f.z, r * v.sin())), f.z, big + r * v.cos()))
            .to_vec();
        let side = move |p: V| {
            let [x, y, z] = f.local(p);
            z * b.cos() - (x.hypot(y) - big) * b.sin()
        };
        out.push(Cut { curves, side: Box::new(side), near: 1e-9 * big });
    }
    out
}

/// Two planes through the axis of a curve turned about it, and the circles of
/// two of its points where it closes.
fn turned_cuts(s: &Surface, f: &Frame, c: &Curve, wraps: [bool; 2], phase: f64, size: f64) -> Vec<Cut> {
    let (f, near) = (*f, 1e-9 * size);
    let mut out = vec![];
    if wraps[0] {
        for k in 0..2 {
            let a = OFF + phase + k as f64 * FRAC_PI_2;
            let n = cross(f.z, f.dir([a.cos(), a.sin(), 0.]));
            let curves = [a, a + PI].map(|a| c.moved(&Rigid::turn(f.o, f.z, a))).to_vec();
            out.push(Cut { curves, side: Box::new(move |p| dot(n, sub(p, f.o))), near });
        }
    }
    if let (true, Some(whole)) = (wraps[1], c.period()) {
        let from = whole * (OFF + phase) / TAU;
        let curves = [0., 0.5]
            .map(|k| {
                let [x, y, z] = f.local(c.point(from + k * whole));
                arc(add(f.o, scale(f.z, z)), f.z, x.hypot(y))
            })
            .to_vec();
        let s = s.clone();
        let side = move |p: V| size * (TAU * (s.inverse(p)[1] - from) / whole).sin();
        out.push(Cut { curves, side: Box::new(side), near });
    }
    out
}

/// Which parameters a face wraps round, and whether it has a pole.
fn wraps(b: &Brep, f: &Face) -> ([bool; 2], bool) {
    let mut seen: BTreeMap<EdgeId, [f64; 2]> = BTreeMap::new();
    let (mut round, mut pole) = ([false; 2], false);
    for c in f.loops.iter().flatten() {
        let e = b.edge(c.edge);
        pole |= matches!(e.curve, EdgeCurve::Degenerate);
        let uv = c.pcurve.at(0.5 * (e.t[0] + e.t[1]), e, &f.surface, b.vertices());
        if let Some(q) = seen.insert(c.edge, uv) {
            for k in 0..2 {
                round[k] |= f.surface.periods()[k].is_some_and(|p| (uv[k] - q[k]).abs() > 0.5 * p);
            }
        }
    }
    (round, pole)
}

/// The boundary of a face without its seams and poles: its uses in rings that
/// close in space.
fn outline(b: &Brep, f: &Face) -> Option<Vec<Loop>> {
    let mut count: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for c in f.loops.iter().flatten() {
        *count.entry(c.edge).or_default() += 1;
    }
    let left: Loop = f
        .loops
        .iter()
        .flatten()
        .filter(|c| count[&c.edge] == 1 && !matches!(b.edge(c.edge).curve, EdgeCurve::Degenerate))
        .map(|c| (c.edge, c.reversed))
        .collect();
    rings(b.edges(), left, None)
}

/// Uses joined end to end. Where a vertex has more than one way on, that is
/// the next one round to the inside, which is to the left of every use as
/// `outward` has it. Without that there is none.
fn rings(
    edges: &[crate::topo::Edge],
    mut left: Loop,
    outward: Option<&dyn Fn(V) -> Option<V>>,
) -> Option<Vec<Loop>> {
    let ends = |(e, r): (EdgeId, bool)| {
        let v = edges[e.index()].v;
        if r { [v[1], v[0]] } else { v }
    };
    let mut out = vec![];
    while let Some(first) = left.pop() {
        // It is among its own ways on: a ring may come by its start and go on.
        left.push(first);
        let mut ring = vec![first];
        loop {
            let back = *ring.last()?;
            let at = ends(back)[1];
            let ways: Vec<usize> = (0..left.len()).filter(|&k| ends(left[k])[0] == at).collect();
            let k = match ways[..] {
                [] => return None,
                [k] => k,
                _ => inmost(edges, back, &left, &ways, outward?)?,
            };
            let next = left.remove(k);
            if next == first {
                break;
            }
            ring.push(next);
        }
        out.push(ring);
    }
    Some(out)
}

/// Of the ways on from the end of a use, the one that bounds what is on its
/// inside there. Two that are tangent are told apart a little way along them.
fn inmost(
    edges: &[crate::topo::Edge],
    back: (EdgeId, bool),
    left: &Loop,
    ways: &[usize],
    outward: &dyn Fn(V) -> Option<V>,
) -> Option<usize> {
    let curve = |e: EdgeId| match &edges[e.index()].curve {
        EdgeCurve::Curve(c) => Some((c, edges[e.index()].t)),
        _ => None,
    };
    let least = ways.iter().map(|&k| left[k].0).chain([back.0]).filter_map(|e| {
        let (c, t) = curve(e)?;
        Some(norm(c.d1(t[0]).1) * (t[1] - t[0]))
    });
    let step = 1e-3 * least.fold(f64::MAX, f64::min);
    // The way out along a use from its start, or back along it from its end.
    let way = |(e, reversed): (EdgeId, bool), from_end: bool| {
        let (c, t) = curve(e)?;
        let high = reversed != from_end;
        let (p, d) = c.d1(t[usize::from(high)]);
        let u = step / norm(d);
        Some((p, sub(c.point(if high { t[1] - u } else { t[0] + u }), p)))
    };
    let (p, x) = way(back, true)?;
    let x = unit(x);
    // Round from it by the inside, which is to its right as seen going out.
    let y = scale(cross(outward(p)?, x), -1.);
    let round = |k: usize| {
        let (_, d) = way(left[k], false)?;
        Some(dot(d, y).atan2(dot(d, x)).rem_euclid(TAU))
    };
    let all: Option<Vec<(f64, usize)>> = ways.iter().map(|&k| Some((round(k)?, k))).collect();
    all?.into_iter().min_by(|a, b| a.0.total_cmp(&b.0)).map(|x| x.1)
}

/// Where the side changes along a stretch of an edge. Nearer than `near` it is
/// on neither.
fn crossings(
    c: &Curve,
    [a, b]: [f64; 2],
    side: &dyn Fn(V) -> f64,
    near: f64,
) -> Vec<f64> {
    const N: usize = 96;
    let read = |t: f64| side(c.point(t));
    let known = (0..=N)
        .map(|i| a + (b - a) * i as f64 / N as f64)
        .filter(|&t| near == 0. || read(t).abs() > near);
    let known: Vec<f64> = known.collect();
    let mut out = vec![];
    for w in known.windows(2) {
        let (mut l, mut h) = (w[0], w[1]);
        let up = read(h) > 0.;
        if (read(l) > 0.) == up {
            continue;
        }
        for _ in 0..80 {
            let m = 0.5 * (l + h);
            if (read(m) > 0.) == up { h = m } else { l = m }
        }
        out.push(0.5 * (l + h));
    }
    out
}

/// Part of a face, the side of each cut it is on.
struct Part {
    rings: Vec<Loop>,
    sides: Vec<f64>,
}

/// The cuts, kept clear of the boundary's vertices and of running along it.
fn clear(b: &Brep, rings: &[Loop], cuts: &[Cut], size: f64) -> bool {
    let edge = |e: EdgeId| b.edge(e);
    rings.iter().flatten().all(|&(e, _)| {
        let (e, EdgeCurve::Curve(c)) = (edge(e), &edge(e).curve) else { return false };
        cuts.iter().all(|cut| {
            let near = |t: f64| (cut.side)(c.point(t)).abs() < 1e-3 * size;
            !near(e.t[0])
                && crossings(c, e.t, &*cut.side, 0.).into_iter().all(|t| {
                    let step = 0.02 * (e.t[1] - e.t[0]);
                    let d = (cut.side)(c.point(t + step)) - (cut.side)(c.point(t - step));
                    d.abs() > 0.1 * norm(sub(c.point(t + step), c.point(t - step)))
                })
        })
    })
}

/// Every edge of the parts that a cut crosses is cut there, for all its faces.
fn cross_edges(edit: &mut Editor, parts: &mut [Part], cut: &Cut) -> Option<()> {
    let mut at: BTreeMap<EdgeId, Vec<(f64, VertexId)>> = BTreeMap::new();
    let used: BTreeSet<EdgeId> = parts.iter().flat_map(|p| p.rings.iter().flatten().map(|u| u.0)).collect();
    for e in used {
        let edge = edit.edges()[e.index()].clone();
        let EdgeCurve::Curve(c) = &edge.curve else { return None };
        for t in crossings(c, edge.t, &*cut.side, cut.near) {
            // One at an end of it is a vertex already.
            let ends = edge.v.map(|v| edit.vertices()[v.index()].p);
            if ends.iter().any(|&q| norm(sub(q, c.point(t))) < cut.near) {
                continue;
            }
            let v = edit.vertex(c.point(t));
            at.entry(e).or_default().push((t, v));
        }
    }
    let pieces = edit.cut_edges(&at);
    for ring in parts.iter_mut().flat_map(|p| &mut p.rings) {
        *ring = ring
            .iter()
            .flat_map(|&(e, r)| {
                let mut ids = pieces.get(&e).cloned().unwrap_or(vec![e]);
                if r { ids.reverse() }
                ids.into_iter().map(move |i| (i, r))
            })
            .collect();
    }
    Some(())
}

/// The parts of a face on either side of a cut its edges are cut at. `holds`
/// tells whether a point of the surface is in the part.
fn cut(
    edit: &mut Editor,
    part: &Part,
    cut: &Cut,
    outward: &dyn Fn(V) -> Option<V>,
    holds: &dyn Fn(V, &[f64]) -> bool,
) -> Option<[Part; 2]> {
    let uses: Loop = part.rings.iter().flatten().copied().collect();
    let on: BTreeSet<VertexId> = uses.iter().flat_map(|u| edit.edges()[u.0.index()].v).collect();
    let mut sides: [Loop; 2] = [vec![], vec![]];
    for (e, r) in uses {
        let edge = &edit.edges()[e.index()];
        let EdgeCurve::Curve(c) = &edge.curve else { return None };
        let at = |f: f64| (cut.side)(c.point(edge.t[0] + (edge.t[1] - edge.t[0]) * f));
        let mut s = at(0.5);
        if [0.25, 0.5, 0.75].iter().all(|&f| at(f).abs() <= cut.near) {
            // It runs along the cut, and what is inside of it tells.
            let (p, d) = c.d1(0.5 * (edge.t[0] + edge.t[1]));
            let left = unit(cross(outward(p)?, scale(d, if r { -1. } else { 1. })));
            s = (cut.side)(add(p, scale(left, 1e3 * cut.near)));
        }
        sides[(s < 0.) as usize].push((e, r));
    }
    for curve in &cut.curves {
        // The way along the curve that keeps the positive side on the left.
        let (p, d) = curve.d1(0.);
        let left = unit(cross(outward(p)?, d));
        let step = 1e-4 * curve.speed();
        let up = (cut.side)(add(p, scale(left, step))) > 0.;
        let round = curve.period();
        let mut here: Vec<(f64, VertexId)> = on
            .iter()
            .filter_map(|&v| {
                let p = edit.vertices()[v.index()].p;
                // Its edge may be fitted, and stand further off the surface
                // than a rounding. The side is not of that.
                let off = |c: &Curve| norm(sub(c.point(c.inverse(p)), p));
                let own = (cut.side)(p).abs() <= cut.near && cut.curves.iter().all(|c| off(curve) <= off(c));
                let t = curve.inverse(p);
                own.then_some((round.map_or(t, |whole| t.rem_euclid(whole)), v))
            })
            .collect();
        here.sort_by(|a, b| a.0.total_cmp(&b.0));
        let n = here.len();
        let Some(whole) = round else {
            for w in here.windows(2) {
                if holds(curve.point(0.5 * (w[0].0 + w[1].0)), &part.sides) {
                    let line = EdgeCurve::Curve(curve.clone());
                    let e = edit.edge(line, [w[0].0, w[1].0], [w[0].1, w[1].1]);
                    sides[0].push((e, !up));
                    sides[1].push((e, up));
                }
            }
            continue;
        };
        if n == 0 {
            if holds(p, &part.sides) {
                let v = edit.vertex(p);
                let e = edit.edge(EdgeCurve::Curve(curve.clone()), [0., whole], [v, v]);
                sides[0].push((e, !up));
                sides[1].push((e, up));
            }
            continue;
        }
        for k in 0..n {
            let (a, b) = (here[k], here[(k + 1) % n]);
            let end = if k + 1 == n { b.0 + whole } else { b.0 };
            if holds(curve.point(0.5 * (a.0 + end)), &part.sides) {
                let e = edit.edge(EdgeCurve::Curve(curve.clone()), [a.0, end], [a.1, b.1]);
                sides[0].push((e, !up));
                sides[1].push((e, up));
            }
        }
    }
    let [a, b] = sides;
    let made = |uses: Loop, s: f64| {
        let rings = rings(edit.edges(), uses, Some(outward))?;
        Some(Part { rings, sides: part.sides.iter().copied().chain([s]).collect() })
    };
    Some([made(a, 1.)?, made(b, -1.)?])
}

/// The faces of a part, on its surface charted about `middle`.
fn faces(edit: &Editor, part: &Part, surface: &Surface, middle: [f64; 2], from: &Face) -> Option<Vec<Face>> {
    let periods = surface.periods();
    let home = |mut uv: [f64; 2]| {
        for k in 0..2 {
            if let Some(p) = periods[k] {
                uv[k] -= p * ((uv[k] - middle[k]) / p).round();
            }
        }
        uv
    };
    let mut loops: Vec<(Vec<Coedge>, Vec<[f64; 2]>, f64)> = vec![];
    for ring in &part.rings {
        let mut wire = vec![];
        let mut line = vec![];
        for &(id, reversed) in ring {
            let e = &edit.edges()[id.index()];
            let read = |t: f64| home(surface.inverse(e.point(t, edit.vertices())));
            let [a, b] = e.t.map(read);
            for i in 0..16 {
                let f = i as f64 / 16.;
                line.push(read(if reversed { e.t[1] + (e.t[0] - e.t[1]) * f } else { e.t[0] + (e.t[1] - e.t[0]) * f }));
            }
            wire.push(Coedge { edge: id, reversed, pcurve: Pcurve::Inverse { a, b } });
        }
        let n = line.len();
        let area: f64 = (0..n).map(|i| line[i][0] * line[(i + 1) % n][1] - line[i][1] * line[(i + 1) % n][0]).sum();
        loops.push((wire, line, if from.reversed { -area } else { area }));
    }
    let within = |[x, y]: [f64; 2], ring: &[[f64; 2]]| {
        let n = ring.len();
        (0..n).filter(|&i| {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            (a[1] > y) != (b[1] > y) && x < a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
        }).count() % 2 == 1
    };
    let (outer, holes): (Vec<_>, Vec<_>) = loops.into_iter().partition(|l| l.2 > 0.);
    let mut out: Vec<(Face, Vec<[f64; 2]>, f64)> = outer
        .into_iter()
        .map(|(wire, line, area)| (Face { surface: surface.clone(), reversed: from.reversed, loops: vec![wire], name: from.name.clone() }, line, area))
        .collect();
    for (wire, line, _) in holes {
        let about = out.iter_mut().filter(|f| within(line[0], &f.1)).min_by(|a, b| a.2.total_cmp(&b.2))?;
        about.0.loops.push(wire);
    }
    Some(out.into_iter().map(|f| f.0).collect())
}

/// One face divided, or none where it cannot be.
fn divided(edit: &mut Editor, i: usize, turn: usize) -> Option<Vec<Face>> {
    let b = edit.as_brep().clone();
    let from = b.faces()[i].clone();
    let (round, pole) = wraps(&b, &from);
    let rings = outline(&b, &from)?;
    let phases = (0..12).map(|k| 0.13 * k as f64 + 0.047 * turn as f64);
    let (cuts, size): (Box<dyn Fn(f64) -> Vec<Cut>>, f64) = match &from.surface {
        Surface::Sphere(f, r) if pole || round[0] => {
            let (f, r) = (*f, *r);
            (Box::new(move |phase| sphere_cuts(&f, r, phase)), r)
        }
        Surface::Torus(f, big, r) if !pole && (round[0] || round[1]) => {
            let (f, big, r) = (*f, *big, *r);
            (Box::new(move |phase| torus_cuts(&f, big, r, round, phase)), r)
        }
        Surface::Revolution(f, c) if !pole && (round[0] || round[1]) => {
            let (s, f, c, size) = (from.surface.clone(), *f, c.clone(), b.size());
            (Box::new(move |phase| turned_cuts(&s, &f, &c, round, phase, size)), size)
        }
        _ => return None,
    };
    let (phase, cuts) = phases.map(|p| (p, cuts(p))).find(|(_, c)| clear(&b, &rings, c, size))?;
    let domain = Domain::new(&b, i);
    let whole = rings.is_empty();
    let holds = |p: V, sides: &[f64]| {
        if !cuts.iter().zip(sides).all(|(c, s)| (c.side)(p) * s > 0.) {
            return false;
        }
        if whole {
            return true;
        }
        let mut uv = from.surface.inverse(p);
        for (k, p) in from.surface.periods().into_iter().enumerate() {
            if let Some(p) = p {
                uv[k] = domain.lo[k] + (uv[k] - domain.lo[k]).rem_euclid(p);
            }
        }
        domain.contains(&b, i, uv)
    };
    let outward = |p: V| from.outward(p);
    let mut parts = vec![Part { rings, sides: vec![] }];
    for c in &cuts {
        let mut next = vec![];
        cross_edges(edit, &mut parts, c)?;
        for p in &parts {
            next.extend(cut(edit, p, c, &outward, &holds)?.into_iter().filter(|p| !p.rings.is_empty()));
        }
        parts = next;
    }
    let mut out = vec![];
    for p in &parts {
        let (surface, middle) = match &from.surface {
            Surface::Sphere(f, r) => {
                // Its own frame, the patch about the equator.
                let turn = sphere_cuts(f, *r, phase);
                let axis = |k: usize| match &turn[k].curves[0] {
                    Curve::Circle(g, _) => scale(g.z, p.sides[k]),
                    _ => unreachable!(),
                };
                let m = unit(add(add(axis(0), axis(1)), axis(2)));
                (Surface::Sphere(Frame::new(f.o, unit(cross(m, axis(0))), m), *r), [0.; 2])
            }
            s => {
                let mut middle = [0.5 * (domain.lo[0] + domain.hi[0]), 0.5 * (domain.lo[1] + domain.hi[1])];
                let mut sides = p.sides.iter();
                if round[0] {
                    // Square to the first plane, and to the second.
                    let (x, y) = (*sides.next()?, *sides.next()?);
                    let [a, b] = [0., FRAC_PI_2].map(|k| OFF + phase + k + FRAC_PI_2);
                    middle[0] = (x * a.sin() + y * b.sin()).atan2(x * a.cos() + y * b.cos());
                }
                if let (true, Some(whole)) = (round[1], s.periods()[1]) {
                    middle[1] = whole * (OFF + phase + FRAC_PI_2 * sides.next()?) / TAU;
                }
                (s.clone(), middle)
            }
        };
        out.extend(faces(edit, p, &surface, middle, &from)?);
    }
    Some(out)
}

/// A ball, a ring, or another curve turned about an axis.
fn turned(s: &Surface) -> bool {
    matches!(s, Surface::Sphere(..) | Surface::Torus(..) | Surface::Revolution(..))
}

/// Whether no one chart holds the face of one of those, or of its image.
fn wound(b: &Brep, f: &Face, turn: usize) -> bool {
    let (round, pole) = wraps(b, f);
    pole || (round[0] && round[1]) || (turn > 0 && (round[0] || round[1]))
}

/// `b` with every ball's, ring's and turned curve's face that wraps round, or holds a pole,
/// cut into patches that do neither. One that cannot be cut is left whole.
/// Every `turn` puts the cuts elsewhere. The first leaves such a face whole
/// that goes round one way only: one chart holds it, as it does a cylinder's.
pub fn divide(mut b: Brep, turn: usize) -> Result<Brep, KernelError> {
    // The image of a ball or a ring is cut as those are, where it is one, and
    // so are its parts their images.
    let image = |b: &Brep, i: usize| match &b.faces()[i].surface {
        Surface::Affine(m) if turned(&m.of) => {
            wound(b, &b.faces()[i], turn).then(|| m.clone())
        }
        _ => None,
    };
    for i in 0..b.faces().len() {
        if let Some(m) = image(&b, i) {
            let of = b.mapped(&m.back);
            if turned(&of.faces()[i].surface) {
                b = divide_balls(of, turn, Some(i))?.mapped(&m.map);
            }
        }
    }
    divide_balls(b, turn, None)
}

/// The same of the balls and rings themselves, or of one of them.
fn divide_balls(b: Brep, turn: usize, only: Option<usize>) -> Result<Brep, KernelError> {
    let closed = |i: usize| {
        let f = &b.faces()[i];
        turned(&f.surface) && wound(&b, f, turn)
    };
    let which: Vec<usize> = (0..b.faces().len()).filter(|&i| only.is_none_or(|k| k == i) && closed(i)).collect();
    if which.is_empty() {
        return Ok(b);
    }
    let size = b.size();
    let mut edit = b.edit();
    for i in which {
        let before = edit.clone();
        match divided(&mut edit, i, turn) {
            Some(parts) if !parts.is_empty() => {
                let mut parts = parts.into_iter();
                edit.set_face(FaceId::new(i), parts.next().unwrap());
                parts.for_each(|f| {
                    edit.face(f);
                });
            }
            _ => {
                if crate::timing() {
                    eprintln!("face {i} could not be divided");
                }
                edit = before
            }
        }
    }
    edit.compacted();
    edit.measure_tolerances();
    let out = edit.finish();
    out.check(crate::geom::tolerance(size))?;
    Ok(out)
}

/// Where a round face touches the planes across `n`, all along a line or a
/// circle: a cylinder that lies along them, and a ring that lies flat. With it
/// how high up `n` those planes are.
fn touched(s: &Surface, n: V, size: f64) -> Option<(Cut, [f64; 2])> {
    let near = 1e-9 * size;
    match *s {
        Surface::Cylinder(f, r) if dot(f.z, n).abs() < 1e-12 => {
            let (o, across) = (f.o, unit(cross(n, f.z)));
            let line = |x: f64| Curve::Line { p: add(o, scale(n, x)), d: f.z };
            let side = Box::new(move |p| dot(across, sub(p, o)));
            let h = dot(n, o);
            Some((Cut { curves: vec![line(r), line(-r)], side, near }, [h + r, h - r]))
        }
        Surface::Torus(f, big, r) if norm(cross(f.z, n)) < 1e-12 => {
            let at = |x: f64| arc(add(f.o, scale(n, x)), f.z, big);
            let side = Box::new(move |p| {
                let [x, y, _] = f.local(p);
                x.hypot(y) - big
            });
            let h = dot(n, f.o);
            Some((Cut { curves: vec![at(r), at(-r)], side, near }, [h + r, h - r]))
        }
        _ => None,
    }
}

/// Where a face goes through the plane across `n` at the height `h`: a flat
/// one and a cylinder along the plane in lines, and one that stands on it and
/// is not whole in a part of a circle.
fn crossed(b: &Brep, i: usize, n: V, h: f64, size: f64) -> Option<Cut> {
    let near = 1e-9 * size;
    let side = Box::new(move |p| dot(n, p) - h);
    let whole = |c: &Curve| {
        let d = Domain::new(b, i);
        let s = &b.faces()[i].surface;
        (0..64).all(|k| d.contains(b, i, s.inverse(c.point(TAU * k as f64 / 64.))))
    };
    match b.faces()[i].surface {
        Surface::Plane(f) => {
            let d = cross(f.z, n);
            if norm(d) < 1e-9 {
                return None;
            }
            let down = cross(f.z, unit(d));
            let p = add(f.o, scale(down, (h - dot(n, f.o)) / dot(n, down)));
            Some(Cut { curves: vec![Curve::Line { p, d: unit(d) }], side, near })
        }
        Surface::Cylinder(f, r) if dot(f.z, n).abs() < 1e-12 => {
            let up = h - dot(n, f.o);
            if up.abs() > r - 1e-6 * size {
                return None;
            }
            let across = scale(unit(cross(n, f.z)), (r * r - up * up).sqrt());
            let o = add(f.o, scale(n, up));
            let line = |x: f64| Curve::Line { p: add(o, scale(across, x)), d: f.z };
            Some(Cut { curves: vec![line(1.), line(-1.)], side, near })
        }
        Surface::Cylinder(f, r) if norm(cross(f.z, n)) < 1e-12 => {
            let o = add(f.o, scale(n, h - dot(n, f.o)));
            let c = arc(o, f.z, r);
            (!whole(&c)).then(|| Cut { curves: vec![c], side, near })
        }
        _ => None,
    }
}

/// How high up `n` the planes across it are that a round face touches.
pub(super) fn touched_levels(b: &Brep, n: V) -> Vec<f64> {
    let size = b.size();
    b.faces().iter().filter_map(|f| touched(&f.surface, n, size)).flat_map(|t| t.1).collect()
}

/// Set a face's parts in its place, if it has more than one.
fn put(edit: &mut Editor, i: usize, c: &Cut, way: V, size: f64) -> usize {
    let before = edit.clone();
    match parted(edit, i, c, way, size) {
        Some(parts) if parts.len() > 1 => {
            let more = parts.len() - 1;
            let mut parts = parts.into_iter();
            edit.set_face(FaceId::new(i), parts.next().unwrap());
            parts.for_each(|f| {
                edit.face(f);
            });
            more
        }
        _ => {
            *edit = before;
            0
        }
    }
}

fn finished(mut edit: Editor, size: f64) -> Result<Brep, KernelError> {
    edit.compacted();
    edit.measure_tolerances();
    let out = edit.finish();
    out.check(crate::geom::tolerance(size))?;
    Ok(out)
}

/// `b` with an edge along every curve that a round face of it touches one of
/// the planes across `n` at `levels` in. A motion that keeps those planes has
/// the curve for a contact at every instant. The solid is the same one.
pub(super) fn part_touching(b: &Brep, n: V, levels: &[f64]) -> Result<Brep, KernelError> {
    let size = b.size();
    let near = 1e-9 * size;
    let known = |h: f64| levels.iter().any(|l| (l - h).abs() <= 2. * near);
    let mut edit = b.clone().edit();
    let mut more = 0;
    for (i, f) in b.faces().iter().enumerate() {
        if let Some((c, at)) = touched(&f.surface, n, size) {
            // A plane it touches that has no sheet leaves it as it was.
            if at.iter().all(|h| known(*h) || !reaches(b, i, n, *h, near)) {
                more += put(&mut edit, i, &c, unit(cross(n, f.surface.frame().z)), size);
            }
        }
    }
    if more == 0 { Ok(b.clone()) } else { finished(edit, size) }
}

/// `b` with an edge along every line, and every part of a circle, that a face
/// of it goes through the plane across `n` at the height `h` in, and which
/// face of `b` each of its own is of. None where nothing goes through it so.
pub(super) fn part_through(b: &Brep, n: V, h: f64) -> Option<(Brep, Vec<usize>)> {
    let size = b.size();
    let mut edit = b.clone().edit();
    let mut from: Vec<usize> = (0..b.faces().len()).collect();
    for i in 0..b.faces().len() {
        if let Some(c) = crossed(b, i, n, h, size) {
            let more = put(&mut edit, i, &c, n, size);
            from.extend(std::iter::repeat_n(i, more));
        }
    }
    if from.len() == b.faces().len() {
        return None;
    }
    Some((finished(edit, size).ok()?, from))
}

/// Whether a face comes to the height `h` up `n`.
fn reaches(b: &Brep, i: usize, n: V, h: f64, near: f64) -> bool {
    let s = &b.faces()[i].surface;
    let d = Domain::new(b, i);
    let Some((c, _)) = touched(s, n, b.size()) else { return false };
    let Some(curve) = c.curves.iter().find(|c| (dot(n, c.point(0.)) - h).abs() <= near) else {
        return false;
    };
    let span = match curve {
        Curve::Line { p, d } => {
            let ends = b.vertices().iter().map(|v| dot(sub(v.p, *p), *d));
            ends.fold([f64::MAX, f64::MIN], |a, x| [a[0].min(x), a[1].max(x)])
        }
        _ => [0., TAU],
    };
    (0..256).any(|k| {
        let t = span[0] + (span[1] - span[0]) * (k as f64 + 0.5) / 256.;
        d.contains(b, i, s.inverse(curve.point(t)))
    })
}

/// A face on the two sides of a cut, or none where it is on one of them. The
/// sides are up `way` and down it.
fn parted(edit: &mut Editor, i: usize, c: &Cut, way: V, size: f64) -> Option<Vec<Face>> {
    let b = edit.as_brep().clone();
    let from = b.faces()[i].clone();
    let rings = outline(&b, &from)?;
    let mut seen = [false; 2];
    for &(e, _) in rings.iter().flatten() {
        let e = b.edge(e);
        let EdgeCurve::Curve(curve) = &e.curve else { return None };
        for k in 0..=32 {
            let s = (c.side)(curve.point(e.t[0] + (e.t[1] - e.t[0]) * k as f64 / 32.));
            if s.abs() > 1e-6 * size {
                seen[usize::from(s < 0.)] = true;
            }
        }
    }
    if seen != [true; 2] {
        return None;
    }
    let domain = Domain::new(&b, i);
    let periods = from.surface.periods();
    let contains = |p: V| {
        let mut uv = from.surface.inverse(p);
        for (k, p) in periods.into_iter().enumerate() {
            if let Some(p) = p {
                uv[k] = domain.lo[k] + (uv[k] - domain.lo[k]).rem_euclid(p);
            }
        }
        domain.contains(&b, i, uv)
    };
    // A little to either side, for a seam that is on the cut.
    let holds = |p: V, _: &[f64]| {
        let (_, a, d) = from.surface.d1(from.surface.inverse(p));
        [a, d].map(unit).into_iter().all(|w| {
            let w = scale(w, 1e-5 * size);
            contains(add(p, w)) && contains(sub(p, w))
        })
    };
    let mut parts = vec![Part { rings, sides: vec![] }];
    cross_edges(edit, &mut parts, c)?;
    let both = cut(edit, &parts[0], c, &|p| from.outward(p), &holds)?;
    let mut out = vec![];
    for p in both.iter().filter(|p| !p.rings.is_empty()) {
        let mut middle = [0, 1].map(|k| 0.5 * (domain.lo[k] + domain.hi[k]));
        if let Surface::Cylinder(f, r) = &from.surface {
            if dot(f.z, way).abs() < 1e-9 {
                middle[0] = from.surface.inverse(add(f.o, scale(way, p.sides[0] * r)))[0];
            }
        }
        out.extend(faces(edit, p, &from.surface, middle, &from)?);
    }
    Some(out)
}
