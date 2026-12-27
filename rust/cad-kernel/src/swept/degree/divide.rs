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
    geom::{Curve, Frame, Surface},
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
    let turn = crate::geom::Rigid::turn([0.; 3], unit([0.41, 0.83, 0.37]), OFF + phase);
    let c = f.o;
    [f.x, f.y, f.z]
        .map(|n| turn.vector(n))
        .into_iter()
        .map(|n| Cut { curves: vec![arc(c, n, r)], side: Box::new(move |p| dot(n, sub(p, c))) })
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
            out.push(Cut { curves, side: Box::new(move |p| dot(n, sub(p, f.o))) });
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
        out.push(Cut { curves, side: Box::new(side) });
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
    rings(b.edges(), left)
}

/// Uses joined end to end. None where a vertex has more than one way on.
fn rings(edges: &[crate::topo::Edge], mut left: Loop) -> Option<Vec<Loop>> {
    let ends = |(e, r): (EdgeId, bool)| {
        let v = edges[e.index()].v;
        if r { [v[1], v[0]] } else { v }
    };
    let mut out = vec![];
    while let Some(first) = left.pop() {
        let mut ring = vec![first];
        while ends(*ring.last()?)[1] != ends(first)[0] {
            let at = ends(*ring.last()?)[1];
            let mut next = left.iter().enumerate().filter(|(_, u)| ends(**u)[0] == at);
            let (k, _) = next.next()?;
            if next.next().is_some() {
                return None;
            }
            ring.push(left.remove(k));
        }
        out.push(ring);
    }
    Some(out)
}

/// Where the side changes along a stretch of an edge.
fn crossings(c: &Curve, [a, b]: [f64; 2], side: &dyn Fn(V) -> f64) -> Vec<f64> {
    const N: usize = 96;
    let at = |i: usize| a + (b - a) * i as f64 / N as f64;
    let read = |t: f64| side(c.point(t));
    let mut out = vec![];
    for i in 0..N {
        let (mut l, mut h) = (at(i), at(i + 1));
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
                && crossings(c, e.t, &*cut.side).into_iter().all(|t| {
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
        for t in crossings(c, edge.t, &*cut.side) {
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
        let s = (cut.side)(c.point(0.5 * (edge.t[0] + edge.t[1])));
        sides[(s < 0.) as usize].push((e, r));
    }
    for curve in &cut.curves {
        // The way along the curve that keeps the positive side on the left.
        let (p, d) = curve.d1(0.);
        let left = unit(cross(outward(p)?, d));
        let step = 1e-4 * curve.speed();
        let up = (cut.side)(add(p, scale(left, step))) > 0.;
        let mut here: Vec<(f64, VertexId)> = on
            .iter()
            .filter_map(|&v| {
                let p = edit.vertices()[v.index()].p;
                let t = curve.inverse(p).rem_euclid(TAU);
                (norm(sub(curve.point(t), p)) < 1e-9 * curve.speed()).then_some((t, v))
            })
            .collect();
        here.sort_by(|a, b| a.0.total_cmp(&b.0));
        let n = here.len();
        if n == 0 {
            if holds(p, &part.sides) {
                let v = edit.vertex(p);
                let e = edit.edge(EdgeCurve::Curve(curve.clone()), [0., TAU], [v, v]);
                sides[0].push((e, !up));
                sides[1].push((e, up));
            }
            continue;
        }
        for k in 0..n {
            let (a, b) = (here[k], here[(k + 1) % n]);
            let end = if k + 1 == n { b.0 + TAU } else { b.0 };
            if holds(curve.point(0.5 * (a.0 + end)), &part.sides) {
                let e = edit.edge(EdgeCurve::Curve(curve.clone()), [a.0, end], [a.1, b.1]);
                sides[0].push((e, !up));
                sides[1].push((e, up));
            }
        }
    }
    let [a, b] = sides;
    let made = |uses: Loop, s: f64| {
        let rings = rings(edit.edges(), uses)?;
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
                if round[1] {
                    middle[1] = OFF + phase + FRAC_PI_2 * sides.next()?;
                }
                (s.clone(), middle)
            }
        };
        out.extend(faces(edit, p, &surface, middle, &from)?);
    }
    Some(out)
}

/// Whether no one chart holds a ball's or a ring's face, or its image's.
fn wound(b: &Brep, f: &Face, turn: usize) -> bool {
    let (round, pole) = wraps(b, f);
    pole || (round[0] && round[1]) || (turn > 0 && (round[0] || round[1]))
}

/// `b` with every ball's and ring's face that wraps round, or holds a pole,
/// cut into patches that do neither. One that cannot be cut is left whole.
/// Every `turn` puts the cuts elsewhere. The first leaves a ring's face whole
/// that goes round one way only: one chart holds it, as it does a cylinder's.
pub fn divide(mut b: Brep, turn: usize) -> Result<Brep, KernelError> {
    // The image of a ball or a ring is cut as those are, where it is one, and
    // so are its parts their images.
    let image = |b: &Brep, i: usize| match &b.faces()[i].surface {
        Surface::Affine(m) if matches!(m.of, Surface::Sphere(..) | Surface::Torus(..)) => {
            wound(b, &b.faces()[i], turn).then(|| m.clone())
        }
        _ => None,
    };
    for i in 0..b.faces().len() {
        if let Some(m) = image(&b, i) {
            let of = b.mapped(&m.back);
            if matches!(of.faces()[i].surface, Surface::Sphere(..) | Surface::Torus(..)) {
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
        matches!(f.surface, Surface::Sphere(..) | Surface::Torus(..)) && wound(&b, f, turn)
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
