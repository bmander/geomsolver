//! Some STEP readers require both uses of a seam to lie on periodic
//! boundaries. At a cusp the two distinct pcurves meet in the interior
//! of a nonperiodic chart. Separate the uses on the export copy only.
use crate::util::fmath::Det;
use crate::geom::{Curve, Surface};
use crate::space::{norm, sub};
use crate::topo::{Brep, EdgeCurve};
type Span = [f64; 2];
use crate::topo::{Coedge, Editor, Pcurve};
use crate::KernelError;
use std::sync::Arc;

fn cusp(loop_: &[Coedge]) -> Option<usize> {
    (0..loop_.len()).find(|&i| loop_[i].edge == loop_[(i + loop_.len() - 1) % loop_.len()].edge)
}

// Locate a diagonal from the cusp to an existing corner. Both sides
// of it are on the same support. Sample the UV boundary to reject
// diagonals through a concavity.
fn diagonal(b: &Brep, f: &crate::topo::Face, cycle: &[Coedge]) -> Option<(usize, Span, Option<Span>, Span)> {
    let mut polygon = vec![];
    for c in cycle {
        let e = &b[c.edge];
        let [a, z] = if c.reversed { [e.t[1], e.t[0]] } else { e.t };
        for i in 0..32 {
            polygon.push(c.pcurve.at(a + (z - a) * (i as f64 / 32.), e, &f.surface, b.vertices()));
        }
    }
    let a = polygon[0];
    polygon.push(a);
    let inside = |[x, y]: Span| {
        polygon
            .windows(2)
            .filter(|p| {
                let [[u, v], [r, s]] = [p[0], p[1]];
                (y < v) != (y < s) && x < u + (r - u) * (y - v) / (s - v)
            })
            .count()
            % 2
            == 1
    };
    let visible =
        |a: Span, z: Span| (1..64).all(|i| inside([0, 1].map(|k| a[k] + (z[k] - a[k]) * (i as f64 / 64.))));
    let length = |z: Span| (z[0] - a[0]).dpowi(2) + (z[1] - a[1]).dpowi(2);
    let mut best = None;
    let mut longest = 0.;
    for j in 2..cycle.len() - 1 {
        let z = polygon[j * 32];
        if length(z) > longest && visible(a, z) {
            best = Some((j, a, None, z));
            longest = length(z);
        }
    }
    if best.is_some() {
        return best;
    }
    // A concave chart can hide every corner from the cusp. Try a
    // single bend inside the face. Keep the longest corner span so
    // the split does not end immediately beside the double curve.
    for p in polygon.iter().skip(8).step_by(8) {
        let mid = [0, 1].map(|i| (a[i] + p[i]) * 0.5);
        if mid == a || !inside(mid) || !visible(a, mid) {
            continue;
        }
        for j in 2..cycle.len() - 1 {
            let z = polygon[j * 32];
            if length(z) > longest && mid != z && visible(mid, z) {
                best = Some((j, a, Some(mid), z));
                longest = length(z);
            }
        }
    }
    best
}

pub(crate) fn separate(b: &Brep) -> Result<Option<Brep>, KernelError> {
    let mut copy = None;
    for id in b.face_ids() {
        let f = &b[id];
        let Surface::Defined(_, s) = &f.surface else { continue };
        if s.periods() != [None, None] {
            continue;
        }
        let [boundary] = f.loops.as_slice() else { continue };
        let Some(i) = cusp(boundary) else { continue };
        // Only separate an explicitly parameterised double curve.
        // On an ordinary seam the same inverse can serve both uses.
        if ![i, (i + boundary.len() - 1) % boundary.len()]
            .into_iter()
            .all(|j| matches!(&boundary[j].pcurve, Pcurve::Curve(pc) if matches!(**pc,Curve::Defined(..))))
        {
            continue;
        }
        let mut cycle = boundary.clone();
        cycle.rotate_left(i);
        let (j, a, bend, z) = diagonal(b, f, &cycle)
            .ok_or_else(|| KernelError::refused("no interior diagonal at a rounded contact cusp"))?;
        let fit = |a: Span, z: Span| {
            let at = |x: f64| f.surface.point([0, 1].map(|k| a[k] * (1. - x) + z[k] * x));
            [16, 32, 64, 128]
                .into_iter()
                .find_map(|n| {
                    let ts = (0..=n).map(|i| i as f64 / n as f64).collect::<Vec<_>>();
                    let c =
                        crate::nurbs::interpolate(&ts.iter().copied().map(at).collect::<Vec<_>>(), &ts, 9)?;
                    (0..n)
                        .all(|i| {
                            let u = (i as f64 + 0.5) / n as f64;
                            norm(sub(at(u), c.point(u))) < crate::fit::EXACT
                        })
                        .then_some(c)
                })
                .ok_or_else(|| KernelError::refused("cannot fit the rounded contact cusp diagonal"))
        };
        let out = copy.get_or_insert_with(|| Editor::from_brep(b.clone()));
        let v = [0, j].map(|m| b[cycle[m].edge].v[usize::from(cycle[m].reversed)]);
        let mut second = cycle.split_off(j);
        let mut path = Vec::new();
        let mut start = (a, v[0]);
        let middle = bend.map(|uv| (uv, out.vertex(f.surface.point(uv))));
        for (end, vertex) in middle.into_iter().chain([(z, v[1])]) {
            let curve = fit(start.0, end)?;
            let edge =
                out.edge(EdgeCurve::Curve(Curve::BSpline(Arc::new(curve))), [0., 1.], [start.1, vertex]);
            path.push(Coedge { edge, reversed: false, pcurve: Pcurve::Line { a: start.0, b: end } });
            start = (end, vertex);
        }
        cycle.extend(crate::topo::reverse_loop(path.clone()));
        second.extend(path);
        out.set_face_loops(id, vec![cycle]);
        out.face(crate::topo::Face { loops: vec![second], ..f.clone() });
    }
    let Some(mut out) = copy else { return Ok(None) };
    if b.shells().len() == 1 {
        out.certify_single_shell()?
    }
    let result = out.finish();
    result.check(crate::fit::EXACT.max(crate::geom::tolerance(b.size())))?;
    Ok(Some(result))
}
