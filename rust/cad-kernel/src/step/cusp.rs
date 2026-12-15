//! Some STEP readers require both uses of a seam to lie on periodic
//! boundaries. At a cusp the two distinct pcurves meet in the interior
//! of a nonperiodic chart. Separate the uses on the export copy only.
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
fn diagonal(b: &Brep, f: &crate::topo::Face, cycle: &[Coedge]) -> Option<(usize, Span, Span)> {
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
    let mut best = None;
    let mut length = 0.;
    for j in 2..cycle.len() - 1 {
        let z = polygon[j * 32];
        let d = (z[0] - a[0]).powi(2) + (z[1] - a[1]).powi(2);
        if d > length && (1..64).all(|i| inside([0, 1].map(|k| a[k] + (z[k] - a[k]) * (i as f64 / 64.)))) {
            length = d;
            best = Some((j, a, z));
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
        let (j, a, z) = diagonal(b, f, &cycle)
            .ok_or_else(|| KernelError::refused("no interior diagonal at a rounded contact cusp"))?;
        let at = |x: f64| f.surface.point([0, 1].map(|k| a[k] * (1. - x) + z[k] * x));
        let curve = [16, 32, 64, 128]
            .into_iter()
            .find_map(|n| {
                let ts = (0..=n).map(|i| i as f64 / n as f64).collect::<Vec<_>>();
                let c = crate::nurbs::interpolate(&ts.iter().copied().map(at).collect::<Vec<_>>(), &ts, 9)?;
                (0..n)
                    .all(|i| {
                        let u = (i as f64 + 0.5) / n as f64;
                        norm(sub(at(u), c.point(u))) < crate::fit::EXACT
                    })
                    .then_some(c)
            })
            .ok_or_else(|| KernelError::refused("cannot fit the rounded contact cusp diagonal"))?;
        let out = copy.get_or_insert_with(|| Editor::from_brep(b.clone()));
        let v = [0, j].map(|m| b[cycle[m].edge].v[usize::from(cycle[m].reversed)]);
        let edge = out.edge(EdgeCurve::Curve(Curve::BSpline(Arc::new(curve))), [0., 1.], v);
        let mut second = cycle.split_off(j);
        cycle.push(Coedge {
            edge,
            reversed: true,
            pcurve: Pcurve::Line { a, b: z },
        });
        second.push(Coedge {
            edge,
            reversed: false,
            pcurve: Pcurve::Line { a, b: z },
        });
        out.set_face_loops(id, vec![cycle]);
        out.face(crate::topo::Face {
            loops: vec![second],
            ..f.clone()
        });
    }
    let Some(mut out) = copy else { return Ok(None) };
    if b.shells().len() == 1 {
        out.certify_single_shell()?
    }
    let result = out.finish();
    result.check(crate::fit::EXACT.max(crate::geom::tolerance(b.size())))?;
    Ok(Some(result))
}
