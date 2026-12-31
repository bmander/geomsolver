//! What a source is given as, put right before it is swept: planes it has twice, a hair apart, and
//! sheets that crease on the edge of their face.
use crate::{
    geom::{tolerance, Surface},
    topo::Brep,
    util::space::*,
    KernelError,
};

/// The source with its inset planes aligned. A plane surrounded by a single other plane
/// may have inherited the latter's hole edges on a parallel support.
/// Require identical orientation, an exact loop pairing and the caller's
/// source tolerance on every affected coedge, including inner loops.
pub fn align_insets(b: Brep, limit: f64) -> Result<Brep, KernelError> {
    if !(limit > 0. && limit.is_finite()) {
        return Err(KernelError::failed("align-insets requires a positive source allowance"));
    }
    let mut faces = b.faces().to_vec();
    for (i, f) in faces.iter_mut().enumerate() {
        let Surface::Plane(mut frame) = f.surface else {
            continue;
        };
        let Some(outer) = f.loops.first() else {
            continue;
        };
        let Some(first) = outer.first() else { continue };
        let Some(side) = b.edge_uses(first.edge).iter().find(|s| s.face.index() != i) else {
            continue;
        };
        let j = side.face.index();
        let surrounding = &b.faces()[j];
        let Surface::Plane(other) = surrounding.surface else {
            continue;
        };
        if side.lp == 0
            || surrounding.loops[side.lp].len() != outer.len()
            || !outer.iter().all(|c| {
                b.edge_uses(c.edge)
                    .iter()
                    .any(|s| s.face.index() == j && s.lp == side.lp)
            })
            || norm(cross(other.z, frame.z)) > 1e-13
            || (dot(other.z, frame.z) > 0.) != (f.reversed == surrounding.reversed)
        {
            continue;
        }
        let shift = dot(other.z, sub(other.o, frame.o));
        if shift.abs() < tolerance(b.size()) || shift.abs() > limit {
            continue;
        }
        frame.o = add(frame.o, scale(other.z, shift));
        let support = Surface::Plane(frame);
        let mut worst: f64 = 0.;
        for c in f.loops.iter().flatten() {
            let edge = b.edge(c.edge);
            for k in 0..=128 {
                let t = edge.t[0] + (edge.t[1] - edge.t[0]) * k as f64 / 128.;
                let uv = c.pcurve.at(t, edge, &support, b.vertices());
                let gap = norm(sub(support.point(uv), edge.point(t, b.vertices())));
                if !gap.is_finite() {
                    return Err(KernelError::failed("nonfinite inset gap"));
                }
                worst = worst.max(gap);
            }
        }
        if worst > limit {
            continue;
        }
        f.surface = support;
    }
    let mut edit = b.edit();
    edit.replace_faces(faces);
    let result = edit.finish();
    result.check(limit)?;
    Ok(result)
}

/// Each spline sheet of the source ended at the crease its trims end at. A sheet may run on past
/// the edge of its face, with a knot of full multiplicity on that edge: there the tangent is the
/// face's own on one side and the unused strip's on the other, and rounding would choose between
/// them. Without the strip the end piece carries on by its own polynomials. The sheet is the same,
/// point for point, wherever the face has any.
pub fn end_at_creases(b: Brep) -> Brep {
    let ended = crate::util::par::indices(b.faces().len(), |i| {
        let f = &b.faces()[i];
        let Surface::BSpline(frame, net) = &f.surface else {
            return None;
        };
        let all = net.domain();
        let periods = f.surface.periods();
        let creases = [0, 1].map(|axis| {
            let [lo, hi] = all[axis];
            let (knots, degree) = [(&net.uknots, net.du), (&net.vknots, net.dv)][axis];
            if periods[axis].is_some() {
                return Vec::new();
            }
            let creased = knots.chunk_by(|a, b| a == b).filter(|k| k.len() >= degree && lo < k[0] && k[0] < hi);
            creased.map(|k| k[0]).collect()
        });
        if creases.iter().all(|c| c.is_empty()) {
            return None;
        }
        let used = super::trim::Domain::new(&b, i);
        let [u, v] = [0, 1].map(|axis| {
            let [lo, hi] = all[axis];
            // the rounding of a trim's own parameters
            let hair = 1e-12 * (hi - lo);
            let at = || creases[axis].iter().copied();
            [
                at().filter(|&k| k <= used.lo[axis] + hair).fold(lo, f64::max),
                at().filter(|&k| k >= used.hi[axis] - hair).fold(hi, f64::min),
            ]
        });
        ([u, v] != all && u[0] < u[1] && v[0] < v[1])
            .then(|| Surface::BSpline(*frame, std::sync::Arc::new(net.segment(u, v))))
    });
    if ended.iter().all(|s| s.is_none()) {
        return b;
    }
    let mut faces = b.faces().to_vec();
    for (f, s) in faces.iter_mut().zip(ended) {
        if let Some(s) = s {
            f.surface = s;
        }
    }
    let mut edit = b.edit();
    edit.replace_faces(faces);
    edit.finish()
}
