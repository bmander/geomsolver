//! Planes a source has twice, a hair apart.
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
