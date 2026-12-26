//! The unit a sweep is read in.
//!
//! The search for trims steps, reaches and looks about it by lengths that
//! suit a tool some ten or twenty across. In a smaller one they pass over
//! whole faces, and in a larger one the lines alone cost the square of its
//! size. Neither the sweep of a scaled tool nor its trims are any other than
//! the scaled ones, so such a tool is read scaled, by a power of two, which
//! rounds nothing.
use crate::{affine::Affine, geom::Curve, topo::{Brep, EdgeCurve}, trajectory::Trajectory, util::space::*, KernelError};

/// The sizes of a tool that is read as it is.
const ORDINARY: [f64; 2] = [8., 100.];
/// What another is brought near.
const SIZE: f64 = 20.;
/// What a quarter of a tool's edges may be shorter than, and no more, once
/// it is made smaller: one of many small faces is large to the search too.
const EDGE: f64 = 1.;
/// How far across a sweep may be made by making its tool larger: a small tool
/// on a long way costs the square of the way.
const REACH: f64 = 400.;
/// Instants the way is measured at.
const INSTANTS: usize = 64;

/// How many times as long everything is read as it is.
pub fn of(tool: &Brep, path: &Trajectory) -> Result<f64, KernelError> {
    let size = tool.size();
    if !(size > 0. && size.is_finite()) {
        return Err(KernelError::failed("need a solid of some size"));
    }
    if (ORDINARY[0]..=ORDINARY[1]).contains(&size) {
        return Ok(1.);
    }
    let k = (SIZE / size).log2().round().exp2();
    if k > 1. {
        let most = (REACH / (size + way(tool, path)?)).log2().floor().exp2();
        return Ok(k.min(most).max(1.));
    }
    let mut edges: Vec<f64> = tool.edges().iter().filter_map(|e| match &e.curve {
        EdgeCurve::Curve(c) => Some(length_of(c, e.t)),
        EdgeCurve::Degenerate => None,
    }).collect();
    edges.sort_by(f64::total_cmp);
    let short = edges.get(edges.len() / 4).map_or(size, |l| *l);
    Ok(k.max((EDGE / short).log2().ceil().exp2()).min(1.))
}

/// The diagonal of the box the middle of the tool stays in.
fn way(tool: &Brep, path: &Trajectory) -> Result<f64, KernelError> {
    let middle = super::center(tool);
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for i in 0..=INSTANTS {
        let p = path.at(i as f64 / INSTANTS as f64)?.point(middle);
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    Ok(distance(lo, hi))
}

fn length_of(c: &Curve, [a, b]: [f64; 2]) -> f64 {
    let at = |i: usize| c.point(a + (b - a) * i as f64 / 8.);
    (0..8).map(|i| distance(at(i), at(i + 1))).sum()
}

/// The map that makes everything `k` times as long.
pub fn by(k: f64) -> Result<Affine, KernelError> {
    Affine::new([[k, 0., 0.], [0., k, 0.], [0., 0., k]], [0.; 3])
}
