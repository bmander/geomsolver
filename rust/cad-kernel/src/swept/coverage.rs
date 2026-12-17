//! Resolution-controlled sweep of a closed solid with arbitrary faces.
//!
//! An oriented prism decomposition tracks entries over whole intervals.
//! Shared facets cancel before ray intersection. Integer coverage trims
//! away buried parts, including later returns to an earlier pose. A
//! locally conservative spline reconstruction uses the surviving cuts.
//!
//! This is an approximation. The contact count is for a piecewise
//! affine motion of a tessellated boundary. It does not certify the
//! original curved sweep. Small channels may close, and components
//! smaller than a section or motion interval can be missed.
use crate::{geom::tolerance, mesh::mesh, topo::Brep, trajectory::Trajectory, KernelError};

mod conserve;
mod fit;
mod prism;
mod raster;
mod separate;

/// Independent controls in model units and parameter intervals.
/// None is a bound on the final envelope's Hausdorff error.
#[derive(Clone, Copy, Debug)]
pub struct Resolution {
    /// Maximum measured sag requested of the source tessellator.
    pub sag: f64,
    /// Number of intervals for the piecewise affine motion.
    pub intervals: usize,
    /// Distance between parallel rays, on each of three axes.
    pub pitch: f64,
    /// Number of ray spacings in a panel cell.
    pub stride: usize,
}

/// Fit the solid swept over the entire span. Resolution is explicit so
/// a caller requesting an analytic sweep never silently receives a fit.
pub fn sweep(
    tool: &Brep,
    path: &Trajectory,
    [a, b]: [f64; 2],
    resolution: Resolution,
) -> Result<Brep, KernelError> {
    let Resolution {
        sag,
        intervals,
        pitch,
        stride,
    } = resolution;
    if !(sag.is_finite()
        && sag > 0.
        && pitch.is_finite()
        && pitch > 0.
        && (1..=8192).contains(&stride)
        && (1..=1_000_000).contains(&intervals)
        && (b - a).is_finite()
        && a != b
        && (pitch * stride as f64).is_finite())
    {
        return Err(KernelError::failed("invalid sweep resolution or span"));
    }
    let (lo, hi) = (a.min(b), a.max(b));
    let poses = (0..=intervals)
        .map(|i| {
            path.at(if i == intervals {
                hi
            } else {
                lo + (hi - lo) * (i as f64 / intervals as f64)
            })
        })
        .collect::<Result<Vec<_>, _>>()?;
    let skin = mesh(tool, sag, 0.17)?;
    if skin.turned != 0 || skin.sag > sag || !tool.closed() {
        return Err(KernelError::failed(
            "sweep needs a closed, consistently oriented source within sag",
        ));
    }
    let lines = raster::Lines::new(&skin, &poses, pitch)?;
    if crate::timing() {
        eprintln!(
            "sweep source {} triangles, directional volumes {:?}",
            skin.tris.len(),
            lines.volumes()
        );
    }
    lines.fit(stride, tolerance(tool.size()))
}
