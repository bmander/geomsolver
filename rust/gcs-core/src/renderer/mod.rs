//! Project evaluated solids into vector drawings, independently of the sketch editor.
//!
//! [`Renderer::prepare`] retains access to a solid's cached edges and immutable geometry.
//! Reuse it for multiple [`View`]s. [`Drawing`] carries page coordinates and source paths;
//! document styling and serialization are adapters, shared by canvas and SVG consumers.
//! The current implementation uses polygonal geometry at the evaluated solid's tolerance.
//! Preparation, visibility and projection are separate seams for profiling and replacement.

pub(crate) mod document;
mod dimensions;
mod projection;
mod visibility;

pub use dimensions::{generated, Dim};
pub use document::{detail_free, inputs, layout, layout_with_stats, section, view, Drawn};
use std::cell::{Cell, OnceCell};
use crate::{plane::Basis, solid::{EvaluatedSolid, LocalPoint, PageFrame}};

/// One projection and its placement on the page. `section` is a world-space cutting plane;
/// the section retains material behind its origin along the view normal.
#[derive(Clone, Copy, Debug)]
pub struct View {
    pub frame: PageFrame,
    pub section: Option<Basis>,
}

/// One stroke of a derived picture, in page coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct Stroke {
    pub pts: Vec<(f64, f64)>,
    /// True where the solid stands between this edge and the eye.
    pub hidden: bool,
    /// A silhouette rather than a corner — a cylinder's side, drawn where the surface turns
    /// away.  Kept apart because it is *not* a fact about the object, only about this view.
    pub silhouette: bool,
    /// `body.bore.wall` — which face of which solid it bounds.
    pub path: String,
    /// Which of the solids projected together it is an edge of (`Renderer::project_together`,
    /// #940): 0 for a solid projected alone.
    pub part: usize,
}

/// A vector drawing with tight bounds, or no bounds when it contains no strokes.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawing {
    pub strokes: Vec<Stroke>,
    pub bounds: Option<[f64; 4]>,
}
impl Drawing {
    fn new(strokes: Vec<Stroke>) -> Self {
        let bounds = bounds_of(strokes.iter().flat_map(|s| s.pts.iter().copied()));
        Self { strokes, bounds }
    }
}

/// Cumulative work since preparation, for comparing algorithms without timing assertions.
#[derive(Clone, Copy, Debug, Default)]
pub struct RenderStats {
    pub visibility_rays: usize,
    pub boundary_candidates: usize,
    pub boundary_exhaustive: usize,
    pub crossing_candidates: usize,
    pub crossing_exhaustive: usize,
    /// Lines a stroke was tried against, to be carried on by one.
    pub join_candidates: usize,
}

/// A prepared renderer borrows one immutable evaluated solid. The solid owns the shared
/// geometry cache; changing a document produces a new snapshot, never mutating this one.
/// All view-dependent work lives here, and no editor or document is needed to project it.
pub struct Renderer<'a> {
    solid: &'a EvaluatedSolid,
    visibility: OnceCell<visibility::FaceIndex>,
    stats: Cell<RenderStats>,
}
impl<'a> Renderer<'a> {
    pub fn prepare(solid: &'a EvaluatedSolid) -> Self {
        Self { solid, visibility: OnceCell::new(), stats: Cell::default() }
    }

    pub fn stats(&self) -> RenderStats { self.stats.get() }

    pub fn project(&self, view: View) -> Drawing {
        projection::project(self, view)
    }

    /// **Several prepared solids as one picture** (#940): an assembly's view, each part's edges
    /// hidden where it or any other part stands between them and the eye, each stroke saying
    /// which part (`Stroke::part`, an index into `renderers`) it is an edge of.
    pub fn project_together(renderers: &[Renderer<'a>], view: View) -> Drawing {
        if renderers.is_empty() { return Drawing::new(Vec::new()) }
        projection::project_together(renderers, view)
    }

    /// **The hatching of the face a section's cut leaves on this solid** (#315): lines at `angle`
    /// (radians from the page's x) a `pitch` apart, in page coordinates, each clipped to where the
    /// cut goes through material.  The lines are the page's, not the solid's — one passes half a
    /// pitch from the projected origin — so faces hatched alike in one view run on into each other.
    /// None for a view with no section; refused where the lines would be past counting.
    pub fn hatching(&self, view: View, angle: f64, pitch: f64)
        -> Result<Vec<[(f64, f64); 2]>, String>
    {
        match view.section {
            Some(cut) => projection::hatching(self, view.frame, cut, angle, pitch),
            None => Ok(Vec::new()),
        }
    }

    /// Conservative bounds without visibility or edge-crossing work. A section can only
    /// shrink these bounds; callers needing tight bounds use the completed Drawing instead.
    pub fn bounds(&self, frame: PageFrame) -> Option<[f64; 4]> {
        let b = self.solid.bounds();
        if b.is_empty() { return None }
        bounds_of((0..8).map(|i| {
            let p = LocalPoint(std::array::from_fn(|k| if i & (1 << k) == 0 { b.lo[k] } else { b.hi[k] }));
            self.solid.to_page(p, frame).0
        }))
    }
}

/// The strokes joined end to end as a drawing's are, points within `tol` of one another one point,
/// and how many pairs of them were tried: `projection::end_to_end`, for its tests.
#[doc(hidden)]
pub fn end_to_end(strokes: Vec<Stroke>, tol: f64) -> (Vec<Stroke>, usize) {
    projection::end_to_end(strokes, tol)
}

/// The box round some page points, `None` for none.
pub(crate) fn bounds_of(points: impl Iterator<Item = (f64, f64)>) -> Option<[f64; 4]> {
    points.fold(None, |bounds, (x, y)| Some(match bounds {
        None => [x, y, x, y],
        Some([a, b, c, d]) => [a.min(x), b.min(y), c.max(x), d.max(y)],
    }))
}
