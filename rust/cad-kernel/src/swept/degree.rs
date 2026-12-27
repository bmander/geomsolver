//! Analytical charts and line sections of a moving solid.
//!
//! A point is covered if it was inside at the start or has entered
//! the moving body at least once. Push the positively moving portion
//! of the source boundary through time. Its boundary carries the
//! signed changes in this integer count, including inward folds.
//! See `lean/ContactDegree.lean` for the local sign identities.
//!
//! The hierarchy only supplies Newton starts. Geometry and normals
//! are evaluated on the original tool and trajectory. Search is
//! numerical, without a completeness guarantee for small branches,
//! tangencies or singularities. This is a procedural solid query,
//! not a shell with all its trimming loops enumerated.
use crate::{
    geom::Surface,
    topo::{Brep, EdgeCurve},
    trajectory::{Motion, Trajectory, Twist},
    KernelError, V,
};
type Uv = [f64; 2];
use crate::util::clock::timed;
use crate::util::space::{across, add, cross, dot, norm, normalised, scale, sub, unit};
#[path = "degree/arrive.rs"]
mod arrive;
#[path = "degree/boundary.rs"]
mod boundary;
#[path = "degree/chart.rs"]
mod chart;
#[path = "degree/closed.rs"]
mod closed;
use closed::{beside, lag, mean, on_turn};
pub use closed::{closes, round_from};
#[path = "degree/cover.rs"]
mod cover;
pub use cover::{SourceCover, SourceMap, SourcePatch};
#[path = "degree/divide.rs"]
mod divide;
pub use divide::divide;
#[path = "degree/first.rs"]
mod first;
#[path = "degree/index.rs"]
mod index;
#[path = "degree/instants.rs"]
mod instants;
#[path = "degree/isolation.rs"]
mod isolation;
pub use isolation::{
    ArrangedRegion, BoundaryBranch, BoundaryCover, BoundaryEvent, BoundaryIssue, BundleRoot,
    CapArc, CapAtlas, CapColumn, CapCycle, CapCycleIssue, CapIssue, CapLabel, CapPart,
    CapTransition, CapVertex, ClosedRegion, ContactWall, CriticalCover, CriticalEvent,
    CriticalKind, CriticalRegion, CriticalReport, CriticalStop, Crossing, CycleUse, DepthExchange,
    EventBox, ExchangeLink, NativeBoundary, NativeIssue, NativeShell, ParallelReport,
    PeriodicBoundary, PeriodicSplit, ProjectionTest, RegionCover, RegionNode, RegionOrder,
    RegionVisit, RootBox, RunCut, RunEnd, SearchBox, SectionAtlas, SectionIndex, SectionReport,
    SectionRow, SectionRun, SectionStrip, SelectedRegion, SelectionIssue, ShellGraph, StripLink,
    StripSeam, TranslationCover, VertexEnd, VertexKind, VertexTransition, ViewCheck, ViewIssue,
    ViewLink, ViewRegion, ViewReport, ViewWall, WallAssembly, WallGap, WallIssue, WallJoinIssue,
    WallLink, WallRim, WallTile,
};
#[path = "degree/insets.rs"]
mod insets;
pub use insets::{align_insets, end_at_creases};
#[path = "degree/join.rs"]
mod join;
#[path = "degree/junction.rs"]
mod junction;
pub use junction::Junction;
#[path = "degree/leaves.rs"]
mod leaves;
#[path = "degree/links.rs"]
mod links;
#[path = "degree/measured.rs"]
mod measured;
pub use measured::measured;
#[path = "degree/network.rs"]
mod network;
pub use network::{EndUse, Network, Wire};
#[path = "degree/pleat.rs"]
mod pleat;
#[path = "degree/reuse.rs"]
mod reuse;
use reuse::{Forward, Midpoints};
#[path = "degree/slid.rs"]
mod slid;
pub use slid::{kept_across, kept_surfaces, part_kept};
#[path = "degree/slight.rs"]
mod slight;
#[path = "degree/slid_section.rs"]
mod slid_section;
#[path = "degree/slid_outline.rs"]
mod slid_outline;
#[path = "degree/solve.rs"]
mod solve;
pub(in crate::swept) use solve::derivatives;
#[path = "degree/steady.rs"]
mod steady;
pub use steady::steady;
#[path = "degree/surfaced.rs"]
mod surfaced;
#[path = "degree/twisted.rs"]
mod twisted;
pub use twisted::twisted;
#[path = "degree/theta.rs"]
mod theta;
#[path = "degree/tracing.rs"]
pub mod tracing;
pub use tracing::{Missed, Tracing};
#[path = "degree/trim.rs"]
mod trim;
pub(in crate::swept) use trim::Domain;
pub use chart::{Patch, Sample, Seam, SeamKind};

/// Source table index for a boundary branch. Knot carries the face,
/// the fixed axis, and the bits of the corresponding knot value.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Generator {
    Start(usize),
    End(usize),
    Edge(usize),
    Face(usize),
    Knot(usize, usize, u64),
    /// A surface the motion keeps, by its place among `kept_surfaces`.
    Slid(usize),
}

#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub generator: Generator,
    /// (u,v,time) on a face or (curve parameter,0,time) on an edge.
    pub args: V,
    pub normal: V,
    pub point: V,
    /// Signed distance along the normalized section line.
    pub distance: f64,
}

/// A reusable sweep of an oriented, closed source solid.
pub struct Envelope<'a> {
    tool: &'a Brep,
    path: &'a Trajectory,
    span: [f64; 2],
    domains: Vec<trim::Domain<'a>>,
    edges: Vec<crate::topo::EdgeId>,
    twins: Vec<Option<usize>>,
    index: index::Index,
    poses: Vec<(f64, Motion)>,
    slabs: Vec<solve::Slab>,
    /// The surfaces the motion keeps, and the edges and faces in them.
    slid: Vec<slid::Slid>,
    /// Corners that are known, with their instants: where the end of a rim in
    /// a kept surface goes the way an edge there leaves along it, and where the
    /// end of one that a face touches the surface in is at either pose. The
    /// sheets there are tangent, and a corner of them is no root of its rows.
    known: Vec<(V, f64)>,
    lying: [Vec<bool>; 2],
    retries: reuse::Retries,
    theta_source: std::sync::OnceLock<crate::query::Located<'a>>,
    /// The source meshed, for what only has to be deep inside it.
    meshed: std::sync::OnceLock<Option<super::member::Solid>>,
    /// Where the motion leaves a face at rest all the time.
    still: std::sync::OnceLock<Vec<network::Still>>,
    /// How far the motion goes, of how far the search is made for.
    grain: std::sync::OnceLock<f64>,
    has_poles: bool,
    source_uncertainty: f64,
    tol: f64,
    size: f64,
}

#[derive(Clone, Copy)]
struct Line {
    origin: V,
    dir: V,
    inverse: V,
    x: V,
    y: V,
}
impl Line {
    fn new(origin: V, dir: V) -> Option<Self> {
        if !origin.into_iter().chain(dir).all(f64::is_finite) {
            return None;
        }
        let dir = normalised(dir)?;
        let (x, y) = across(dir);
        Some(Self {
            origin,
            dir,
            inverse: dir.map(|x| x.recip()),
            x,
            y,
        })
    }
}

impl<'a> Envelope<'a> {
    /// Build the search index. Time intervals control root discovery,
    /// with no interpolation of the motion between the search stations.
    pub fn new(
        tool: &'a Brep,
        path: &'a Trajectory,
        [a, b]: [f64; 2],
        intervals: usize,
    ) -> Result<Self, KernelError> {
        if !(a < b && (b - a).is_finite() && intervals > 0 && intervals <= 16384) {
            return Err(KernelError::failed("invalid contact search domain"));
        }
        let size = tool.size();
        if tool.faces().is_empty()
            || !(size > 0. && size.is_finite())
            || path.body_velocity_rate(a, [0.; 3]).is_none()
        {
            return Err(KernelError::failed(
                "need a solid and an analytic body velocity derivative",
            ));
        }
        fn read(s: &Surface) -> bool {
            match s {
                Surface::Plane(_)
                | Surface::Cylinder(..)
                | Surface::Cone(..)
                | Surface::Sphere(..)
                | Surface::Torus(..)
                | Surface::Extrusion(..)
                | Surface::Revolution(..)
                | Surface::BSpline(..) => true,
                Surface::Affine(m) => read(&m.of),
                _ => false,
            }
        }
        if let Some(face) = tool.faces().iter().find(|f| !read(&f.surface)) {
            let kind = face.surface.kind();
            return Err(KernelError::failed(format!("no contact differential of a face of the kind {kind}")));
        }
        for id in tool.edge_ids() {
            if matches!(tool.edge(id).curve, EdgeCurve::Curve(_)) {
                let sides = tool.edge_uses(id);
                let reversed = |i: usize| {
                    let s = &sides[i];
                    tool.face(s.face).loops[s.lp][s.at].reversed
                };
                if sides.len() != 2 || reversed(0) == reversed(1) {
                    return Err(KernelError::failed(
                        "need two opposite uses per regular source edge",
                    ));
                }
            }
        }
        let domains = crate::util::par::indices(tool.faces().len(), |i| trim::Domain::new(tool, i));
        let edges: Vec<_> = tool.edge_ids().collect();
        let mut env = Self {
            tool,
            path,
            span: [a, b],
            domains,
            twins: boundary::twin_lines(tool, &edges),
            edges,
            index: index::Index::default(),
            poses: Vec::new(),
            slabs: Vec::new(),
            slid: Vec::new(),
            known: Vec::new(),
            lying: [vec![false; tool.edges().len()], vec![false; tool.faces().len()]],
            retries: Default::default(),
            theta_source: Default::default(),
            meshed: Default::default(),
            still: Default::default(),
            grain: Default::default(),
            has_poles: tool
                .edge_ids()
                .any(|id| matches!(tool.edge(id).curve, EdgeCurve::Degenerate)),
            source_uncertainty: 0.,
            tol: size * 2e-13,
            size,
        };
        // All initial solves start at an endpoint or a time-cell
        // midpoint. Reuse those exact poses also for repeated cap
        // iterations. Newton iterates must never be quantized.
        let grid = |j: usize| a + (b - a) * j as f64 / intervals as f64;
        for i in 0..intervals {
            let slab = [grid(i), grid(i + 1)];
            let t = 0.5 * (slab[0] + slab[1]);
            env.poses.push((t, path.at(t)?));
            env.slabs.push(solve::Slab::new(path, slab)?);
        }
        env.poses.extend([(a, path.at(a)?), (b, path.at(b)?)]);
        env.slid = slid::slid(tool, path, env.span);
        let (turns, span) = (env.turns(), env.span);
        for s in &env.slid {
            let touch = s.rims.iter().filter(|r| !r.round() && r.walls.iter().any(|w| w.along));
            // A motion that goes round has no first pose and no last one.
            let poses = if turns { &[][..] } else { &span[..] };
            let ends = touch.flat_map(|r| r.v).flat_map(|v| poses.iter().map(move |&t| (v, t)));
            for (v, t) in s.turnings.iter().copied().chain(ends) {
                env.known.push((path.at(t)?.point(s.tool.vertices()[v].p), t));
            }
            let rims = s.rims.iter().filter_map(|r| s.edge_of[r.edge?]);
            rims.for_each(|e| env.lying[0][e] = true);
            s.faces.iter().for_each(|&f| env.lying[1][s.face_of[f]] = true);
        }
        env.index = index::Index::build(&env, intervals)?;
        Ok(env)
    }
    /// Account for inconsistent pcurves in a toleranced exchange model.
    /// The limit is in model units. It only applies to incidences
    /// inherited from the source, never independent intersections.
    /// A junction must also demonstrate a discrepancy of that size
    /// on the source itself. By default use only the kernel tolerances.
    pub fn with_source_uncertainty(mut self, limit: f64) -> Result<Self, KernelError> {
        if !limit.is_finite() || limit < 0. {
            return Err(KernelError::failed("invalid source uncertainty"));
        }
        self.source_uncertainty = limit;
        self.theta_source.take();
        self.retries = Default::default();
        Ok(self)
    }

    fn source_threshold(&self) -> f64 {
        self.source_uncertainty
            .max(crate::geom::tolerance(self.size))
    }

    /// How far an edge may be off its faces: what is allowed of the whole
    /// source, or what this one is measured to be, where that is more than
    /// rounding. Between two readings it may stand off by somewhat more.
    fn allowed(&self, id: crate::topo::EdgeId) -> f64 {
        let off = 1.25 * self.tool.edge(id).tol();
        let more = off > 0.5 * crate::geom::tolerance(self.size);
        self.source_uncertainty.max(if more { off } else { 0. })
    }

    /// The same of the edges of some contacts.
    fn allowed_of<'h>(&self, sides: impl IntoIterator<Item = &'h Hit>) -> f64 {
        let edge = |h: &Hit| match h.generator {
            Generator::Edge(i) => self.allowed(self.edges[i]),
            _ => 0.,
        };
        sides.into_iter().map(edge).fold(self.source_uncertainty, f64::max)
    }

    /// `source_threshold`, at an edge.
    fn threshold(&self, id: crate::topo::EdgeId) -> f64 {
        self.source_threshold().max(self.allowed(id))
    }

    /// The source, indexed for distances. One index serves every pass, so
    /// its tolerance is chosen here alone.
    fn located(&self) -> &crate::query::Located<'a> {
        let index = || crate::query::Located::new(self.tool, self.source_threshold() * 0.001);
        self.theta_source.get_or_init(index)
    }

    fn pose(&self, t: f64) -> Option<Motion> {
        match self.saved_pose(t) {
            Some(m) => Some(*m),
            None => self.path.at(t).ok(),
        }
    }
    /// The pose at `t` where it is one of those kept.
    #[inline]
    fn saved_pose(&self, t: f64) -> Option<&Motion> {
        let n = self.poses.len() - 2;
        let [a, b] = self.span;
        let index = if t == a {
            n
        } else if t == b {
            n + 1
        } else {
            ((t - a) / (b - a) * n as f64) as usize
        };
        let (k, m) = self.poses.get(index)?;
        (k.to_bits() == t.to_bits()).then_some(m)
    }
    /// Candidate signed crossings, including buried sheets. The normal
    /// points towards decreasing degree. Use section for solid queries.
    pub fn events(&self, origin: V, dir: V) -> Result<Vec<Hit>, KernelError> {
        self.events_from(origin, dir, None)
    }
    fn push_event(&self, hits: &mut Vec<Hit>, h: Hit) {
        if !hits.iter().any(|q: &Hit| {
            q.generator == h.generator
                && (q.distance - h.distance).abs() < self.tol * 10000.
                && dot(q.normal, h.normal) > 0.
                && lag(q.args[2], h.args[2]).abs() < 1e-7
        }) {
            hits.push(h)
        }
    }
    fn trim(&self, hits: &[Hit], dir: V) -> Option<Vec<Hit>> {
        let mut depth = 0i32;
        let mut out: Vec<Hit> = Vec::new();
        for &h in hits {
            let before = depth;
            depth += if dot(dir, h.normal) < 0. { 1 } else { -1 };
            if depth < 0 {
                return None;
            }
            if before == 0 && out.last().is_some_and(|q| self.never_left(scale(add(q.point, h.point), 0.5))) {
                out.pop();
            } else if before == 0 || depth == 0 {
                out.push(h)
            }
        }
        (depth == 0).then_some(out)
    }

    // The degree counts entries in time, so it is independent of
    // which line was used to measure it at a regular point. In
    // particular, a whole group of hidden folds can be skipped if
    // every open interval between their events is still covered.
    /// Membership away from the boundary by agreement of transverse cuts.
    pub fn contains(&self, p: V) -> Result<bool, KernelError> {
        let mut vote = 0i32;
        for d in [
            [0.71, 0.31, 0.83],
            [-0.23, 0.957, 0.13],
            [0.1, -0.72, 0.93],
            [0.833, 0.22, -0.56],
            [-0.77, 0.93, 0.68],
        ] {
            let hits = self.events(p, d)?;
            if let Some(cuts) = self.trim(&hits, d) {
                if cuts.iter().any(|h| h.distance.abs() < self.tol * 10.) {
                    continue;
                }
                let n = cuts.partition_point(|h| h.distance < 0.);
                vote += if n % 2 != 0 { 1 } else { -1 };
                if vote.abs() >= 2 {
                    return Ok(vote > 0);
                }
            }
        }
        Err(KernelError::failed("unresolved transverse sweep section"))
    }
    /// Whether one line through a point runs in the sweep for more than
    /// `near` each way from it, if the line can be read. A point some pose
    /// holds by more than that has a ball of the radius about it in the sweep,
    /// so where the line comes out no pose does. That one does not follow from
    /// its running on. Only a search of the whole motion shows either way for
    /// itself, and it takes longest where the point is on the boundary, as
    /// nearly all are.
    pub(crate) fn runs_on(&self, p: V, way: V, near: f64) -> Option<bool> {
        let line = self.section(p, way).ok()?;
        Some(line.chunks_exact(2).any(|w| w[0].distance < -near && w[1].distance > near))
    }

    /// Ordered enter / leave pairs on a transverse infinite line.
    /// Repeated coverage stays inside. Unbalanced events require
    /// independent verification or return an error.
    pub fn section(&self, origin: V, dir: V) -> Result<Vec<Hit>, KernelError> {
        self.section_from(origin, dir, None)
    }
    fn section_from(
        &self,
        origin: V,
        dir: V,
        first: Option<Midpoints>,
    ) -> Result<Vec<Hit>, KernelError> {
        let hits = self.events_from(origin, dir, first)?;
        if let Some(out) = self.trim(&hits, dir) {
            return Ok(out);
        }
        let mut inside = false;
        let mut out = Vec::new();
        for (i, &h) in hits.iter().enumerate() {
            let next = if i + 1 == hits.len() {
                false
            } else {
                self.contains(scale(add(h.point, hits[i + 1].point), 0.5))?
            };
            if next != inside {
                if next != (dot(dir, h.normal) < 0.) {
                    return Err(KernelError::failed("inconsistent sweep event"));
                }
                // Confirm that this event itself is on a visible sheet.
                let d = add(h.normal, scale(unit(dir), 0.1));
                let cross = self.events(h.point, d)?;
                if self
                    .trim(&cross, d)
                    .is_none_or(|v| !v.iter().any(|x| x.distance.abs() < self.tol * 1000.))
                {
                    return Err(KernelError::failed("unverified sweep boundary"));
                }
                out.push(h);
            }
            inside = next;
        }
        Ok(out)
    }
}
