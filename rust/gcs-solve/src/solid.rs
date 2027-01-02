//! **What a solid is, and the one question everything asks of it** (Solvent §6.9).
//!
//! A feature tree is imperative because it is *stateful*: step *n* acts on the anonymous "body
//! as of step *n − 1*" and names faces by the order they were made in.  Solvent names
//! everything, so a solid here is a **term** — its stock, plus everything in `union` with it,
//! minus everything that `cut`s it — over primitives that are faces swept.  The order lives
//! inside the term, over names, exactly as it lives inside `h = w / 2`; between statements there
//! is no order at all, which is P2 and is what a feature tree cannot have.
//!
//! **Nothing three-dimensional is ever solved for.**  A solid owns no parameter: every extent is
//! an expression the flattener settled, and the geometry it is swept from is the drawing, solved
//! in 2D as it always was.  The strata run one way — the sketch solves, the depths are worked
//! out, the terms are ordered, and the outputs are read — with no edge back.
//!
//! **Consumers share a validated `EvaluatedSolid` for a solved pose and approximation policy.**
//! It owns the local frame, CSG classifier, retained boundary and provenance, with lazy edges
//! and mesh. The kernel remains classification against `Csg` (Requicha & Voelcker's boundary
//! evaluation); no additional B-rep or replacement CSG engine is introduced.
//!
//! **One rule holds the whole thing together: the classifier reads the facets the candidates are
//! cut from.**  A primitive is reduced to a closed polyhedron of planar convex facets — arcs and
//! circles tessellated by the sagitta rule the drawing itself is drawn by, a revolution faceted
//! about its axis the same way — and `classify` casts a ray against *those* facets and no ideal
//! surface.  Classify exactly against the true circle instead, and every facet centroid of a
//! bore's wall would lie inside the true bore by the sagitta, both its samples would read
//! *outside*, and the wall would silently vanish.

#[allow(unused_imports)]
use crate::fmath::Det;
mod evaluated;
pub(crate) mod exact;
pub use exact::Exact;
pub(crate) use exact::build as build_exact;
pub mod unkept;
pub use unkept::{joined_and_cut, unkept, Unkept};
pub mod refilled;
pub use refilled::{refilled, Refilled};
pub(crate) mod field_mesh;
pub use field_mesh::{FieldMesher, FieldMeshing, FieldProgress, FieldSurface, ExactFaces, ExactEdge, FieldJob, ObjectJob, ObjectState, Supplied, Supplies, field_key, reads_key, FINENESS as FIELD_FINENESS};
pub use field_mesh::{first_pass as field_first_pass, creases as field_creases};
mod incremental;
pub use incremental::{Incremental, Store};
pub mod cad;
pub mod region;
pub mod bounded;
pub mod grown;
pub mod joined;
pub mod shelled;
pub mod unrounded;
pub mod canal;
pub mod distributed;
pub mod paced;
pub mod without;

/// **`sk` as the body `body` is built from** (#684 C, L): a copy of the drawing that writes each
/// sweep it reaches under a driven joint as its joint's over the law's reach (`paced`), then each
/// cut of a union's sweep as its members' (`distributed`, over the first's copy, so a union under a
/// drive is its members' sweeps under the joint); `None` where neither rewrites anything. What
/// admission, the export, the accuracy meter and the page's stepped build read.
pub fn lowered(sk: &Sketch, body: usize) -> Option<Sketch> {
    let paced = paced::lowered(sk, body);
    distributed::lowered(paced.as_ref().unwrap_or(sk), body).or(paced)
}
pub mod roll;
pub mod lowering;
pub mod defined;
pub mod endless;
pub mod says;
pub mod carried;
pub mod faces;
pub mod on_face;
pub mod touching;
pub mod conditions;
pub mod carrier;
pub(crate) mod profile;
mod primitive;
pub(crate) mod document;
mod reads;
pub use profile::{FacePoly,face_poly,face_reach,material_side,material_within,arcs_looped,
                  arcs_turned_in,face_fault,FaceFault};
pub use profile::{ring_area, ring_centroid};
pub use section::inside_ring;
use profile::loop_poly;
pub use primitive::{prism,revolve};
pub(crate) use primitive::area_vector;
use primitive::{facet_normal,finish};
pub use document::resolve;
pub use reads::{reads,same_reads,Memo,MemoKey,ShapeKey};
pub(crate) use reads::Rigidly;
mod static_boundary;
pub use static_boundary::{static_solid,indexed,indexed_faces,primitive_triangles,StaticSolid,static_solid_at_unit};
pub use document::{applied_to,built_on,evaluation_operands,region_unknowns,operand_paths,past_step,reaches,unmakeable,body_reached,
                   operands_reached,route_past,step_between,step_labels,step_through,uses,Use};
pub(crate) use document::ends_nowhere;
use document::{frame_origin,resolve_at};
mod field;
pub use field::region as region_field;
pub use field::{PlanarField,RevolvedField,ExtrudedField,SpatialField,SweptField,SweepEvaluator,SweepError,CHORD_SLACK};
pub use field::{MaterialField,MaterialEvaluator,MaterialBounds,MaterialSweepQuery,SIDE_EVALUATIONS};
pub use field::{Millimetres,MillimetreEvaluator};
pub use field::{OperandId,Query,Reading,Source,Want,Resolution,crease};
pub use field::{MaterialProbe,ProbeState};
pub use field::{BoundaryOptions,BoundaryError,BoundaryStage,FieldBoundary,BoundaryCell,BoundaryPoint,BoundaryCrossing};
pub(crate) use field::{BuiltField, RegionField};
pub use field::BoundaryComponent;
mod raycast;
#[doc(hidden)]
pub mod slabs;
mod section;
pub(crate) mod family;
pub use family::{integrated, SteppedFrom, Stepping, Steppings};
pub mod sheet;
pub mod enclosed;
pub mod rated;
pub(crate) mod surface;
mod sweep_contacts;
pub mod admission;
pub mod constant_twist;
pub mod planar_class;
pub mod planar_subtraction;
pub mod closed_class;
pub mod agreement;
pub mod accuracy;
pub mod contracts;
pub mod sector;
pub mod export;
pub mod blank_features;
pub use sweep_contacts::{CapSurface,ExtrudedSurface,Material,SweepContacts,TimedContact,PatchEdge,PointContactError,Tool,
    ToolSurface};
pub use surface::{ReadProjector,ReadRevolved,RegionLocation,RegionSample,RevolvedRegion,RevolvedSurface,
    SurfaceProjection,SurfaceProjector,RevolvedContact};
pub(crate) use raycast::RayIndex;
use section::face_polys;
pub use evaluated::{ApproximationPolicy, EvaluatedSolid, LocalPoint, WorldPoint, PagePoint, PageFrame, RoundFeature};
pub use evaluated::{DrawnFrom, Unbuilt};
pub use evaluated::{Renamed, Rigid};
pub use evaluated::brep_meshes;

use crate::model::{EntKind, EntRef, Roll, Sense, Sketch, SolidDef};
use crate::plane::{self, Basis};
use std::collections::BTreeMap;

/// How far off a face a sample is pushed before it is classified, as a fraction of the solid's
/// smallest positive primitive dimension. Comfortably above `SNAP` so no sliver survives
/// between the two, and comfortably below any feature a person draws.
pub const EPS: f64 = 1e-5;

/// How near two planes must be, relatively, to be *one* plane — and how short a side must be to
/// be no side at all.
///
/// The 2D solve agrees only to its own tolerance, so a bore's cap solved at `ct + 3e-11` and the
/// face it is flush with at `ct` are one plane to a draughtsman and two to arithmetic.  The
/// answer is to compare at this tolerance, **not** to round the coordinates to a grid: a grid
/// fine enough to leave the drawing's own numbers alone is far finer than the noise it was meant
/// to collapse, and one coarse enough to collapse the noise moves every vertex — a block sixty
/// across came out `72000.0036` instead of `72000`, which is a wrong answer bought to fix a
/// problem that was already handled.  What actually keeps the classifier out of the gap is
/// `EPS`, four orders coarser than the noise, and `same_plane`, which reads the two as one and
/// never splits a facet by its own plane.
pub const SNAP: f64 = 1e-9;

/// The faceting a *report* is computed at.
///
/// A volume is a property of the document and not of the zoom, so it may not be asked at the
/// screen's `unit` (§16.3) — and it need not be asked at the finest faceting either.  A round
/// surface cut into `n` chords is under the true one by about `6.6/n²` of its volume, so this
/// buys a report good to one part in ten thousand, which is four digits more than a drawing
/// states.  Ten times finer costs eight times the facets and every boolean over them: the
/// O-ring groove test ran ten seconds at `2e-4` and under two here, for a number that agreed to
/// the digit either way.
pub const REPORT_UNIT: f64 = 2e-3;

/// How fine a *mesh* of a solid is cut, as a fraction of the object's own diagonal.
///
/// **A volume and a mesh want different faceting, and giving them one number is a mistake that
/// costs an order of magnitude.**  A volume is a number quoted to four digits, so `REPORT_UNIT`
/// is chosen to be good to one part in ten thousand — and a mesh inheriting it cut the V-twin
/// cylinder's 16 mm bore into 257 flats, a six ten-thousandths of a millimetre sagitta, for a
/// part whose printer resolves a tenth of a millimetre and whose viewer resolves a pixel.  That
/// is 98,000 triangles where 8,000 are indistinguishable.
///
/// So a mesh is cut to the **object** and not to the report: a sagitta this fraction of the
/// solid's own diagonal, which is scale-free and therefore says the same thing whether a
/// document is written in millimetres or in inches.
pub const MESH_SAGITTA: f64 = 1e-4;

/// The `unit` a mesh of this solid should be cut at — `MESH_SAGITTA` of its own diagonal, put
/// back through `curve::flatness`, which is the one conversion between a tolerance and a `unit`.
///
/// Asked of the *solid's* bounds and not the sketch's: a part sheet's extent is the whole sheet,
/// three views wide, and a part is not.
pub fn mesh_unit(sk: &Sketch, i: usize) -> f64 {
    // from the primitives' own boxes and not from an evaluated boundary: the answer only has to
    // pick a faceting, and paying for a fine boundary to decide how fine a boundary to build
    // would be the tail wagging the dog.  A coarse tessellation gives a box right to its own
    // sagitta, which is far below anything this then rounds to.
    // A body a file gives is its edges' box here, never meshed (`document::extent_at`): this is
    // asked on the page's thread every edit
    let origin = frame_origin(sk, i, REPORT_UNIT * 20.0);
    let b = document::extent_at(sk, i, REPORT_UNIT * 20.0, origin);
    if b.is_empty() {
        return REPORT_UNIT;
    }
    let diag = (0..3).map(|k| (b.hi[k] - b.lo[k]).dpowi(2)).sum::<f64>().sqrt();
    (diag * MESH_SAGITTA / crate::curve::FLATNESS_PX).max(REPORT_UNIT)
}

/// A planar convex facet of a primitive's boundary, with its outward normal and the name the
/// document reaches it by.
#[derive(Clone, Debug)]
pub struct Facet {
    /// Its corners: shared with the piece of the boundary it is, where it is one (`csg::Piece`).
    pub pts: std::sync::Arc<[[f64; 3]]>,
    pub n: [f64; 3],
    /// Which of the primitive's faces this is a piece of — `near`, `far`, or the edge it was
    /// swept from.  A path, never an index: a boolean never renames, so this is what
    /// `body.bore.wall` resolves through.
    pub face: usize,
    /// True when this facet's seams with its neighbours around the sweep are a *tessellation*
    /// joint rather than a corner of the design — the flats of a bore's wall.  A draughtsman
    /// draws a cylinder's silhouette and not its facets, and this is what lets `hidden` tell
    /// them apart.
    pub smooth: bool,
}

impl Facet {
    pub fn centroid(&self) -> [f64; 3] {
        let k = 1.0 / self.pts.len() as f64;
        let mut c = [0.0; 3];
        for p in self.pts.iter() {
            for i in 0..3 {
                c[i] += p[i] * k;
            }
        }
        c
    }

    pub fn bbox(&self) -> Box3 {
        let mut b = Box3::empty();
        for p in self.pts.iter() {
            b.add(*p);
        }
        b
    }

    /// `n·x = d`, the facet's own plane.
    pub fn offset(&self) -> f64 {
        plane::dot(self.n, self.pts[0])
    }
}

/// An axis-aligned box in space — every pairwise walk in the kernel is culled by one.
#[derive(Clone, Copy, Debug)]
pub struct Box3 {
    pub lo: [f64; 3],
    pub hi: [f64; 3],
}

impl Box3 {
    pub fn empty() -> Box3 {
        Box3 { lo: [f64::INFINITY; 3], hi: [f64::NEG_INFINITY; 3] }
    }
    /// The box about `points`: empty where there are none.
    pub fn of(points: impl IntoIterator<Item = [f64; 3]>) -> Box3 {
        let mut b = Box3::empty();
        points.into_iter().for_each(|p| b.add(p));
        b
    }
    /// Its largest side; 0 for an empty box.
    pub fn side(&self) -> f64 {
        if self.is_empty() { return 0.0 }
        (0..3).map(|k| self.hi[k] - self.lo[k]).fold(0.0, f64::max)
    }
    pub fn add(&mut self, p: [f64; 3]) {
        for i in 0..3 {
            self.lo[i] = self.lo[i].min(p[i]);
            self.hi[i] = self.hi[i].max(p[i]);
        }
    }
    pub fn grown(&self, k: f64) -> Box3 {
        Box3 {
            lo: [self.lo[0] - k, self.lo[1] - k, self.lo[2] - k],
            hi: [self.hi[0] + k, self.hi[1] + k, self.hi[2] + k],
        }
    }
    pub fn overlaps(&self, o: &Box3) -> bool {
        (0..3).all(|i| self.lo[i] <= o.hi[i] && o.lo[i] <= self.hi[i])
    }
    pub fn holds(&self, p: [f64; 3]) -> bool {
        (0..3).all(|i| p[i] >= self.lo[i] && p[i] <= self.hi[i])
    }
    pub fn is_empty(&self) -> bool {
        self.lo[0] > self.hi[0]
    }
    /// Whether the line `p + t·d`, for `t` past `near`, passes through the box (the slab test):
    /// a ray from `p` with `near` 0, the whole line with −∞.
    pub fn meets(&self, p: [f64; 3], d: [f64; 3], near: f64) -> bool {
        if self.is_empty() { return false }
        let (mut near, mut far) = (near, f64::INFINITY);
        for k in 0..3 {
            if d[k] == 0.0 {
                if p[k] < self.lo[k] || p[k] > self.hi[k] { return false }
            } else {
                let a = (self.lo[k] - p[k]) / d[k];
                let z = (self.hi[k] - p[k]) / d[k];
                near = near.max(a.min(z));
                far = far.min(a.max(z));
                if far < near { return false }
            }
        }
        true
    }
}

/// One swept face, as the closed polyhedron the classifier and the boundary walk both read.
#[derive(Clone, Debug)]
pub struct Prim {
    pub facets: Vec<Facet>,
    pub bbox: Box3,
    /// The names of this primitive's faces, by the index a `Facet` carries: `near`, `far`, the
    /// drawn edge each side was swept from, `start`/`end` for a partial revolution.
    pub faces: Vec<String>,
    /// The solid statement this primitive came from — what a face path is prefixed by.
    pub of: String,
    /// The facets are an exact B-rep's mesh (`solid::Exact`): each of `faces` is a whole path, `of`
    /// prefixes nothing, and two faces meet at a crease however their facets lie.
    pub exact: bool,
}

/// The term a solid *is*.  Order lives here, over names, and nowhere else.
#[derive(Clone, Debug)]
pub enum Term {
    Prim(usize),
    Union(Box<Term>, Box<Term>),
    Diff(Box<Term>, Box<Term>),
    /// What two operands share: the `common` side of the body rule (§6.9).
    Inter(Box<Term>, Box<Term>),
    /// A term nothing could be built for — a face that would not close, a degenerate sweep.
    /// Classifies as empty, so an output is missing rather than wrong.
    Empty,
}

/// A solid, resolved: the primitives it is made of and the term over them.
#[derive(Clone, Debug)]
pub struct Csg {
    pub prims: Vec<Prim>,
    pub term: Term,
}

impl Csg {
    /// Classification tolerance depends only on this term's primitives, never on sheet layout.
    /// Use the smallest positive primitive dimension so a long thin part keeps its thin features.
    pub fn epsilon(&self) -> f64 {
        let feature = self
            .prims
            .iter()
            .flat_map(|p| (0..3).map(move |k| p.bbox.hi[k] - p.bbox.lo[k]))
            .filter(|d| *d > 0.0 && d.is_finite())
            .fold(f64::INFINITY, f64::min);
        if feature.is_finite() {
            feature * EPS
        } else {
            EPS
        }
    }

    pub fn bbox(&self) -> Box3 {
        let mut b = Box3::empty();
        for p in &self.prims {
            if !p.bbox.is_empty() {
                b.add(p.bbox.lo);
                b.add(p.bbox.hi);
            }
        }
        b
    }

    /// **Is `p` inside this solid?**  The one question, and the only thing any output asks.
    ///
    /// A primitive answers by casting a ray against its own facets and counting crossings, so
    /// what is classified is exactly what is drawn and meshed.  A ray that grazes an edge or a
    /// vertex is not perturbed away — the *direction* is, from a fixed table, so the answer
    /// stays deterministic (a jittered point would move the boundary instead of the question).
    pub fn inside(&self, p: [f64; 3]) -> bool {
        self.eval(&self.term, p, None)
    }

    pub(crate) fn inside_indexed(&self, p: [f64; 3], indices: &[RayIndex]) -> bool {
        self.eval(&self.term, p, Some(indices))
    }

    fn eval(&self, t: &Term, p: [f64; 3], indices: Option<&[RayIndex]>) -> bool {
        match t {
            Term::Empty => false,
            Term::Prim(i) => in_prim(&self.prims[*i], p, indices.map(|v| &v[*i])),
            Term::Union(a, b) => self.eval(a, p, indices) || self.eval(b, p, indices),
            Term::Diff(a, b) => self.eval(a, p, indices) && !self.eval(b, p, indices),
            Term::Inter(a, b) => self.eval(a, p, indices) && self.eval(b, p, indices),
        }
    }
}

/// The directions a ray is cast along, in order.  Irrational ratios, so a facet of a drawing
/// written in round numbers is never parallel to one; tried in turn when a cast is degenerate.
pub(crate) const RAYS: [[f64; 3]; 4] = [
    [0.4472135954999579, 0.6155870112510924, 0.6494442148951877],
    [-0.7071067811865476, 0.5000000000000000, 0.5000000000000000],
    [0.3015113445777636, -0.9045340337332909, 0.3015113445777636],
    [0.5773502691896258, 0.5773502691896258, -0.5773502691896258],
];

fn in_prim(prim: &Prim, p: [f64; 3], index: Option<&RayIndex>) -> bool {
    if !prim.bbox.grown(1e-12).holds(p) {
        return false;
    }
    for d in RAYS {
        if let Some(hits) = cast(prim, p, d, index) {
            return hits % 2 == 1;
        }
    }
    false
}

/// Crossings of the ray `p + t·d`, `t > 0`, with the primitive's facets.  `None` when the ray
/// passes too near an edge for the count to be trusted — the caller tries another direction.
fn cast(prim: &Prim, p: [f64; 3], d: [f64; 3], index: Option<&RayIndex>) -> Option<usize> {
    let mut hits = 0usize;
    let mut visit = |i: usize| {
        let f = &prim.facets[i];
        hits += crossing(&f.pts, f.n, f.offset(), p, d)? as usize;
        Some(())
    };
    if let Some(index) = index {
        index.visit(p, d, &mut visit)?;
    } else {
        for i in 0..prim.facets.len() { visit(i)?; }
    }
    Some(hits)
}

/// Whether the ray `p + t·d`, `t > 0`, crosses the convex facet `pts` of the plane `n·x = w`;
/// `None` where it passes too near the outline for that to be said.
pub(crate) fn crossing(pts: &[[f64; 3]], n: [f64; 3], w: f64, p: [f64; 3], d: [f64; 3])
    -> Option<bool> {
    let denom = plane::dot(n, d);
    if denom.abs() < 1e-12 {
        return Some(false);
    }
    let t = (w - plane::dot(n, p)) / denom;
    if t <= 0.0 {
        return Some(false);
    }
    match in_facet(pts, n, [p[0] + t * d[0], p[1] + t * d[1], p[2] + t * d[2]]) {
        Hit::In => Some(true),
        Hit::Out => Some(false),
        Hit::Edge => None,
    }
}

enum Hit {
    In,
    Out,
    Edge,
}

/// Is `x` — already on the facet's plane — inside its convex outline?  `Edge` when it is within
/// a hair of the outline, where a crossing count would be a coin toss.
fn in_facet(pts: &[[f64; 3]], n: [f64; 3], x: [f64; 3]) -> Hit {
    let mut scale = 0.0f64;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        scale = scale.max(plane::norm([b[0] - a[0], b[1] - a[1], b[2] - a[2]]));
    }
    let tol = scale.max(1e-12) * 1e-9;
    let mut sign = 0i32;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        let e = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let w = [x[0] - a[0], x[1] - a[1], x[2] - a[2]];
        let c = plane::dot(n, plane::cross(e, w));
        let len = plane::norm(e).max(1e-300);
        if (c / len).abs() < tol {
            return Hit::Edge;
        }
        let s = if c > 0.0 { 1 } else { -1 };
        if sign == 0 {
            sign = s;
        } else if sign != s {
            return Hit::Out;
        }
    }
    Hit::In
}

/// **Whether this build evaluates solids** (the `solids` feature, on by default).  Without it each
/// way into the evaluator refuses with `UNEVALUATED`: what that leaves out, and why the guard is a
/// constant, is docs/contract/architecture.md's.
pub const EVALUATES: bool = cfg!(feature = "solids");

/// What a build that evaluates no solids says where one is asked for.
pub const UNEVALUATED: &str =
    "this build of the solver evaluates no solids (its `solids` feature is off)";

/// Validate solved geometry, not the hint that existed before the constraint solve.
/// Exporters and diagnostics share this check, including every operand of a body.
#[inline]
pub fn validate(sk: &Sketch, si: usize) -> Result<(), String> {
    if !EVALUATES {
        return Err(UNEVALUATED.into());
    }
    let _holding = sk.caches.held.open();
    validate_at(sk, si, REPORT_UNIT).map(|_| ())
}

/// Why solid `si` is not built, where it is not: `validate`'s refusal, or — a continuous sweep being
/// drawn by its material field alone — its field's, said at the sweep's statement and in a solved
/// document as in any other (#588).
pub fn refusal(sk: &Sketch, si: usize) -> Result<(), String> {
    let _holding = sk.caches.held.open();
    // (rounds taken off a body are built first: each region of them is then read already)
    let _ = unrounded::built(sk, si);
    validate(sk, si)?;
    let s = &sk.solids[si];
    let SolidDef::Swept { source, .. } = s.def else { return Ok(()) };
    MaterialField::read(sk, si, cad::AXIS_TOLERANCE).map(|_| ()).map_err(|e|
        format!("`{}` sweeps `{}`, whose material the field does not read: {e}", s.name, sk.solids[source as usize].name))
}

/// Whether a continuous motion sweep is among the solid's operands: its boundary is then the
/// field's, meshed once whatever approximation is asked for. False for a solid that does not
/// validate, whose operands are not known, and for an object a host builds
/// (`Sketch::awaits_supply`, #671): it has no field here, its boundary is its build, and it is not
/// validated by the sketch awaiting it — validating a sweep finds its roll, a march along its
/// motion that is the host's work.
pub(crate) fn has_sweep(sk: &Sketch, si: usize) -> bool {
    if !EVALUATES || sk.awaits_supply(si) {
        return false;
    }
    let _holding = sk.caches.held.open();
    // asked before every evaluation of the solid, a remembered one too (`Sketch::evaluated_solid`'s
    // slot), and it reads every operand's route: a body rounded all over is a region for each
    // edge and corner, each reading the body's stratum.  Remembered against what the solid reads,
    // and what it was found to be wherever it stood, where it has only moved since (#1371)
    sk.caches.swept.get_or(si, MemoKey::of(sk, si), || {
        let key = ShapeKey::of(sk, si);
        if let Some((_, was)) = sk.caches.swept_moved.get(si, &key) {
            return was;
        }
        let swept = validate_at(sk, si, REPORT_UNIT).map(|ops| sweeps_among(sk, &ops)).unwrap_or(false);
        sk.caches.swept_moved.put(si, key, swept);
        swept
    })
}

/// Whether a continuous motion sweep no ball's tube builds (`canal::is_canal`), or a region no
/// exact construction builds (`region::Route::field_only`), is among `operands` (`validate_at`'s):
/// their boundary is the field's.  A shell's cavity built exactly (`shelled::built`) stands for the
/// solids it is made of; it is built only where nothing else decides, the dearest question here.
/// The one test, asked by `has_sweep` and by an evaluation that has validated the operands already
/// at its own unit.
fn sweeps_among(sk: &Sketch, operands: &std::collections::BTreeSet<usize>) -> bool {
    let field_only = |i: usize| matches!(sk.solids[i].def, SolidDef::Swept { .. }) && !canal::is_canal(sk, i)
        || matches!(sk.solids[i].def, SolidDef::Region { .. }) && region::route(sk, i).is_ok_and(|r| r.field_only());
    let (shells, under) = shells_among(sk, operands);
    operands.iter().filter(|i| !under.contains(i)).any(|&i| field_only(i))
        || shells.iter().any(|(i, u)| !matches!(shelled::built(sk, *i), Some(Ok(_)))
            && (field_only(*i) || u.iter().any(|&x| field_only(x as usize))))
}

/// The shells among `operands`, each with the solids it stands for, and every solid a shell
/// accounts for (itself and those): what `sweeps_among` and `field_only_reasons` read apart.
fn shells_among(sk: &Sketch, operands: &std::collections::BTreeSet<usize>)
    -> (Vec<(usize, Vec<u32>)>, std::collections::BTreeSet<usize>) {
    let shells: Vec<(usize, Vec<u32>)> = operands.iter().filter_map(|&i| shelled::stands_for(sk, i).map(|u| (i, u))).collect();
    let under = shells.iter()
        .flat_map(|(i, u)| std::iter::once(*i).chain(u.iter().map(|&x| x as usize))).collect();
    (shells, under)
}

/// The first sweep in solid `i`, from it down through what it is made of, whose search of its roll is
/// not proven to meet every pass of its tool (`SweptField::proven`): what is read of `i`'s field then
/// rests on that search. None where every one is, or where the field is none it reads.
pub fn unproven_sweep(sk: &Sketch, i: usize) -> Option<usize> {
    if matches!(sk.solids[i].def, SolidDef::Swept { .. }) && !canal::is_canal(sk, i)
        && MaterialField::read(sk, i, cad::AXIS_TOLERANCE).is_ok_and(|f| f.sweep().is_some_and(|s| !s.proven())) {
        return Some(i);
    }
    sk.solids[i].operands().into_iter().find_map(|o| unproven_sweep(sk, o as usize))
}

/// **Why a solid whose boundary is the field's has no exact construction** (#762): `sweeps_among`'s
/// test read for its reasons — each of `operands` it finds the field's, in its own words, in
/// their order: a region's refusal by the entry that recognised it (a round's gate, #194), or that
/// none builds it; a sweep no ball's tube builds; a shell's cavity refused.  Said as an export's
/// refusal is (`cad::said`): a round or a chamfer, whose pieces no document names, by the faces it
/// is where they meet (#387).  Nothing is built here
/// that the test did not build.
pub(crate) fn field_only_reasons(sk: &Sketch, operands: &std::collections::BTreeSet<usize>)
    -> Vec<lowering::Refusal> {
    let why = |i: usize| -> Option<lowering::Refusal> {
        match &sk.solids[i].def {
            SolidDef::Swept { .. } if cad::swept_twice(sk, i).is_some() => cad::swept_twice(sk, i).map(Into::into),
            // read by its field where no exact build of it was made (`--png` makes one where the
            // kernel builds it, `brep::export::supply_exact_where`)
            SolidDef::Swept { .. } if !canal::is_canal(sk, i) => Some(format!(
                "`{}` is a continuous motion sweep, read by its field: no exact build of it was made",
                sk.solid_name(i)).into()),
            SolidDef::Region { .. } => {
                let route = region::route(sk, i).ok()?;
                let why = match &route {
                    region::Route::Lowered(Err(e)) => cad::refused(sk, i, e),
                    _ => cad::said(sk, i, route.refusal()?),
                };
                Some(lowering::Refusal { why, impossible: route.impossible(), by_end: false })
            }
            _ => None,
        }
    };
    let (shells, under) = shells_among(sk, operands);
    // a sweep of a body with a sweep in it before the sweep it is of, which is the lesser half of why
    let (twice, once): (Vec<usize>, Vec<usize>) = operands.iter().filter(|i| !under.contains(i))
        .partition(|&&i| matches!(sk.solids[i].def, SolidDef::Swept { .. }) && cad::swept_twice(sk, i).is_some());
    let mut out: Vec<lowering::Refusal> = twice.into_iter().chain(once).filter_map(why).collect();
    for (i, u) in &shells {
        let built = shelled::built(sk, *i);
        if matches!(built, Some(Ok(_))) { continue }
        let parts: Vec<lowering::Refusal> = u.iter().filter_map(|&x| why(x as usize)).collect();
        let own = why(*i);
        if own.is_none() && parts.is_empty() { continue }
        // the cavity's own refusal, where its construction refused, says more than its route's
        match built {
            Some(Err(e)) => out.push(cad::said(sk, *i, e).into()),
            _ => out.extend(own),
        }
        out.extend(parts);
    }
    out
}

/// Every solid `si` is evaluated over, itself among them, each held to be one that can be built at
/// `unit` (`sound`).
fn validate_at(sk: &Sketch, si: usize, unit: f64) -> Result<std::collections::BTreeSet<usize>, String> {
    validated(sk, si, unit, None).or_else(|(why, unsound)| {
        // (a cycle is one however its tools are ended)
        let Some(i) = unsound else { return Err(why) };
        let apart = document::Apart::of(sk, si);
        if apart.among.contains(&i) { return Err(why) }
        validated(sk, si, unit, Some(&apart)).map_err(|(why, _)| why)
    })
}

/// `validate_at`, each tool of no end ended by what `apart` says: why not, and the solid not sound
/// where that is why.
fn validated(sk: &Sketch, si: usize, unit: f64, apart: Option<&document::Apart>)
    -> Result<std::collections::BTreeSet<usize>, (String, Option<usize>)> {
    let mut pending = vec![(si, false)];
    let mut seen = std::collections::BTreeSet::new();
    let mut active = std::collections::BTreeSet::new();
    while let Some((i, ready)) = pending.pop() {
        if seen.contains(&i) { continue; }
        let s = sk.solids.get(i).ok_or_else(|| (format!("no solid at index {i}"), None))?;
        if ready { active.remove(&i); seen.insert(i); continue; }
        if !active.insert(i) { return Err((format!("`{}`: cyclic solid operands", s.name), None)); }
        pending.push((i, true));
        let on = sk.caches.held.sound(i, unit, || sound(sk, i, unit)).map_err(|why| (why, Some(i)))?;
        let on = match apart.and_then(|a| a.ended(sk, i)) {
            Some(bodies) => document::ended_by(sk, i, &bodies).map_err(|why| (why, None))?.into(),
            None => on,
        };
        pending.extend(on.iter().rev().map(|&o| (o as usize, false)));
    }
    Ok(seen)
}

/// **Solid `i`'s own soundness at `unit`**, its operands' left to them: the solids it is built on,
/// in order, or why it cannot be built.  Asked once for a reading held still (`Held::sound`,
/// #534): a blank a hundred placed cuts lead back to is read once, not once for each.
fn sound(sk: &Sketch, i: usize, unit: f64) -> Result<Vec<u32>, String> {
    crate::progress::made(crate::progress::Made::Validated, || sk.solids[i].name.clone());
    let s = &sk.solids[i];
    let mut on = Vec::new();
    let fail = |why: &str| format!("`{}`: {why}", s.name);
    if let Some(why) = defined::open_as_it_stands(sk, i) { return Err(why) }
    endless::reads(sk, i)?;
    let face = match &s.def {
        SolidDef::Swept { motion, roll, .. } => {
            if let Roll::Stated(r) = roll {
                let [from, to] = r.radians();
                if !from.is_finite() || !to.is_finite() || from >= to {
                    return Err(fail("a continuous motion sweep needs finite increasing angular bounds"));
                }
            }
            let family = crate::motion::Family::read(sk,*motion as usize)?;
            // its tool, and a body's material its roll through it is found against (#271)
            let on = evaluation_operands(sk, i)?;
            let [from, to] = roll::interval(sk, i)?;
            family.at(from)?; family.at(to)?;
            return Ok(on);
        }
        SolidDef::Placed { source, motion, at } => {
            crate::motion::Family::read(sk,*motion as usize)?.at(at.value)?;
            return Ok(vec![*source]);
        }
        SolidDef::Mirrored { source, .. } => return Ok(vec![*source]),
        SolidDef::Prism { face, from, to, .. } => {
            if !from.value.is_finite() || !to.value.is_finite() || from.value == to.value {
                return Err(fail("a prism needs two distinct finite ordinates"));
            }
            *face
        }
        SolidDef::Through { face, .. } => {
            on = evaluation_operands(sk, i)?;
            *face
        }
        SolidDef::Revolve { face, .. } => *face,
        SolidDef::Family { .. } => {
            family::built(sk, i, unit).map_err(|m| fail(&m))?;
            return Ok(on);
        }
        SolidDef::Body { .. } => return Ok(s.operands()),
        SolidDef::Empty => return Err(fail(crate::model::EMPTY)),
        // a body a file gives was held sound as it was read (`brep::step_read`)
        SolidDef::Given(_, at) => {
            return match sk.stood(at) {
                Some(_) => Ok(on),
                None => Err(fail("the frame it stands in, or the centre of the ring turning it, is \
                                  not there")),
            };
        }
        // its terms on one axis, bounded all round: what its meridian says; else in general
        // position, bounded all round
        SolidDef::Region { .. } => {
            region::readable(sk, i).map_err(|m| fail(&m))?;
            return Ok(on);
        }
    };
    // a face with an edge of no length is no profile a kernel builds: refused in the face's
    // own words, which a front end says once at the face (#962), never the kernel's loop
    if let Some(fault) = profile::edge_of_no_length(sk, face as usize) {
        return Err(fail(&fault.words(sk, face as usize)));
    }
    let polys = face_polys(sk, face as usize, unit).map_err(|m| fail(&m))?;
    let poly = &polys[0];
    let reserved = s.caps();
    if let Some(name) = polys.iter().flat_map(|p| &p.names).find(|n| reserved.contains(&n.as_str())) {
        return Err(fail(&format!(
            "edge `{name}` collides with a sweep cap; rename the source edge"
        )));
    }
    // a draft that takes a side to nothing, or past it, is no solid of those sides: said where
    // it comes to nothing, measured from the plane the face is drawn in, which the sides lean
    // from whatever the ordinates (#765)
    if let SolidDef::Prism { from, to, draft: Some(d), .. } = &s.def {
        let (reach, taper) = (from.value.abs().max(to.value.abs()), d.value.dtan());
        // read by the section's own rule where the face's sides are lines, arcs and circles
        // (each corner where the moved sides meet, a corner where an arc meets a side at an
        // angle sliding along the arc: `brep::build::drafted_away`, #962); else by its facets,
        // a tessellated arc's chords coming to nothing a little short of the arc
        // (its edges' kinds read first, so a traced or formula curve is never fitted for it)
        let lines_and_arcs = sk.faces[face as usize].boundaries().all(|(edges, _)| edges.iter()
            .all(|e| matches!(e.kind, EntKind::Line | EntKind::Arc | EntKind::Circle)));
        let exact = lines_and_arcs.then(|| {
            cad::profile(sk, face as usize, &crate::brep::recipe::Writer::world(1.0))
                .and_then(|s| crate::brep::build::Profile::of(&s).map_err(String::from)).ok()
        }).flatten();
        let away = match exact {
            // (a profile the rule moves not at all, a corner turning straight back, is refused
            // where the kernel builds it, in its words)
            Some(p) => crate::brep::build::drafted_away(&p, reach, taper).unwrap_or(None),
            None => polys.iter().enumerate().find_map(|(k, p)| {
                primitive::drafted_away(&p.pts, reach, primitive::loop_taper(k, taper))
                    .map(|(i, at)| (format!("takes the side `{}` to nothing", p.names[p.of[i].0]), at))
            }),
        };
        if let Some((what, at)) = away {
            let length = |x: f64| crate::units::Dim::LENGTH.number_text(x, sk.units);
            // to three figures
            let figures = 10f64.dpowi(2 - at.abs().dlog10().floor() as i32);
            let at = (at * figures).round() / figures;
            return Err(fail(&format!("a draft of `{}` {what} {} from the face's own plane, \
                within the prism's ordinates ({} to {}): its sides lean from the plane the \
                face is drawn in, the parting plane, so draw the face where the draft parts",
                d.text, length(at), length(from.value), length(to.value))));
        }
    }
    if let SolidDef::Revolve { face, axis, sweep, .. } = &s.def {
        if !sweep.value.is_finite() || sweep.value <= 0.0 {
            return Err(fail("a revolution needs a finite positive sweep"));
        }
        let (a, b) = sk.revolve_axis(*face, *axis)
            .ok_or_else(|| fail("the revolution axis does not lie in the profile's plane"))?;
        let length = (b.0 - a.0).dhypot(b.1 - a.1);
        if !length.is_finite() || length <= 0.0 { return Err(fail("a revolution axis must have nonzero finite length")); }
        let distances: Vec<_> = poly.pts.iter().map(|p|
            (-(p.0 - a.0) * (b.1 - a.1) + (p.1 - a.1) * (b.0 - a.0)) / length).collect();
        let tol = distances.iter().fold(0.0f64, |m, x| m.max(x.abs())) * SNAP;
        if distances.iter().any(|&x| x > tol) && distances.iter().any(|&x| x < -tol) {
            return Err(fail("the revolution axis crosses the profile"));
        }
    }
    Ok(on)
}

/// The faces the drawing's loads bear on that their bodies have not, each with why: none where this
/// build evaluates no solids, which says so once instead (`diagnose`, `program::refused`).
pub fn bearing_errors(sk: &Sketch) -> Vec<(&crate::model::SolidBearing, String)> {
    if !EVALUATES {
        return Vec::new();
    }
    sk.solid_bearings.iter().filter_map(|b| {
        let exists = sk.evaluated_solid(b.solid as usize, ApproximationPolicy::Report)
            .is_ok_and(|s| s.surviving_faces().contains(&b.path));
        (!exists).then(|| (b, format!("`{}` has no surviving face to bear on", b.path)))
    }).collect()
}
