//! Parameters, primitives and the Sketch container.
//!
//! Every scalar degree of freedom is a `Param`.  Primitives are thin bundles of Param indices;
//! the Sketch owns the ordered list of Params (its parameter vector) and the ordered list of
//! Constraints.  Ordering is deterministic by construction — insertion order, never hashing — so
//! identical edits give bit-identical solves.
//!
//! Identity is an integer everywhere: a Param is its index, an entity is `(kind, index)`, and a
//! constraint is a monotonic `id`.  The bindings intern their proxies on those, so `is` / `===`
//! keep working across the FFI without any pointer ever leaving the core.

use crate::constraints::Constraint;
use crate::vocab::Classes;
use std::collections::BTreeMap;

// Private responsibility modules; existing model paths remain the public API.
mod entities;
mod curves;
mod solids;
mod region;
mod solid_eval;
mod construction;
mod parameters;
mod geometry;
mod measure;
mod topology;
mod attitude;
mod turns;
mod bindings;
mod stands;
mod duals;
mod set_uses;
mod rates;
mod caches;
mod excerpt;
mod running;
mod material;
mod scenario;
mod measured;
mod beam;
mod rounds;
mod shown;
pub mod developed;
mod among;
mod on_face;
mod face_touch;
mod intrinsic;

pub use entities::{
    Param, EntKind, Ends, Run, Field, EntRef, PointE, LineE, CircleE, AxisE, ArcE, SplineE,
    FrameE, Chart, Joint,
    LiftE, article, entity_name, kind_initial, Remap,
};

pub(crate) use entities::{renumbered, renumbered_opt, renumbered_all};
pub use curves::{CURVE_STEPS, CurveDef, CurveBody, CurveE, Extremal, Home, Trim, extremal_def, whole};
pub use among::ClearAmong;
pub use on_face::OnFace;
pub use face_touch::FaceTouch;
pub use developed::{developed_def, Developed, Panel, Rail};
pub use intrinsic::{same_row, Along, Origin, Owner, Place, RoundIn};
pub use solids::{
    FaceLoop, FaceE, Length, SolidRequirement, SolidClaim, SolidBearing, Sweep,
    DerivedE, Extent, Roll, Sense, SolidDef, SolidE, EnvelopeE,
    Ease, Flank, Held, MeshingE, SetKind, SetShape, SurfaceE, TracedE,
    MotionDef, MotionE, station_prefix, FamilyLeg, Leg, objects, Given, GIVEN_FACE, Stand, EMPTY,
};
pub use region::{Member, RegionShape, OffsetBy, RegionTerm, TermNumber, FaceRef, Named, Target};
pub use solid_eval::{End, Way, turn_between, turn_of};
pub use construction::{ThreePointArc, three_point_arc};
pub use turns::{Turn, Mirror, Images, Derivation, Tie};
pub use bindings::{Binding, Bound, Naming};
pub use duals::{Dual, Move, Moves, Toward};
pub use set_uses::SetUse;
pub use rates::{RateRow, RateWord};
pub use caches::Caches;
pub use excerpt::{Excerpt, Excerpts};
pub(crate) use caches::Evaluation;
pub use running::Running;
pub use material::{principal, von_mises, Criterion, Material, Property, Strength, FAILS};
pub use shown::Kinds;
pub use rounds::{fitting, overruns, rounded, Round, Rounded, RoundSide};
pub use beam::{Beam, Over, Section, SectionProp};
pub use scenario::{
    Applied, Grade, Hold, InPlane, Load, LoadKind, LoadValue, Output, PlaneReading, Requirement,
    Scenario, Support,
};
pub use measured::{integral_var, integrand_var, Domain, Integral, Measured, Reading, POINT_VARS};
pub use geometry::{Box2, grow};
pub use topology::{edge_ends, expand};
pub use measure::polyline_distance;
pub use measure::{
    signed_point_to_line, point_to_drawn, seg_distance, pick, pick_by, angle_between, on_radius,
    distance_between, orientation, orientation_xy, increments,
};

/// An unknown the source declared (`Sketch::declared`): the dimension it was declared with
/// and, where one was written, the number its solve begins at, in user units (degrees).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Declared {
    pub dim: crate::units::Dim,
    pub seed: Option<f64>,
}

/// A face family's running number (`Sketch::held`): its fixed parameter, in the units a person
/// reads (degrees for an angle), and what it is — or a number of the geometry a station reads
/// (`reads`, the entity and which of its scalars: `HELD_X`, `HELD_Y`, `HELD_Z`, `HELD_R`), held
/// at what that geometry stands at whenever the expressions are worked out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeldNumber {
    pub param: u32,
    pub dim: crate::units::Dim,
    pub reads: Option<(EntRef, u8)>,
}

/// Which scalar of the geometry a held number reads (`HeldNumber::reads`): a point's coordinates
/// on its page (or in space), a circle's or an arc's radius.
pub const HELD_X: u8 = 0;
pub const HELD_Y: u8 = 1;
pub const HELD_Z: u8 = 2;
pub const HELD_R: u8 = 3;

/// **What a driving row's mesh is held by on `Sketch::meshed`** (#510 S2, S3): a deflection's
/// scenario (its index on `Sketch::scenarios`), point and direction, or a mass's or a volume's
/// statement (its index on `Sketch::measured`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum MeshedKey {
    Deflection { scenario: usize, at: usize, along: EntRef },
    Measure(usize),
}

/// **What a held mesh was made from** (`Sketch::meshed`): the drawing's parameters where it was
/// made and how many times a reading's size it is, the mesher being the same bits on any number of
/// threads; and a digest of what came of it, so one that does not come again is known.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshedFrom {
    pub key: MeshedKey,
    pub at: Vec<f64>,
    pub coarser: f64,
    pub digest: u64,
}

#[derive(Default, Debug)]
pub struct Sketch {
    pub roles: BTreeMap<EntRef, crate::semantics::GeometryRoles>,
    pub params: Vec<Param>,
    pub points: Vec<PointE>,
    pub lines: Vec<LineE>,
    pub circles: Vec<CircleE>,
    /// The axes: directed lines in space, drawn in no view.
    pub axes: Vec<AxisE>,
    /// A fixed Param holding 0 that an axis's direction is read against (`Sketch::origin_param`).
    pub zero: Option<u32>,
    pub arcs: Vec<ArcE>,
    pub splines: Vec<SplineE>,
    pub frames: Vec<FrameE>,
    /// The hidden points in space a spatial relation reads — see `LiftE`.  Derived state,
    /// re-minted rather than saved.
    pub lifts: Vec<LiftE>,
    /// Each tangency's derivative (§6.21): the point it moves, what moves it and the geometry the
    /// use made — see `Dual`.  Document state, saved and grafted; its tangent columns are minted
    /// by the rows that read them.
    pub duals: Vec<Dual>,
    /// Each use of a set that puts a point on it (§6.21, #106), with the rows its body stated:
    /// what the set is drawn from (`set_trace`).
    pub set_uses: Vec<SetUse>,
    /// The points drawn in further planes (`point in P, G`, §6.7), each with its **twins**: a
    /// point of its own in each further plane, tied to it in space (`Sketch::tie_twin`,
    /// `hold_twins`).  A reader drawn in a plane reads the point there by its twin
    /// (`Sketch::twin_in`).
    pub twins: BTreeMap<usize, Vec<usize>>,
    /// **What rides on frames** (#383): a point drawn in nested `in` blocks, or an envelope or
    /// a swept solid riding on its observer, to the frames of its path, outermost first — its
    /// carriers are their joints (`Sketch::carriers`).  At rest it is drawn where it stands: the
    /// path enters no row but a reading at a roll.
    pub rides: BTreeMap<EntRef, Vec<u32>>,
    pub curves: Vec<CurveE>,
    /// The faces and solids the document names (§6.8, §6.9).  Built after every other kind,
    /// since a face is written over edges and a solid over faces and solids; evaluated after
    /// the drawing is solved, since nothing about either is an unknown.
    pub faces: Vec<FaceE>,
    pub solids: Vec<SolidE>,
    pub surfaces: Vec<SurfaceE>,
    pub motions: Vec<MotionE>,
    pub envelopes: Vec<EnvelopeE>,
    /// The meshings of pairs of flanks (#283): tooth contact analyses.
    pub meshings: Vec<MeshingE>,
    /// The bodies traced in space (#326): curves and surfaces a contact holds to.
    pub traced: Vec<TracedE>,
    /// The pictures the document asks for (§6.11): `view(body) in right`, `section(body, at: mid)
    /// in front`.  Not entities — nothing on the sheet is held to one, and no solve moves one —
    /// but document state like `branches`, saved and grafted with everything else.
    pub derived: Vec<DerivedE>,
    /// The claims the document makes about its solids (§9.8).  Judged at the end of a diagnosis
    /// and never solved: a solid claim compiles no row, so it cannot move geometry, weld two
    /// figures into one drag part or paint a sketch Over — the bargain §9.7 already struck for a
    /// 2D claim, one stratum further out.
    pub solid_claims: Vec<SolidClaim>,
    /// The claims that no two of several solids share material (#1894), judged with those.
    pub clear_among: Vec<ClearAmong>,
    pub solid_bearings: Vec<SolidBearing>,
    /// The curves said to lie on a solid's face, stated and claimed (#1394, `OnFace`).
    pub on_faces: Vec<OnFace>,
    /// The faces of two solids claimed to touch (#1895, `FaceTouch`).
    pub face_touches: Vec<FaceTouch>,
    /// What the document calls each plane, for the one diagnostic that has to say so — see
    /// `plane_name`.
    pub plane_names: BTreeMap<u32, String>,
    /// The curve families this document defines.  Document state like `branches`: a curve
    /// instance names one by index.
    pub curve_defs: Vec<CurveDef>,
    /// A `ring`'s copies, each the representative turned (`model/turns.rs`): document state like
    /// `branches`, saved and grafted, from which the derived parameters are worked out.
    pub turns: Vec<Turn>,
    /// A mirrored instance's images, each an entity of its body reflected (`model/turns.rs`,
    /// #578): document state like `turns`, saved and grafted, from which more derived parameters
    /// are worked out.
    pub mirrors: Vec<Mirror>,
    /// **Numbers a frame carries rigidly** (#904 A5, `program::mated`): each a fixed linear
    /// combination of a frame's place and its axes' directions, so what a part made stands in
    /// space where its frame carries it while the frame alone is solved for its mate.  Made on a
    /// copy of a document for that solve, never on a document; derived as a ring's copies are
    /// (`Sketch::derived`).
    pub rigid: Vec<Derivation>,
    pub constraints: Vec<Constraint>,
    /// Recorded root choices (Stage 5), persisted with the document.
    pub branches: BTreeMap<String, i32>,
    /// **The root choices the document states** (§9.6, #157): each `ccw`, one record of one
    /// triangle as `branches` keeps it (`decompose::branch_record`), and kept apart from it —
    /// `branches` is also the plan's cache, where a replay writes the orientation its seeds had.
    /// A document solve holds the drawing to these (`solve::orientations_hold`), steering a point
    /// across the line through the other two where one does not; a recorded choice it never
    /// reads.  Written by the elaborator; saved and grafted with `branches`.
    pub orientations: BTreeMap<String, i32>,
    /// Where a dimension's callout has been dragged to, by constraint id, in the frame that
    /// callout hangs off — see `callout::Frame`.  Document state, like `branches`: an entry
    /// only exists for a dimension somebody has moved, and dropping one puts that callout back
    /// where the layout would have placed it.
    pub placements: BTreeMap<u32, (f64, f64)>,
    /// **The unknowns the document names, each one unknown however it is read** (#75), by name, an
    /// index into `params`: a number its dimension expressions read (`expr::Free`), or a place
    /// along a curve its contacts are pinned to (`path tangent(t == s) ground`), which each of
    /// them owns (`places`).  Derived state: `expr::free_param` allocates one for the first reader
    /// of the name, a dimension or a contact, and gives it back to the next once it was retired,
    /// and `expr::evaluate` retires the ones nothing reads.
    pub free_vars: BTreeMap<String, u32>,
    /// The contacts' places tied to one of those by a number (`t == s + 120`), each derived from
    /// it (`Sketch::derived`) and gone with the contact that owns it.
    pub ties: Vec<Tie>,
    /// **The face families' running numbers** (#243 L1), by name (`#f12.s`): each a *fixed*
    /// parameter, the station the family's instance is solved at.  `expr::evaluate` reads one
    /// as a number, whatever the text does with it, so it is no free variable; a contact pinned
    /// to one (`t == s`) owns its parameter (`Sketch::add`).  The drawn station stands at the
    /// middle of the interval; `solid::family` moves it.
    pub held: BTreeMap<String, HeldNumber>,
    /// **The rate rows** (#339 D3, `rates.rs`): what a station states of its rates along its
    /// family's running number.  No row of the drawing — the drawn station is the home, its
    /// initial value — but what the family integrates the station by (`solid::rated`).  Grafted
    /// with the entities they name.
    pub rates: Vec<RateRow>,
    /// **The parameters a chain's later leg carries** (#363 S4): a station that states a rate,
    /// drawn on a link of a chain past the first, has no home there — its frame is the one the
    /// last leg's flow carried across the joint, which nothing in the drawing knows — so its rows
    /// are `Constraint::carried` and its own parameters held where they were seeded, these, until
    /// its family's part frees them (`solid::family::part_of`).  Set by the elaborator
    /// (`program::solids::carry_legs`).
    pub carried: std::collections::BTreeSet<u32>,
    /// **The splines drawn over points in space** (#363 S3), each to the curve traced in space it
    /// is (`traced::RowKind::Spline`): its name reads the traced curve, and the spline itself,
    /// kept so no index moves, is no primitive — neither drawn nor grafted.  Set by the
    /// elaborator (`program::entities::splines_in_space`).
    pub spline_traced: std::collections::BTreeMap<u32, u32>,
    /// **The arcs a chain walks from their end** (#363 S4), so a family along the chain runs each
    /// from there.  One in a plane is drawn as it is written and only run the other way
    /// (`arc_runs_back`, #528), so it keeps the drawing's own points and a face walks it like any
    /// other.  One in space is drawn from there over points of its own: its start and end swapped
    /// and its turn reversed, the same arc (`arc_turned_back`).  A name reads the points as
    /// written either way (`program::resolve::follow`).  Set by the elaborator
    /// (`program::entities::walked_back`, read by `arcs_in_space`); carried by the JSON, and one in a
    /// plane by `graft`.
    pub walked_back: std::collections::BTreeSet<u32>,
    /// **The arcs said to turn clockwise in a plane and drawn from their end** (#573): `arc(
    /// center: c, start: a, end: b, sense: cw)` that no chain enters at its start is the
    /// counter-clockwise arc from `b` to `a`, the same arc in its own plane, so it owns nothing
    /// the arc it describes does not.  Its start and end are stored swapped, and what reads an
    /// end or a fraction of its turn reads it as written: `at: start` is `a`
    /// (`Constraint::contact_point`), `t == 0` is `a` and `t` runs clockwise to `b`
    /// (`point_along_arc`, its constant), a frame along it runs from `a`.  Set by the elaborator
    /// (`program::entities::arcs_in_space`), carried by `graft` and the JSON.
    pub reversed: std::collections::BTreeSet<u32>,
    /// **The corner rounds a chain's joints mint** (#576), each with the lines it rounds and its
    /// corner (`model::Round`): what a round that does not fit is said by (`overruns`) and what a
    /// chain walking a round drawn from its end reads it entered at its end by.  Set by the
    /// elaborator (`program::rounds`); derived state, never saved.
    pub rounds: Vec<Round>,
    /// Each free curve's energy as `settle_variational` last read it: its statements, pegs and
    /// whether its length is free.  Derived state, never saved.
    pub variational: Vec<crate::variational::Energy>,
    /// What each `least` statement came to and the rows it holds the drawing by (§9.13, #74):
    /// read where the drawing stands (`least::settle`, `least::read`), and no document state.
    pub leasts: Vec<crate::least::Settled>,
    /// Physical dimensions inferred by expression evaluation, in user units (angles in degrees).
    pub free_dimensions: BTreeMap<String, crate::units::Dim>,
    /// The unknowns the source declared, by name — an input nothing binds (`param beta:
    /// Angle hint(30deg)`), a formal left unbound with a seed — and what each is: read by
    /// `expr::evaluate` when it allocates the unknown (its seed, its dimension).  Set by
    /// elaboration and never written to a document.
    pub declared: BTreeMap<String, Declared>,
    /// **The numbers with limits the drawing states** (#1898), by name: what a claim is judged
    /// over.  The drawing is solved at what each is stated as.
    pub limits: BTreeMap<String, crate::expr::Limits>,
    /// How each dimension varies with them, by its constraint and which argument it is; made with
    /// the dimensions' numbers (`expr::evaluate`).
    pub varied: BTreeMap<(u32, u32), crate::expr::Varies>,
    /// **The parameter axes the source declares** (#391 S1), by name: `param t: Angle over
    /// (0deg, 360deg)`, a number that runs over an interval rather than one the solve answers
    /// for.  Represented once, as every running number is (`Running`); nothing reads one yet.
    /// Set by elaboration and never written to a document, as `declared` is.
    pub parameters: BTreeMap<String, Running>,
    /// **The materials the document states** (#510 P3), by absolute name: `steel :=
    /// material(E: 200GPa, …)`, each a model value in SI, which a solid made of one names
    /// (`SolidE::material`).  Nothing reads one yet.  Document state: grafted with the solids
    /// and written to JSON.
    pub materials: BTreeMap<String, Material>,
    /// **The beams the document states** (#510 S0), in the order written: `arm := beam(span, A:
    /// …) of steel`, each the lines it makes members of a frame, by a section and a material.
    /// Read by an analysis of a scenario (`frame.rs`), never by the solve.  Set by elaboration
    /// and carried by the Solvent source alone, as a solid's `of` is: never written to JSON.
    pub beams: Vec<Beam>,
    /// **The load scenarios a driving row reads** (#510 S1): a scenario's supports and loads,
    /// which a frame's deflection driven under it (`CKind::Deflection`) is solved under, by index
    /// Only a scenario that drives is here: one of claims adds nothing to the drawing.  Set by
    /// elaboration and carried by the Solvent source alone, as a beam is: never written to JSON.
    pub scenarios: Vec<Scenario>,
    /// **The equations of integrals the drawing states** (§6.25, `model::Measured`), which a
    /// row driven (`CKind::Integral`) reads by index, and the claims judged after the solve.  Set by elaboration and carried by the Solvent source alone: never written to JSON.
    pub measured: Vec<Measured>,
    /// **The developable panels the document names** (#645): each set recognised as a panel a
    /// plane touches along each ruling, by its name and its rails, which the report reads
    /// (`{panel}.rulings`, `{panel}.closed`).  Set by elaboration and carried by the Solvent
    /// source alone, as a beam is: never written to JSON.
    pub panels: Vec<Panel>,
    /// **The regions a driving row over a plane reads** (#510 S2), and the prisms one over a solid
    /// reads (#510 S3, its face's mesh stacked): each meshed once, where the drawing stood when its
    /// row was compiled (`prisms::Row`), by what the row names (`MeshedKey`) — so every compile
    /// of the row through a solve reads one topology, its nodes moving with the drawing, and
    /// shares it rather than copying it.  Set by elaboration with the row, carried by the Solvent
    /// source alone.
    pub meshed: BTreeMap<MeshedKey, std::sync::Arc<crate::prisms::Row>>,
    /// **Where the drawing stood when its meshes were last made again** (#510 S2;
    /// `Sketch::remesh`): `None` while each is where elaboration made it.  A drawing read again
    /// from its source is meshed there (`Sketch::mesh_at`) to read on the meshes this one was
    /// solved on — a page's worker reading its scenarios, the same bits.
    pub meshed_at: Option<Vec<f64>>,
    /// **Where the elaboration read the drawing's solids** (#1980): every parameter as it stood
    /// while the faces a block runs over were named, which is where a solve of the drawing
    /// without those blocks left it.  A document solve that comes back within its own step
    /// tolerance of it ends there (`Sketch::stand_where_read`), so the bodies built to name the
    /// faces are the drawing's to the last bit, and one read back from an object file, which
    /// has none of them, builds the same.  `None` where no solid was read.
    pub read_at: Option<Vec<f64>>,
    /// **Where each face family's march was begun** (#1980) that the elaboration left for the
    /// drawing it ended with (`solid::SteppedFrom`): a pass's start, from which the family steps as
    /// it does from the drawing solved but for a rounding.  One read back from an object file,
    /// which has none of the marches, begins them there again, so it steps to the same bits.
    pub stepped_from: Vec<crate::solid::SteppedFrom>,
    /// **Where a declared parameter's march stands the drawing** (#398 L): the instant shown, and
    /// the drawing at home, where it was drawn, to go back to (`follow::stand`, `follow::home`).
    /// Presentation, as a wobble is: what is drawn moves and the document does not — a march
    /// starts from home, and no seed is written back from an instant (`edit::commit_seeds`).
    /// Never written to a document.
    pub standing: Option<crate::follow::Standing>,
    /// **What the outline has taken out of the drawing** (#435): entities and solids not drawn,
    /// not lit and not picked — the workspace's figures, panes, axes and objects pass them by
    /// (`Sketch::shown`, `seen`, `overview::shown_objects`).  View state, as the orbit is: it
    /// still solves and still holds its constraints, is never saved, exported or undone, and
    /// the front end sets it whole (`set_hidden`) on every drawing it is handed.
    pub hidden: std::collections::BTreeSet<EntRef>,
    /// **The kinds of thing the workspace draws** (#678): an entity of a kind turned off is
    /// passed by as a hidden one is (`Sketch::shown`), unless it is in `shown_anyway`.  View
    /// state, as `hidden` is, set whole by the front end (`set_kinds`).
    pub kinds: Kinds,
    /// What is shown whatever its kind (#678): a plane chosen to draw on, a row chosen from the
    /// outline.
    pub shown_anyway: std::collections::BTreeSet<EntRef>,
    /// **What of the face families' stations is drawn** (#243): a station is written in place and
    /// is not drawn (`stations`), as what a closed part makes is not, until the front end opens it
    /// or shows a row of it.  Empty wherever no front end says so.  View state, as `hidden` is.
    pub opened: std::collections::BTreeSet<EntRef>,
    /// **An assembly shown on its parts** (#679): what its parts draw to make their objects is
    /// hidden, and its datums are drawn the size of its objects rather than of the workspace
    /// (`overview::panes`).  View state, as `kinds` is.
    pub on_parts: bool,
    /// **The plane the workspace is sectioned by**, the side its normal points to taken away: its
    /// objects are drawn and picked as `EvaluatedSolid::section` leaves them — a face the cut took
    /// away is not met, and the face it leaves is the object's.  View state, as `hidden` is:
    /// never saved, exported, solved or undone, set by the front end on every drawing it is
    /// handed.
    pub cut: Option<crate::plane::Basis>,
    /// **The sweeps a union's cut is written as** (#684 C, `solid::distributed`): each sweep of a
    /// member of a union tool, minted on the copy of the drawing a body cutting the union's sweep is
    /// built from, to the union's sweep, whose roll it rolls over (`solid::roll::interval`) and whose
    /// cutter names its faces (`brep::sweep::sheet::SweptCut::read`).  Empty in every document.
    pub distributed: BTreeMap<u32, u32>,
    /// What the sketch remembers and could work out again — polylines, evaluated and exact
    /// solids, regions' readings, bodies' faces — and what a clone keeps of it (`Caches`).
    pub caches: Caches,
    /// Solids' surfaces a host built or meshed elsewhere (`supply_field`, `supply_object`), or the
    /// build's refusal (`refuse_object`), each against the `solid::reads` it was supplied under,
    /// so a moved drawing reads none as its own; and the solids such a host builds
    /// (`solid::Supplies`).
    pub field_surfaces: std::cell::RefCell<crate::solid::Supplies>,
    /// Where a swept solid with no supplied surface is meshed (`solid::FieldMeshing`): here, or —
    /// set by a host that meshes swept solids itself, a page with a worker — elsewhere, the solid
    /// refused until its surface is supplied rather than meshed on the thread that draws; or every
    /// object built elsewhere, exactly (`FieldMeshing::Supplied`, #671).
    pub field_meshing: std::cell::Cell<crate::solid::FieldMeshing>,
    /// The document's presentation: its style sheet, what each class looks like, which `style`
    /// puts here and reads back (`Sketch::sheet`, `set_sheet`, `style_of`).  Carried, never read:
    /// it is document state, grafted with everything else, and the core resolving it is what
    /// keeps two front ends from disagreeing about how one drawing is drawn — but the model holds
    /// it as an `Annex`, so the solver does not name the type (#409, step 5).
    pub presentation: Annex,
    /// What the document's numbers are in (`units.rs`).  Storing it costs the solve nothing —
    /// every kernel is homogeneous in length, so scaling a whole sketch moves no residual, no
    /// tolerance and no rank — but it is what makes `80mm` mean something and what lets a paste
    /// out of a document in inches arrive in a document in millimetres as the same drawing.
    pub units: crate::units::Units,
    /// Bumped whenever the sheet or a class changes, so a binding may cache the resolved styles
    /// against it.  Geometry moves every frame and presentation almost never does; the counter
    /// is what lets the second be read at the second's rate.
    pub style_epoch: u32,
    /// Bumped whenever a solid's shape is changed in place — an extrusion being sized
    /// (`set_prism`) — which neither re-elaborates nor moves a parameter, so a binding caching a
    /// mesh keys on it too.
    pub shape_epoch: u32,
    pub(crate) next_cid: u32,
}

/// A copy of a drawing keeps what its original remembers (`Caches`' `Clone`, which says what): a
/// copy made to read the drawing changed (`solid::faces::without`) is handed its caches instead
/// (`clone_with`), so none is copied only to be replaced (#994).
impl Clone for Sketch {
    fn clone(&self) -> Sketch {
        self.clone_with(self.caches.clone())
    }
}

impl Sketch {
    /// This drawing copied, remembering into `caches`: every other field as `clone` copies it.
    pub(crate) fn clone_with(&self, caches: Caches) -> Sketch {
        Sketch {
            roles: self.roles.clone(),
            params: self.params.clone(),
            points: self.points.clone(),
            lines: self.lines.clone(),
            circles: self.circles.clone(),
            axes: self.axes.clone(),
            zero: self.zero.clone(),
            arcs: self.arcs.clone(),
            splines: self.splines.clone(),
            frames: self.frames.clone(),
            lifts: self.lifts.clone(),
            duals: self.duals.clone(),
            set_uses: self.set_uses.clone(),
            twins: self.twins.clone(),
            rides: self.rides.clone(),
            curves: self.curves.clone(),
            faces: self.faces.clone(),
            solids: self.solids.clone(),
            surfaces: self.surfaces.clone(),
            motions: self.motions.clone(),
            envelopes: self.envelopes.clone(),
            meshings: self.meshings.clone(),
            traced: self.traced.clone(),
            derived: self.derived.clone(),
            solid_claims: self.solid_claims.clone(),
            clear_among: self.clear_among.clone(),
            solid_bearings: self.solid_bearings.clone(),
            on_faces: self.on_faces.clone(),
            face_touches: self.face_touches.clone(),
            plane_names: self.plane_names.clone(),
            curve_defs: self.curve_defs.clone(),
            turns: self.turns.clone(),
            mirrors: self.mirrors.clone(),
            rigid: self.rigid.clone(),
            constraints: self.constraints.clone(),
            branches: self.branches.clone(),
            orientations: self.orientations.clone(),
            placements: self.placements.clone(),
            free_vars: self.free_vars.clone(),
            ties: self.ties.clone(),
            held: self.held.clone(),
            rates: self.rates.clone(),
            carried: self.carried.clone(),
            spline_traced: self.spline_traced.clone(),
            walked_back: self.walked_back.clone(),
            reversed: self.reversed.clone(),
            rounds: self.rounds.clone(),
            variational: self.variational.clone(),
            leasts: self.leasts.clone(),
            free_dimensions: self.free_dimensions.clone(),
            declared: self.declared.clone(),
            limits: self.limits.clone(),
            varied: self.varied.clone(),
            parameters: self.parameters.clone(),
            materials: self.materials.clone(),
            beams: self.beams.clone(),
            scenarios: self.scenarios.clone(),
            measured: self.measured.clone(),
            panels: self.panels.clone(),
            meshed: self.meshed.clone(),
            meshed_at: self.meshed_at.clone(),
            read_at: self.read_at.clone(),
            stepped_from: self.stepped_from.clone(),
            standing: self.standing.clone(),
            hidden: self.hidden.clone(),
            kinds: self.kinds.clone(),
            shown_anyway: self.shown_anyway.clone(),
            opened: self.opened.clone(),
            on_parts: self.on_parts.clone(),
            cut: self.cut.clone(),
            distributed: self.distributed.clone(),
            caches,
            next_cid: self.next_cid,
            field_surfaces: self.field_surfaces.clone(),
            field_meshing: self.field_meshing.clone(),
            presentation: self.presentation.clone(),
            units: self.units.clone(),
            style_epoch: self.style_epoch.clone(),
            shape_epoch: self.shape_epoch.clone(),
        }
    }
}

/// What a layer above the model keeps on a sketch and the model only carries: cloned with it,
/// grafted with it, never read by it.  The style sheet is the one there is (`style::Sheet`), and
/// the module that owns its type is the one that puts it here and reads it back — so the model
/// holds a document's presentation without importing it (#409, step 5).
///
/// Shared on clone and replaced whole on write, so a copy of the sketch costs a count, and a
/// writer changing what it holds builds a new value (`Sketch::set_sheet`).
#[derive(Clone, Default)]
pub struct Annex(Option<std::rc::Rc<dyn std::any::Any>>);

impl Annex {
    /// What it holds, if it holds a `T`.
    pub fn get<T: 'static>(&self) -> Option<&T> {
        self.0.as_deref()?.downcast_ref()
    }

    pub fn set<T: 'static>(&mut self, value: T) {
        self.0 = Some(std::rc::Rc::new(value));
    }
}

impl std::fmt::Debug for Annex {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(if self.0.is_some() { "Annex(..)" } else { "Annex(empty)" })
    }
}

impl Sketch {
    pub fn new() -> Sketch {
        Sketch::default()
    }

    // -- presentation: roles and classes, as tags (`style.rs` resolves them) ----

    /// Semantic intent of this entity, independent of its drawing style.
    pub fn roles_of(&self, e: EntRef) -> crate::semantics::GeometryRoles {
        self.roles.get(&e).copied().unwrap_or_default()
    }

    /// Fixed semantic selectors followed by authored presentation classes.
    pub fn class_of(&self, e: EntRef) -> Classes {
        let authored = match e.kind {
            EntKind::Point => Classes::default(),
            EntKind::Line => self.lines[e.i()].class.clone(),
            EntKind::Circle => self.circles[e.i()].class.clone(),
            EntKind::Axis => self.axes[e.i()].class.clone(),
            EntKind::Arc => self.arcs[e.i()].class.clone(),
            EntKind::Spline => self.splines[e.i()].class.clone(),
            EntKind::Frame => self.frames[e.i()].class.clone(),
            EntKind::Curve => self.curves[e.i()].class.clone(),
            EntKind::Face => self.faces[e.i()].class.clone(),
            EntKind::Solid => self.solids[e.i()].class.clone(),
            EntKind::Surface => self.surfaces[e.i()].class.clone(),
            EntKind::Motion => self.motions[e.i()].class.clone(),
            EntKind::Envelope => self.envelopes[e.i()].class.clone(),
            EntKind::Meshing => self.meshings[e.i()].class.clone(),
            EntKind::Traced => self.traced[e.i()].class.clone(),
        };
        Classes(self.roles_of(e).selectors().map(str::to_string).chain(authored.0).collect())
    }

    /// Give an entity a class, or take one away.  The one write path, so the epoch a binding
    /// caches against cannot be missed.
    pub fn set_class(&mut self, e: EntRef, name: &str, on: bool) {
        let slot = match e.kind {
            EntKind::Point => return,
            EntKind::Line => self.lines.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Circle => self.circles.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Axis => self.axes.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Arc => self.arcs.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Spline => self.splines.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Frame => self.frames.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Curve => self.curves.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Face => self.faces.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Solid => self.solids.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Surface => self.surfaces.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Motion => self.motions.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Envelope => self.envelopes.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Meshing => self.meshings.get_mut(e.i()).map(|x| &mut x.class),
            EntKind::Traced => self.traced.get_mut(e.i()).map(|x| &mut x.class),
        };
        if let Some(c) = slot {
            c.set(name, on);
            self.style_epoch = self.style_epoch.wrapping_add(1);
        }
    }

    /// What the document calls a plane.  A plane carries no name of its own — the source map
    /// holds those — so this is the label a *diagnostic* uses, and it is the one thing here that
    /// would rather have had one.
    pub fn plane_name(&self, i: usize) -> String {
        self.plane_names.get(&(i as u32)).cloned().unwrap_or_else(|| format!("v{i}"))
    }
}

// Object file schema.  `meshed` is written as what each was made from (`Sketch::meshed_from`),
// beside the drawing, and meshed again where it is read (`Sketch::mesh_from`).
crate::record!(Declared { dim, seed });
crate::record!(HeldNumber { param, dim, reads });
crate::record!(MeshedFrom { key, at, coarser, digest });
crate::choice!(MeshedKey { Deflection { scenario, at, along }, Measure(a0) });
crate::record!(Sketch { roles, params, points, lines, circles, axes, zero, arcs, splines, frames, lifts,
    duals, set_uses, twins, rides, curves, faces, solids, surfaces, motions, envelopes, meshings, traced, derived,
    solid_claims, clear_among, solid_bearings, on_faces, face_touches, plane_names, curve_defs, turns, mirrors, rigid,
    constraints, branches, orientations, placements, free_vars, ties, held, rates, carried, spline_traced, walked_back,
    reversed, rounds, variational, free_dimensions, declared, limits, varied, parameters, materials, beams,
    scenarios, measured, panels,
    hidden, kinds, shown_anyway, opened, on_parts, cut, distributed, units, style_epoch, shape_epoch, next_cid,
    meshed_at, read_at, stepped_from;
    caches, leasts, presentation, meshed, field_surfaces, field_meshing, standing });
