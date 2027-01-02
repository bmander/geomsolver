//! Instance expansion: a program with components and repetition becomes a flat list of statements.
//!
//! This is spec §14.1's first phase, and it is where the language's structure *goes*.  Everything
//! after it — building the geometry, adding the constraints, evaluating the expressions — works on
//! a list with no components and no blocks in it, exactly as it did before either existed.
//!
//! **Connection is aliasing, and aliasing is free.**  Passing an entity to an instance does not
//! add a constraint; it makes two names denote one entity, which costs no residual and cannot
//! be violated (spec P1).  That is not an optimisation — it is why a
//! component boundary is free, and it needs nothing from the model at all: a name resolves to an
//! entity, and several names may resolve to the same one.
//!
//! Names go out of the top absolute — `t#3.lead` — and are never printed.  A program is printed
//! by lifting the *sketch* it elaborated to (`program::to_program`), which mints `p0`, `l1` and
//! the rest, so an internal name has no spelling to keep valid.

use crate::expr::{self, Aff};
use crate::ir::PathStep;
use crate::program::{Code, Diag};
use crate::syntax::{
    build_rank, under_root, Block, BlockKind, Component, CurveTarget, Decl, Kid, Name, OpenJoint,
    OpenNamed, OpenSide, Program, Ref, Seg, Span, Stmt, StmtKind, Ty,
};
use crate::units::Units;
use std::collections::{BTreeMap, BTreeSet};

// Expansion state stays here; each private module owns one phase of the walk.
mod values;
mod above;
mod queries;
pub mod every;
pub use every::FacesClaimed;
mod emitted;
mod expand;
mod bindings;
mod resolve;
mod words;
mod apply;
mod sets;
pub mod surfaces;
mod set_kinds;
mod set_names;
mod set_rings;
pub mod developable;
mod faces;
mod interfaces;
mod gives;
mod keys;
mod steps;
mod through;
mod sheets;
mod reflected;
pub(crate) mod opposites;
mod image;
mod carried;
mod valued;
mod held_axes;
mod handed;
mod same;
mod table;
mod framed;
mod threads;
mod on_chain;
mod bound;
mod asked;
mod members;
mod lists;
mod tools;
mod bounded;
mod given;
pub(crate) mod said;

pub(crate) use keys::copy;
pub(crate) use queries::FACES;
pub(crate) use faces::REACH;
pub(crate) use faces::not_beside;
pub use faces::{CurvePlace, CurveTouch, FaceAxis, FacePlane, LinkWanted, RoundLean, RoundSide,
                StationBeside, StationStart, Toward as AxisToward};
pub use bound::Bound;
pub use reflected::Reflected;
pub use opposites::Opposite;
pub(crate) use crate::vocab::OPPOSITE;

pub(crate) use words::{among, faults as word_faults, file_number_names, texts_mut as written_texts};
pub(crate) use interfaces::check as interface_faults;
pub(crate) use gives::why_not_given;
pub(crate) use keys::{swept_edge, control_of, is_of_a_set, frame_datum, frame_datums, frame_instance, image, image_datum, instance_frame,
                      held_said, is_probe};
use crate::lowering::Lowered;

pub(crate) use values::{bearing_read, is_reference, substitute_with, value_aff, value_minted,
                        value_read};
use values::{free, typed, value_of, reads_geometry};
use resolve::Lookup;
pub(crate) use resolve::names_no_face;
use table::{Table, Vals};
use crate::syntax::ref_text;

/// No set walked as a set for want of an element: `SetState::unlowered` where nothing was.
static NONE: BTreeSet<String> = BTreeSet::new();

/// How deep components and blocks may nest.  A document is untrusted input and
/// `wasm32-unknown-unknown` aborts rather than unwinding, so recursion is bounded here.
pub const MAX_DEPTH: usize = 32;

/// How many sets deep one may be defined over another, `b := { q | q in a }` over `a`, and `q in a
/// or q in c` two (#1951).  A chain of sets is expanded in a loop, a round for each, so this bounds
/// the work and no stack: each round passes over what those before it made.
pub const MAX_SETS: usize = 2048;

/// How many statements an expansion may produce.  `repeat 1000000` is a program somebody can
/// write; running out of memory is not the answer it should get.
pub const MAX_FLAT: usize = 200_000;

/// What the E103 of an expansion past `MAX_FLAT` from blocks over a solid's faces says to do
/// (#994): `Walk::body`'s, said where the limit is reached, and `Walk::projection`'s, said
/// before it is.
const FEWER_FACES: &str = "run it over fewer faces at once: a feature's (`round(r: …) \
    part.pocket`), or two faces' (`A round(r: …) B`)";

/// What a `next` or a `prev` means where a statement stands.
#[derive(Clone)]
struct Cyc {
    prefix: String,
    k: usize,
    n: usize,
}

/// The `ring` a statement stands in (§12.3): the prefix every copy's name starts with, how many
/// copies, and whether the statement is of a turned copy (k ≥ 1) rather than the representative.
#[derive(Clone)]
struct Ring {
    prefix: String,
    turned: bool,
}

/// A ring the walk expanded: what its copies' names start with, its centre (an absolute
/// reference once resolved), how many copies, and the block, for a message about it.
#[derive(Clone, Debug)]
pub struct RingInfo {
    pub prefix: String,
    pub about: Ref,
    /// The centre as the source writes it, where a frame's value carries what it is of (#1866).
    pub carried: Option<String>,
    pub n: u32,
    pub span: Span,
}

/// What the names in one statement are resolved against: the prefixes it is nested in, innermost
/// first.  An instance's entity arguments are not here: a formal is an *alias* under the
/// instance's own prefix (`bind`), found by `lookup` through the prefixes like any other name.
#[derive(Clone, Default)]
struct Scope {
    /// Lexical component, independent of temporary prefixes used for indexed lookup.
    owner: String,
    /// What it may not name of what stands outside it: private names, and what an instance of a
    /// component does not give.
    access: std::rc::Rc<gives::Access>,
    /// Whether what is read here is a name the walk found and wrote itself (`Scope::absolute`):
    /// whoever wrote what it was found by was judged there, and `private` is asked no more.
    found: bool,
    /// Whether the statement is of the document's `preview`, which reads the file's own components
    /// whole (`Walk::whole`): said of it and of its blocks, and of no body it reaches.
    whole: bool,
    /// The groups an interface types (`Walk::typed`), by absolute key, to the interface's name:
    /// a field read past one names nothing it declares (`lookup`).  Given with `access`.
    typed: std::rc::Rc<BTreeMap<String, String>>,
    prefixes: Vec<String>,
    closed: bool,
    /// The names a closed component may not capture — see `Outside`.
    forbidden: Outside,
    /// The group and set names in force, shared as `vals` is.
    groups: std::rc::Rc<BTreeSet<String>>,
    /// The numbers in force where the statement was written — the enclosing counts, params and
    /// block binders.  An index (`p[i + 1]`) is an expression over exactly these, and references
    /// are resolved in a later pass where the walk's own environment is gone, so it travels here.
    /// Shared and not copied: every statement of a body carries the body's table, and the root's
    /// holds every instance's numbers (`P0.w`), so a copy per statement is quadratic (#403) —
    /// and a block's copy, a `when` or an application adds a frame over it, never a copy of it
    /// (#405, `Vals`).
    vals: std::rc::Rc<Vals>,
    /// The **sides** in force: a `Side` formal to the word it was given (`s` → `right`).  A side
    /// is a word and not a number (§9.2), so it travels in a table of its own rather than as a
    /// ±1 in `vals` — which is exactly the idiom issue #48's item 4 takes out of the helpers, and
    /// putting it back one level down would leave `s * 90deg` writable inside a body.
    sides: std::rc::Rc<BTreeMap<String, String>>,
    /// The file the body being walked was written in — the document (`None`) or a module — which
    /// is what a call's component name is resolved from (`Program::resolve_component`).
    module: Option<usize>,
    /// The blocks the statement stands in — see `InBlock`.
    block: InBlock,
    /// What the enclosing instances put on every declaration emitted under them — see `Stamps`.
    stamps: Stamps,
    /// How a predicate's body is being walked, where the statement is in one — see `PredWalk`.
    pred: PredWalk,
    /// Which reading at an instant the statement is one way of writing out (#391 S2), and which
    /// way: the index into `Walk::readings` and what its source must be for this to be the one
    /// kept (`carried`, `Walk::settle_readings`).
    reading: Option<(usize, carried::Read)>,
    /// **Where a definition's body stands** (#524): the `in`s around its instance's call and
    /// around every call enclosing it, outermost first — what `std.front` in the body names the
    /// datums of (`Lookup::datum`).  Empty at the root, the world.  `None` outside a definition's
    /// body: the document's own scope, a relation word's, a traced body's.
    stands: Option<std::rc::Rc<Vec<InPlane>>>,
}

/// The numbers in force outside a closed component's body (`Scope::forbidden`): the scope the
/// instance was written in and the document's, which a body that reads one by name has captured
/// rather than been handed (E103).  The tables themselves, shared, and asked at lookup: a set of
/// their names built per instance is a copy of the root's table per instance (#403).
#[derive(Clone, Default)]
struct Outside {
    around: std::rc::Rc<Vals>,
    file: std::rc::Rc<Vals>,
    /// The numbers of the file the body is written in that are or read an unknown, and so are
    /// no constants of it (#461 PC2): out of reach, said so (`Walk::file_numbers`).
    unknowns: std::rc::Rc<BTreeSet<String>>,
}

impl Outside {
    fn contains(&self, name: &str) -> bool {
        self.around.contains_key(name) || self.file.contains_key(name) || self.unknown(name)
    }

    /// Whether `name` is a number of the body's file, or of the document's, that is or reads an
    /// unknown.
    fn unknown(&self, name: &str) -> bool {
        self.unknowns.contains(name)
            || self.file.get(name).or_else(|| self.around.get(name)).is_some_and(|v| v.free.is_some())
    }
}

/// The blocks a statement stands in (`Scope::block`).
#[derive(Clone, Default)]
struct InBlock {
    cyc: Option<Cyc>,
    /// The `ring` the statement stands in, through however many instances and blocks.
    ring: Option<Ring>,
    /// Whether a `cycle` or a `repeat` stands anywhere above: the prefix in force then carries a
    /// block's id (`#3.0.`) rather than an instance's name, and a declaration under it is one
    /// *copy* — shown and selected by, never written into a statement.  This walk is the only
    /// place that is known (`syntax::Named`, issue #39).
    copies: bool,
}

/// What the enclosing instances put on every declaration emitted under them (`Scope::stamps`).
#[derive(Clone, Default)]
struct Stamps {
    roles: crate::semantics::GeometryRoles,
    /// The view an enclosing instance is drawn `in` (§6.7): every point-bearing declaration
    /// emitted under it joins the plane.  The ref as *written* at the instance, with the
    /// prefixes of the scope it was written in — `rewrite` resolves it there and not in the
    /// component's own chain, where a body declaration called `top` would take it (#45.4).
    plane: Option<InPlane>,
    /// The frames further out that an enclosing instance rides on (#383), outermost first, each
    /// as written where it was: what its statements ride on beyond `plane`.
    rides: Vec<InPlane>,
    /// The classes every enclosing instance was given (`t2 := Throw(…) class phantom`), which
    /// every declaration emitted under them carries beneath its own (§13.2).
    class: crate::style::Classes,
    /// Members of an unnamed call have internal keys but no path another statement can write.
    anonymous: bool,
}

/// How a predicate's body is being walked (§6.21), where a statement stands in one
/// (`Scope::pred`).
#[derive(Clone, Default)]
struct PredWalk {
    /// As itself; for what it makes and nothing it states (the geometry a tangency at a point
    /// reads its derivatives over); or a second time for a tangency, each relation emitted as
    /// its derivative and nothing made again.
    pass: apply::Pass,
    /// The statement a relation made by a predicate's use was written as in the body, kept when
    /// the application stamps the use's own over it (`apply`): what a set used there is applied
    /// under (`begin_nth`), so two uses in one body stand apart by what the source wrote.
    written: Option<crate::syntax::StmtId>,
    /// Under a set measured from (#183 F2): the point its body is applied to is a probe whose
    /// conditions are terms, so each equality a relation states is held as a bound at its number
    /// (`Written::held`, `apply`) — the one rule a region's term is read by (#192).  Carried into
    /// every use applied under it.
    held: bool,
}

impl Scope {
    /// The derivative a body walked for a tangency states its relations as (§6.21).
    fn twin(&self) -> Option<&crate::syntax::Along> {
        match &self.pred.pass {
            apply::Pass::Along(a) => Some(a),
            apply::Pass::Itself | apply::Pass::Made => None,
        }
    }

    /// Whether what is read here is read as an edge a face is swept from (`faces::reading`): the
    /// rows of a face's set, which no file wrote, name the document's by absolute name and stand
    /// beside none of it — so a word in one is a word whatever the document declares (#1580).
    fn edges(&self) -> bool {
        !self.owner.is_empty() && self.prefixes.iter().any(|p| p.is_empty())
    }

    /// The scope of a reference the walk makes to a name it has found, by its absolute name: one
    /// no source wrote, so no reader answers for it (`Scope::found`).
    fn absolute() -> Scope {
        Scope { prefixes: vec![String::new()], found: true, ..Scope::default() }
    }

    /// The private member `name` is or lies in, the innermost, that a statement here may not
    /// name (§13.3): one of a component it does not stand in, but for those it was `handed`
    /// something in or under.
    fn shut<'n>(&self, name: &'n str, handed: &[String]) -> Option<&'n str> {
        std::iter::successors(Some(name), |n| n.rsplit_once('.').map(|(up, _)| up)).find(|member| {
            self.access.private.get(*member).is_some_and(|owner| {
                self.owner != *owner
                    && !self.owner.strip_prefix(*member).is_some_and(|s| s.starts_with('.'))
                    && !handed.iter().any(|to| resolve::under_member(to, member))
            })
        })
    }

    /// `inner` read where `ip` was written: its owner, prefixes, file and place (#45.4, #524).
    fn written_at(ip: &InPlane, inner: &Scope) -> Scope {
        Scope { owner: ip.owner.clone(), prefixes: ip.prefixes.clone(), closed: ip.closed,
                module: ip.module, stands: ip.stands.clone(), ..inner.clone() }
    }

    /// The innermost prefix — what a name declared here is put under.
    fn prefix(&self) -> &str {
        self.prefixes.first().map(String::as_str).unwrap_or("")
    }

    /// Whether this is the body of an instance declared in `ring` (#566), not the ring's own
    /// body or a ring inside a body.
    fn in_instance_of(&self, ring: &Ring) -> bool {
        self.closed && self.instance_prefix().starts_with(&ring.prefix)
    }

    /// The innermost *instance's* prefix — what a dotted name read inside a body is made
    /// absolute under (`t.w` in `u` is `u.t.w`).  A block copy's prefix (`#3.0.`) is skipped: a
    /// `cycle` is a repetition of statements written in the body around it.
    fn instance_prefix(&self) -> &str {
        self.prefixes.iter().map(String::as_str).find(|p| !is_copy_prefix(p)).unwrap_or("")
    }
}

/// Every number `{from}.…` in `vals`, copied into `sub` as `{to}.…`: what a group or a set
/// argument carries into the body it is handed to.
fn copy_members(vals: &Vals, from: &str, to: &str, sub: &mut BTreeMap<String, Aff>) {
    let start = format!("{from}.");
    for (k, v) in vals.under(&start) {
        sub.insert(format!("{to}.{}", &k[start.len()..]), v);
    }
}

/// The names a body makes — what each of its statements binds, and each relation's label — and
/// whether each is a number, a group or an instance, or is what is drawn by it.
fn names_made(body: &[Stmt]) -> impl Iterator<Item = (&str, bool)> {
    body.iter().filter_map(|st| match &st.kind {
        StmtKind::Relation(r) => r.name.as_ref().map(|n| (n, false)),
        kind => {
            let read =
                matches!(kind, StmtKind::Param(_) | StmtKind::Group(_) | StmtKind::Instance(_));
            kind.bound_name().map(|n| (n, read))
        }
    }).map(|(n, read)| (n.text.as_str(), read)).filter(|(n, _)| !n.starts_with('#'))
}

/// The names `body` makes (`names_made`), each a name of the scope whose numbers are `vals`
/// (#1865).
fn bind_names(body: &[Stmt], vals: &mut Vals) {
    for (name, read) in names_made(body) {
        if read { vals.bind(name) } else { vals.draw(name) }
    }
}

/// Whether a prefix ends in a block copy's segments, `…#<statement>.<copy>.`, or in those of a
/// word's application, `…#<statement>.u<n>.`: neither is an instance's.
fn is_copy_prefix(p: &str) -> bool {
    let mut segs = p.trim_end_matches('.').rsplit('.');
    let copy = segs.next().unwrap_or("");
    let block = segs.next().unwrap_or("");
    let copy = crate::vocab::application_of(copy).unwrap_or(copy);
    !copy.is_empty()
        && copy.bytes().all(|b| b.is_ascii_digit())
        && block.starts_with('#')
        && block[1..].bytes().all(|b| b.is_ascii_digit())
}

/// An instance's `in PLANE`, and where it was written — see `Stamps::plane`.
#[derive(Clone)]
struct InPlane {
    owner: String,
    plane: Ref,
    prefixes: Vec<String>,
    closed: bool,
    /// The file and the place it was written in (`Scope::{module, stands}`): what a standard
    /// datum it names is read by (#524).
    module: Option<usize>,
    stands: Option<std::rc::Rc<Vec<InPlane>>>,
}

impl InPlane {
    /// `plane`, written in `sc`.
    fn at(plane: &Ref, sc: &Scope) -> InPlane {
        InPlane { owner: sc.owner.clone(), plane: plane.clone(), prefixes: sc.prefixes.clone(),
                  closed: sc.closed, module: sc.module, stands: sc.stands.clone() }
    }
}

/// **The standard datums** (#524, #542), as a definition's body reads them: the files that say
/// `use std` — the document (`None`) or a module — empty where the drawing has none, and every
/// frame declared, by absolute name, whose own datums an instance standing in it reads.  `read`
/// is every frame a body has read a datum of that is made (`std.front`, not `std.x`, which is the
/// frame's `u`): its `FrameDatums`, whose declarations `own` are, walked once each after the
/// document (`Walk::finish`) under `keys::frame_datums`.
#[derive(Clone, Default)]
struct Datums {
    files: BTreeSet<Option<usize>>,
    frames: BTreeMap<String, Frame>,
    /// Shared by every clone (`drawn_incidences` resolves through one), so no read is lost.
    read: std::rc::Rc<std::cell::RefCell<BTreeSet<String>>>,
    own: BTreeMap<String, crate::model::EntKind>,
    /// **An instance read as a frame** (#548): every instance, by absolute name, whose `b.std.D`
    /// the scope declaring it or one around it writes (`framed::read_outside`) — each standing in
    /// a frame of its own, `keys::instance_frame` — and of those, the ones refused it because
    /// their body reads no datum, to the name of their definition.
    outside: BTreeSet<String>,
    /// **Every member of an instance a body reads past it** ([0.217]), `b.od` of `b.od.at`, by
    /// absolute name: an instance handing out a datum of its own in that member — a port — is
    /// read as a frame (`framed::ports`).
    ported: BTreeSet<String>,
    refused: BTreeMap<String, String>,
    /// **The mirrored instances** (#578), by prefix (`left.`): what a reference from outside
    /// reads under one is its image (`keys::image`), and its `b.std.D` its image's datums
    /// (`keys::image_datum`).
    mirrored: BTreeSet<String>,
    /// **The given bodies** (#993 stage 2): the given modules, and what has been read of them.
    given: given::Given,
}

/// A frame declared (#524, #542): a reading at an instant (`Walk::walk_reading_at`) is one where
/// its source, read where it was written, is — `None` for one declared bare — and its datums are
/// walked where it was, so what a part declares it in makes them.
#[derive(Clone)]
struct Frame {
    reads: Option<(Ref, Scope)>,
    path: Vec<PathStep>,
}

pub struct Expansion {
    pub private_names: BTreeMap<String, String>,
    pub flat: Vec<crate::ir::Statement>,
    pub diagnostics: Vec<Diag>,
    /// Every instance the walk bound, drawn or not — what a curve is a curve *of* (§6.5): the
    /// elaborator finds the instance a curve's point belongs to here, with the entities it was
    /// given resolved to absolute names and the numbers it was given worked out.
    pub instances: Vec<InstanceInfo>,
    /// Every formal bound to an actual, resolved: absolute name to absolute name.  What a
    /// curve's point is when the name it was asked by is an alias.
    pub aliases: BTreeMap<String, String>,
    /// The statements that hold something `coincident` with what a `path` formal was given, by
    /// statement and instance: a joint's axis so held on a line rides along it, where it turns and
    /// slides by nothing about it (`program::motions`, #880).
    pub on_paths: BTreeSet<(crate::syntax::StmtId, Vec<PathStep>)>,
    /// Every unknown the document declared, by absolute name: an input nothing binds (`param
    /// beta: Angle`) and a formal a call left unbound with a seed (`Wing(f, beta: hint(15deg))`)
    /// — what each is and where its solve begins (`model::Declared`).
    pub unknowns: BTreeMap<String, crate::model::Declared>,
    /// Every parameter axis the document declared (`param t: Angle over (a, b)`, #391 S1), by
    /// name: a number that runs over its interval, read by nothing yet.
    pub parameters: BTreeMap<String, crate::model::Running>,
    /// Every material the document states (`steel := material(E: 200GPa, …)`, #510 P3), by
    /// absolute name.
    pub materials: BTreeMap<String, crate::model::Material>,
    /// Every number the document names and the walk worked out (#596), by absolute name — see
    /// `Valued`.
    pub values: BTreeMap<String, Valued>,
    /// Every number with limits the drawing states (#1898), by name (`Sketch::limits`).
    pub limits: BTreeMap<String, crate::expr::Limits>,
    /// Every claim over values, judged, in the order walked (#596) — see `ValueClaimed`.
    pub value_claims: Vec<ValueClaimed>,
    /// Every claim over measurements of the solved drawing, to be judged after the solve (#940)
    /// — see `MeasuredClaim`.
    pub measured_claims: Vec<MeasuredClaim>,
    /// Every claim over a set of faces, in the order walked (#993).
    pub face_claims: Vec<FacesClaimed>,
    /// Every block whose count measures the solved drawing (#1056) — see `Counted`.
    pub counted: Vec<Counted>,
    /// Every `ring` expanded, its centre resolved — what the elaborator turns copies about.
    pub rings: Vec<RingInfo>,
    /// Every set drawn as an element, for the elaborator to judge (`lowering`, #105).
    pub lowered: Vec<Lowered>,
    /// Every band of a recognised sheet at a region solid's probe (#645): its term is the band,
    /// built exactly (`model::RegionShape::Sheet`).
    pub sheets: Vec<developable::SheetInfo>,
    /// Each closed shell's inside at a region solid's probe (#953), the shell's members recorded
    /// and its body never applied: what `program::developed` makes the probe's term.
    pub shells: Vec<developable::EnclosedInfo>,
    /// See `SourceMap::sets`.
    pub sets: BTreeMap<String, crate::syntax::StmtId>,
    /// See `SourceMap::made_of`.
    pub made_of: BTreeSet<String>,
    /// Every recognised development (#645): its laid rails made by the elaborator
    /// (`model::Developed`).
    pub developed: Vec<developable::DevelopedInfo>,
    /// Every set recognised as a developable panel (#645), by its absolute name and its rails:
    /// what the report reads it by.
    pub panels: Vec<(String, [developable::RailInfo; 2])>,
    /// Every point drawn in further planes and each of its twins, by absolute key (§6.7).
    pub twins: Vec<(String, String)>,
    /// Every plane a valued frame's block draws in, read as drawn in the frame (#398 B): the
    /// hidden twin's absolute key, and what the source calls it, `std.top in carrier` — the name
    /// a diagnostic gives it (#823).
    pub carried_planes: BTreeMap<String, String>,
    /// The curves read of a sheet between an arc and a line or an arc ([0.379]), by absolute name,
    /// each with its two edges': its weights are the arc's (`SplineE::beside`).
    pub beside: Vec<(String, [String; 2])>,
    /// Every image point `b := a mirrored(D)` made ([0.238]) — see `Reflected`.
    pub reflected: Vec<Reflected>,
    /// Every axis and line the drawing reads turned round (#1897), `-std.x`, by the key it is read
    /// by (`keys::opposite`) — see `Opposite`.
    pub opposites: BTreeMap<String, Opposite>,
    /// What every reference reading a member `normal` reads it of, absolute (`P.normal` gives
    /// `P`): the planes among them mint their normal as they are built
    /// (`Sketch::plane_normal`), and the rest are said to have none where they are read.
    pub normals: BTreeSet<String>,
    /// What every reference reading a member `u`, `v`, `origin` or `normal` reads it of,
    /// absolute (#383): a frame declared bare among them mints its axes as it is built, and
    /// one not among them owns nothing.
    pub charts: BTreeSet<String>,
    /// What every reference reading a joint's member `axis`, `ratio` or `advance` reads it of, and
    /// every frame a `fix` holds a ratio or an advance of, absolute (#383): a frame among them
    /// mints its joint as it is built.
    pub joints: BTreeSet<String>,
    /// Where a declaration reads through a name already said to name nothing — a formal its
    /// call gave nothing that is (#253): the elaborator, finding nothing there, says no more.
    pub quiet: BTreeSet<Span>,
    /// **Each read of a given body refused under a drawn plane, which is no frame** (E106,
    /// #993), by where it is read: the body's path — so where the same read is a body statement's
    /// body, refused as extending it (E080), the elaborator says that one alone (`body_rule`).
    pub misplaced: BTreeMap<Span, String>,
    /// Every region solid's probe, by absolute key: the point its set is applied to (§6.21).
    pub probes: Vec<String>,
    /// Those of `probes` a statement was refused at, said where it is written: what is read of
    /// one — a solid, a distance from its set — says nothing more (#1952).
    pub refused: BTreeSet<String>,
    /// The surface each set states that a region solid's point was put in, by the probe and the set as
    /// written there (#1954): what its refusal says the set with an inside by.
    pub surfaces: BTreeMap<(String, String), surfaces::Told>,
    /// **Some points of sets** ([0.212]): each point a `some` binds, by absolute key (a probe,
    /// among `probes`), the statement binding it under the use it was applied by — the points
    /// one quantifier binds share it, so the elaborator reads them together — and the set's point
    /// its relation is read at (another quantifier's binder where sets nest).
    pub binders: BTreeMap<String, (String, String)>,
    /// **Every point of a curve, or some** (#74): each point a drawn curve's quantifier binds, by
    /// absolute key, whether it is `every`, and where its curve is written.
    pub ranging: BTreeMap<String, (bool, Span, crate::syntax::StmtId)>,
    /// Each line whose piece a claim puts on a face (#1922), by absolute key, and
    /// what the source calls the piece: `std.sets.Segment(a, b)`.
    pub pieces: BTreeMap<String, String>,
    /// The solids a block runs over the faces of, whose faces were not given (#183 F4): the
    /// elaborator names them once it has built the solids, and expands again.
    pub face_repeats: BTreeSet<String>,
    /// The solids a sweep cuts whose boundary a set's condition asked of, which naming their faces
    /// left unbuilt (#1974): read, and the document expanded again.
    pub faces_asked: BTreeSet<String>,
    /// Each set of faces not made, its solid's faces not named (#993).  What stands once the
    /// elaborator can name no more is a set its solid is made with.
    pub face_sets: Vec<Waiting>,
    /// The plane each face of a solid used as a set is drawn in, under the hidden name its
    /// carrier reads it by (`faces`), for the elaborator to bind once memberships are in.
    pub face_planes: Vec<FacePlane>,
    /// The hidden axis each side used as a set is level along, for the elaborator to seed.
    pub face_axes: Vec<FaceAxis>,
    /// Each station of a face family drawn beside it for a use of one of its sides (#243), for the
    /// elaborator to judge the rates it states (`rated::rest_beside`).
    pub stations_beside: Vec<StationBeside>,
    /// Each point put on a side of a face family run over a chain, whose link the elaborator is to
    /// say (#1576), in the order met.
    pub links_wanted: Vec<LinkWanted>,
    /// The hidden place each point put on a curved side is read at, for the elaborator to seed.
    pub curve_places: Vec<CurvePlace>,
    /// Where a prism's round sides' hidden parts start out (#162), by the names they have here.
    pub round_sides: Vec<RoundSide>,
    /// Every `path` formal bound (#251) and every member an interface asks to be an entity of a
    /// kind (§8.1 [0.84]), as given: for the elaborator to judge once it knows what each name is
    /// (E103).
    pub(crate) kinds: Vec<KindAsked>,
    /// Every face family's running number (#243 L1), by absolute name (`#f12.s`): its dimension
    /// and the number the drawn station stands at, the middle of its interval — see `Held`.
    pub held: BTreeMap<String, (crate::units::Dim, f64)>,
    /// Every number of the geometry a face family's station reads in a dimension (#243 L1), as
    /// its traced body would: the name the text reads it by (`#f12.g.p2.y`), the declaration it
    /// resolved to and the fields past it — for the elaborator to hold as the geometry stands.
    pub reads: Vec<(String, String, Vec<String>)>,
    /// Every joint's value a dimension reads (#398 D, `a.value`): the name the text reads it by,
    /// and the frame it resolved to — for the elaborator to write in (`program::joint_values`).
    pub joint_reads: BTreeMap<String, String>,
    /// Every pair of faces a set left apart (#625): faces it read as meeting nowhere where the
    /// drawing is seeded, which made the copy nothing — for the elaborator to read again where
    /// it is solved (`program::at_solve`).
    pub apart: Vec<Apart>,
    /// The solids whose flush faces a condition read (#1930), as they stood.
    pub flush: Vec<FlushRead>,
    /// Every block over a solid's faces that copied only the faces meeting one (#994), with the
    /// pairs it read apart and made nothing of: read as `apart` is.
    pub pruned: Vec<Pruned>,
    /// Every statement whose blocks over a solid's faces may have selected no edge (#962), in
    /// each instance that states it (#1901) — for the elaborator to read where it is solved (`program::at_solve::unmade`).
    pub unmade: Vec<Unmade>,
    /// Every set of faces that read faces along a direction or square to it (#763), where the drawing
    /// is seeded — for the elaborator to decide again where it is solved (`program::at_solve`).
    pub along: Vec<SetRead>,
    /// The faces each `every b in S` of a set ranged over (#993), what `FaceRead::Every` indexes.
    pub every: Vec<every::List>,
    /// Every direction a set held a face against that it was not given (#763): for the
    /// elaborator to read off the drawing, and walk again (`Directions`).
    pub directions_wanted: BTreeSet<String>,
    /// Each path into something drawn that a set's body puts its point in, or out of (`FacePast`).
    pub set_paths: Vec<FacePast>,
    /// Each definition written as a path past a solid (`side := part.block.r`), refused as no
    /// number until the elaborator tells whether it names a face or a body (`NamedPast`, #1876).
    pub named_past: Vec<NamedPast>,
    /// Every set of faces that held a face against a direction of a solid whose boundary was not built
    /// where the drawing is seeded (#948), by where its E103 is said: for the elaborator to read
    /// again where it solves (`program::at_solve`) — a seed off its arc's circle builds no face,
    /// where the solve does.
    pub unread: BTreeSet<Span>,
    /// Every document statement whose `a meets b` read a solid whose boundary is not built
    /// where the drawing stands (#994), once per statement and solid, with the stratum's reason:
    /// its spans are in `unread` too, to be read again where the drawing solves, and where it is
    /// not built there either the statement is not built, said as built on that body
    /// (`program::refused::solids`), with no copy made for any two or three of its faces.
    pub unbuilt: Vec<Unbuilt>,
    /// Every document statement whose set asked whether faces of two solids meet (#961),
    /// once each: for the elaborator to refuse, naming the body that holds both where one does
    /// (`program::solids::across`).
    pub across: Vec<Across>,
    /// Whether the walk stopped at `MAX_FLAT`, its statements cut short: no drawing.
    pub overflowed: bool,
}

/// **A statement whose blocks over a solid's faces may have selected no edge** (#962, W120): a
/// round's or a chamfer's, whose sets read faces and none of whose pairs read where the drawing
/// stands met in a way that could not be told — to be read edge by edge where it is solved
/// (`program::at_solve::unmade`), and said there if no two of its faces meet in an edge.  The
/// pairs its blocks made no copy of, read apart (#994), are pairs too: its `Pruned`s.  It is one
/// statement as it is written, in one instance of the body it stands in (#1901, `Stated`), with
/// what each application of a word under it selected: a statement in a `repeat` has one a copy,
/// and selects an edge where any of them does.
#[derive(Clone, Debug)]
pub struct Unmade {
    pub of: Stated,
    pub uses: Vec<Selected>,
}

/// **A statement as the document or a module of its author's writes it** (#1901), in one instance
/// of the body it stands in: what a round's faces are judged under (W120).  A word's use is one,
/// whatever its body states, and so is an instance of a component of `std`'s, whose own rounds are
/// that library's affair; an instance of any other component is none, its body's statements each
/// their own.
#[derive(Clone, Debug)]
pub struct Stated {
    /// Where it is written, and by which path the walk first reached it.
    pub site: crate::program::Site,
    /// The instance whose body it is of, by its absolute name: empty in the document's own.
    pub instance: String,
    /// The document's statement it was met under (`FaceState::at`).
    pub under: Span,
    /// Whether it is a block, whose sets and blocks over faces its author wrote by hand.
    pub block: bool,
}

/// **What one application of a word under a statement selected** (`Unmade`), or a block written by
/// hand.
#[derive(Clone, Debug)]
pub struct Selected {
    /// The statement's own path, its copies' among them.
    pub path: crate::program::InstPath,
    /// The solid, by its absolute name.
    pub solid: String,
    /// What each block ran over is called (the path from the solid, or a set of faces' name) and
    /// its faces (by name from the solid), in the order met: a round's `A` then its `B`, once each.
    pub blocks: Vec<(String, Vec<String>)>,
    /// Each pair of faces a set asked `meets` of (each by its name from the solid), with the
    /// layer it read them in — none where no set paired two (one face, paired with itself).
    pub pairs: Vec<([String; 2], usize)>,
    /// The pairs its blocks made no copy of (#994), by place in `Expansion::pruned`.
    pub pruned: Vec<usize>,
}

/// **What the walk is judged under as it reads faces** (`FaceState::judged`, #1901): the statement,
/// and which application of a word under it.  A block or a set set aside keeps its own.
#[derive(Clone, Default)]
struct By {
    /// `None` before any statement is met.
    of: Option<std::rc::Rc<Stated>>,
    /// The application, numbered as they are met.
    nth: u32,
    within: Within,
}

/// Where a statement being walked stands, as to which it is judged under (`Walk::judge_under`).
#[derive(Clone, Copy, Default, PartialEq)]
enum Within {
    /// A body's own statement.
    #[default]
    Body,
    /// In a block: a word's use is still its own statement, a set or a block over faces the block's.
    Block,
    /// In a word's body, which is its use's.
    Word,
}

/// What the sets of faces under one application read of faces and made (`Selected`): the blocks
/// over a solid's faces met under it, the pairs asked `meets` of, whether any read a face, how many
/// were made, and whether any was refused or read faces whose meeting no boundary says (faces of
/// two solids, or of one not built where the drawing stands) or ran over a path naming none (W116).
#[derive(Default)]
struct Selecting {
    by: By,
    blocks: Vec<(String, String, Vec<String>)>,
    pairs: BTreeSet<(String, [String; 2], usize)>,
    /// The pairs its blocks made no copy of, by place in `FaceState::pruned`.
    pruned: BTreeSet<usize>,
    /// How many copies' sets of faces held: made (#994).
    made: usize,
    asked: bool,
    unsure: bool,
}

/// **Two faces of two solids a set's `… meets …` asked of** (#961): each by its solid's absolute
/// name and its name from it, and the document's statement that made the block.  An edge is two
/// faces of one body meeting, so the block is refused, not made.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Across {
    pub faces: [(String, String); 2],
    pub at: Span,
}

/// **Two faces of a solid a set's `… meets …` left apart** (#625): the solid by its absolute
/// name, the faces by theirs from it, and the document's statement that made the block.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Apart {
    pub solid: String,
    pub faces: [String; 2],
    /// The layer of the solid they were read in (`solid::faces::Layered`).
    pub layer: usize,
    pub at: Span,
}

/// **Which of a solid's names a condition took for names of one face** (#1930): `a == b` and `c in B` read
/// every name in layer `layer` of the solid so, and `held` is how they stood; `at` the document's
/// statement that asked first.
#[derive(Clone, Debug)]
pub struct FlushRead {
    pub solid: String,
    pub layer: usize,
    pub at: Span,
    pub held: crate::solid::faces::Flush,
}

/// **The faces a block over a solid's faces did not copy** (#994): the set it runs over asks `v meets y` of
/// the face each copy calls `v` and a face `y` read before the block, so a face `meets` reads
/// apart from `y` makes no copy (`Walk::adjacent`) — the pairs the walk would have read apart
/// and made nothing of, kept as one record of the block rather than one per pair: `face` is `y`
/// by its name from the solid, `faces` the block's faces (one list shared by every block that
/// lists them alike, `FaceState::lists`), and `apart` each one read apart from `y`, by its place
/// in `faces`, with the layer it was read in.  Recorded once however many copies of an outer
/// block read the same pairs (a corner's block, in each copy for a neighbour of `y`).  Read with
/// the `Apart`s, pair by pair (`read_apart`), where the drawing is solved; and with the `Unmade`
/// at its statement.
#[derive(Clone, Debug, PartialEq)]
pub struct Pruned {
    pub solid: String,
    pub face: String,
    pub faces: std::sync::Arc<[String]>,
    pub apart: Vec<(u32, u32)>,
    pub at: Span,
}

impl Pruned {
    /// Each pair read apart, `face` first, with the layer it was read in.
    pub fn pairs(&self) -> impl Iterator<Item = ([&str; 2], usize)> + '_ {
        self.apart.iter().map(|&(k, layer)| ([self.face.as_str(), self.faces[k as usize].as_str()],
                                             layer as usize))
    }
}

/// **Every pair of faces read apart where the drawing is seeded** (#625, #994): each a set
/// read apart that alone left its block out (`Apart`), then each a block made no copy of
/// (`Pruned::pairs`) — with the document's statement that made the block, the solid by its
/// absolute name, the two faces by their names from it and the layer they were read in.  One
/// list, however the walk kept a pair, for whatever reads them again where the drawing solves.
pub fn read_apart<'a>(apart: impl IntoIterator<Item = &'a Apart>, pruned: &'a [Pruned])
    -> impl Iterator<Item = (Span, &'a str, [&'a str; 2], usize)> {
    apart.into_iter()
        .map(|a| (a.at, a.solid.as_str(), [a.faces[0].as_str(), a.faces[1].as_str()], a.layer))
        .chain(pruned.iter().flat_map(|p| {
            p.pairs().map(move |(faces, layer)| (p.at, p.solid.as_str(), faces, layer))
        }))
}

/// **A face a set's `… parallel …` or `… perpendicular …` read** (#763): the solid by its absolute
/// name, the face by its name from it, the word, the direction by the absolute name it stands for,
/// and what the face was read as where the drawing is seeded.
#[derive(Clone, Debug, PartialEq)]
pub struct AlongRead {
    pub solid: String,
    pub face: String,
    /// The layer of the solid it was read in (`solid::faces::Layered`).
    pub layer: usize,
    pub along: crate::expr::Along,
    pub line: String,
    pub held: bool,
}

/// **A point a set's `… in …` read against a face** (#993): the solid by its absolute name, the
/// face by its name from it, the point by the absolute name it stands for, and whether it was on
/// the face where the drawing is seeded.
#[derive(Clone, Debug, PartialEq)]
pub struct ThroughRead {
    pub solid: String,
    pub face: String,
    pub layer: usize,
    pub point: String,
    pub held: bool,
}

/// **A comparison a set made of what faces measure** (#993): `radius(a) == 3mm`, every number the
/// document names written in it as the number it is; the faces it measures, each as it calls it;
/// and whether it held where the drawing is seeded.
#[derive(Clone, Debug, PartialEq)]
pub struct MeasuredRead {
    pub cond: crate::expr::Cond,
    pub faces: Vec<FaceAt>,
    pub held: bool,
}

/// A face as a condition calls it: the solid by its absolute name, the face by its name from it,
/// and the layer of the solid it is read in.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceAt {
    pub name: String,
    pub solid: String,
    pub face: String,
    pub layer: usize,
}

impl MeasuredRead {
    /// **Whether the comparison `cond` holds**, `measure` answering what each face it names comes to
    /// (`solid::faces::ListedFaces::measures`): two numbers within the solve's tolerance are one
    /// (`Cmp::stands`), and one that reads a radius of a face that has none, or a face there is
    /// nothing of, holds of nothing, whichever way it compares — its dimensions said all the same.
    pub fn decide(cond: &crate::expr::Cond,
        measure: &dyn Fn(crate::expr::Measure, &str) -> Result<Option<f64>, String>)
        -> Result<bool, crate::expr::ExprError> {
        use crate::expr::Fault;
        let missing = std::cell::Cell::new(false);
        let held = crate::expr::decide_measured(cond, &BTreeMap::<String, crate::expr::Aff>::new(),
            &|m, of| Ok(crate::expr::Aff::of_dim(measure(m, &of[0])?.unwrap_or_else(|| {
                missing.set(true);
                1.0
            }), m.dim())));
        match held {
            Err(e) if e.fault == Fault::Dimension || !missing.get() => Err(e),
            held => Ok(!missing.get() && held.unwrap_or(false)),
        }
    }
}

/// **What a set read of a solid's faces** (#625, #763), as it read it where the drawing is
/// seeded: two faces of one solid meeting or not (the solid by its absolute name, the faces by
/// theirs from it), a face along a direction, a point on a
/// face, or an answer no pose changes — faces of two solids,
/// or of a body whose boundary does not say, taken to meet — or a condition asked of every face
/// of a set (`every`).
#[derive(Clone, Debug, PartialEq)]
pub enum FaceRead {
    Meets { solid: String, faces: [String; 2], layer: usize, held: bool },
    Along(AlongRead),
    Through(ThroughRead),
    Measured(MeasuredRead),
    Every(every::EveryRead),
    /// Two faces of a body a sweep cuts that no condition has asked to be built (#1974), taken to meet
    /// by a word of the library: no pose changes it, and whether they do is read for W120 alone (#1979).
    Taken { solid: String, faces: [String; 2], layer: usize },
    Fixed(bool),
}

impl FaceRead {
    /// What it was read as where the drawing is seeded.
    pub fn held(&self) -> bool {
        match self {
            FaceRead::Meets { held, .. } | FaceRead::Along(AlongRead { held, .. }) => *held,
            FaceRead::Through(ThroughRead { held, .. })
            | FaceRead::Measured(MeasuredRead { held, .. }) | FaceRead::Fixed(held) => *held,
            FaceRead::Every(e) => e.broke.is_none(),
            FaceRead::Taken { .. } => true,
        }
    }
}

/// **A set of faces that asked how one lies, or of a point on it** (#763, #993): the document's
/// statement it was met under, its conditions of one face as a truth over what they read
/// (`Truth::Read` indexing `reads`, in the order they were asked), and those reads — each pair it
/// asked `meets` of among them, so the face is decided again with both as the drawing solves.
#[derive(Clone, Debug)]
pub struct SetRead {
    pub at: Span,
    /// What the set is called.
    pub set: String,
    pub truth: Truth,
    pub reads: Vec<FaceRead>,
}

/// **A set of faces waiting for its solid's to be named** (#993, `Expansion::face_sets`).
#[derive(Clone, Debug)]
pub struct Waiting {
    /// Its absolute name, `part.faces` one of its own.
    pub set: String,
    /// What it is called where it is said.
    pub called: String,
    /// The solid, by its absolute name.
    pub solid: String,
    pub at: Span,
}

/// **A set of faces' condition decided** (#763): a truth over what it read of faces (`Read`, each
/// with its answer where it was decided, numbered in the order asked, an `and`'s and an `or`'s
/// left side first), everything else it asks decided where it was — what its block is made by,
/// decided again with the faces as the drawing solves.
#[derive(Clone, Debug)]
pub enum Truth {
    Is(bool),
    Read(usize, bool),
    And(Box<Truth>, Box<Truth>),
    Or(Box<Truth>, Box<Truth>),
    Not(Box<Truth>),
}

impl Truth {
    /// Whether it holds with read `k` answered `read(k)`.
    pub fn holds(&self, read: &dyn Fn(usize) -> bool) -> bool {
        match self {
            Truth::Is(b) => *b,
            Truth::Read(k, _) => read(*k),
            Truth::And(a, b) => a.holds(read) && b.holds(read),
            Truth::Or(a, b) => a.holds(read) || b.holds(read),
            Truth::Not(a) => !a.holds(read),
        }
    }

    /// Whether it holds as it was decided.
    pub fn value(&self) -> bool {
        match self {
            Truth::Is(b) | Truth::Read(_, b) => *b,
            Truth::And(a, b) => a.value() && b.value(),
            Truth::Or(a, b) => a.value() || b.value(),
            Truth::Not(a) => !a.value(),
        }
    }
}

/// **A number the document names** (#596): `ratio := teeth / 12 * 4`, a `param`, a group's
/// member, as the walk worked it out — of its dimension, in the document's own units (a length in
/// its unit, the bases beyond length and angle in SI's).  Only a number: one affine in an unknown
/// of the drawing is the solve's to give, and is not here.
#[derive(Clone, Debug)]
pub struct Valued {
    pub value: f64,
    pub dim: crate::units::Dim,
}

/// **A claim over values, judged** (#596): `claim torque >= 2Nm` where it stands, its text as
/// written, whether it holds, and each value it reads by absolute name, as it was worked out.  A
/// value is worked out before the solve, so the claim is a theorem or refuted, never consuming;
/// one that cannot be decided is a diagnostic, and is not here.
#[derive(Clone, Debug)]
pub struct ValueClaimed {
    pub text: String,
    pub span: Span,
    /// Whether it holds: for every size within the limits, where it reads a number with limits.
    pub holds: bool,
    pub reads: Vec<(String, Valued)>,
    /// Whether it holds of the numbers as they are stated.
    pub drawn: bool,
    /// What is found of it over the limits of what it reads (#1898); `None` where nothing it reads
    /// has any.
    pub within: Option<crate::expr::limits::Verdict>,
    /// The numbers with limits it reads, by name.
    pub limits: std::collections::BTreeSet<String>,
}

/// **A claim over measurements of the solved drawing** (#940): `claim length(post) <= 96"`,
/// `claim distance(a, b) <= 8ft`, `claim angle(rafter, joist) >= 20deg`.  Its numbers are worked
/// out where it stands, as a claim over values' are; its measurements are of where the solve puts
/// the geometry, so it is judged after it (`program::judge_measured`): holds or refuted, at the
/// pose the drawing solved to.  `prefix` is the scope it was walked under, and `prefixes` that and
/// each around it, the innermost first: what its measurements' names are read in.
#[derive(Clone, Debug)]
pub struct MeasuredClaim {
    pub text: String,
    pub span: Span,
    pub prefix: String,
    pub prefixes: Vec<String>,
    pub cond: crate::expr::Cond,
    /// The numbers it reads by the names it reads them by, worked out where it stands.
    pub env: BTreeMap<String, crate::expr::Aff>,
    /// The sweep it is judged over, where it stands in a `claim every t:` (#74): the elaborator's.
    pub over: Option<crate::model::Sweep>,
}

/// **A block whose head measures the solved drawing** (#1056): `repeat ceil(length(rafter) /
/// 7in) as i { … }`, or a `cycle` or a `ring` headed so, and `when length(wall) > 96in { … }`,
/// whose count is one or none.  What it measures is where the solve puts
/// the geometry, so the elaborator solves the drawing, reads the count and expands the document
/// again with it (`Named::counts`), until which it makes no copy.
#[derive(Clone, Debug)]
pub struct Counted {
    /// The block in its copy: the scope it stands in, and where it is written.
    pub key: String,
    /// The count as written, and the block's head.
    pub text: String,
    pub span: Span,
    /// The scopes its measurements' names are read in, the innermost first.
    pub prefixes: Vec<String>,
    pub head: Head,
    /// The numbers it reads by the names it reads them by, worked out where it stands.
    pub env: BTreeMap<String, crate::expr::Aff>,
    /// How many copies were made, where the elaborator had read it.
    pub made: Option<usize>,
}

/// What a block that measures is headed by.
#[derive(Clone, Debug)]
pub enum Head {
    Count(crate::expr::Ast),
    When(crate::expr::Cond),
}

/// What a count that measures came to: how many copies, or why it comes to no count.
pub type Count = Result<usize, (Code, String)>;

/// **A face family's running number** (#243 L1), as the walk carries it: a free value named
/// after the formal (`#f12.s`, the unbound formal `bind` makes), which a text affine in it
/// carries as any unknown's, and a text that is not — `twist * (3 * s^2 - 2 * s^3)` — is
/// **kept** and written in where it is read, as a trace keeps one (`Sym`).  It is no unknown:
/// the sketch holds it at a number (`Sketch::held`), the station the family solves at.
#[derive(Default)]
struct Held {
    /// Each running number, its dimension and where the drawn station stands.
    names: BTreeMap<String, (crate::units::Dim, f64)>,
    /// Params and arguments that came to text over one, by absolute name.
    texts: BTreeMap<String, String>,
    /// The numbers of the geometry the stations read — see `Expansion::reads`.
    reads: Vec<(String, String, Vec<String>)>,
    /// Each face family run over a named chain (#243 L4), by its instance's absolute key: one
    /// leg per link its interval reaches, each the leg's running number and the link's index.
    chained: BTreeMap<String, Vec<(String, f64)>>,
    /// Each leg's running number: the link's index — where the leg's `s` starts, so the
    /// family's formal reads `k + s` there — and the absolute names of its links, one per chain
    /// run in step, on which a contact pinned to `s` reads the leg's own number.
    legs: BTreeMap<String, (f64, Vec<String>)>,
    /// Each face family's running formal, by its instance's absolute key (#398 B): the one the
    /// call gives the parameter it runs over, or the one named as it.
    formals: BTreeMap<String, String>,
    /// Each face family's call, by its instance's absolute key: what draws one more station of it
    /// (`Walk::station`), for a point on what an edge sweeps and for a cap.
    calls: BTreeMap<String, FamilyCall>,
    /// The leg whose link the relation being settled names, where it names it: a pin to `s`
    /// there is the leg's running number (`settle_relation`).
    on_leg: Option<(String, f64)>,
    /// The running number of the station being drawn beside its family, where one is: the
    /// drawing's own unknown, which the rates it states are along (`rate_over`).
    beside: Option<String>,
    /// The number of a cap's station being drawn, which stands at that end and runs no rate.
    stands: Option<String>,
    /// How many families have been read off their sets: the next one's station is keyed by it
    /// (`Walk::family_said`).
    families: u32,
}

/// A face family's call as `walk_family` read it (#243): the instance with the running formal
/// taken off, the formal, the interval it runs over, and where the call stands.
#[derive(Clone)]
struct FamilyCall {
    instance: crate::syntax::Instance,
    swept: String,
    dim: crate::units::Dim,
    ends: (f64, f64),
    st: Stmt,
    scope: Scope,
    vals: Vals,
    path: Vec<PathStep>,
    depth: usize,
    /// Over a chain, the link this leg runs and the absolute names of its links (`Held::legs`):
    /// its interval is the leg's own, the family's number less the link's index.
    link: Option<(f64, Vec<String>)>,
}

/// What one more station of a face family is given for its running number (`Walk::station`).
#[derive(Clone, Copy, PartialEq)]
enum StationAt {
    /// The drawing's own unknown, begun at the middle of the interval.
    Free,
    /// This number: a cap's.
    At(f64),
    /// The middle of the interval, to be run from as the station the family holds is.
    Run,
}

/// An entity a call gave where a kind (or any `path`) is asked for: the absolute name of what it
/// is, where the argument is written, what is asked, and who asks — a `path` formal by its name
/// (`asked` `None`), an interface's member as the call reaches it (`gear_cone.generator`), or what a
/// component gives by its name there.
#[derive(Clone, Debug)]
pub(crate) struct KindAsked {
    pub target: String,
    pub span: Span,
    pub ty: crate::syntax::Ty,
    pub what: String,
    /// Who asks and for what, where it is no `path` formal's: `where `Gear` asks for a line`.
    pub asked: Option<String>,
}

/// One instance, as bound: which component, under what prefix, given what.
#[derive(Clone, Debug)]
pub struct InstanceInfo {
    /// The absolute prefix every name of its expansion starts with — `leg.`, `g.t.r.`, or
    /// `#c12.` for an instance written in place inside a curve.
    pub prefix: String,
    /// The component as the call wrote it (`Tooth`, `engine.parts.Crank`).
    pub component: String,
    /// Which of the program's components it is.
    pub comp: usize,
    /// The entity formals in order, each with the absolute name of the actual it aliases —
    /// `None` where the instance gave none, or gave one that resolved to nothing.
    pub ents: Vec<(String, Option<String>)>,
    /// The numeric formals, by name: a number, or the drawing's unknown a formal left unbound
    /// became (a free `Aff`, `bind`).
    pub values: BTreeMap<String, Aff>,
    /// The numeric formals its call gives as the caller's of the same name (`s: s`): what the
    /// caller's runs over, this one's runs over with it (`Walk::owner_of`).
    pub handed: Vec<String>,
    /// Whether its body was expanded onto the sheet.  An instance written in place inside a
    /// curve is bound and never drawn: the curve is the only thing made of it.
    pub drawn: bool,
    /// The instances and blocks enclosing its body's statements, this one last — the path every
    /// site of what it made starts with (`program::InstPath`).  Empty for one never expanded.
    pub path: Vec<PathStep>,
    /// What it is a function of, where it is closed (#566): its binding's key and the frame it
    /// stands in.  `None` for any other instance.
    pub binding: Option<Bound>,
    /// Where the call is mirrored, `mirrored(front)` (#578).  `None` for any other.
    pub mirror: Option<Mirroring>,
    /// The numbers of the document's file, which a curve's body reads as a drawn one's does.
    pub(crate) document: FileNumbers,
}

/// What the definitions of a file read of its numbers (#461 PC1, `Walk::file_numbers`): its
/// constants, and beside them the names of its numbers that are none.
pub(crate) type FileNumbers = (std::rc::Rc<Vals>, std::rc::Rc<BTreeSet<String>>);

/// **A mirrored call** (#578): the axis of the frame it stands in its image reverses
/// (`syntax::Mirrored::axis`), where the trailer is written, and where the call gives what a
/// closed instance is not given — an entity, a group or an unknown — which a refusal points at.
#[derive(Clone, Debug)]
pub struct Mirroring {
    pub axis: u8,
    pub span: Span,
    pub given: Option<Span>,
}

/// A block over a chain's edges, set aside by the walk until the chain it names can be found:
/// its count is the chain's length, and the chain may stand further down or inside an instance
/// the walk has not reached (P2).  The block statement itself stands in the walk's output where
/// it was met, at its own path, and its copies replace it there.
struct Pending {
    st: Stmt,
    scope: Scope,
    path: Vec<PathStep>,
    depth: usize,
    /// The document's statement it was met under (`FaceState::at`).
    at: Span,
    /// What its faces are judged under (`FaceState::judged`).
    by: By,
}

/// One link of a walk a block runs over (#243 L8).
#[derive(Clone)]
enum Link {
    /// An edge written — a chain's link, or an edge a face names — with the scope it was
    /// written in.
    Edge(Ref, Scope),
    /// The straight run a face of corners makes from one corner to the next, the corners read
    /// in the face's scope: a line drawn once under the face's key for it (`keys::run`), which
    /// the source cannot name.
    Run { from: Ref, to: Ref, scope: Scope, key: String },
}

/// The walk's *symbolic* mode: a component expanded over its formals as **variables**, which is
/// what compiling a curve over it needs (§6.5).  The numeric formals are bound as free values
/// named after themselves, so the ordinary machinery carries them — `substitute` writes a free
/// value back out by name, `settle` keeps a dimension that comes to no number — and the mode
/// adds one policy: a text that cannot be worked out at all (a `param` or a seed over `sin(u)`,
/// say) is **kept** as text and written in where it is read, where the sheet would report it.
#[derive(Default)]
struct Sym {
    /// Params and arguments that came to text rather than a value, by absolute name: `(sin(u))`.
    texts: BTreeMap<String, String>,
}

struct Walk<'a> {
    /// (shared: each block set aside is looked up in a scope that reads it, `pending_scope`)
    access: std::rc::Rc<gives::Access>,
    prog: &'a Program,
    /// What the document's numbers are in — carried through the walk because every expression
    /// worked out here is worked out in them.
    units: Units,
    out: emitted::Emitted,
    /// Every absolute name a declaration will make.  Collected as the walk goes and used to
    /// resolve references afterwards, so forward reference works — which spec P2 requires, since
    /// a body is a set and a set has no "before".
    names: BTreeSet<String>,
    /// What a curve's body is written over, by kind: names no statement declares and no call gives.
    formals: Vec<(String, crate::model::EntKind)>,
    /// Those of them that are also direction words (`down`), of every body walked into: known
    /// before its first statement is walked, which is asked of there (`names_here`).
    directions: BTreeSet<String>,
    /// Those of them a solid's declaration makes: a reference past one may name one copy's faces
    /// (`flange.drill[1]`, `Lookup::face_of_copy`).
    solid_names: BTreeSet<String>,
    /// Each family's instance whose body says a sweep, or a part of one, by absolute name (#737,
    /// `said`): what it says as the scope of the call that made it names it, that scope beside it.
    said: BTreeMap<String, (said::Gathered, Scope)>,
    /// The formals typed `face` and bound, by absolute name (`bounded`).
    faced: BTreeSet<String>,
    /// The names of those, as their families write them.
    faced_names: BTreeSet<String>,
    /// A formal bound to an actual: one name for what another names.  Resolved transitively,
    /// after the walk.
    aliases: Vec<(String, Ref, Scope)>,
    /// `Expansion::on_paths`.
    on_paths: BTreeSet<(crate::syntax::StmtId, Vec<PathStep>)>,
    /// Each name a list written in place gives its copies (#882), with the scope it is read in:
    /// one that names nothing is said at the item once every alias is known (`listed_names`).
    listed: Vec<(Ref, Scope)>,
    /// Each key of `aliases` with its entries' indices in order, kept up to as many of them as
    /// `resolve::Lazy` last read (only ever added to, so brought up to date from there).
    alias_keys: std::cell::RefCell<(usize, BTreeMap<String, Vec<usize>>)>,
    instances: Vec<InstanceInfo>,
    /// Each instance's body this pass walked, by its prefix: the scope it is read in, which
    /// `bind_closed` reads its frame by — a body of nothing but calls emits no statement of its
    /// own to read it from (#1056).
    bodies: BTreeMap<String, Scope>,
    /// The developments met, their sets resolved once every set is known (#645).
    developing: Vec<developable::Pending>,
    /// The developments resolved — see `Expansion::developed`.
    developed: Vec<developable::DevelopedInfo>,
    /// The sets recognised as panels — see `Expansion::panels`.
    panels: Vec<(String, [developable::RailInfo; 2])>,
    /// The chains and closed paths a panel's rail may name (#645).
    rails_seen: developable::RailsSeen,
    /// `Some` while a component is expanded over its formals as variables — see `Sym`.
    sym: Option<Sym>,
    /// Root values, used to diagnose accidental capture by a closed component.
    file_vals: std::rc::Rc<Vals>,
    /// Module values exported to importing root bodies; component bodies receive arguments.
    module_vals: Vec<Option<BTreeMap<String, Aff>>>,
    /// The constants each file's definitions read (#461 PC1), by the file (`None` the
    /// document's), worked out once each, with the names of its numbers that are none: what
    /// `file_numbers` gives.
    constants: BTreeMap<Option<usize>, FileNumbers>,
    diagnostics: Vec<Diag>,
    /// Whether the walk has made `MAX_FLAT` statements, said once (`Expansion::overflowed`).
    overflowed: bool,
    /// Every call already read for how its arguments are written (`check_call`), by where it is
    /// written.  The question is about the *text* — which formal a written argument lands on — so
    /// it is asked once per call however many times the walk binds it: thirty copies of a `cycle`
    /// are one mistake.  A call the core wrote itself (`edit::add_rectangle`'s instance, a curve's
    /// arguments) carries no span and so is read at most once, which costs nothing: it labels
    /// every number by construction.
    called: BTreeSet<Span>,
    /// The standard datums (`StandardDatums`): who reads them, where a file read says `use std`,
    /// and the frames that refuse them — see `Datums`.
    standard: Datums,
    group_names: BTreeSet<String>,
    /// The names a definition gives a group by naming it (`small := sizes`, or a member
    /// `{bar: bar}`, #594), by absolute key, to the group's: an alias of that group, never a
    /// group of its own.
    group_aliases: BTreeMap<String, String>,
    /// The groups the source defines in braces (`g := {…}`, and one in place in it), by absolute
    /// key: of `group_names`, the ones that are no instance, no typed formal and no argument.
    defined_groups: BTreeSet<String>,
    /// Every interface of the program, resolved once (`interfaces::shapes`).
    shapes: Vec<std::rc::Rc<interfaces::Shape>>,
    /// What each of the program's components gives (`gives`).
    gives: Vec<Option<gives::Given>>,
    /// The formals and the interfaces' members that are a `solid`, by absolute key: each given
    /// whole, with no faces past it.
    views: BTreeMap<String, Vec<gives::View>>,
    /// The groups interfaces type (`Walk::typed`), by absolute key, to the interface's name.
    typed: BTreeMap<String, String>,
    /// What a binding or a read asks that only every name known can answer — see `Checks`.
    checks: Checks,
    /// Blocks set aside until their chain is found — see `Aside`.
    aside: Aside,
    /// The unknowns declared so far — see `Expansion::unknowns`.
    unknowns: BTreeMap<String, crate::model::Declared>,
    /// The parameter axes declared so far — see `Expansion::parameters`.
    parameters: BTreeMap<String, crate::model::Running>,
    /// The materials declared so far — see `Expansion::materials` — or `None` for one whose
    /// properties were refused: still a name a solid's `of` may give, already said to be wrong.
    materials: BTreeMap<String, Option<crate::model::Material>>,
    /// The values worked out and the claims over them judged so far — see `Expansion::values`
    /// and `Expansion::value_claims` — the claims by where each stands and the prefix it is
    /// walked under, so a body walked again (§6.21) judges nothing twice.
    values: BTreeMap<String, Valued>,
    /// See `Expansion::limits`.
    limits: BTreeMap<String, crate::expr::Limits>,
    value_claims: Vec<ValueClaimed>,
    measured_claims: Vec<MeasuredClaim>,
    /// See `Expansion::face_claims`.
    face_claims: Vec<FacesClaimed>,
    /// See `Expansion::counted`, and each count the elaborator has read (`Named::counts`).
    counted: Vec<Counted>,
    counts: BTreeMap<String, Count>,
    claims_judged: BTreeSet<(Span, String)>,
    /// Every reading at an instant walked and not yet settled (#391 S2): what it reads, and the
    /// scope that names it in — see `carried`.
    readings: Vec<(Ref, Scope)>,
    /// The sheets made (Solvent [0.235], `sheets`), by absolute name.
    sheets: BTreeMap<String, sheets::Made>,
    /// The absolute names of the splines walked, which a sheet's items are.
    spline_names: BTreeSet<String>,
    /// And of the lines, arcs and circles, a pair of which a sheet runs between ([0.379]).
    edge_names: BTreeMap<String, crate::model::EntKind>,
    /// See `Expansion::beside`.
    beside: Vec<(String, [String; 2])>,
    /// The control points of the sheets' curves read at an instant, by their rail's control
    /// points, the roll, the prefix and the plane they are drawn in: one point a column.
    sheet_points: BTreeMap<(Vec<String>, String, String, String), String>,
    /// The components being expanded, outermost first, each with the numbers it was given: a
    /// call to one already here is a component instantiating itself, walked like any other call
    /// (a `when` ends it, §12.9) unless it is given the numbers it was given there, which make
    /// the same choices again and so never end (E003).
    instantiating: Vec<(&'a Component, std::rc::Rc<Vals>)>,
    /// The rings expanded — see `Rings`.
    rings: Rings,
    /// The relation words applied and what applications bound — see `WordState`.
    words: WordState,
    /// The sets made and how they are drawn — see `SetState`.
    sets: SetState<'a>,
    /// Every point drawn in further planes and each of its twins — see `Expansion::twins`.
    twins: Vec<(String, String)>,
    /// See `Expansion::reflected`, and each image point made by what it is the image of and the
    /// axis it is reflected along.
    reflected: Vec<Reflected>,
    /// See `Expansion::opposites`.
    opposites: BTreeMap<String, Opposite>,
    /// The prefix of each image an instance has by name (`reflected`), as `instances` has its own.
    reflected_groups: BTreeSet<String>,
    reflected_points: BTreeMap<(String, u8), String>,
    /// See `Expansion::carried_planes`.
    carried_planes: BTreeMap<String, String>,
    /// See `Expansion::normals`.
    normals: BTreeSet<String>,
    /// See `Expansion::charts`.
    charts: BTreeSet<String>,
    /// See `Expansion::joints`.
    joints: BTreeSet<String>,
    /// See `Expansion::quiet`.
    quiet: BTreeSet<Span>,
    /// The solids' faces read as sets and blocks over them — see `FaceState`.
    faces: FaceState,
    /// The face families' running numbers — see `Held`.
    held: Held,
    /// What the walk found to be one thing stated twice (#415) — see `same`.
    same: same::Same,
}

/// What a binding or a read asks that only every name known can answer (`resolve`), and the
/// kinds it asked for (`Walk::checks`).
#[derive(Default)]
struct Checks {
    /// A group or set formal's alias key, where it was given, and which of the two it wants:
    /// checked against what the alias reaches once every name is known (`resolve`).
    groups: Vec<(String, Span, crate::syntax::Ty)>,
    /// The group and set formals (`rotor.dims`) an earlier walk found given no group or set, each
    /// said at its argument: the call's body is not walked, and what reads the instance is quiet
    /// (#317, `expand_faces`).
    void: BTreeSet<String>,
    /// Those this walk finds.
    voided: BTreeSet<String>,
    /// The formals (`s.w`) an earlier walk found given what is no number, or nothing drawn, each
    /// said at its argument (#1854, `expand_faces`): the call's body is walked, for what else is
    /// wrong in it, and what reads the formal is quiet as what reads a definition that did not work
    /// out is.
    unread: BTreeSet<String>,
    /// Those this walk finds.
    refused_formals: BTreeSet<String>,
    /// Those among them whose text is a number once an unknown of the drawing it reads is: what
    /// a curve over an instance holding the call reads as its column (`Walk::over_unread`).
    over_unknown: BTreeSet<String>,
    /// The instances (`leg.`, the document `""`) an earlier walk left a relation out of, one of its
    /// operands naming nothing (#1970, `expand_faces`): no curve is traced over one, which would be
    /// told what is left free in it.
    unstated: BTreeSet<String>,
    /// Those this walk finds.
    left_out: BTreeSet<String>,
    /// A `path` formal's alias key, where it was given and the formal's name: resolved with the
    /// rest (`resolve`) into `Expansion::kinds`.
    paths: Vec<(String, Span, String)>,
    /// A formal an interface types: the key of the whole argument's alias, where it was given,
    /// the shape, and the argument as written — checked against what the alias reaches
    /// (`resolve`, `conform`).
    interfaces: Vec<(String, Span, std::rc::Rc<interfaces::Shape>, String)>,
    /// What path formals and interfaces asked to be an entity of a kind, for `Expansion::kinds`.
    kinds: Vec<KindAsked>,
    group_fields: Vec<(String, Span)>,
    /// The dotted names a dimension's text reads that nothing numeric in scope answers to, with
    /// where each was written and the scope to resolve it in: judged once every name is known
    /// (`resolve`), since only then can `k.r` (a circle's radius) be told from `t.w` (a named
    /// dimension of the instance `t`).
    /// A station's text kept whole (`Walk::station_text`) carries the key each read is written
    /// in as, its copy's own (`#3.0.e.p1.x`), so the corners of a block's copies stay apart.
    dim_reads: Vec<(String, Span, Scope, Option<String>)>,
    /// See `Expansion::joint_reads`.
    joint_reads: BTreeMap<String, String>,
    /// The absolute names a number given in a face family's station already reads (#243 L8,
    /// `Walk::station_text`): its geometry's, set aside where the number is written, and the
    /// unknowns it is affine in.  A text they are written into is settled with them as they are.
    settled: BTreeSet<String>,
    /// Every definition that did not work out, by absolute name: what is wrong with it is said where
    /// it is written, so a statement naming it says nothing more (`check_aliases`).
    unworked: BTreeSet<String>,
    /// Those written as a name alone (`O := std.origin`), with the reference, the scope it is read
    /// in and what is to be said: judged once every name is known, since only then can a name for
    /// a point be told from one for nothing (`names_as_values`).
    named: Vec<(String, Ref, Scope, Diag)>,
    /// Each definition and group's member that came to no number and is written as an axis or a
    /// line turned round (`aft := -std.x`, #1897): its absolute name, an alias of that, what it
    /// names, where, and what was found wrong of it as a number — said where it names nothing.
    turned: Vec<(String, Ref, Scope, Diag)>,
    /// Those among them naming a path past a solid: see `Expansion::named_past`.
    past: Vec<NamedPast>,
    /// Each name a block or a set of faces runs over that names nothing, with its scope and why:
    /// said once what a call or a use was given is (`Walk::missing_walks`).
    missing: Vec<(Ref, Scope, (Code, String))>,
    /// Where a statement read a name nothing declares (E101): the statement is not emitted, so
    /// the name never reaches the expression graph to become an unknown of its own making.
    refused: Vec<Span>,
}

/// Blocks over a chain's edges, set aside until their chain is found (`Walk::aside`).
#[derive(Default)]
struct Aside {
    /// The blocks waiting for their chain — see `Pending`.
    blocks: Vec<Pending>,
    /// The sets of faces waiting for their solid's faces, or a set they read — see `queries`.
    queries: Vec<queries::Query>,
    /// The claims over a set of faces, judged of what the sets are once each is made.
    claims: Vec<queries::Claim>,
    /// The splines through a chain's corners, waiting for every chain — see `through::Fit`.
    fits: Vec<through::Fit>,
    /// The splines whose items may be curves, waiting for every curve — see `sheets::Sheet`.
    sheets: Vec<sheets::Sheet>,
    /// What is mirrored by name, waiting for what it names — see `reflected::Reflection`.
    reflections: Vec<reflected::Reflection>,
    /// Set while those are made, so a spline walked then is walked, never set aside again.
    sheets_settling: bool,
    /// The readings at an instant whose source may be a sheet — see `sheets::SheetRead`.
    sheet_reads: Vec<sheets::SheetRead>,
    /// Statements held aside in the walk's own output while a deferred block is expanded into a
    /// vector of its own, so the statement cap counts them.
    held: usize,
}

/// The rings the walk expanded (`Walk::rings`).
#[derive(Default)]
struct Rings {
    /// Waiting for their centres to be resolved with everything else: the copies' prefix, the
    /// centre as written and the scope it was written in, the count, the block.
    written: Vec<(String, Ref, Scope, usize, Span)>,
    /// Those resolved — see `Expansion::rings`.
    infos: Vec<RingInfo>,
}

/// The relation words applied, and what a call's or a use's application bound
/// (`Walk::words`).
#[derive(Default)]
struct WordState {
    /// Each relation word reached, read once — see `expand_word`.
    kinds: BTreeMap<usize, Option<std::rc::Rc<BTreeMap<String, words::Param>>>>,
    /// What each was found to be given wrong — see `misgiven`.
    asked: asked::Asked,
    /// The relation words being applied, outermost first, each with where its outermost use is
    /// written: one reached again inside its own application is defined in terms of itself.
    applying: Vec<(usize, Span)>,
    /// The names an application bound to what its use wrote (`apply::bind_to_use`): one that
    /// names nothing is said once, at the operand, and not again inside the body.
    use_aliases: BTreeSet<String>,
    /// The names bound to what a call or a use wrote: an instance's entity formals and an
    /// application's bound variables.  A ring's representative is judged by the argument as
    /// written (E021), and not again where a body reads the name (#226).
    arguments: BTreeSet<String>,
    /// The statements a word's body places a point of its own by, claimed with the word's use until
    /// what the point is in is known (`Walk::memberships`): each by its statement and its scope.
    placing: BTreeSet<(crate::syntax::StmtId, String)>,
    /// The applications whose body declares something, by prefix: an operand read there may be
    /// built on rather than related, which a ring's instance may not do with its frame's datums
    /// (#566).
    declaring: BTreeSet<String>,
    /// How many applications were put under another's outer keys (`keys::rooted`).
    rooted: usize,
}

/// The points no drawing places, in the order made, and the same to be asked of: every use of a set
/// asks whether its point is one, and a union has one for each member (#1971).
#[derive(Default)]
struct Probes {
    made: Vec<String>,
    known: BTreeSet<String>,
}

impl Probes {
    fn push(&mut self, key: String) {
        self.known.insert(key.clone());
        self.made.push(key);
    }

    fn contains(&self, key: &str) -> bool {
        self.known.contains(key)
    }
}

/// The sets the walk made (§6.21) and how each is drawn (`Walk::sets`).
struct SetState<'a> {
    /// Every set the walk made, by absolute name — see `sets::Site`.
    made: BTreeMap<String, sets::Site>,
    /// Those drawn as elements (`lowering`), by the same name, with what each is judged by.
    lowered: BTreeMap<String, crate::lowering::Form>,
    /// The sets the elaborator refused as elements, walked as sets (`expand_with`).
    unlowered: &'a BTreeSet<String>,
    /// Whether the uses of sets are being applied, so a set made now is made inside one.
    applying: bool,
    /// Every region solid's probe — see `Expansion::probes`.
    probes: Probes,
    /// Each point a `some` binds, its quantifier and its set's point — see `Expansion::binders`.
    binders: BTreeMap<String, (String, String)>,
    /// Each point bound along a drawn curve — see `Expansion::ranging`.
    ranging: BTreeMap<String, (bool, Span, crate::syntax::StmtId)>,
    /// Each line whose piece a claim puts on a face — see `Expansion::pieces`.
    pieces: BTreeMap<String, String>,
    /// Each band of a recognised sheet at a probe (#645) — see `Expansion::sheets`.
    sheets: Vec<developable::SheetInfo>,
    shells: Vec<developable::EnclosedInfo>,
    /// See `SourceMap::sets`.
    by: BTreeMap<String, crate::syntax::StmtId>,
    /// Those of `probes` a solid's set is read at: its own, and each a statement of that set reads
    /// another at (a `some`'s binder, a complement's point).  A claim's or a measurement's is none.
    of_solids: BTreeSet<String>,
    /// Those a measurement in a solid's set reads another set at (`measured_sets`), and each point
    /// that set reads another at in turn: what is in a closed curve there is in its face (`bounded`).
    measured: BTreeSet<String>,
    /// See `SourceMap::made_of`.
    made_of: BTreeSet<String>,
    /// The last set `made_with` noted, and how much of its name it shared with what it was for.
    noted: (String, usize),
    /// Where a set's body names what is nothing, said so (`Walk::set_names`).
    said: BTreeSet<Span>,
    /// The sets whose body reads a number, a word or a call that is not there, said so
    /// (`Walk::set_reads`), or that are in a ring of sets or read one (`Walk::set_rings`): what
    /// uses one is quiet.
    broken: BTreeSet<String>,
    /// Whether the names of each set's body were judged (`Walk::set_names`).
    judged: bool,
    /// How many of `made` a round has asked what their points are in (`Site::told`).
    told: usize,
    /// How many errors were said, one said already counted again each time: whether a use of a
    /// set was refused is whether this grew.
    errors: usize,
    /// See `Expansion::surfaces`.
    surfaces: BTreeMap<(String, String), surfaces::Told>,
    /// See `Expansion::refused`.
    refused: BTreeSet<String>,
    /// Each solid that is a sweep its set says, and that set.
    swept: BTreeMap<String, String>,
    /// What a set refused leaves unmade: each solid swept over it, and what a family's call given
    /// what its body does not take would have made of its own (`Walk::miscalled`).
    unmade: BTreeSet<String>,
    /// Whether the walk has stopped at a limit since this was cleared: what the use being applied
    /// makes is cut short.
    cut: bool,
    /// Where each set made in a definition was (`sets::Within`), and that of the set whose body is
    /// being expanded.
    within: Vec<sets::Within>,
    using: Option<usize>,
    /// The points no drawing places whose uses of sets were cut off at a limit, and the solids read
    /// at them (`Walk::unplaced`).
    unplaced: BTreeSet<String>,
}

/// A document statement whose `a meets b` read a solid not built where the drawing stands
/// (`Expansion::unbuilt`, #994).
#[derive(Clone, Debug, PartialEq)]
pub struct Unbuilt {
    /// The document's statement.
    pub at: Span,
    /// The solid, by its absolute name.
    pub solid: String,
    /// Why its boundary is not built (`solid::faces::Unread::Unbuilt`).
    pub why: String,
}

/// **A solid's faces as the elaborator names them** (#183 F4): each by the path it is named by
/// from the solid, and which of them meet (#625, `Meets`) and how each lies (#763, `Lays`), where
/// its boundary says — in each layer the solid's rounds stand in (`Layers`, `Layered`, #879) —
/// and where it does not, why (`Unread`, #994).
#[derive(Clone, Debug)]
pub struct Listed {
    pub paths: Vec<crate::solid::faces::FacePath>,
    pub layers: crate::solid::faces::Layers,
    pub read: Result<crate::solid::faces::Layered, crate::solid::faces::Unread>,
}

/// **What the elaborator names for the walk off the drawing** (#183 F4, #763): each solid a
/// block runs over the faces of (`Listed`), by its absolute name, and each direction a set
/// holds a face against — read where the drawing is seeded, or where a pass before solved
/// (#761) — and the names of the directions read so, to read again where they are cleared.
#[derive(Clone, Debug, Default)]
pub struct Named {
    pub faces: BTreeMap<String, Listed>,
    pub directions: Directions,
    pub asked: BTreeSet<String>,
    /// How many copies each block whose count measures the solved drawing makes (#1056), by its
    /// `Counted::key`: read where a pass before solved.
    pub counts: BTreeMap<String, Count>,
    /// The link of a chain each point put on a side of the family run over it starts by, by
    /// `LinkWanted::key` (#1576).
    pub links: BTreeMap<String, usize>,
}

impl Named {
    /// Nothing named, to be named again at another pose: the directions asked of kept by name,
    /// and the counts read.
    pub fn clear(&mut self) {
        self.faces.clear();
        self.links.clear();
        self.directions.clear();
    }

    /// `more` named beside what is.
    pub fn extend(&mut self, more: Named) {
        self.faces.extend(more.faces);
        self.asked.extend(more.directions.keys().cloned());
        self.directions.extend(more.directions);
        self.counts.extend(more.counts);
        self.links.extend(more.links);
    }
}

/// **The directions a set holds faces against, where the drawing is seeded** (#763): an
/// axis's, a line's from its first point to its second, a frame's `u`, `v` and `normal`, by the
/// absolute name a set reads it by — what `a parallel std.z` holds a face against.  Given with
/// the faces, each once a walk has wanted it (`Expansion::directions_wanted`); and with them each
/// point a set's `p in a` asks a face of (#993).
pub type Directions = BTreeMap<String, Drawn>;

/// What a name a set holds a face against stands for, where the drawing stands: the way it
/// runs, or the world point it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Drawn {
    Direction([f64; 3]),
    Point([f64; 3]),
}

/// **What a document statement's blocks over a solid's faces run over** (#994): what is said of
/// it (`Walk::tally`) — how many faces, and how many of them meet — as the first is expanded,
/// and in the one E103 where its expansion passes the limit; how many copies its sets of
/// faces will hold as its faces meet, where its boundary says or its field's is taken to; the
/// statements its blocks over faces have made so far, and how many copies held.  What an expansion is projected to
/// by, to be refused before it is made (`Walk::projection`).
struct Tally {
    said: String,
    will: Option<usize>,
    made: usize,
    held: usize,
}

/// The solids' faces read as sets, and the blocks over them (`Walk::faces`).
#[derive(Default)]
struct FaceState {
    /// Each solid's faces, where the elaborator has said (#183 F4) — see
    /// `Expansion::face_repeats`.
    given: BTreeMap<String, Listed>,
    /// Every solid the walk has declared, by its absolute name, wherever its declaration stands
    /// while a block's copies are made.
    solids: BTreeSet<String>,
    repeats: BTreeSet<String>,
    /// See `Expansion::faces_asked`.
    asked: std::cell::RefCell<BTreeSet<String>>,
    /// Every set of faces met, by its absolute name, and the faces in it once it is made (#993).
    sets: BTreeMap<String, Option<queries::Members>>,
    /// Each set of faces written in a block of the document's, and why none of its copies' holds a
    /// face, or `None` once one does (W116).
    empty: BTreeMap<Span, Option<String>>,
    /// See `Expansion::face_sets`.
    waiting: Vec<Waiting>,
    /// The paths past a solid a condition only compares (`Walk::compared_past`).
    compared: Vec<FacePast>,
    /// See `Expansion::apart`.
    apart: BTreeSet<Apart>,
    /// See `Expansion::flush`: by the solid and its layer, the statement that asked first.
    flush: std::cell::RefCell<BTreeMap<(String, usize), Span>>,
    /// Whether the claims over faces are read (`claim_faces`): each is judged where the drawing solves and
    /// selects nothing here, so what it asks of flush faces is not kept to be read again.
    claiming: bool,
    /// See `Expansion::pruned`.
    pruned: Vec<Pruned>,
    /// Each list of faces a `Pruned` holds, once, with the order it was first met in (#994):
    /// what every block listing them alike shares.
    lists: BTreeMap<std::sync::Arc<[String]>, usize>,
    /// Each `Pruned` in `pruned` by its statement, solid, face, list (by its order in `lists`)
    /// and the pairs it read apart, to its place there: what the same record is not kept twice by.
    recorded: BTreeMap<(Span, String, String, usize, Vec<(u32, u32)>), usize>,
    /// What each document statement's blocks over a solid's faces run over, by the statement —
    /// see `Tally`.
    tally: BTreeMap<Span, Tally>,
    /// Each solid's faces in `given` by name from the solid, to their place in its paths: what
    /// a set looks a face up by, as often as it is asked (#994).
    index: BTreeMap<String, BTreeMap<String, usize>>,
    /// What the sets of faces under each application read of faces and made (#962), by its number
    /// (`By::nth`) — see `Expansion::unmade`.
    selecting: BTreeMap<u32, Selecting>,
    /// What is judged under as the walk stands, and how many applications it has numbered.
    judged: By,
    applied: u32,
    /// See `Expansion::along`.
    along: Vec<SetRead>,
    /// See `Expansion::every`: added to as a set of faces is asked its conditions.
    every: std::cell::RefCell<Vec<every::List>>,
    /// The directions drawn, where the elaborator has said (`Directions`).
    directions: Directions,
    /// See `Expansion::directions_wanted`.
    wanted: BTreeSet<String>,
    /// See `Expansion::unread`.
    unread: BTreeSet<Span>,
    /// See `Expansion::unbuilt`.
    unbuilt: Vec<Unbuilt>,
    /// See `Expansion::across`.
    across: Vec<Across>,
    /// The document's own statement being walked — its root body's — where a block set aside
    /// was met: what a fault deep in what it expands to is said at (#625).
    at: Span,
    /// See `Expansion::face_planes` and `face_axes`.
    planes: Vec<FacePlane>,
    axes: Vec<FaceAxis>,
    /// See `Expansion::stations_beside`.
    stations: Vec<StationBeside>,
    /// See `Expansion::links_wanted`, and the links said (`Named::links`).
    links_wanted: Vec<LinkWanted>,
    links: BTreeMap<String, usize>,
    /// The point the face being read is said of (`Walk::leg_read`).
    by: Option<String>,
    /// See `Expansion::curve_places`.
    places: Vec<CurvePlace>,
    /// See `Expansion::round_sides`.
    rounds: Vec<RoundSide>,
}

/// Expand a program's root component into a flat list of declarations, constraints, gauges and
/// orientations, with every name made absolute.
pub fn expand(prog: &Program, units: Units) -> Expansion {
    expand_with(prog, units, &BTreeSet::new())
}

/// `expand`, with the sets named in `unlowered` walked as sets though their bodies are elements'
/// — those the elaborator refused (`lowering::refused`).
pub fn expand_with(prog: &Program, units: Units, unlowered: &BTreeSet<String>) -> Expansion {
    expand_faces(prog, units, unlowered, &Named::default())
}

/// `expand_with`, each solid a block runs over the faces of given its faces (#183 F4), and the
/// directions drawn a set may hold one against (#763).
pub fn expand_faces(
    prog: &Program,
    units: Units,
    unlowered: &BTreeSet<String>,
    named: &Named,
) -> Expansion {
    // a call whose group or set argument is none is said at the argument, and its body, which
    // reads nothing else, is not walked (#317): which arguments are none is known only once every
    // name is, so the walk that finds one is made again knowing it — and again where what is not
    // made leaves another call an argument that names nothing
    // — and a number argument that is none likewise (#1854), read above the call and from outside
    // it by what the first walk had not yet found refused
    // — and a curve over an instance a relation was left out of likewise (#1970)
    let (mut void, mut unread, mut unstated) = <(BTreeSet<_>, BTreeSet<_>, BTreeSet<_>)>::default();
    loop {
        let mut w = Walk::new(prog, units, None);
        w.checks.void = void.clone();
        w.checks.unread = unread.clone();
        w.checks.unstated = unstated.clone();
        let (expansion, found) = expand_root(w, prog, unlowered, named);
        let known = void.len() + unread.len() + unstated.len();
        void.extend(found.voided);
        unread.extend(found.unread);
        unstated.extend(found.unstated);
        if void.len() + unread.len() + unstated.len() == known {
            return expansion;
        }
    }
}

/// The arguments a walk found refused, by the absolute name of the formal each was for.
struct Found {
    /// See `Checks::voided`.
    voided: BTreeSet<String>,
    /// See `Checks::refused_formals`.
    unread: BTreeSet<String>,
    /// See `Checks::left_out`.
    unstated: BTreeSet<String>,
}

/// The walk `w` of a program's root, and the arguments it found refused.
fn expand_root<'a>(
    mut w: Walk<'a>,
    prog: &'a Program,
    unlowered: &'a BTreeSet<String>,
    named: &Named,
) -> (Expansion, Found) {
    w.sets.unlowered = unlowered;
    w.faces.given = named.faces.clone();
    w.faces.index = named.faces.iter().map(|(solid, listed)| {
        (solid.clone(), listed.paths.iter().enumerate().map(|(k, f)| (f.text(), k)).collect())
    }).collect();
    w.faces.directions = named.directions.clone();
    w.counts = named.counts.clone();
    w.faces.links = named.links.clone();
    let root = prog.root();
    // A definitions-only file has nothing to expand. In particular, imported parameters must
    // not be evaluated in a unit system that only an eventual instantiating model will supply.
    if root.body.is_empty() {
        return w.finish_found();
    }
    let scope = Scope { prefixes: vec![String::new()], ..Scope::default() };
    w.body(&root.body, &scope, &mut Vals::default(), &[], 0);
    w.finish_found()
}

/// Expand one component **over its formals** — the form a curve is compiled from (§6.5).
///
/// The entity formals are names the body may reach (`c`, `c.center`), bound to nothing: what
/// they denote is the curve's own business, a column of its variable table per coordinate.  The
/// numeric formals are variables too, so nothing that reads one is worked out — see `Sym`.  What
/// comes out is the body as a flat list of statements under an empty prefix, exactly as a drawn
/// instance's would come out under its own, with `param`s, nested instances and repetition all
/// done here and not again by the compile.  The constants of its file are its numbers here as on
/// the sheet: `document` is the document's, as the walk that bound the instance worked them out.
pub(crate) fn expand_component(prog: &Program, comp: &Component, units: Units,
                               document: &FileNumbers) -> Expansion {
    let mut w = Walk::new(prog, units, Some(Sym::default()));
    w.constants.insert(None, document.clone());
    let (constants, unknowns) = w.file_numbers(comp.module);
    let scope = Scope {
        prefixes: vec![String::new()],
        closed: true,
        module: comp.module,
        forbidden: Outside { unknowns, ..Outside::default() },
        ..Scope::default()
    };
    let mut vals = Vals::over(constants);
    for f in &comp.formals {
        vals.bind(&f.name.text);
        match f.ty {
            Ty::Ent(_) | Ty::Path | Ty::Group | Ty::Set => {
                w.names.insert(f.name.text.clone());
            }
            // a variable of the curve: a free value named after itself, which the ordinary
            // walk carries into every text that reads it
            ty => {
                vals.insert(f.name.text.clone(), free(f.name.text.clone(), ty));
            }
        }
    }
    w.formals = comp.formals.iter().filter_map(|f| match f.ty {
        Ty::Ent(k) => Some((f.name.text.clone(), k)),
        _ => None,
    }).collect();
    w.body(&comp.body, &scope, &mut vals, &[], 1);
    let mut ex = w.finish();
    ex.declare_opposites();
    ex
}

impl<'a> Walk<'a> {
    fn new(prog: &'a Program, units: Units, sym: Option<Sym>) -> Walk<'a> {
        let std_module = prog.modules.iter().position(|m| m.name == "std");
        let standard = std_module.and_then(|k| prog.component_in(Some(k), "StandardDatums"));
        let declared = |c: &'a Component| c.body.iter().filter_map(|st| match &st.kind {
            StmtKind::Decl(d) => Some((d.name.key().text.clone(), d.kind)),
            _ => None,
        });
        let shadowed = prog.root().body.iter().any(|st| match &st.kind {
            StmtKind::Instance(i) => i.name.text == "std",
            StmtKind::Decl(d) => d.name.key().text == "std",
            StmtKind::Group(g) => g.name.text == "std",
            _ => false,
        });
        // the datums are the standard library's names like any other (§14.4): a file reaches
        // `std.front` through a `use std` of its own — the document at its root and in its
        // definitions, a module in its definitions (#524) — and they are made where any does
        let made = sym.is_none() && standard.is_some() && !shadowed;
        let files: BTreeSet<Option<usize>> = std::iter::once(None)
            .chain((0..prog.modules.len()).map(Some))
            .filter(|&f| made && prog.uses_of(f).contains(&"std"))
            .collect();
        // a given module's body is a name of the document's root, where the document `use`s it
        let given = given::Given::new(prog);
        let given_names: BTreeSet<String> =
            if sym.is_none() { given.document_names().cloned().collect() } else { BTreeSet::new() };
        let shapes = interfaces::shapes(prog);
        Walk {
            access: Default::default(),
            prog,
            units,
            out: Default::default(),
            names: if !files.is_empty() {
                declared(standard.unwrap()).map(|(n, _)| format!("std.{n}")).collect()
            } else { BTreeSet::new() }.into_iter().chain(given_names.iter().cloned()).collect(),
            formals: Vec::new(),
            solid_names: given_names,
            said: BTreeMap::new(),
            directions: BTreeSet::new(),
            faced: BTreeSet::new(),
            faced_names: BTreeSet::new(),
            aliases: Vec::new(),
            on_paths: BTreeSet::new(),
            listed: Vec::new(),
            alias_keys: Default::default(),
            instances: Vec::new(),
            bodies: BTreeMap::new(),
            sym,
            file_vals: Default::default(),
            module_vals: vec![None; prog.modules.len()],
            constants: BTreeMap::new(),
            diagnostics: Vec::new(),
            overflowed: false,
            called: BTreeSet::new(),
            standard: Datums {
                files,
                own: std_module.and_then(|k| prog.component_in(Some(k), "FrameDatums"))
                    .into_iter().flat_map(declared).collect(),
                given,
                ..Datums::default()
            },
            group_names: BTreeSet::new(),
            group_aliases: BTreeMap::new(),
            defined_groups: BTreeSet::new(),
            gives: gives::given_shapes(prog, &shapes),
            views: BTreeMap::new(),
            shapes,
            typed: BTreeMap::new(),
            checks: Checks::default(),
            aside: Aside::default(),
            unknowns: BTreeMap::new(),
            parameters: BTreeMap::new(),
            materials: BTreeMap::new(),
            values: BTreeMap::new(),
            limits: BTreeMap::new(),
            value_claims: Vec::new(),
            measured_claims: Vec::new(),
            face_claims: Vec::new(),
            counted: Vec::new(),
            counts: BTreeMap::new(),
            claims_judged: BTreeSet::new(),
            readings: Vec::new(),
            sheets: BTreeMap::new(),
            spline_names: BTreeSet::new(),
            edge_names: BTreeMap::new(),
            beside: Vec::new(),
            sheet_points: BTreeMap::new(),
            instantiating: Vec::new(),
            rings: Rings::default(),
            words: WordState::default(),
            sets: SetState {
                made: BTreeMap::new(),
                lowered: BTreeMap::new(),
                unlowered: &NONE,
                applying: false,
                probes: Probes::default(),
                binders: BTreeMap::new(),
                ranging: BTreeMap::new(),
                pieces: BTreeMap::new(),
                sheets: Vec::new(),
                shells: Vec::new(),
                by: BTreeMap::new(), said: BTreeSet::new(), broken: BTreeSet::new(),
                errors: 0, surfaces: BTreeMap::new(), refused: BTreeSet::new(),
                swept: BTreeMap::new(), unmade: BTreeSet::new(),
                judged: false,
                told: 0,
                cut: false,
                within: Vec::new(),
                using: None,
                unplaced: BTreeSet::new(),
                of_solids: BTreeSet::new(),
                measured: BTreeSet::new(),
                made_of: BTreeSet::new(),
                noted: (String::new(), 0),
            },
            developing: Vec::new(),
            developed: Vec::new(),
            panels: Vec::new(),
            rails_seen: Default::default(),
            twins: Vec::new(),
            carried_planes: BTreeMap::new(),
            reflected: Vec::new(),
            opposites: BTreeMap::new(),
            reflected_groups: BTreeSet::new(),
            reflected_points: BTreeMap::new(),
            normals: BTreeSet::new(),
            charts: BTreeSet::new(),
            joints: BTreeSet::new(),
            quiet: BTreeSet::new(),
            faces: FaceState::default(),
            held: Held::default(),
            same: same::Same::default(),
        }
    }

    fn err(&mut self, code: Code, span: Span, message: impl Into<String>) {
        self.diagnostic(Diag::new(code, span, None, message.into()));
    }

    /// **The statements whose blocks over a solid's faces may have selected no edge** (#962), each
    /// in each instance that states it (#1901): one with an application whose sets read faces, none
    /// of its applications' refused nor reading faces whose meeting no boundary says, nor over a
    /// path said to name no face (W116) — where an application paired faces, every pair asked of
    /// its one solid (to be read edge by edge where the drawing is solved); where none did and none
    /// was made, its blocks ran over one face alone.  An application that read none (a set empty in
    /// this copy) is none of it.  Taken out of the state, as `finish` hands it on.
    fn unmade(&mut self) -> Vec<Unmade> {
        let mut all: BTreeMap<(Span, String), Option<Unmade>> = BTreeMap::new();
        for s in std::mem::take(&mut self.faces.selecting).into_values() {
            let Some(of) = s.by.of.clone().filter(|_| s.asked || s.unsure) else { continue };
            let selected = self.selected(s);
            let unmade = all.entry((of.site.span, of.instance.clone()))
                .or_insert_with(|| Some(Unmade { of: (*of).clone(), uses: Vec::new() }));
            match selected {
                Some(s) => if let Some(u) = unmade { u.uses.extend(s) },
                // of one that cannot be told, nothing is said of the statement
                None => *unmade = None,
            }
        }
        all.into_values().flatten().filter(|u| !u.uses.is_empty()).collect()
    }

    /// What one application selected, to be judged; `Some(None)` where it ran over no face, `None`
    /// where it cannot be told (`unmade`).
    fn selected(&self, s: Selecting) -> Option<Option<Selected>> {
        let of = s.by.of.as_ref()?;
        if s.unsure || self.diagnostics.iter()
            .any(|d| d.code == Code::W116 && d.span == of.site.span) {
            return None;
        }
        let Some((solid, ..)) = s.blocks.first() else { return Some(None) };
        // the pairs a set read are among those it asked; those its blocks made no copy of are
        // not (#994)
        if s.blocks.iter().any(|b| &b.0 != solid) || s.pairs.iter().any(|p| &p.0 != solid)
            || s.pruned.iter().any(|&k| &self.faces.pruned[k].solid != solid) {
            return None;
        }
        // what a block written by hand makes in a copy is its own: made, it is something
        if of.block && s.made > 0 {
            return None;
        }
        // where no set paired two, one face, and no copy made
        let faces = || s.blocks.iter().flat_map(|b| &b.2).collect::<BTreeSet<_>>().len();
        if s.pairs.is_empty() && s.pruned.is_empty() && (s.made > 0 || faces() != 1) {
            return None;
        }
        Some(Some(Selected {
            path: of.site.path.clone(),
            solid: solid.clone(),
            blocks: s.blocks.into_iter().map(|(_, called, listed)| (called, listed)).collect(),
            pairs: s.pairs.into_iter().map(|(_, faces, layer)| (faces, layer)).collect(),
            pruned: s.pruned.into_iter().collect(),
        }))
    }

    /// **What `st`'s faces are judged under** (#1901, W120), met at `path` in `scope`: the
    /// statement itself — a word's use or an instance wherever a body or a block of its author's
    /// holds it, and a block or a set of faces that is a body's own.  What stands in a word's body
    /// is its use's; a statement of `std`'s is that of the author's that reached it; and one in a
    /// `when` stands as the `when` does.
    fn judge_under(&mut self, st: &Stmt, scope: &Scope, path: &[PathStep]) {
        let within = self.faces.judged.within;
        let to = match &st.kind {
            // a word's body is its use's, but for a component it makes an instance of
            StmtKind::Instance(_) if within == Within::Word => {
                self.faces.judged.within = Within::Body;
                return;
            }
            _ if within == Within::Word => return,
            // (a relation the language defines makes no block)
            StmtKind::Relation(r) if r.form.written()
                .is_some_and(|w| !crate::constraints::builtin_word(&w.word.text, w.fixity)) => Within::Word,
            StmtKind::Instance(_) => Within::Body,
            StmtKind::Block(b) if b.kind != crate::syntax::BlockKind::When => Within::Block,
            StmtKind::Faces(_) => within,
            _ => return,
        };
        self.faces.judged.within = to;
        let own = within == Within::Body
            || matches!(&st.kind, StmtKind::Relation(_) | StmtKind::Instance(_));
        let authored = self.prog.owns(st.span) || self.prog.source_at(st.span.lo as usize).0
            .is_none_or(|k| !crate::modules::is_std(&self.prog.modules[k].name));
        if !own || !authored {
            return;
        }
        let site = crate::program::Site {
            stmt: st.id, span: st.span, path: crate::program::InstPath(path.to_vec()),
        };
        self.faces.judged.of = Some(std::rc::Rc::new(Stated {
            site, instance: scope.owner.trim_end_matches('.').to_string(), under: self.faces.at,
            block: matches!(to, Within::Block),
        }));
        self.apart_from_others();
    }

    /// Another application of a word begun under the statement in hand.
    fn apart_from_others(&mut self) {
        self.faces.applied += 1;
        self.faces.judged.nth = self.faces.applied;
    }

    /// What the application `by` selected, so far.
    fn selecting(&mut self, by: &By) -> &mut Selecting {
        self.faces.selecting.entry(by.nth)
            .or_insert_with(|| Selecting { by: by.clone(), ..Selecting::default() })
    }

    /// An error said once at its place, however many times the walk passes it — a block in a
    /// component instantiated thirty times is one mistake.
    fn once(&mut self, code: Code, span: Span, message: impl Into<String>) {
        if !self.diagnostics.iter().any(|d| d.code == code && d.span == span) {
            self.err(code, span, message);
        } else {
            self.sets.errors += 1;
        }
    }

    fn diagnostic(&mut self, diag: Diag) {
        self.sets.errors += usize::from(diag.severity() == crate::program::Severity::Error);
        // a text refused for reading a definition that did not work out says nothing (#824):
        // the definition's own error, where it is written, is the one
        if diag.message.contains(values::UNWORKED) {
            return;
        }
        if self.diagnostics.len() < 200 {
            self.diagnostics.push(diag);
        }
    }

    /// The standard datums' component and the scope its statements are walked in, where the
    /// drawing has them (a `use std` in any file read).
    fn datums(&self) -> Option<(&'a Component, Scope)> {
        if self.standard.files.is_empty() {
            return None;
        }
        let comp = self.std_component("StandardDatums")?;
        Some((comp, Scope { prefixes: vec!["std.".into()], module: comp.module, ..Scope::default() }))
    }

    /// `std`'s component `name`.
    fn std_component(&self, name: &str) -> Option<&'a Component> {
        self.prog.component_in(self.prog.modules.iter().position(|m| m.name == "std"), name)
    }

    /// Frame `abs`, declared at `path` (`Datums::frames`): its own datums' names made with it, a
    /// key no source can spell, so a name only to a body reading them as `std` (#542).
    fn declare_frame(&mut self, abs: String, reads: Option<(Ref, Scope)>, path: &[PathStep]) {
        let made = keys::frame_datums(&abs);
        self.names.extend(self.standard.own.keys().map(|d| format!("{made}{d}")));
        self.standard.frames.insert(abs, Frame { reads, path: path.to_vec() });
    }

    /// **A frame's own standard datums** (#542), for every frame a body standing in it read one
    /// of (`Datums::read`): `std`'s `FrameDatums` walked under `keys::frame_datums`, its formal
    /// the frame, once a frame and where the frame is declared — after the document's own and the
    /// world's, which resolution by name lets every body read whatever order they are made in.
    fn frame_datums(&mut self) {
        let Some(comp) = self.std_component("FrameDatums") else { return };
        let [formal] = &comp.formals[..] else { return };
        let frames = self.standard.read.borrow().clone();
        for frame in frames {
            let prefix = keys::frame_datums(&frame);
            let root = Scope::absolute();
            let given = Ref::dotted(&frame, formal.name.span);
            self.aliases.push((format!("{prefix}{}", formal.name.text), given, root));
            // named by no name a reader sees: they are read only as a body's `std`
            let mut scope = Scope { prefixes: vec![prefix], module: comp.module, ..Scope::default() };
            scope.stamps.anonymous = true;
            let mut vals = Vals::of(self.module_params(comp.module.unwrap()));
            let path = self.standard.frames.get(&frame).map(|f| f.path.clone()).unwrap_or_default();
            self.body(&comp.body, &scope, &mut vals, &path, 1);
            // the world a frame with a value carries is said by its planes, `std.front in f`
            if let Some(top) = self.carried_planes.get(&frame).cloned() {
                for d in self.standard.own.keys() {
                    let said = top.replacen("std.top", &format!("std.{d}"), 1);
                    self.carried_planes.insert(format!("{}{d}", keys::frame_datums(&frame)), said);
                }
            }
        }
    }

    fn finish(self) -> Expansion {
        self.finish_found().0
    }

    /// `finish`, and the arguments found to be no group, set or number where one is taken.
    fn finish_found(mut self) -> (Expansion, Found) {
        // a solid swept from a curve is swept from its face, before a block reads its faces
        self.bounded_faces(None);
        self.expand_pending();
        self.memberships(None);
        self.expand_fits();
        self.expand_sheets();
        // what each reading at an instant reads, once every name is known (#391 S2): a solid's
        // faces are named of what it is
        self.settle_readings();
        // a set's uses, once every set is known (§6.21) — a solid's faces among them — and a use
        // may hold a block over a chain
        // (a set a body is made with is a solid first, [0.412])
        self.tools();
        self.bounded_faces(None);
        self.face_sets();
        self.expand_sets();
        // each development, its set known (#645)
        self.developments();
        self.expand_pending();
        // and one a block over a chain, a set or a solid's faces stated
        if self.tools() {
            self.face_sets();
            self.expand_sets();
        }
        self.bounded_faces(None);
        self.expand_fits();
        self.expand_sheets();
        self.listed_names();
        let (mut flat, mut aliases) = self.resolve();
        // the given bodies the document read, declared before everything else (#993 stage 2)
        let (mut given, misplaced) = self.given_bodies();
        given.append(&mut flat);
        flat = given;
        let lowered = self.to_judge(&aliases);
        if let Some((comp, scope)) = self.datums() {
            // A document that says `use std` has the standard datums, as a CAD part has its
            // origin planes, whether or not anything refers to them yet: the workspace offers
            // them as places to draw.  They are ordinary library statements with their own spans.
            // They follow the document's own, so its points keep the indices they would have
            // without them; resolution is by name, so nothing reads them the worse for it.
            let mut vals = Vals::of(self.module_params(comp.module.unwrap()));
            self.body(&comp.body, &scope, &mut vals, &[], 1);
            self.frame_datums();
            self.expand_pending();
            let (mut datums, resolved) = self.resolve();
            flat.append(&mut datums);
            aliases = resolved;
        }
        let unmade = self.unmade();
        let set_paths = self.set_paths();
        // quiet is never success: what kept a reader quiet was said (#824, #1854)
        debug_assert!(self.sym.is_some() || self.checks.unworked.is_empty()
            || self.diagnostics.iter().any(|d| d.severity() == crate::program::Severity::Error),
            "nothing said of {:?}", self.checks.unworked);
        let found = Found {
            voided: std::mem::take(&mut self.checks.voided),
            unread: std::mem::take(&mut self.checks.refused_formals),
            unstated: std::mem::take(&mut self.checks.left_out),
        };
        (Expansion {
            private_names: std::rc::Rc::unwrap_or_clone(self.access).private,
            flat,
            diagnostics: self.diagnostics,
            instances: self.instances,
            aliases,
            on_paths: self.on_paths,
            unknowns: self.unknowns,
            parameters: self.parameters,
            materials: self.materials.into_iter().filter_map(|(k, m)| Some((k, m?))).collect(),
            values: self.values,
            limits: self.limits,
            value_claims: self.value_claims,
            measured_claims: self.measured_claims,
            face_claims: self.face_claims,
            counted: self.counted,
            rings: self.rings.infos,
            lowered,
            twins: self.twins,
            carried_planes: self.carried_planes,
            beside: self.beside,
            reflected: self.reflected,
            opposites: self.opposites,
            normals: self.normals,
            charts: self.charts,
            joints: self.joints,
            quiet: self.quiet,
            misplaced,
            probes: self.sets.probes.made,
            surfaces: self.sets.surfaces,
            refused: self.sets.refused,
            binders: self.sets.binders,
            ranging: self.sets.ranging,
            pieces: self.sets.pieces,
            sheets: self.sets.sheets,
            shells: self.sets.shells,
            sets: self.sets.by,
            made_of: self.sets.made_of,
            developed: self.developed,
            panels: self.panels,
            face_repeats: self.faces.repeats,
            faces_asked: self.faces.asked.into_inner(),
            face_sets: self.faces.waiting,
            face_planes: self.faces.planes,
            face_axes: self.faces.axes,
            stations_beside: self.faces.stations,
            links_wanted: self.faces.links_wanted,
            curve_places: self.faces.places,
            round_sides: self.faces.rounds,
            kinds: self.checks.kinds,
            held: self.held.names,
            reads: self.held.reads,
            joint_reads: self.checks.joint_reads,
            apart: self.faces.apart.into_iter().collect(),
            flush: self.faces.flush.into_inner().into_iter().filter_map(|((solid, layer), at)| {
                let held = self.faces.given.get(&solid)?.read.as_ref().ok()?.flush(layer).clone();
                Some(FlushRead { solid, layer, at, held })
            }).collect(),
            pruned: self.faces.pruned,
            unmade,
            along: self.faces.along,
            every: self.faces.every.into_inner(),
            directions_wanted: self.faces.wanted,
            set_paths,
            named_past: self.checks.past,
            unread: self.faces.unread,
            unbuilt: self.faces.unbuilt,
            across: self.faces.across,
            overflowed: self.overflowed,
        }, found)
    }
}

/// A path read past `of` where a set's body names it: what the elaborator, which knows a solid's
/// faces, checks names one of them.
#[derive(Clone, Debug, PartialEq)]
pub struct FacePast {
    pub of: String,
    pub path: Vec<String>,
    pub at: Span,
}

/// A definition that came to no number and is written as a path past a solid, `side :=
/// part.block.r`: the path and where, the name defined, and the path as written.
#[derive(Clone, Debug, PartialEq)]
pub struct NamedPast {
    pub past: FacePast,
    pub name: String,
    pub written: String,
}

// Object file schema.
crate::record!(FacePast { of, path, at });
crate::record!(NamedPast { past, name, written });
crate::record!(AlongRead { solid, face, layer, along, line, held });
crate::record!(Apart { solid, faces, layer, at });
crate::record!(FlushRead { solid, layer, at, held });
crate::record!(ThroughRead { solid, face, layer, point, held });
crate::record!(MeasuredRead { cond, faces, held });
crate::record!(FaceAt { name, solid, face, layer });
crate::choice!(FaceRead { Meets { solid, faces, layer, held }, Along(a0), Through(a0), Measured(a0),
    Every(a0), Taken { solid, faces, layer }, Fixed(a0) });
crate::record!(MeasuredClaim { text, span, prefix, prefixes, cond, env, over });
crate::record!(Pruned { solid, face, faces, apart, at });
crate::choice!(Truth { Is(a0), Read(a0, a1), And(a0, a1), Or(a0, a1), Not(a0) });
crate::record!(Unbuilt { at, solid, why });
crate::record!(Unmade { of, uses });
crate::record!(Stated { site, instance, under, block });
crate::record!(Selected { path, solid, blocks, pairs, pruned });
crate::record!(ValueClaimed { text, span, holds, reads, drawn, within, limits });
crate::record!(Valued { value, dim });
crate::record!(SetRead { at, set, truth, reads });
